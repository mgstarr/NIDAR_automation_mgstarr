"""Survivor tagger node: detected survivors -> positions on the map -> 1 m grid cells.

For every detection it takes the depth inside the box (how far the survivor is), the drone's own
position at the moment the picture was taken (where that is on the map), and combines all
sightings of the same survivor into one tag. The method is the tagging team's library
(external/NIDAR-Tagging); this node connects it to our topics. The walls on the map (walls.py) add two
things: the 1 m grid is laid along them, because the map as a whole is slightly turned, and they are
removed from the depth picture, so that neither a wall nor a pattern on it is taken for a person.

Subscribes: /detection/survivors (vision_msgs/Detection2DArray, stamp = picture time),
            /camera/depth/image_rect_raw + /camera/color/camera_info (same pixels as the colour image),
            /odom and TF map -> odom (own position), TF base_link -> camera, /mission/state,
            /map (walls for the grid, result picture).
Publishes:  /survivor_tagging/tags (survivor_tagging_msgs/SurvivorTagArray, latched),
            /survivor_tagging/markers (MarkerArray for RViz, sent again every second),
            /survivor_tagging/telemetry (TelemetryPacket: 25-byte records for a slow radio link),
            /survivor_tagging/diagnostics (std_msgs/String, JSON, 1 Hz),
            /survivor_tagging/candidates (std_msgs/String, JSON, 1 Hz: survivors seen fewer than
            min_sightings times, with map position; the explorer goes back to confirm them).
Services:   /survivor_tagging/set_grid_registration (official grid; it is then no longer moved),
            /survivor_tagging/commit_final_tags (final list).
Files:      <result_dir>/<date_time>/survivor_map.png and survivors.json when the mission is over.
Parameters: config/tagging.yaml.
"""

from __future__ import annotations

import json
import math
from collections import deque
from datetime import datetime
from pathlib import Path

import cv2
import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from survivor_tagging_msgs.msg import SurvivorTagArray, TelemetryPacket
from survivor_tagging_msgs.srv import CommitFinalTags, SetGridRegistration
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection2DArray
from visualization_msgs.msg import MarkerArray

from airmouse_tagging import markers as M
from airmouse_tagging.inputs import (BODY_FRAME, DEFAULTS, MAP_FRAME, detections_input, forget_glimpses,
                                     grid_request, library_config, map_pose_input, name_survivors,
                                     person_only, transform_matrix)
from airmouse_tagging.picture import result_picture
from airmouse_tagging.walls import arena_on_map, in_arena, straight_walls
from survivor_tagging_ros.convert import dict_to_msg
from survivor_tagging_ros.runtime import TaggerRuntime

NODE_NAME = 'survivor_tagger_node'
DEPTH_MEMORY = 20           # depth images kept (1.3 s at 15 Hz): the detector answers later
POSE_MEMORY = 100           # own positions kept (2 s at 50 Hz), for the same reason
SAME_PICTURE_NS = 20_000_000    # colour and depth images this close in time belong together
MAP_JUMP = 0.10             # m: warn when map -> odom moves this much (loop closure)
ALIGN_PERIOD = 10.0         # s between two looks at the walls
MIN_TURN, MIN_SHIFT = math.radians(0.1), 0.02      # smaller corrections of the grid are not worth it
FLYING = ('TAKEOFF', 'EXPLORE', 'RETURN_HOME', 'LAND', 'ABORT')


def stamp_ns(header) -> int:
    """Header stamp in nanoseconds."""
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


class SurvivorTaggerNode(Node):
    """Feeds the tagging library and publishes its tags."""

    def __init__(self, **kwargs) -> None:
        super().__init__(NODE_NAME, **kwargs)
        self.p = {k: self.declare_parameter(k, v).value for k, v in DEFAULTS.items()}
        self.result_dir = self.declare_parameter('result_dir', 'results').value
        self.align = self.declare_parameter('align_to_walls', True).value
        b = self.p['arena_bounds']
        self.arena = (0.0, (b[0], b[2]))               # its direction and corner on the map
        self.runtime: TaggerRuntime | None = None      # built once the camera mount is known (TF)
        self.info: CameraInfo | None = None
        self.mount = None                              # camera pose in base_link, 4x4
        self.depths: deque[Image] = deque(maxlen=DEPTH_MEMORY)
        self.waiting: deque[Detection2DArray] = deque(maxlen=8)     # their depth image is still to come
        self.map_odom = None
        self.poses = deque(maxlen=POSE_MEMORY)         # own position in the map frame
        self.map: OccupancyGrid | None = None
        self.track: list[tuple[float, float]] = []     # flown positions, one every 0.1 m
        self.state, self.t_start, self.t_end = 'IDLE', None, None
        self.names: dict[int, str] = {}                # library id -> 'S1', 'S2', ...: tagged survivors
        self.known: dict[int, tuple] = {}              # library id -> cell: what the log said last
        self.grid_version = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(CameraInfo, '/camera/color/camera_info', self.on_camera_info,
                                 qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/depth/image_rect_raw', self.on_depth, qos_profile_sensor_data)
        self.create_subscription(Detection2DArray, '/detection/survivors', self.on_detections, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 50)
        self.create_subscription(String, '/mission/state', self.on_state, latched)
        self.create_subscription(OccupancyGrid, '/map', lambda m: setattr(self, 'map', m), 1)
        self.tags_pub = self.create_publisher(SurvivorTagArray, '/survivor_tagging/tags', latched)
        self.marker_pub = self.create_publisher(MarkerArray, '/survivor_tagging/markers', 10)
        self.telemetry_pub = self.create_publisher(TelemetryPacket, '/survivor_tagging/telemetry', 10)
        self.diag_pub = self.create_publisher(String, '/survivor_tagging/diagnostics', 10)
        self.cand_pub = self.create_publisher(String, '/survivor_tagging/candidates', 10)
        self.create_service(SetGridRegistration, '/survivor_tagging/set_grid_registration', self.srv_grid)
        self.create_service(CommitFinalTags, '/survivor_tagging/commit_final_tags', self.srv_commit)
        self.create_timer(0.2, self.tick)
        self.create_timer(1.0, self.draw)
        self.create_timer(1.0, self.publish_candidates)
        self.create_timer(ALIGN_PERIOD, self.align_grid)

    # ------------------------------------------------------------------ inputs
    def on_camera_info(self, msg: CameraInfo) -> None:
        """Camera calibration; the library is started once the camera's mount is known from TF."""
        if self.runtime is None:
            try:
                tf = self.tf_buffer.lookup_transform(BODY_FRAME, msg.header.frame_id, Time()).transform
            except TransformException:
                return
            self.mount = transform_matrix(tf.translation, tf.rotation)
            adapter_cfg, cfg = library_config(self.p, self.mount)
            self.runtime = TaggerRuntime(
                adapter_cfg, cfg, lambda: self.get_clock().now().nanoseconds, self.publish,
                log=lambda s: self.get_logger().warn(s, throttle_duration_sec=10.0))
            g = self.runtime.pipeline.grid
            self.get_logger().info(f'ready: {g.n_cells_x} x {g.n_cells_y} cells of {g.cell_size_m} m, cell (0,0) '
                                   f'starts at {g.origin_in_map_m} on the map')
        if self.info is None or self.info.k.tolist() != msg.k.tolist():
            self.info = msg
            self.runtime.on_camera_info(msg)

    def on_depth(self, msg: Image) -> None:
        """Keep the last depth images; only one that belongs to a detection is ever decoded."""
        self.depths.append(msg)
        while self.waiting and stamp_ns(self.waiting[0].header) <= stamp_ns(msg.header):
            self.feed(self.waiting.popleft())

    def on_detections(self, msg: Detection2DArray) -> None:
        """Boxes of one colour image."""
        if not msg.detections:
            return
        if self.depths and stamp_ns(self.depths[-1].header) >= stamp_ns(msg.header):
            self.feed(msg)
        else:
            self.waiting.append(msg)

    def feed(self, msg: Detection2DArray) -> None:
        """Hand the detections and the depth image of the same moment to the library."""
        if self.runtime is None or self.info is None:
            return
        t = stamp_ns(msg.header)
        depth = min(self.depths, key=lambda d: abs(stamp_ns(d.header) - t))
        if abs(stamp_ns(depth.header) - t) > SAME_PICTURE_NS:
            self.get_logger().warn('no depth image for a detection', throttle_duration_sec=10.0)
            return
        if not self.poses:
            return
        own = min(self.poses, key=lambda p: abs(stamp_ns(p.header) - t)).pose.pose
        camera = transform_matrix(own.position, own.orientation) @ self.mount
        boxes = detections_input(msg, self.info.width, self.info.height)
        depth, found = person_only(depth, [d.bbox_xyxy for d in boxes.detections], self.info.k, camera, self.walls())
        if not all(found):
            self.get_logger().info('detection ignored: only a wall or the floor in the box',
                                   throttle_duration_sec=5.0)
        boxes.detections = [d for d, person in zip(boxes.detections, found) if person]
        if boxes.detections:
            self.runtime.on_depth(depth)
            self.runtime.on_detections(boxes)

    def walls(self) -> tuple | None:
        """Walls on our own map, for person_only."""
        if not self.p['ignore_walls'] or self.map is None:
            return None
        m = self.map.info
        return (straight_walls(self.map.data, m.width, m.height, m.resolution), m.resolution,
                (m.origin.position.x, m.origin.position.y))

    def on_odom(self, msg: Odometry) -> None:
        """Own position: /odom moved into the map frame."""
        if self.runtime is None:
            return
        try:
            tf = self.tf_buffer.lookup_transform(MAP_FRAME, msg.header.frame_id, Time()).transform
        except TransformException:
            return
        t = tf.translation
        if self.map_odom is not None and max(abs(t.x - self.map_odom[0]), abs(t.y - self.map_odom[1])) > MAP_JUMP:
            self.get_logger().warn('the map moved (loop closure): survivors tagged before are not moved with it')
            self.map_odom = None
        if self.map_odom is None:
            self.map_odom = (t.x, t.y)
        pose = map_pose_input(msg, t, tf.rotation)
        self.poses.append(pose)
        self.runtime.on_pose(pose)
        p = pose.pose.pose.position
        if self.t_end is None and (not self.track or math.dist(self.track[-1], (p.x, p.y)) > 0.1):
            self.track.append((p.x, p.y))

    def on_state(self, msg: String) -> None:
        """Mission state: runs the clock in the headline; the end of the mission gives the result."""
        if msg.data == self.state:
            return
        self.state, now = msg.data, self.get_clock().now().nanoseconds * 1e-9
        if self.state in FLYING and self.t_start is None:
            self.t_start = now
        if self.state in ('DONE', 'ABORT') and self.t_end is None:
            self.t_end = now
            self.save_result()

    def align_grid(self) -> None:
        """Lay the 1 m grid along the walls on the map; the library puts every tag into its cell again."""
        if not self.align or self.runtime is None or self.map is None:
            return
        m = self.map.info
        found = arena_on_map(self.map.data, m.width, m.height, m.resolution,
                             (m.origin.position.x, m.origin.position.y), self.p['arena_bounds'])
        if found is None or (abs(found[0] - self.arena[0]) < MIN_TURN
                             and math.dist(found[1], self.arena[1]) < MIN_SHIFT):
            return
        self.arena = found
        self.runtime.call_set_registration(grid_request(self.runtime.pipeline.grid, *found))
        self.get_logger().info(f'grid laid along the walls: turned {math.degrees(found[0]):+.1f} degrees, '
                               f'corner at ({found[1][0]:.2f}, {found[1][1]:.2f}) m')

    # ------------------------------------------------------------------ outputs
    def tick(self) -> None:
        """Let the library's clock run (time-outs, telemetry schedule)."""
        if self.runtime is not None:
            forget_glimpses(self.runtime, self.get_clock().now().nanoseconds)
            self.runtime.tick()

    def publish_candidates(self) -> None:
        """1 Hz: survivors seen, but fewer than min_sightings times, for the explorer to confirm."""
        if self.runtime is None:
            return
        out = []
        for pt in self.runtime.pipeline.published():
            if pt.removed or pt.survivor_id in self.names or pt.tag.p_map_m is None:
                continue
            x, y = float(pt.tag.p_map_m[0]), float(pt.tag.p_map_m[1])
            out.append({'id': int(pt.survivor_id), 'x': round(x, 3), 'y': round(y, 3),
                        'sightings': int(pt.tag.observation_count)})
        self.cand_pub.publish(String(data=json.dumps({'needed': self.p['min_sightings'], 'candidates': out})))

    def publish(self, key: str, payload) -> None:
        """Called by the library with a new result."""
        if key == 'tags':
            self.tags_pub.publish(dict_to_msg(SurvivorTagArray, payload))
            self.log_changes()
            self.draw()
        elif key == 'telemetry':
            self.telemetry_pub.publish(dict_to_msg(TelemetryPacket, payload))
        elif key == 'diagnostics':
            self.diag_pub.publish(String(data=json.dumps(payload)))

    def current(self) -> list:
        """Published tags that are still valid."""
        return [pt for pt in self.runtime.pipeline.published() if not pt.removed and pt.tag.cell is not None]

    def place(self, tag) -> tuple[float, float]:
        """Position in the arena: metres from the start point, along the walls."""
        return in_arena(tag.p_map_m, self.arena, self.p['arena_bounds'])

    def log_changes(self) -> None:
        """One log line when a survivor is tagged, its cell changes, or its tag is withdrawn."""
        name_survivors(self.current(), self.p['min_sightings'], self.names)
        new = {pt.survivor_id: pt.tag for pt in self.current() if pt.survivor_id in self.names}
        for sid, t in new.items():
            if self.known.get(sid) != t.cell:
                x, y = self.place(t)
                self.get_logger().info(
                    f"SURVIVOR {self.names[sid]} {'moved to' if sid in self.known else 'TAGGED in'} cell "
                    f'{t.cell} ({100 * t.localisation_quality:.0f}% sure), at ({x:.2f}, {y:.2f}) m, '
                    f'{t.observation_count} sightings')
        for sid in self.known.keys() - new.keys():
            self.get_logger().info(f'survivor {self.names[sid]} withdrawn: the same person as another tag')
        self.known = {sid: t.cell for sid, t in new.items()}

    def clock_text(self) -> str:
        """Mission time as mm:ss."""
        if self.t_start is None:
            return '00:00'
        s = int((self.t_end or self.get_clock().now().nanoseconds * 1e-9) - self.t_start)
        return f'{s // 60:02d}:{s % 60:02d}'

    def draw(self) -> None:
        """RViz markers: grid and tags (sent again every second for an RViz that starts later)."""
        if self.runtime is None:
            return
        pl, stamp = self.runtime.pipeline, self.get_clock().now().to_msg()
        n = sum(pt.survivor_id in self.names for pt in self.current())
        text = f'{self.state}  {self.clock_text()}  survivors tagged: {n}'
        tags = M.tag_markers(pl.published(), pl.grid, stamp, self.names)
        self.marker_pub.publish(M.array(M.grid_markers(pl.grid, stamp) + tags + [M.headline(text, pl.grid, stamp)]))

    def save_result(self) -> None:
        """Mission over: the final list by the configured policy, in the log and as files."""
        if self.runtime is None:
            return
        self.align_grid()
        self.runtime.finish()
        pl = self.runtime.pipeline
        self.log_changes()
        final = {t.survivor_id for t in pl.final_tags()}
        tags, minutes = [pt for pt in self.current() if pt.survivor_id in final], self.clock_text()

        def entries(named: bool) -> list[dict]:
            out = []
            for pt in (pt for pt in tags if (pt.survivor_id in self.names) == named):
                x, y = self.place(pt.tag)
                out.append({'id': self.names.get(pt.survivor_id, '?'), 'cell': list(pt.tag.cell), 'x': round(x, 3),
                            'y': round(y, 3), 'sightings': pt.tag.observation_count,
                            'cell_probability': round(float(pt.tag.localisation_quality), 3)})
            return out

        found = entries(True)
        title = f'{self.state} {minutes} - {len(found)} survivors tagged'
        self.get_logger().info('\n'.join([f'MISSION {title}'] + [
            f"  {e['id']}: cell {tuple(e['cell'])}, ({e['x']:.2f}, {e['y']:.2f}) m" for e in found]))
        if not self.result_dir or self.map is None:
            return
        folder, m = Path(self.result_dir) / f'{datetime.now():%Y-%m-%d_%H-%M-%S}', self.map.info
        record = {'state': self.state, 'time': minutes, 'survivors': found, 'glimpses': entries(False)}
        try:
            folder.mkdir(parents=True, exist_ok=True)
            (folder / 'survivors.json').write_text(json.dumps(record, indent=1) + '\n')
            cv2.imwrite(str(folder / 'survivor_map.png'), result_picture(
                self.map.data, m.width, m.height, m.resolution, (m.origin.position.x, m.origin.position.y),
                tags, pl.grid, self.names, self.track, title))
            self.get_logger().info(f'result saved: {folder.resolve() / "survivor_map.png"}')
        except OSError as exc:
            self.get_logger().error(f'result not saved: {exc}')

    # ------------------------------------------------------------------ services
    def srv_grid(self, req, resp):
        """New grid origin / direction: every survivor is put into its cell again. From now on this
        grid counts; it is no longer moved to the walls."""
        if self.runtime is None:
            resp.reason = 'not ready'
            return resp
        answer = self.runtime.call_set_registration(req)
        self.align = self.align and not answer['accepted']
        return dict_to_msg(SetGridRegistration.Response, answer)

    def srv_commit(self, req, resp):
        """Final list of tags by a chosen policy."""
        if self.runtime is None:
            resp.reason = 'not ready'
            return resp
        return dict_to_msg(CommitFinalTags.Response, self.runtime.call_commit_final_tags(req))


def main(args: list[str] | None = None) -> None:
    """Run the tagger node until shutdown.

    Args:
        args: Command-line arguments forwarded to rclpy.
    """
    rclpy.init(args=args)
    node = SurvivorTaggerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node.runtime is not None:
            node.runtime.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
