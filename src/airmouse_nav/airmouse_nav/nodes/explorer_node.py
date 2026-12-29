"""Explorer node: runs the mission (core/mission.py) and exploration (core/viewpoint.py).

Subscribes: /map, /nav/controller_state, TF map -> base_link, optional /battery (the return
            budget also counts the battery: home with battery_land_fraction left).
Publishes:  /nav/path (to the controller; republished at least every replan_period),
            /nav/goal (chosen viewpoint), /nav/frontiers (MarkerArray: map frontiers orange,
            view frontiers cyan), /nav/coverage (OccupancyGrid: 0 = seen, 100 = free but unseen,
            -1 = other), /mission/state (String, latched; also republished every second).
Services:   /mission/start, /mission/abort, /mission/return_home (std_srvs/Trigger).

Per state (tick at 10 Hz):
  TAKEOFF      vertical path to flight_altitude at the start point (= home).
  EXPLORE      360-degree look-around first (four 90-degree turns), then viewpoint replans at
               replan_period, on goal reached, or when > large_map_change of known cells
               changed. Heading modes: use_lidar true -> the path carries the viewpoint yaw
               (the controller turns before arrival); false -> the path keeps the travel
               heading and the drone turns to the viewpoint yaw after arriving.
               -> RETURN_HOME when no viewpoint is left, or by the return-budget rule
               (Dijkstra from home, refreshed every 10 s).
  RETURN_HOME  A* to home, replanned at replan_period.
  LAND         vertical path to z = 0 at home.
  ABORT        hold position for 2 s, then a vertical landing path where the drone is.
Aborts: /mission/abort, no pose for localization_lost_timeout, or the pose outside
arena_bounds (geofence breach).
Phase 6 (check_odometry true, i.e. use_ground_truth false): if no valid sensor odometry
(/rtabmap/odom from the LiDAR or /rtabmap/vis_odom from the camera, either one) arrives
for odometry_timeout, or the EKF's position standard deviation (/odom) exceeds max_position_std,
the drone hovers (empty path -> the controller holds position); if that lasts
localization_lost_timeout the mission ABORTs (hover, then land in place).
"""

from __future__ import annotations

import json
import math
import time  # noqa: F401  (perf_counter)

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Float32MultiArray, String
from std_srvs.srv import Trigger as TriggerSrv
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from airmouse_nav.core.astar import plan
from airmouse_nav.core.battery import battery_time_left
from airmouse_nav.core.confirm import confirm_view
from airmouse_nav.core.coverage import Coverage
from airmouse_nav.core.grid_utils import (OCCUPIED_THRESHOLD, GridInfo, build_planning_grid,
                                          cell_to_world, clear_unknown_around, clearance_map,
                                          grid_from_occupancy, world_to_cell)
from airmouse_nav.core.mapclean import clean_noise
from airmouse_nav.core.mission import (Mission, State, Trigger, localization_status,
                                       should_return)
from airmouse_nav.core.viewpoint import (BRAKE_TIME, ExplorationPlanner, ExplorerParams,
                                         dijkstra_costs, joined, relaxed_margins, way_ahead)
from airmouse_nav.core.unknown import approach_point, area_id, large_unknown_areas

NODE_NAME = 'explorer_node'
TICK = 0.1                 # s
LOOK_STEPS = 4             # look-around: four 90-degree turns
ABORT_HOLD = 2.0           # s of hover before landing in place
TURN_TIMEOUT = 8.0         # s: give up a turn-on-arrival that does not finish
HOME_SNAP_RADIUS = 0.6     # m: land this close to home if the home cell itself is blocked
ANSWER_TIME = 0.3          # s after a new path or state in which 'reached' may belong to the one before
AHEAD = 1.2                # m of path ahead checked for tight spots
TURN_AHEAD = 0.8           # m of path ahead checked before turning is allowed
TURN_BUFFER = 0.04         # m: the drone keeps turning a little after the stop (Gazebo: yaw lag 0.77 s)
LOOK_HOLD = 2.0            # s of hover when looking into an unknown area


def yaw_of(q) -> float:
    """Yaw of a quaternion message."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class ExplorerNode(Node):
    """Mission + exploration."""

    def __init__(self) -> None:
        super().__init__(NODE_NAME)
        d = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        self.replan_period = d('replan_period', 1.0)
        self.time_limit = d('mission_time_limit', 1200.0)
        self.reserve = d('return_reserve', 120.0)
        self.safety_factor = d('return_safety_factor', 1.5)
        self.loc_timeout = d('localization_lost_timeout', 3.0)
        self.bounds = list(d('arena_bounds', [-0.6, 13.8, -7.2, 7.2]))
        self.landing_time = d('landing_time', 15.0)
        self.capacity_wh = d('battery_capacity_wh', 216.0)
        self.land_fraction = d('battery_land_fraction', 0.20)
        self.battery_left_s: float | None = None    # flight time until land_fraction (None: no battery)
        self.battery_energy = [0.0, 0.0]            # J and s with the motors on, for the mean power
        self.battery_last: float | None = None
        self.large_change = d('large_map_change', 0.02)
        self.use_lidar = d('use_lidar', True)
        # Phase 6 localization health (only checked when the stack runs on its own odometry).
        self.check_odometry = d('check_odometry', False)
        self.odometry_timeout = d('odometry_timeout', 1.0)
        self.max_position_std = d('max_position_std', 0.5)
        self.last_odometry: float | None = None     # last VALID /rtabmap/odom (ROS time)
        self.position_std: float | None = None      # from the EKF's /odom covariance
        self.loc_bad_since: float | None = None
        self.flight_altitude = d('flight_altitude', 1.2)
        self.max_speed = d('max_speed', 0.6)
        self.tol = d('goal_tolerance_xy', 0.15)
        self.p = ExplorerParams(
            camera_hfov=math.radians(d('camera_hfov', 87.0)),
            coverage_range=d('coverage_range', 2.5),
            coverage_min_range=d('coverage_min_range', 0.3),
            min_cluster_size=int(d('min_cluster_size', 6)),
            min_gain=d('min_gain', 0.0),
            gain_weight=d('gain_weight', 1.0),
            goal_switch_margin=d('goal_switch_margin', 0.2),
            stuck_timeout=d('stuck_timeout', 10.0),
            guarded_radius=d('guarded_radius', 0.30),
            safety_margin=d('safety_margin', 0.10),
            min_safety_margin=d('min_safety_margin', 0.015),
            wall_cost_weight=d('wall_cost_weight', 2.0),
            wall_cost_range=d('wall_cost_range', 0.5))

        # Owner, 2026-12-29: rectangular drone, slow and straight in tight spots, emergency way home,
        # no finish while a large part of the arena is unknown, confirm half-seen survivors.
        length, width = d('drone_length', 0.606), d('drone_width', 0.518)
        self.turn_clearance = math.hypot(length / 2, width / 2) + self.p.min_safety_margin
        self.tight_speed = d('tight_speed', 0.3)
        self.emergency_speed = d('emergency_speed', 0.15)
        self.emergency_radii = [r for r in (self.p.guarded_radius, width / 2, 0.20, 0.10)
                                if r <= self.p.guarded_radius]
        self.no_path_land_after = d('no_path_land_after', 20.0)
        self.clean_map = d('clean_map', True)
        self.unknown_area = d('large_unknown_area', 1.0)
        self.unknown_width = d('large_unknown_width', 0.6)
        self.unknown_tries = int(d('unknown_tries', 2))
        self.confirm_tries = int(d('confirm_tries', 2))
        self.confirm_hold = d('confirm_hold', 6.0)
        self.confirm_quiet = d('confirm_quiet', 3.0)
        self.special_timeout = d('special_travel_timeout', 40.0)
        self.emergency = False                     # flying the emergency way home
        self.no_path_since: float | None = None
        self.special: dict | None = None           # current side trip: confirm a survivor / look at an unknown area
        self.tried: dict = {}                      # ('confirm', id) or ('unknown', area id) -> tries
        self.candidates: dict[int, dict] = {}      # half-seen survivors from the tagger
        self.cand_needed = 5
        self.cand_time = -math.inf
        self.grid_cache = (None, None, None)       # (map message, cleaned planning grid, clearance)
        self.limits_sent = (None, None, -math.inf)

        self.mission = Mission()
        self.explorer = ExplorationPlanner(self.p)
        self.coverage: Coverage | None = None
        self.map_msg: OccupancyGrid | None = None
        self.map_known = 0
        self.map_known_at_plan = 0
        self.controller_state = ''
        self.pose = None              # (x, y, z, yaw)
        self.pose_time = -math.inf    # wall time of the last good pose
        self.pose_stamp = -math.inf   # time the last pose is from
        self.speed = 0.0              # m/s, horizontal, from the last two poses
        self.plan_time = 0.15         # s, how long planning takes here: the slowest of late
        self.home = None
        self.home_target = None       # landing point (home, or the nearest safe cell to it)
        self.t_start = None
        self.state_since = self.now()
        self.path_points: list[tuple[float, float, float]] = []
        self.path_yaw: float | None = None
        self.last_publish = 0.0
        self.path_since = 0.0         # time of the newest path (not of its repetitions) or state
        self.next_replan = 0.0
        self.look_step = 0
        self.turning_to: float | None = None
        self.turn_started = 0.0
        self.home_costs = None
        self.home_costs_t = -math.inf

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        qos_map = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.VOLATILE)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, qos_map)
        self.create_subscription(String, '/nav/controller_state', self.on_controller, 10)
        self.create_subscription(String, '/survivor_tagging/candidates', self.on_candidates, 10)
        self.limits_pub = self.create_publisher(Float32MultiArray, '/nav/limits', 10)
        if self.check_odometry:
            # Sensor odometry: LiDAR scan matching and/or camera visual odometry. Position
            # counts as alive while EITHER source delivers valid updates.
            for topic in ('/rtabmap/odom', '/rtabmap/vis_odom'):
                self.create_subscription(Odometry, topic, self.on_sensor_odometry, 10)
            self.create_subscription(Odometry, '/odom', self.on_ekf_odometry, 10)
        try:
            from sensor_msgs.msg import BatteryState
            self.create_subscription(BatteryState, '/battery', self.on_battery, 1)
        except ImportError:   # pragma: no cover
            pass
        self.path_pub = self.create_publisher(Path, '/nav/path', 10)
        self.goal_pub = self.create_publisher(PoseStamped, '/nav/goal', 10)
        self.front_pub = self.create_publisher(MarkerArray, '/nav/frontiers', 1)
        self.cov_pub = self.create_publisher(OccupancyGrid, '/nav/coverage', latched)
        self.state_pub = self.create_publisher(String, '/mission/state', latched)
        self.create_service(TriggerSrv, '/mission/start', self.srv_start)
        self.create_service(TriggerSrv, '/mission/abort', self.srv_abort)
        self.create_service(TriggerSrv, '/mission/return_home', self.srv_return)
        self.create_timer(TICK, self.tick)
        self.create_timer(1.0, self.publish_slow)
        self.publish_state()
        self.get_logger().info(f'ready (use_lidar={self.use_lidar}); call /mission/start')

    def now(self) -> float:
        """ROS time in seconds (sim time in simulation: mission timing follows the sim)."""
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------------ inputs
    def on_map(self, msg: OccupancyGrid) -> None:
        """Keep the latest map; re-grid the coverage to it."""
        self.map_msg = msg
        info = self.grid_info(msg)
        if self.coverage is None:
            self.coverage = Coverage(info)
        else:
            self.coverage.match(info)
        self.map_known = int(np.count_nonzero(np.asarray(msg.data, dtype=np.int8) >= 0))

    def on_candidates(self, msg: String) -> None:
        """Half-seen survivors from the tagger; remember when each one last got a new sighting."""
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        self.cand_needed, now, seen = int(data.get('needed', 5)), self.now(), {}
        for c in data.get('candidates', []):
            old = self.candidates.get(c['id'])
            grew = old is None or c['sightings'] > old['sightings']
            seen[c['id']] = {**c, 'changed': now if grew else old['changed']}
        self.candidates, self.cand_time = seen, now

    def planning_map(self):
        """(cleaned grid with the outside of the arena blocked, GridInfo, clearance to occupied cells);
        computed once per map."""
        m = self.map_msg
        if self.grid_cache[0] is not m:
            info = self.grid_info(m)
            grid = grid_from_occupancy(m.data, m.info.width, m.info.height)
            if self.clean_map:
                grid = clean_noise(grid)
            grid = self.outside_blocked(grid, info)
            self.grid_cache = (m, grid, clearance_map(grid >= OCCUPIED_THRESHOLD, info.resolution))
        return self.grid_cache[1], self.grid_info(m), self.grid_cache[2]

    def update_limits(self, x: float, y: float) -> None:
        """Slow down where the path ahead is tight; no turning where a corner could touch a wall."""
        speed, lock = 0.0, False                   # 0 = no cap
        if self.map_msg is not None and self.mission.state in (State.EXPLORE, State.RETURN_HOME):
            _, info, clr = self.planning_map()

            def at(px, py):
                r, c = world_to_cell(info, px, py)
                return clr[r, c] if 0 <= r < info.rows and 0 <= c < info.cols else 0.0
            here = at(x, y)
            ahead, near, left, last = here, here, AHEAD, (x, y)
            if self.path_points:
                k = min(range(len(self.path_points)),
                        key=lambda i: math.dist(self.path_points[i][:2], (x, y)))
                for px, py, _ in self.path_points[k:]:
                    left -= math.dist(last, (px, py))
                    last = (px, py)
                    if left < 0:
                        break
                    ahead = min(ahead, at(px, py))
                    if AHEAD - left <= TURN_AHEAD:
                        near = min(near, at(px, py))
            if ahead < self.p.guarded_radius + self.p.safety_margin:
                speed = self.tight_speed
            if self.emergency:
                speed = self.emergency_speed
            lock = near < self.turn_clearance + TURN_BUFFER
        sent = self.limits_sent
        if (speed, lock) != sent[:2] or self.now() - sent[2] > 1.0:
            self.limits_pub.publish(Float32MultiArray(data=[float(speed), 1.0 if lock else 0.0]))
            if (speed, lock) != sent[:2] and speed:
                self.get_logger().info(f'tight spot: {speed:.2f} m/s' + (', no turning' if lock else ''),
                                       throttle_duration_sec=5.0)
            self.limits_sent = (speed, lock, self.now())

    def on_controller(self, msg: String) -> None:
        """Track the controller's state (following / reached / ...)."""
        self.controller_state = msg.data

    def arrived(self) -> bool:
        """The controller is at the end of the newest path (it reports 30 times a second)."""
        return self.controller_state == 'reached' and self.now() - self.path_since > ANSWER_TIME

    def on_sensor_odometry(self, msg: Odometry) -> None:
        """RTAB-Map odometry: valid unless it reports "lost" (covariance >= 9999)."""
        if msg.pose.covariance[0] < 9000.0:
            self.last_odometry = self.now()

    def on_ekf_odometry(self, msg: Odometry) -> None:
        """EKF output: keep the larger of the x and y standard deviations."""
        self.position_std = math.sqrt(max(msg.pose.covariance[0], msg.pose.covariance[7], 0.0))

    def localization_healthy(self, airborne: bool) -> bool:
        """Phase 6 failsafe: hover while the position estimate is bad; ABORT if it stays bad
        for localization_lost_timeout. Returns False while hovering (skip the state actions)."""
        if not self.check_odometry or not airborne:
            self.loc_bad_since = None
            return True
        status = localization_status(self.now(), self.last_odometry, self.position_std,
                                     self.odometry_timeout, self.max_position_std)
        if status == 'ok':
            if self.loc_bad_since is not None:
                self.get_logger().info('localization recovered: resuming')
                self.loc_bad_since = None
                self.path_points, self.next_replan = [], 0.0
                self.turning_to = None        # an interrupted turn-on-arrival is dropped
            return True
        if self.loc_bad_since is None:
            self.loc_bad_since = self.now()
            self.get_logger().warn(f'localization {status}: hovering')
            self.publish_path([])              # empty path: the controller holds position
            self.path_points = []
        elif self.now() - self.loc_bad_since > self.loc_timeout:
            self.get_logger().error(f'localization {status} for {self.loc_timeout} s')
            self.change(Trigger.LOCALIZATION_LOST)
        return False

    def on_battery(self, msg) -> None:
        """Battery state: flight time left until battery_land_fraction, at the mean power so far."""
        t, power = self.now(), abs(msg.voltage * msg.current)
        if self.battery_last is not None and power > 1.0 and 0.0 < t - self.battery_last < 5.0:
            self.battery_energy[0] += power * (t - self.battery_last)
            self.battery_energy[1] += t - self.battery_last
        self.battery_last = t
        mean = self.battery_energy[0] / self.battery_energy[1] if self.battery_energy[1] > 10.0 else 0.0
        self.battery_left_s = battery_time_left(msg.percentage, self.land_fraction, self.capacity_wh, mean)
        left = '' if self.battery_left_s is None else f', {self.battery_left_s / 60:.1f} min to {self.land_fraction:.0%}'
        self.get_logger().info(f'battery {msg.percentage:.0%}{left}', throttle_duration_sec=60.0)

    @staticmethod
    def grid_info(msg: OccupancyGrid) -> GridInfo:
        """GridInfo of an OccupancyGrid message."""
        return GridInfo(msg.info.resolution, msg.info.origin.position.x,
                        msg.info.origin.position.y, msg.info.height, msg.info.width)

    def read_pose(self) -> None:
        """Latest map -> base_link pose."""
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return
        t = tf.transform.translation
        z = t.z
        try:    # height above the floor from the odom frame (see controller_node)
            z = self.tf_buffer.lookup_transform('odom', 'base_link', Time()).transform.translation.z
        except TransformException:
            pass
        stamp = Time.from_msg(tf.header.stamp).nanoseconds * 1e-9
        if self.now() - stamp <= self.loc_timeout:
            if self.pose is not None and stamp > self.pose_stamp:
                self.speed = min(self.max_speed, math.hypot(t.x - self.pose[0], t.y - self.pose[1])
                                 / (stamp - self.pose_stamp))
            self.pose, self.pose_stamp = (t.x, t.y, z, yaw_of(tf.transform.rotation)), stamp
            self.pose_time = self.now()

    # ------------------------------------------------------------------ services
    def srv_start(self, _req, resp):
        """IDLE -> TAKEOFF."""
        if self.mission.state != State.IDLE or self.pose is None:
            resp.success, resp.message = False, (
                f'cannot start in {self.mission.state.value}' if self.pose else 'no pose yet')
            return resp
        self.home = (self.pose[0], self.pose[1])
        self.t_start = self.now()
        self.change(Trigger.START)
        resp.success, resp.message = True, 'mission started'
        return resp

    def srv_abort(self, _req, resp):
        """Any state -> ABORT."""
        self.change(Trigger.ABORT)
        resp.success, resp.message = True, f'state {self.mission.state.value}'
        return resp

    def srv_return(self, _req, resp):
        """Emergency recall -> RETURN_HOME."""
        old = self.mission.state
        new = self.change(Trigger.RECALL)
        resp.success = new == State.RETURN_HOME
        resp.message = f'{old.value} -> {new.value}'
        return resp

    def change(self, trigger: Trigger) -> State:
        """Apply a trigger; reset per-state bookkeeping on a change."""
        old = self.mission.state
        new = self.mission.handle(trigger)
        if new != old:
            self.get_logger().info(f'mission: {old.value} --{trigger.value}--> {new.value}')
            self.state_since = self.now()
            self.path_since = self.now()
            if new != State.RETURN_HOME:      # the way home starts on the current path (way_ahead)
                self.path_points = []
            self.next_replan = 0.0
            self.turning_to = None
            self.special = None
            self.emergency = False
            if new == State.ABORT:
                self.publish_path([])          # empty path: the controller holds position
            self.publish_state()
        return new

    # ------------------------------------------------------------------ outputs
    def publish_state(self) -> None:
        """Publish /mission/state."""
        self.state_pub.publish(String(data=self.mission.state.value))

    def publish_path(self, points: list[tuple[float, float, float]],
                     yaw: float | None = None) -> None:
        """Publish /nav/path; the last pose carries `yaw` (zero quaternion = no goal yaw)."""
        self.path_points, self.path_yaw = points, yaw
        msg = Path()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        for i, (x, y, z) in enumerate(points):
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = x, y, z
            if i == len(points) - 1:
                if yaw is not None:
                    ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
                else:
                    ps.pose.orientation.w = 0.0
            else:
                nx, ny, _ = points[i + 1]
                h = math.atan2(ny - y, nx - x)
                ps.pose.orientation.z, ps.pose.orientation.w = math.sin(h / 2), math.cos(h / 2)
            msg.poses.append(ps)
        self.path_pub.publish(msg)
        self.last_publish = self.path_since = self.now()

    def republish(self) -> None:
        """Keep the current path fresh for the controller's path_timeout."""
        if self.path_points and self.now() - self.last_publish > 0.5:
            since = self.path_since
            self.publish_path(self.path_points, self.path_yaw)
            self.path_since = since

    def publish_slow(self) -> None:
        """1 Hz: state, coverage grid."""
        self.publish_state()
        if self.coverage is None or self.map_msg is None:
            return
        m = self.map_msg
        grid = grid_from_occupancy(m.data, m.info.width, m.info.height)
        if grid.shape != self.coverage.seen.shape:
            return
        free = (grid >= 0) & (grid < 50)
        out = OccupancyGrid()
        out.header = m.header
        out.info = m.info
        vals = np.full(grid.shape, -1, np.int8)
        vals[free] = 100
        vals[free & self.coverage.seen] = 0
        out.data = vals.ravel().tolist()
        self.cov_pub.publish(out)

    def publish_frontiers(self, decision) -> None:
        """MarkerArray: map frontiers (orange) and view frontiers (cyan) as cube lists."""
        info = self.grid_info(self.map_msg)
        arr = MarkerArray()
        for k, (clusters, rgb) in enumerate(((decision.map_clusters, (1.0, 0.5, 0.0)),
                                              (decision.view_clusters, (0.0, 0.8, 1.0)))):
            mk = Marker()
            mk.header.frame_id = 'map'
            mk.header.stamp = self.get_clock().now().to_msg()
            mk.ns, mk.id, mk.type, mk.action = 'frontiers', k, Marker.CUBE_LIST, Marker.ADD
            mk.scale.x = mk.scale.y = info.resolution
            mk.scale.z = 0.02
            mk.color.r, mk.color.g, mk.color.b, mk.color.a = *rgb, 0.8
            mk.pose.orientation.w = 1.0
            from geometry_msgs.msg import Point
            for cl in clusters:
                for r, c in cl.cells[::2]:
                    x, y = cell_to_world(info, int(r), int(c))
                    mk.points.append(Point(x=x, y=y, z=0.05 + 0.02 * k))
            arr.markers.append(mk)
        self.front_pub.publish(arr)

    # ------------------------------------------------------------------ main loop
    def tick(self) -> None:
        """10 Hz: safety checks, coverage, state actions."""
        self.read_pose()
        st = self.mission.state
        airborne = st in (State.TAKEOFF, State.EXPLORE, State.RETURN_HOME, State.LAND)
        if airborne and self.now() - self.pose_time > self.loc_timeout:
            self.get_logger().error('localization lost')
            self.change(Trigger.LOCALIZATION_LOST)
            return
        if self.pose is None:
            return
        if not self.localization_healthy(airborne):
            return
        x, y, z, yaw = self.pose
        if airborne and not (self.bounds[0] <= x <= self.bounds[1]
                             and self.bounds[2] <= y <= self.bounds[3]):
            self.get_logger().error(f'geofence breach at ({x:.2f}, {y:.2f})')
            self.change(Trigger.GEOFENCE_BREACH)
            return
        if self.coverage is not None and self.map_msg is not None and z > 0.5:
            m = self.map_msg
            grid = grid_from_occupancy(m.data, m.info.width, m.info.height)
            if grid.shape == self.coverage.seen.shape:
                self.coverage.update(grid, x, y, yaw, self.p.camera_hfov, self.p.coverage_range,
                                     self.p.coverage_min_range)

        reached = self.arrived()
        self.update_limits(x, y)
        if st == State.TAKEOFF:
            if not self.path_points:
                self.publish_path([(x, y, z), (x, y, self.flight_altitude)], yaw)
            elif reached and z >= self.flight_altitude - self.tol:
                self.look_step = 0
                self.change(Trigger.ALTITUDE_REACHED)
        elif st == State.EXPLORE:
            self.explore_step(x, y, z, yaw, reached)
        elif st == State.RETURN_HOME:
            self.return_step(x, y, z, yaw, reached)
        elif st == State.LAND:
            if not self.path_points:
                self.publish_path([(x, y, z), (x, y, 0.0)], yaw)
            elif (reached or z < 0.15) and self.now() - self.state_since > 2.0:
                self.publish_path([])
                self.change(Trigger.LANDED)
        elif st == State.ABORT:
            if not self.path_points and self.now() - self.state_since > ABORT_HOLD and z > 0.15:
                self.publish_path([(x, y, z), (x, y, 0.0)], yaw)
            elif self.path_points and (reached or z < 0.15):
                self.publish_path([])
        self.republish()

    def explore_step(self, x, y, z, yaw, reached) -> None:
        """Look-around, then viewpoint replans."""
        if self.look_step < LOOK_STEPS:
            if not self.path_points or reached:
                if reached:
                    self.look_step += 1
                if self.look_step < LOOK_STEPS:
                    target = yaw + math.pi / 2
                    self.publish_path([(x, y, self.flight_altitude)] * 2, target)
            return
        if self.map_msg is None or self.coverage is None:
            return
        if self.turning_to is not None:          # no-LiDAR mode: turn on arrival
            if reached or self.now() - self.turn_started > TURN_TIMEOUT:
                self.turning_to = None
                self.explorer.goal_reached()
                self.next_replan = 0.0
            return
        if self.special is not None:
            self.special_step(x, y, yaw, reached)
            return
        if reached and self.path_points:
            if not self.use_lidar and self.explorer.goal is not None:
                self.turning_to = self.explorer.goal.yaw
                self.turn_started = self.now()
                self.publish_path([(x, y, self.flight_altitude)] * 2, self.turning_to)
                return
            self.explorer.goal_reached()
            self.next_replan = 0.0
        changed = abs(self.map_known - self.map_known_at_plan) > self.large_change * max(1, self.map_known_at_plan)
        if self.now() < self.next_replan and not changed:
            return
        self.next_replan = self.now() + self.replan_period
        self.map_known_at_plan = self.map_known
        m = self.map_msg
        grid, info, _ = self.planning_map()
        if self.start_confirm(grid, info, x, y):
            return
        t0 = time.perf_counter()
        lead = self.lead(x, y, grid, info)
        dec = self.explorer.replan(grid, info, (*lead[-1], yaw), self.now(), self.coverage.seen)
        dt = time.perf_counter() - t0
        self.plan_time = max(dt, 0.9 * self.plan_time)
        self.publish_frontiers(dec)
        if dec.done and self.start_unknown(grid, info, x, y):
            return
        if dec.done:
            self.get_logger().info(f'exploration complete: {self.mapped(m, info):.0%} of the arena is on '
                                   f'the map ({dec.reason})')
            self.change(Trigger.EXPLORATION_DONE)
            return
        if dec.reason:
            self.get_logger().info(f'replan: {dec.reason}')
        if self.explorer.margin_used < self.p.safety_margin:
            self.get_logger().warn(f'viewpoints reachable only with the safety margin reduced '
                                   f'to {self.explorer.margin_used:.2f} m',
                                   throttle_duration_sec=10.0)
        if self.budget_low(grid, info, x, y):
            self.get_logger().warn('return budget reached')
            self.change(Trigger.BUDGET_LOW)
            return
        if dec.goal is None or dec.plan is None or not dec.plan.success:
            # Nothing reachable right now: turn in place so the map around the drone refreshes.
            if not self.path_points or self.controller_state in ('reached', 'idle'):
                self.publish_path([(x, y, self.flight_altitude)] * 2, yaw + math.pi / 4)
            return
        g = dec.goal
        self.publish_path([(px, py, self.flight_altitude) for px, py in joined(lead, dec.plan)],
                          g.yaw if self.use_lidar else None)
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = g.x, g.y, self.flight_altitude
        goal.pose.orientation.z, goal.pose.orientation.w = math.sin(g.yaw / 2), math.cos(g.yaw / 2)
        self.goal_pub.publish(goal)
        self.get_logger().info(
            f'goal ({g.x:.2f}, {g.y:.2f}) gain {g.gain:.2f} m2 cost {g.cost:.2f} m, '
            f'path {dec.plan.length:.1f} m, replan {1e3 * dt:.0f} ms',
            throttle_duration_sec=5.0)

    # ------------------------------------------------------------------ side trips
    def side_trip(self, grid, info, x, y, pick):
        """Plan to the spot `pick(pg, costs)` returns (x, y, yaw), at the full margin first, never below
        the minimum margin. Returns (spot, path) or None."""
        g = clear_unknown_around(grid, info, (x, y), self.p.clear_radius)
        for margin in relaxed_margins(self.p.safety_margin, self.p.min_safety_margin):
            pg = build_planning_grid(g, info, self.p.guarded_radius, margin, self.p.wall_cost_range)
            costs = dijkstra_costs(pg, (x, y), self.p.wall_cost_weight)
            spot = pick(pg, costs)
            if spot is None:
                continue
            res = plan(pg, (x, y), spot[:2], wall_cost_weight=self.p.wall_cost_weight)
            if res.success:
                return spot, res
        return None

    def go_special(self, kind: str, key, spot, res, x, y, why: str) -> None:
        """Start a side trip."""
        self.tried[(kind, key)] = self.tried.get((kind, key), 0) + 1
        self.special = {'kind': kind, 'key': key, 'since': self.now(), 'hold': None, 'spot': spot}
        self.explorer.goal = None
        self.publish_path([(x, y, self.flight_altitude)] + [(px, py, self.flight_altitude)
                                                            for px, py in res.path[1:]], spot[2])
        self.get_logger().info(f'{why}: flying to ({spot[0]:.2f}, {spot[1]:.2f}), {res.length:.1f} m')

    def start_confirm(self, grid, info, x, y) -> bool:
        """Go back to a survivor that was seen, but too few times, once the drone has stopped seeing it."""
        if self.confirm_tries <= 0 or self.now() - self.cand_time > 3.0:
            return False
        waiting = [c for c in self.candidates.values()
                   if c['sightings'] < self.cand_needed and self.now() - c['changed'] > self.confirm_quiet
                   and self.tried.get(('confirm', c['id']), 0) < self.confirm_tries]
        for c in sorted(waiting, key=lambda c: math.dist((c['x'], c['y']), (x, y))):
            trip = self.side_trip(grid, info, x, y,
                                  lambda pg, costs: confirm_view(grid, info, costs, pg.blocked, (c['x'], c['y'])))
            if trip is None:
                self.tried[('confirm', c['id'])] = self.confirm_tries      # no view of it: give up
                continue
            self.go_special('confirm', c['id'], *trip, x, y,
                            f"survivor half seen ({c['sightings']} of {self.cand_needed} sightings) at "
                            f"({c['x']:.2f}, {c['y']:.2f})")
            return True
        return False

    def start_unknown(self, grid, info, x, y) -> bool:
        """Before finishing: look into the largest unknown area that is still left (if any)."""
        for area in large_unknown_areas(grid, info, self.bounds, self.unknown_area, self.unknown_width):
            key = area_id(area, info)
            if self.tried.get(('unknown', key), 0) >= self.unknown_tries:
                continue
            trip = self.side_trip(grid, info, x, y,
                                  lambda pg, costs: approach_point(area, costs, pg.blocked, info))
            if trip is None:
                self.tried[('unknown', key)] = self.unknown_tries
                continue
            self.go_special('unknown', key, *trip, x, y,
                            f'not finished: {area.area:.1f} m2 of the arena still unknown near '
                            f'({area.centre[0]:.1f}, {area.centre[1]:.1f})')
            return True
        return False

    def special_step(self, x, y, yaw, reached) -> None:
        """Fly the side trip; then hold (confirm: until tagged or confirm_hold; unknown: LOOK_HOLD)."""
        sp, now = self.special, self.now()
        done = False
        if sp['hold'] is None:
            if reached:
                sp['hold'] = now
            elif now - sp['since'] > self.special_timeout:
                self.get_logger().warn(f"{sp['kind']} trip: not there after {self.special_timeout:.0f} s, given up")
                done = True
        else:
            if sp['kind'] == 'confirm':
                c = self.candidates.get(sp['key'])
                if c is None or c['sightings'] >= self.cand_needed:
                    self.get_logger().info('half-seen survivor: ' + ('tagged' if c is None else 'enough sightings'))
                    done = True
                elif now - sp['hold'] > self.confirm_hold:
                    self.get_logger().info(f"half-seen survivor: still {c['sightings']} sightings after "
                                           f'{self.confirm_hold:.0f} s, moving on')
                    done = True
            elif now - sp['hold'] > LOOK_HOLD:
                done = True
        if done:
            self.special = None
            self.explorer.no_view_since = None
            self.next_replan = 0.0

    def lead(self, x: float, y: float, grid, info) -> list[tuple[float, float]]:
        """What the drone still flies of its current path before it can turn; a new one starts there."""
        return way_ahead(self.path_points, (x, y), self.speed * (BRAKE_TIME + self.plan_time), grid, info,
                         self.p.guarded_radius)

    def budget_low(self, grid, info, x, y) -> bool:
        """Return-budget rule with a Dijkstra search from home (refreshed every 10 s)."""
        r, c = world_to_cell(info, x, y)
        stale = self.home_costs is None or self.home_costs.shape != grid.shape
        if stale or self.now() - self.home_costs_t > 10.0 or not np.isfinite(self.home_costs[r, c]):
            g = clear_unknown_around(grid, info, self.home, self.p.clear_radius)
            for margin in relaxed_margins(self.p.safety_margin, self.p.min_safety_margin):
                pg = build_planning_grid(g, info, self.p.guarded_radius, margin, self.p.wall_cost_range)
                self.home_costs = dijkstra_costs(pg, self.home, self.p.wall_cost_weight)
                if np.isfinite(self.home_costs[r, c]):
                    break
            self.home_costs_t = self.now()
        hc = self.home_costs[r, c]
        if not np.isfinite(hc):
            hc = 2.0 * math.hypot(x - self.home[0], y - self.home[1])
        elapsed = self.now() - self.t_start
        limit = self.time_limit
        if self.battery_left_s is not None:
            limit = min(limit, elapsed + self.battery_left_s)
        return should_return(elapsed, limit, hc, self.max_speed,
                             self.safety_factor, self.landing_time, self.reserve)

    def return_step(self, x, y, z, yaw, reached) -> None:
        """Fly home; AT_HOME when there and the controller reports reached.

        If the home point itself is blocked on the map (on a SLAM map the walls of the entry
        cell can sit a few centimetres off), the nearest safe cell within HOME_SNAP_RADIUS is
        used as the landing point."""
        target = self.home_target or self.home
        if math.hypot(x - target[0], y - target[1]) <= self.tol and reached:
            self.change(Trigger.AT_HOME)
            return
        if self.now() < self.next_replan or self.map_msg is None:
            return
        self.next_replan = self.now() + self.replan_period
        grid, info, _ = self.planning_map()
        lead = self.lead(x, y, grid, info)
        grid = clear_unknown_around(grid, info, (x, y), self.p.clear_radius)
        grid = clear_unknown_around(grid, info, self.home, self.p.clear_radius)
        r, c = world_to_cell(info, *self.home)
        # Full safety margin first; half, then none, only if there is no way home otherwise
        # (smeared walls on a SLAM map can close a 1 m corridor at the full margin).
        tries = [(self.p.guarded_radius, m) for m in relaxed_margins(self.p.safety_margin,
                                                                      self.p.min_safety_margin)]
        # Every passage closed: the shortest way home anyway (owner, 2026-12-29), slowly; the walls on
        # the map are usually drawn thicker than they are. Smaller and smaller drone sizes, no margin.
        tries += [(radius, 0.0) for radius in self.emergency_radii]
        for k, (radius, margin) in enumerate(tries):
            pg = build_planning_grid(grid, info, radius, margin, self.p.wall_cost_range)
            target = self.home
            if not (0 <= r < info.rows and 0 <= c < info.cols) or pg.blocked[r, c]:
                free = np.argwhere(~pg.blocked)
                if free.size:
                    d2 = (free[:, 0] - r) ** 2 + (free[:, 1] - c) ** 2
                    k = int(np.argmin(d2))
                    if d2[k] * info.resolution ** 2 <= HOME_SNAP_RADIUS ** 2:
                        target = cell_to_world(info, int(free[k, 0]), int(free[k, 1]))
            res = plan(pg, lead[-1], target, wall_cost_weight=self.p.wall_cost_weight)
            if res.success:
                break
        self.home_target = target
        emergency = res.success and radius < self.p.guarded_radius or (res.success and margin == 0.0)
        if emergency and not self.emergency:
            self.get_logger().warn(f'EMERGENCY way home: every passage looks closed; shortest way for a '
                                   f'{2 * radius:.2f} m drone, no margin, {self.emergency_speed} m/s')
        self.emergency = emergency
        if res.success and not emergency and margin < self.p.safety_margin:
            self.get_logger().warn(f'way home found only with the safety margin reduced to '
                                   f'{margin:.2f} m', throttle_duration_sec=10.0)
        if not res.success:
            # Not even a way through the map's free cells: do not hover until the battery is empty.
            self.no_path_since = self.no_path_since or self.now()
            self.get_logger().warn(f'no path home at all: {res.reason}', throttle_duration_sec=5.0)
            if self.now() - self.no_path_since > self.no_path_land_after:
                self.get_logger().error(f'no way home for {self.no_path_land_after:.0f} s: landing here')
                self.change(Trigger.ABORT)
            return
        self.no_path_since = None
        self.publish_path([(px, py, self.flight_altitude) for px, py in joined(lead, res) + [target]], None)

    def mapped(self, msg: OccupancyGrid, info: GridInfo) -> float:
        """Share of the arena that is known on the map (walls, people and floor)."""
        grid = grid_from_occupancy(msg.data, info.cols, info.rows)
        inside = self.outside_blocked(np.zeros_like(grid), info) == 0
        xa, xb, ya, yb = self.bounds
        return float(np.count_nonzero(inside & (grid >= 0))) * info.resolution ** 2 / ((xb - xa) * (yb - ya))

    def outside_blocked(self, grid: np.ndarray, info: GridInfo) -> np.ndarray:
        """Cells outside arena_bounds count as occupied (never explore outside the arena)."""
        rows, cols = np.ogrid[0:info.rows, 0:info.cols]
        cx = info.origin_x + (cols + 0.5) * info.resolution
        cy = info.origin_y + (rows + 0.5) * info.resolution
        xa, xb, ya, yb = self.bounds
        out = (cx < xa) | (cx > xb) | (cy < ya) | (cy > yb)
        g = grid.copy()
        g[out] = 100
        return g


def main(args: list[str] | None = None) -> None:
    """Run the explorer node until shutdown.

    Args:
        args: Command-line arguments forwarded to rclpy.
    """
    rclpy.init(args=args)
    node = ExplorerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
