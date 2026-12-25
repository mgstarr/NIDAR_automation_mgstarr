"""Survivor detector node: colour camera -> YOLO11n -> detections for RViz and for tagging.

Subscribes: /camera/color/image_raw (sensor_msgs/Image, rgb8 or bgr8),
            /camera/depth/image_rect_raw (optional; 32FC1 metres or 16UC1 millimetres),
            /camera/color/camera_info (focal length, for wall_filter).
Publishes:  /detection/survivors (vision_msgs/Detection2DArray; class id "person", score,
            pixel box; header = the camera frame's header, so tagging can use TF at that time),
            /detection/image (sensor_msgs/Image, bgr8: the frame with boxes drawn),
            /detection/json (std_msgs/String: one detection-output record, spec v0.1 of the
            detection team + "range_m" and "rejected" per detection).
Parameters (config/detection.yaml): model_path (default: the handoff weights installed with this
package), confidence, image_size, device, rate (frames in between are skipped; detection is never
in the flight-control loop), wall_filter (drop boxes that are only a pattern on a wall: they are
drawn grey and kept in the JSON record, but not published in /detection/survivors).

Confirmation over several frames and the position on the map: airmouse_tagging.
"""

from __future__ import annotations

import json
from collections import deque
from pathlib import Path

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from airmouse_detection.detector import (SurvivorDetector, add_ranges, draw_detections,
                                         frame_record, free_standing)

NODE_NAME = 'survivor_detector_node'
SAME_PICTURE = 0.02     # s: colour and depth images this close in time belong together
DEPTH_LOST = 1.0        # s without depth images: carry on with colour alone


def stamp(msg) -> float:
    """Header stamp in seconds."""
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def image_to_bgr(msg: Image) -> np.ndarray | None:
    """sensor_msgs/Image (rgb8 / bgr8) -> BGR numpy array, without cv_bridge."""
    if msg.encoding not in ('rgb8', 'bgr8'):
        return None
    arr = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step // 3, 3)[:, :msg.width]
    return arr[:, :, ::-1].copy() if msg.encoding == 'rgb8' else arr.copy()


def depth_to_metres(msg: Image) -> np.ndarray | None:
    """Depth image -> float32 metres (32FC1 as is, 16UC1 millimetres / 1000)."""
    if msg.encoding == '32FC1':
        return np.frombuffer(msg.data, np.float32).reshape(msg.height, -1)[:, :msg.width]
    if msg.encoding == '16UC1':
        return np.frombuffer(msg.data, np.uint16).reshape(msg.height, -1)[:, :msg.width] / 1000.0
    return None


class SurvivorDetectorNode(Node):
    """Runs the detector at a limited rate on the latest camera frame."""

    def __init__(self) -> None:
        super().__init__(NODE_NAME)
        default = str(Path(get_package_share_directory('airmouse_detection')) / 'models'
                      / 'survivor_yolo11n_demo.pt')
        model_path = self.declare_parameter('model_path', '').value or default
        conf = self.declare_parameter('confidence', 0.403).value
        imgsz = self.declare_parameter('image_size', 416).value
        device = self.declare_parameter('device', 'cpu').value
        self.period = 1.0 / self.declare_parameter('rate', 3.0).value
        self.wall_filter = self.declare_parameter('wall_filter', True).value
        self.detector = SurvivorDetector(model_path, conf, imgsz, device)
        self.depths: deque[Image] = deque(maxlen=5)
        self.pending: Image | None = None       # colour image waiting for its depth image
        self.focal: float | None = None
        self.frame_id = 0
        self.last_run = -1e9
        self.create_subscription(Image, '/camera/color/image_raw', self.on_image,
                                 qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/depth/image_rect_raw', self.on_depth,
                                 qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera/color/camera_info', self.on_camera_info,
                                 qos_profile_sensor_data)
        self.det_pub = self.create_publisher(Detection2DArray, '/detection/survivors', 10)
        self.img_pub = self.create_publisher(Image, '/detection/image', 2)
        self.json_pub = self.create_publisher(String, '/detection/json', 10)
        self.get_logger().info(f'ready: {Path(model_path).name}, conf {conf}, imgsz {imgsz}, '
                               f'{device}, {1 / self.period:.1f} Hz')

    def on_camera_info(self, msg: CameraInfo) -> None:
        """Focal length in pixels."""
        self.focal = msg.k[0]

    def on_depth(self, msg: Image) -> None:
        """Keep the last depth images (same resolution as colour in sim and on the D435i)."""
        self.depths.append(msg)
        self.process()

    def on_image(self, msg: Image) -> None:
        """Take this frame if the rate limit allows; it is processed when its depth is there."""
        if self.pending is None and stamp(msg) - self.last_run >= self.period:
            self.pending = msg
        depth_lost = not self.depths or stamp(msg) - stamp(self.depths[-1]) > DEPTH_LOST
        self.process(depth_lost)

    def process(self, depth_lost: bool = False) -> None:
        """Run the detector on the waiting frame, with the depth image of the same moment."""
        msg = self.pending
        if msg is None:
            return
        t = stamp(msg)
        same = [d for d in self.depths if abs(stamp(d) - t) <= SAME_PICTURE]
        if not same and not depth_lost:
            if self.depths and stamp(self.depths[-1]) > t + SAME_PICTURE:
                self.pending = None             # its depth image was lost: take the next frame
            return
        self.pending, self.last_run = None, t
        frame = image_to_bgr(msg)
        if frame is None:
            self.get_logger().warn(f'unsupported image encoding {msg.encoding}',
                                   throttle_duration_sec=10.0)
            return
        dets = self.detector.detect(frame)
        depth = depth_to_metres(same[0]) if same else None
        if depth is not None and depth.shape != frame.shape[:2]:
            depth = None
        add_ranges(dets, depth)
        if self.wall_filter and depth is not None and self.focal:
            for d in dets:
                d['rejected'] = not free_standing(d['bbox_xyxy'], depth, self.focal)

        found = [d for d in dets if not d.get('rejected')]
        out = Detection2DArray()
        out.header = msg.header
        for d in found:
            det = Detection2D()
            det.header = msg.header
            x1, y1, x2, y2 = d['bbox_xyxy']
            det.bbox.center.position.x, det.bbox.center.position.y = d['bbox_center']
            det.bbox.size_x, det.bbox.size_y = x2 - x1, y2 - y1
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id, hyp.hypothesis.score = 'person', d['confidence']
            if d['range_m'] is not None:
                hyp.pose.pose.position.z = d['range_m']     # camera optical frame: z forward
            det.results.append(hyp)
            det.id = str(d['det_id'])
            out.detections.append(det)
        self.det_pub.publish(out)

        record = frame_record(self.frame_id, 'camera', msg.width, msg.height,
                              self.detector.last_inference_ms, dets)
        self.json_pub.publish(String(data=json.dumps(record)))
        self.frame_id += 1

        if self.img_pub.get_subscription_count():       # nobody looks (RViz closed): do not draw it
            annotated = draw_detections(frame, dets)
            img = Image()
            img.header = msg.header
            img.height, img.width = annotated.shape[:2]
            img.encoding, img.step = 'bgr8', annotated.shape[1] * 3
            img.data = annotated.tobytes()
            self.img_pub.publish(img)
        if found:
            best = max(found, key=lambda d: d['confidence'])
            rng = f", {best['range_m']:.1f} m away" if best['range_m'] is not None else ''
            self.get_logger().info(
                f'SURVIVOR DETECTED: {len(found)} in view, best confidence '
                f"{best['confidence']:.2f}{rng} ({self.detector.last_inference_ms:.0f} ms)",
                throttle_duration_sec=2.0)


def main(args: list[str] | None = None) -> None:
    """Run the detector node until shutdown.

    Args:
        args: Command-line arguments forwarded to rclpy.
    """
    rclpy.init(args=args)
    node = SurvivorDetectorNode()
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
