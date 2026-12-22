"""The tagger node with real ROS messages: camera, pose and detections in; tags and files out."""

import json
import math
import time

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('survivor_tagging_msgs.msg')

from geometry_msgs.msg import TransformStamped  # noqa: E402
from nav_msgs.msg import OccupancyGrid, Odometry  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from survivor_tagging_msgs.msg import SurvivorTagArray  # noqa: E402
from tf2_ros import StaticTransformBroadcaster  # noqa: E402
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose  # noqa: E402

from airmouse_tagging.survivor_tagger_node import SurvivorTaggerNode  # noqa: E402

TILT = math.radians(30)
OPTICAL = 'camera_optical_frame'


def transform(parent: str, child: str, x=0.0, z=0.0, q=(0.0, 0.0, 0.0, 1.0)) -> TransformStamped:
    """Static transform message."""
    t = TransformStamped()
    t.header.frame_id, t.child_frame_id = parent, child
    t.transform.translation.x, t.transform.translation.z = x, z
    r = t.transform.rotation
    r.x, r.y, r.z, r.w = q
    return t


@pytest.mark.parametrize('wall', [False, True])
def test_node_tags_a_survivor_and_saves_the_result(tmp_path, monkeypatch, wall: bool) -> None:
    """A survivor 2 m ahead of a camera that looks 30 degrees down: one tag at the right place, and
    survivors.json + survivor_map.png once the mission is DONE. With a wall on the map exactly there:
    no tag."""
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')     # its messages must not reach
    rclpy.init(domain_id=78)                                             # a mission, here or elsewhere
    try:
        node = SurvivorTaggerNode(parameter_overrides=[Parameter('result_dir', value=str(tmp_path))])
        helper = rclpy.create_node('helper')
        ex = SingleThreadedExecutor()
        ex.add_node(node)
        ex.add_node(helper)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        got = []
        helper.create_subscription(SurvivorTagArray, '/survivor_tagging/tags', got.append, latched)
        pub = {k: helper.create_publisher(t, k, q) for k, t, q in (
            ('/camera/color/camera_info', CameraInfo, 10), ('/camera/depth/image_rect_raw', Image, 10),
            ('/detection/survivors', Detection2DArray, 10), ('/odom', Odometry, 10), ('/map', OccupancyGrid, 1),
            ('/mission/state', String, latched))}
        # base_link -> optical frame: roll -90 deg - tilt, yaw -90 deg
        a, h = (-math.pi / 2 - TILT) / 2, -math.pi / 4
        q = (math.sin(a) * math.cos(h), math.sin(a) * math.sin(h), math.cos(a) * math.sin(h),
             math.cos(a) * math.cos(h))
        StaticTransformBroadcaster(helper).sendTransform(
            [transform('map', 'odom'), transform('base_link', OPTICAL, 0.17, 0.02, q)])

        def spin(seconds: float) -> None:
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                ex.spin_once(timeout_sec=0.01)

        info = CameraInfo(width=424, height=240, distortion_model='plumb_bob', d=[0.0] * 5,
                          k=[223.0, 0.0, 212.0, 0.0, 223.0, 120.0, 0.0, 0.0, 1.0])
        info.header.frame_id = OPTICAL
        cells = np.zeros((288, 288), np.int8)
        if wall:
            cells[124:164, 75] = 100                    # x = 3.17 m, y from -1 to 1 m
        grid = OccupancyGrid(data=cells.ravel().tolist())
        grid.info.resolution, grid.info.width, grid.info.height = 0.05, 288, 288
        grid.info.origin.position.x, grid.info.origin.position.y = -0.6, -7.2
        pub['/mission/state'].publish(String(data='EXPLORE'))
        for _ in range(100):                             # up to 20 s on a busy computer
            pub['/camera/color/camera_info'].publish(info)
            pub['/map'].publish(grid)
            spin(0.2)
            if node.runtime is not None and node.map is not None:
                break
        assert node.runtime is not None, 'camera mount not read from TF'
        assert node.map is not None, 'map not received'

        # Drone at (1.0, 0.0, 1.2) looking along +x; the survivor's front is 2.0 m ahead of the camera
        # and 0.6 m below it. Depth is measured along the camera's axis.
        ahead, below = 2.0, 0.6
        depth = ahead * math.cos(TILT) + below * math.sin(TILT)
        up = ahead * math.sin(TILT) - below * math.cos(TILT)
        v = 120 - 223 * up / depth
        z = np.full((240, 424), 3.0, np.float32)
        z[int(v) - 40:int(v) + 40, 195:230] = depth
        for _ in range(12):
            stamp = node.get_clock().now().to_msg()
            odom = Odometry()
            odom.header.stamp, odom.header.frame_id, odom.child_frame_id = stamp, 'odom', 'base_link'
            odom.pose.pose.position.x, odom.pose.pose.position.z = 1.0, 1.2
            odom.pose.pose.orientation.w = 1.0
            odom.pose.covariance = (np.eye(6) * 1e-3).ravel().tolist()
            image = Image(width=424, height=240, encoding='32FC1', step=4 * 424, data=z.tobytes())
            image.header.stamp, image.header.frame_id = stamp, OPTICAL
            det = Detection2D()
            det.bbox.center.position.x, det.bbox.center.position.y = 212.5, float(v)
            det.bbox.size_x, det.bbox.size_y = 35.0, 80.0
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id, hyp.hypothesis.score = 'person', 0.8
            det.results = [hyp]
            boxes = Detection2DArray(header=image.header, detections=[det])
            pub['/odom'].publish(odom)
            pub['/camera/depth/image_rect_raw'].publish(image)
            pub['/detection/survivors'].publish(boxes)
            spin(0.1)
        spin(0.3)
        pub['/mission/state'].publish(String(data='DONE'))
        spin(0.5)

        result = json.loads(next(tmp_path.glob('*/survivors.json')).read_text())
        if wall:
            assert result['survivors'] == result['glimpses'] == []
            return
        assert got and len(got[-1].tags) == 1
        (one,) = result['survivors']
        assert result['state'] == 'DONE' and one['sightings'] >= 5
        assert math.hypot(one['x'] - 3.17 - 0.13, one['y']) < 0.08       # front + half a body
        assert one['cell'] == [3, 7]
        assert next(tmp_path.glob('*/survivor_map.png')).stat().st_size > 5000
    finally:
        rclpy.shutdown()
