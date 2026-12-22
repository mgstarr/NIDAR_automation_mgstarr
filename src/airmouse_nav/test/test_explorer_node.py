"""The explorer node's way home and landing, with a controller that answers like the real one."""

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')
from nav_msgs.msg import OccupancyGrid  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from airmouse_nav.core.mission import State, Trigger  # noqa: E402
from airmouse_nav.nodes.explorer_node import ExplorerNode  # noqa: E402


@pytest.fixture
def node(monkeypatch):
    """Explorer in RETURN_HOME on an empty 4 m x 4 m map, with a clock and a pose set by the test."""
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')     # its messages must not reach
    rclpy.init(domain_id=77)                                             # a mission, here or elsewhere
    n = ExplorerNode()
    n.t = 100.0
    n.now = lambda: n.t
    n.read_pose = lambda: setattr(n, 'pose_time', n.t)
    n.bounds = [-2.0, 2.0, -2.0, 2.0]
    msg = OccupancyGrid()
    msg.info.resolution, msg.info.width, msg.info.height = 0.05, 80, 80
    msg.info.origin.position.x = msg.info.origin.position.y = -2.0
    msg.data = np.zeros(6400, np.int8).tolist()
    n.on_map(msg)
    n.home, n.t_start, n.mission.state = (0.0, 0.0), 0.0, State.RETURN_HOME
    yield n
    n.destroy_node()
    rclpy.shutdown()


def fly(node, seconds: float, position, answer) -> None:
    """Run the node's main loop; `position(t)` is the drone, `answer(t)` the controller's state."""
    t0 = node.t
    while node.t - t0 < seconds and node.mission.state == State.RETURN_HOME:
        t = node.t - t0
        node.pose = (position(t), 0.0, node.flight_altitude, 0.0)
        for _ in range(3):                                      # the controller reports at 30 Hz
            node.on_controller(String(data=answer(t)))
        node.tick()
        node.t += 0.1


def test_lands_although_the_controller_never_says_following_again(node) -> None:
    """Demonstration flight of 2026-12-22: the controller said 'reached' 0.17 m from home, just before the
    next path came. That path ended where the drone already was, so 'following' never came back, and the
    drone hovered for 90 s."""
    fly(node, 5.0, lambda t: 0.5 if t < 0.85 else 0.17 if t < 1.25 else 0.08,
        lambda t: 'following' if t < 0.85 else 'reached')
    assert node.mission.state == State.LAND


def test_an_answer_counts_only_for_the_newest_path(node) -> None:
    """Right after a new path, 'reached' may still belong to the path before."""
    node.on_controller(String(data='reached'))
    node.publish_path([(1.0, 0.0, 1.2)] * 2)
    assert not node.arrived()
    node.t += 0.6
    node.republish()                                            # the same path again: no new question
    assert node.arrived()
    node.change(Trigger.AT_HOME)                                # nor for the state before
    assert not node.arrived()
