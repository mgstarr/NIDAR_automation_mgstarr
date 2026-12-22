#!/usr/bin/env python3
"""Follow a running mission: print each state change with the time since the start (sim time), and
exit when the mission is over (DONE; ABORT + 25 s for the landing) or after --timeout seconds.

Usage:
    python3 tools/mission_watch.py [--timeout 2400]
"""

from __future__ import annotations

import argparse
import sys
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String


def main() -> int:
    """Returns 0 when the mission ended with DONE."""
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--timeout', type=float, default=2400.0, help='seconds of real time')
    args = ap.parse_args()
    rclpy.init()
    node = rclpy.create_node('mission_watch', parameter_overrides=[Parameter('use_sim_time', value=True)])
    state, start = '', None

    def on_state(msg: String) -> None:
        nonlocal state, start
        if msg.data == state:
            return
        state, now = msg.data, node.get_clock().now().nanoseconds * 1e-9
        if state == 'TAKEOFF' or start is None:
            start = now
        print(f'{now - start:.0f}s STATE {state}', flush=True)

    node.create_subscription(String, '/mission/state', on_state,
                             QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    end = time.monotonic() + args.timeout
    try:
        while time.monotonic() < end and state != 'DONE':
            rclpy.spin_once(node, timeout_sec=1.0)
            if state == 'ABORT':
                end = min(end, time.monotonic() + 25.0)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    if state not in ('DONE', 'ABORT'):
        print('TIMEOUT', flush=True)
    return 0 if state == 'DONE' else 1


if __name__ == '__main__':
    sys.exit(main())
