"""battery_sim_node: simulated battery for Gazebo (core/battery.py).

Subscribes: /sim/rotor_states (sensor_msgs/JointState of the four rotor joints; Gazebo turns
            them rotor_slowdown times slower than the motor model's speed).
Publishes:  /battery (sensor_msgs/BatteryState, 2 Hz): percentage, voltage, current (negative =
            discharge), capacity in Ah.
Energy is counted only while the drone is off the floor (/ground_truth/odom z > airborne_height):
in Gazebo the rotors also turn on the floor, the real drone is disarmed there.
Logs a summary every 60 s of flight and when it stops: energy used, mean and peak power.
Parameters: capacity_wh, cells, mass, motor_constant, hover_power, avionics_power, rotor_slowdown.
"""
from __future__ import annotations

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import BatteryState, JointState

from airmouse_nav.core.battery import Battery, BatteryParams, electrical_power


class BatterySimNode(Node):
    """Battery drain from the rotor speeds, published as /battery."""

    def __init__(self) -> None:
        super().__init__('battery_sim_node')
        d = BatteryParams()
        p = BatteryParams(**{k: float(self.declare_parameter(k, float(getattr(d, k))).value)
                             for k in ('capacity_wh', 'mass', 'motor_constant', 'hover_power',
                                       'avionics_power')},
                          cells=int(self.declare_parameter('cells', d.cells).value))
        self.bat = Battery(p)
        self.last_t: float | None = None
        self.last_log = 0.0
        self.slowdown = float(self.declare_parameter('rotor_slowdown', 10.0).value)
        self.airborne_height = float(self.declare_parameter('airborne_height', 0.15).value)
        self.airborne = False
        self.create_subscription(JointState, '/sim/rotor_states', self.on_speeds, 10)
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_odom, 10)
        self.pub = self.create_publisher(BatteryState, '/battery', 10)
        self.create_timer(0.5, self.publish)
        self.get_logger().info(f'ready: {p.capacity_wh:.0f} Wh, hover {p.hover_power:.0f} W at {p.mass:.2f} kg')

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, msg) -> None:
        self.airborne = msg.pose.pose.position.z > self.airborne_height

    def on_speeds(self, msg) -> None:
        t = self.now()
        power = 0.0 if not self.airborne else electrical_power([v * self.slowdown for v in msg.velocity], self.bat.p)
        if self.last_t is not None and 0.0 < t - self.last_t < 1.0:
            self.bat.step(power, t - self.last_t)
        self.last_t = t
        if self.bat.flight_s - self.last_log >= 60.0:
            self.last_log = self.bat.flight_s
            self.get_logger().info(self.summary())

    def summary(self) -> str:
        b = self.bat
        return (f'BATTERY {b.fraction:.1%} left after {b.flight_s:.0f} s with motors on: '
                f'{b.used_wh:.1f} Wh used, mean {b.mean_power:.0f} W, peak {b.peak_w:.0f} W, '
                f'now {b.power_w:.0f} W')

    def publish(self) -> None:
        b, m = self.bat, BatteryState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.voltage = float(b.voltage)
        m.current = float(-b.power_w / max(b.voltage, 1.0))
        m.percentage = float(b.fraction)
        m.capacity = m.design_capacity = float(b.p.capacity_wh / (b.p.cells * 3.6))
        m.charge = float(m.capacity * b.fraction)
        m.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        m.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LION
        m.present = True
        self.pub.publish(m)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = BatterySimNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.get_logger().info(node.summary())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
