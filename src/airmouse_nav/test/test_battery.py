"""Simulated battery: power model and time left."""
import math

from airmouse_nav.core.battery import (Battery, BatteryParams, battery_time_left, cell_voltage,
                                       electrical_power)


def hover_speed(p):
    return math.sqrt(p.mass * 9.81 / p.rotors / p.motor_constant)


def test_hover_draws_the_stated_power():
    p = BatteryParams()
    assert electrical_power([hover_speed(p)] * 4, p) == __import__('pytest').approx(650.0)


def test_no_power_with_motors_off_and_more_thrust_costs_more():
    p = BatteryParams()
    assert electrical_power([0.0] * 4, p) == 0.0
    w = hover_speed(p)
    assert electrical_power([1.1 * w] * 4, p) > 650.0 * 1.1 ** 2


def test_energy_and_time_left():
    p = BatteryParams()
    b = Battery(p)
    for _ in range(600):               # 10 min of hover
        b.step(650.0, 1.0)
    assert abs(b.used_wh - 650.0 / 6) < 1e-6 and abs(b.mean_power - 650.0) < 1e-6
    left = battery_time_left(b.fraction, 0.2, p.capacity_wh, b.mean_power)
    assert abs(left - (216.0 * 0.8 - 650.0 / 6) * 3600 / 650.0) < 1e-6   # about 6 min more
    assert battery_time_left(0.15, 0.2, 216.0, 650.0) == 0.0
    assert battery_time_left(0.9, 0.2, 216.0, 0.0) is None


def test_voltage_curve():
    assert cell_voltage(1.0) == 4.2 and cell_voltage(0.0) == 3.0 and abs(cell_voltage(0.5) - 3.6) < 1e-9
