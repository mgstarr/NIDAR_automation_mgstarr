"""Simulated battery: electrical power from the four motor speeds, energy drawn from the pack.

Power model (momentum theory): a rotor's power grows with its thrust to the power 1.5. It is
calibrated so that hovering at the take-off weight draws exactly `hover_power` from the battery
(the owner's figure, spec tables 2026-12-25: about 45 A, 650 W). The avionics (flight controller,
Raspberry Pi, camera, LiDAR) draw `avionics_power` on top while the motors turn; it is part of the
hover figure.

The pack (4S3P Li-ion, 15,000 mAh, 216 Wh) is counted by energy. The voltage shown is a simple
open-circuit curve per cell (4.2 V full, 3.6 V nominal, 3.0 V empty), for display only.
"""
from __future__ import annotations

from dataclasses import dataclass

G = 9.81


@dataclass
class BatteryParams:
    capacity_wh: float = 216.0
    cells: int = 4
    mass: float = 3.0                 # kg, take-off weight
    rotors: int = 4
    motor_constant: float = 8.44e-6   # N per (rad/s)^2, as in model.sdf
    hover_power: float = 650.0        # W from the battery while hovering, avionics included
    avionics_power: float = 15.0      # W


def electrical_power(speeds: list[float], p: BatteryParams) -> float:
    """Battery power (W) for the given motor speeds (rad/s); 0 when no motor turns."""
    if not speeds or max(abs(w) for w in speeds) < 1.0:
        return 0.0
    hover_thrust = p.mass * G / p.rotors
    per_rotor = (p.hover_power - p.avionics_power) / p.rotors
    motors = sum(per_rotor * (p.motor_constant * w * w / hover_thrust) ** 1.5 for w in speeds)
    return motors + p.avionics_power


def cell_voltage(fraction: float) -> float:
    """Open-circuit voltage of one Li-ion cell at the given state of charge (0..1)."""
    f = min(max(fraction, 0.0), 1.0)
    pts = ((0.0, 3.0), (0.1, 3.3), (0.5, 3.6), (0.9, 4.0), (1.0, 4.2))
    for (f0, v0), (f1, v1) in zip(pts, pts[1:]):
        if f <= f1:
            return v0 + (v1 - v0) * (f - f0) / (f1 - f0)
    return pts[-1][1]


class Battery:
    """Energy bookkeeping for one flight."""

    def __init__(self, p: BatteryParams) -> None:
        self.p = p
        self.used_wh = 0.0
        self.flight_s = 0.0
        self.peak_w = 0.0
        self.power_w = 0.0

    def step(self, power_w: float, dt: float) -> None:
        self.power_w = power_w
        if power_w <= 0.0 or dt <= 0.0:
            return
        self.used_wh += power_w * dt / 3600.0
        self.flight_s += dt
        self.peak_w = max(self.peak_w, power_w)

    @property
    def fraction(self) -> float:
        return max(0.0, 1.0 - self.used_wh / self.p.capacity_wh)

    @property
    def voltage(self) -> float:
        return self.p.cells * cell_voltage(self.fraction)

    @property
    def mean_power(self) -> float:
        return self.used_wh * 3600.0 / self.flight_s if self.flight_s > 0 else 0.0


def battery_time_left(fraction: float, land_fraction: float, capacity_wh: float,
                      mean_power_w: float) -> float | None:
    """Seconds until the pack reaches land_fraction at the mean power so far; None if unknown."""
    if mean_power_w <= 1.0:
        return None
    return max(0.0, fraction - land_fraction) * capacity_wh * 3600.0 / mean_power_w
