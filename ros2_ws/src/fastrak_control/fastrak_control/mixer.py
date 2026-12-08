"""Differential-drive mixing for the FasTrak alpha."""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class WheelCommand:
    left: int
    right: int


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def mix_twist(linear_mps: float, angular_rps: float, track_width_m: float, max_wheel_mps: float) -> WheelCommand:
    if track_width_m <= 0:
        raise ValueError("track_width_m must be > 0")
    if max_wheel_mps <= 0:
        raise ValueError("max_wheel_mps must be > 0")
    if not (math.isfinite(linear_mps) and math.isfinite(angular_rps)):
        # Backstop for the driver's own check: NaN slips past every comparison
        # below and would otherwise reach int(round(nan)) and raise.
        return WheelCommand(left=0, right=0)

    left = linear_mps - angular_rps * track_width_m / 2.0
    right = linear_mps + angular_rps * track_width_m / 2.0

    peak = max(abs(left), abs(right))
    if peak > max_wheel_mps:
        scale = max_wheel_mps / peak
        left *= scale
        right *= scale

    return WheelCommand(
        left=int(round(clamp(left / max_wheel_mps, -1.0, 1.0) * 1000)),
        right=int(round(clamp(right / max_wheel_mps, -1.0, 1.0) * 1000)),
    )
