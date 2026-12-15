from __future__ import annotations

import math
from collections.abc import Sequence

from ..config import MotionLimits
from ..errors import SafetyError
from ..units import Joints, PoseMm, joints


class SafetyGate:
    """Reject invalid or out-of-envelope commands before any backend call."""

    def __init__(self, limits: MotionLimits) -> None:
        self.limits = limits

    @staticmethod
    def _finite(values: Sequence[float], label: str) -> None:
        if any(not math.isfinite(value) for value in values):
            raise SafetyError(f"{label} contains a non-finite value")

    @staticmethod
    def _rate(value: float, maximum: float, label: str) -> None:
        if not math.isfinite(value) or value <= 0 or value > maximum:
            raise SafetyError(f"{label} must be in (0, {maximum}]")

    def joints(self, target: Sequence[float]) -> Joints:
        if len(target) != 6:
            raise SafetyError("a joint target must contain six angles")
        self._finite(target, "joint target")
        for axis, (angle, (low, high)) in enumerate(zip(target, self.limits.joint_bounds()), 1):
            if not low <= angle <= high:
                raise SafetyError(f"joint {axis}={angle:.6g} rad is outside [{low:.6g}, {high:.6g}]")
        return joints(target)

    def pose(self, target: Sequence[float]) -> PoseMm:
        if len(target) != 6:
            raise SafetyError("a Cartesian target must contain [x, y, z, rx, ry, rz]")
        self._finite(target, "Cartesian target")
        for axis, (value, low, high) in enumerate(zip(
            target[:3], self.limits.cartesian_min_mm, self.limits.cartesian_max_mm
        )):
            if not low <= value <= high:
                raise SafetyError(f"Cartesian axis {axis}={value:.6g} mm is outside [{low:.6g}, {high:.6g}]")
        if any(abs(value) > self.limits.max_rotation_rad for value in target[3:]):
            raise SafetyError("rotation-vector component exceeds the configured limit")
        return tuple(float(value) for value in target)  # type: ignore[return-value]

    def joint_motion(self, speed: float, acceleration: float) -> None:
        self._rate(speed, self.limits.max_joint_speed_rad_s, "joint speed")
        self._rate(acceleration, self.limits.max_joint_acceleration_rad_s2, "joint acceleration")

    def tcp_motion(self, speed_mm_s: float, acceleration_mm_s2: float) -> None:
        self._rate(speed_mm_s, self.limits.max_tcp_speed_mm_s, "TCP speed")
        self._rate(acceleration_mm_s2, self.limits.max_tcp_acceleration_mm_s2, "TCP acceleration")
