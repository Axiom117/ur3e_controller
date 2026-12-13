"""The single boundary between UR SI units and M-REx Cartesian units."""

from __future__ import annotations

from collections.abc import Sequence

PoseMm = tuple[float, float, float, float, float, float]
Joints = tuple[float, float, float, float, float, float]


def _six(values: Sequence[float], field: str) -> tuple[float, ...]:
    if len(values) != 6:
        raise ValueError(f"{field} must contain exactly six values")
    return tuple(values)


def joints(values: Sequence[float]) -> Joints:
    """Joint positions remain radians at both boundaries."""
    return _six(values, "joints")  # type: ignore[return-value]


def pose_to_ur(values: Sequence[float]) -> list[float]:
    """Convert [x, y, z, rx, ry, rz] from mm/rad to UR's m/rad."""
    x, y, z, rx, ry, rz = _six(values, "pose")
    return [x / 1000.0, y / 1000.0, z / 1000.0, rx, ry, rz]


def pose_from_ur(values: Sequence[float]) -> PoseMm:
    """Convert UR's m/rad pose to M-REx mm/rad."""
    x, y, z, rx, ry, rz = _six(values, "UR pose")
    return (x * 1000.0, y * 1000.0, z * 1000.0, rx, ry, rz)
