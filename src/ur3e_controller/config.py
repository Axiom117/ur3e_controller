from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Literal, Mapping

import yaml

from .errors import ConfigurationError
from .kinematics import DhParameters, TcpParameters, UR3E_DH, UR3E_TCP
from .units import Joints, joints

Limits = tuple[tuple[float, float], ...]


@dataclass(frozen=True, slots=True)
class MotionLimits:
    joint_min_rad: Joints
    joint_max_rad: Joints
    max_joint_speed_rad_s: float
    max_joint_acceleration_rad_s2: float
    cartesian_min_mm: tuple[float, float, float]
    cartesian_max_mm: tuple[float, float, float]
    max_tcp_speed_mm_s: float
    max_tcp_acceleration_mm_s2: float
    max_rotation_rad: float

    def joint_bounds(self) -> Limits:
        return tuple(zip(self.joint_min_rad, self.joint_max_rad))


@dataclass(frozen=True, slots=True)
class Config:
    host: str = "192.168.1.10"
    backend: Literal["mock", "rtde"] = "mock"
    state_publish_endpoint: str | None = None
    state_rate_hz: float = 50.0
    command_timeout_s: float = 1.0
    disable_servos_on_stop: bool = False
    mock_realtime: bool = False
    dh: DhParameters = UR3E_DH
    tcp: TcpParameters = UR3E_TCP
    limits: MotionLimits = field(default_factory=lambda: MotionLimits(
        joint_min_rad=(-6.283185307179586,) * 6,
        joint_max_rad=(6.283185307179586,) * 6,
        max_joint_speed_rad_s=0.5,
        max_joint_acceleration_rad_s2=1.0,
        cartesian_min_mm=(-500.0, -500.0, 50.0),
        cartesian_max_mm=(500.0, 500.0, 700.0),
        max_tcp_speed_mm_s=100.0,
        max_tcp_acceleration_mm_s2=250.0,
        max_rotation_rad=6.283185307179586,
    ))


def _mapping(value: Any, label: str) -> Mapping[str, Any]:
    if not isinstance(value, Mapping):
        raise ConfigurationError(f"{label} must be a mapping")
    return value


def _fields(document: Mapping[str, Any], allowed: set[str], label: str) -> None:
    unknown = set(document) - allowed
    if unknown:
        raise ConfigurationError(f"{label} has unknown fields: {sorted(unknown)}")


def _float(document: Mapping[str, Any], key: str, default: float, *, positive: bool = True) -> float:
    value = document.get(key, default)
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ConfigurationError(f"{key} must be a number")
    result = float(value)
    if positive and result <= 0 or result < 0:
        raise ConfigurationError(f"{key} must be greater than zero")
    return result


def _vector(
    document: Mapping[str, Any],
    key: str,
    count: int = 6,
    *,
    label: str | None = None,
) -> tuple[float, ...]:
    name = label or key
    value = document.get(key)
    if not isinstance(value, list) or len(value) != count:
        raise ConfigurationError(f"{name} must be a list of {count} numbers")
    if any(isinstance(item, bool) or not isinstance(item, (int, float)) for item in value):
        raise ConfigurationError(f"{name} must contain only numbers")
    return tuple(float(item) for item in value)


def _dh_parameters(document: Mapping[str, Any]) -> DhParameters:
    raw_dh = _mapping(document.get("dh", {}), "dh")
    _fields(raw_dh, {"a", "d", "alpha"}, "dh")
    values = {
        key: _vector(raw_dh, key, label=f"dh.{key}") if key in raw_dh else getattr(UR3E_DH, key)
        for key in ("a", "d", "alpha")
    }
    try:
        return DhParameters(**values)
    except ValueError as exc:
        raise ConfigurationError(str(exc)) from exc


def _xyz(document: Mapping[str, Any], key: str) -> tuple[float, float, float]:
    return _vector(document, key, 3)  # type: ignore[return-value]


def _tcp_parameters(document: Mapping[str, Any]) -> TcpParameters:
    raw_tcp = _mapping(document.get("tcp", {}), "tcp")
    _fields(raw_tcp, {"name", "offset_mm", "rotation_deg"}, "tcp")
    name = raw_tcp.get("name", UR3E_TCP.name)
    if not isinstance(name, str) or not name:
        raise ConfigurationError("tcp.name must be a non-empty string")
    offset = _vector(raw_tcp, "offset_mm", 3, label="tcp.offset_mm") if "offset_mm" in raw_tcp else UR3E_TCP.offset_mm
    rotation = _vector(raw_tcp, "rotation_deg", 3, label="tcp.rotation_deg") if "rotation_deg" in raw_tcp else UR3E_TCP.rotation_deg
    try:
        return TcpParameters(name=name, offset_mm=offset, rotation_deg=rotation)  # type: ignore[arg-type]
    except ValueError as exc:
        raise ConfigurationError(str(exc)) from exc


def load_config(path: str | Path | None = None) -> Config:
    """Read standalone configuration; no superproject paths are required."""
    if path is None:
        return Config()
    try:
        document = _mapping(yaml.safe_load(Path(path).read_text(encoding="utf-8")), "config")
    except (OSError, yaml.YAMLError) as exc:
        raise ConfigurationError(f"cannot read config: {exc}") from exc
    _fields(document, {"host", "backend", "state_publish_endpoint", "state_rate_hz",
                       "command_timeout_s", "disable_servos_on_stop", "mock_realtime", "dh", "tcp", "limits"}, "config")
    backend = document.get("backend", "mock")
    if backend not in ("mock", "rtde"):
        raise ConfigurationError("backend must be 'mock' or 'rtde'")
    host = document.get("host", "192.168.1.10")
    endpoint = document.get("state_publish_endpoint")
    if not isinstance(host, str) or not host:
        raise ConfigurationError("host must be a non-empty string")
    if endpoint is not None and (not isinstance(endpoint, str) or not endpoint):
        raise ConfigurationError("state_publish_endpoint must be null or a non-empty endpoint")
    raw_limits = _mapping(document.get("limits", {}), "limits")
    _fields(raw_limits, {
        "joint_min_rad", "joint_max_rad", "max_joint_speed_rad_s", "max_joint_acceleration_rad_s2",
        "cartesian_min_mm", "cartesian_max_mm", "max_tcp_speed_mm_s",
        "max_tcp_acceleration_mm_s2", "max_rotation_rad",
    }, "limits")
    defaults = Config().limits
    limits = MotionLimits(
        joint_min_rad=joints(_vector(raw_limits, "joint_min_rad")) if "joint_min_rad" in raw_limits else defaults.joint_min_rad,
        joint_max_rad=joints(_vector(raw_limits, "joint_max_rad")) if "joint_max_rad" in raw_limits else defaults.joint_max_rad,
        max_joint_speed_rad_s=_float(raw_limits, "max_joint_speed_rad_s", defaults.max_joint_speed_rad_s),
        max_joint_acceleration_rad_s2=_float(raw_limits, "max_joint_acceleration_rad_s2", defaults.max_joint_acceleration_rad_s2),
        cartesian_min_mm=_xyz(raw_limits, "cartesian_min_mm") if "cartesian_min_mm" in raw_limits else defaults.cartesian_min_mm,
        cartesian_max_mm=_xyz(raw_limits, "cartesian_max_mm") if "cartesian_max_mm" in raw_limits else defaults.cartesian_max_mm,
        max_tcp_speed_mm_s=_float(raw_limits, "max_tcp_speed_mm_s", defaults.max_tcp_speed_mm_s),
        max_tcp_acceleration_mm_s2=_float(raw_limits, "max_tcp_acceleration_mm_s2", defaults.max_tcp_acceleration_mm_s2),
        max_rotation_rad=_float(raw_limits, "max_rotation_rad", defaults.max_rotation_rad),
    )
    config = Config(
        host=host,
        backend=backend,
        state_publish_endpoint=endpoint,
        state_rate_hz=_float(document, "state_rate_hz", 50.0),
        command_timeout_s=_float(document, "command_timeout_s", 1.0),
        disable_servos_on_stop=bool(document.get("disable_servos_on_stop", False)),
        mock_realtime=bool(document.get("mock_realtime", False)),
        dh=_dh_parameters(document),
        tcp=_tcp_parameters(document),
        limits=limits,
    )
    if any(low >= high for low, high in config.limits.joint_bounds()):
        raise ConfigurationError("each joint minimum must be below its maximum")
    if any(low >= high for low, high in zip(config.limits.cartesian_min_mm, config.limits.cartesian_max_mm)):
        raise ConfigurationError("each Cartesian minimum must be below its maximum")
    return config
