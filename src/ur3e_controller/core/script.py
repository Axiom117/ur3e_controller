from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping, Sequence

import yaml

from ..errors import ConfigurationError
from ..units import Joints, PoseMm


@dataclass(frozen=True, slots=True)
class JointStep:
    target: Joints
    speed_rad_s: float
    acceleration_rad_s2: float
    dwell_s: float = 0.0


@dataclass(frozen=True, slots=True)
class TcpStep:
    target: PoseMm
    speed_mm_s: float
    acceleration_mm_s2: float
    dwell_s: float = 0.0


@dataclass(frozen=True, slots=True)
class ServoStep:
    enabled: bool


Step = JointStep | TcpStep | ServoStep


@dataclass(frozen=True, slots=True)
class MotionScript:
    steps: tuple[Step, ...]


def _numbers(value: Any, label: str, count: int = 6) -> Sequence[float]:
    if not isinstance(value, list) or len(value) != count:
        raise ConfigurationError(f"{label} must be a list of {count} numbers")
    if any(isinstance(item, bool) or not isinstance(item, (int, float)) for item in value):
        raise ConfigurationError(f"{label} must contain only numbers")
    return value


def _number(document: Mapping[str, Any], key: str, default: float) -> float:
    value = document.get(key, default)
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ConfigurationError(f"{key} must be a number")
    return float(value)


def _dwell(document: Mapping[str, Any]) -> float:
    value = _number(document, "dwell_s", 0.0)
    if value < 0:
        raise ConfigurationError("dwell_s cannot be negative")
    return value


def load_script(path: str | Path) -> MotionScript:
    """Parse a module-private script, never an L0 cross-module document."""
    try:
        document = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc:
        raise ConfigurationError(f"cannot read script '{path}': {exc}") from exc
    if not isinstance(document, Mapping) or set(document) != {"steps"}:
        raise ConfigurationError("script must be a mapping containing only 'steps'")
    raw_steps = document["steps"]
    if not isinstance(raw_steps, list) or not raw_steps:
        raise ConfigurationError("steps must be a non-empty list")
    steps: list[Step] = []
    for index, raw in enumerate(raw_steps, 1):
        label = f"step {index}"
        if not isinstance(raw, Mapping):
            raise ConfigurationError(f"{label} must be a mapping")
        action = raw.get("action")
        if action == "set_servo":
            if set(raw) != {"action", "enabled"} or not isinstance(raw["enabled"], bool):
                raise ConfigurationError(f"{label}: set_servo requires a Boolean enabled field")
            steps.append(ServoStep(enabled=raw["enabled"]))
        elif action in ("move_joints", "move_tcp"):
            allowed = {"action", "target", "speed", "acceleration", "dwell_s"}
            if action == "move_joints":
                allowed.add("target_deg")
            if set(raw) - allowed:
                raise ConfigurationError(f"{label}: allowed fields are {sorted(allowed)}")
            if action == "move_joints":
                if ("target" in raw) == ("target_deg" in raw):
                    raise ConfigurationError(
                        f"{label}: move_joints requires exactly one of target (rad) or target_deg (deg)"
                    )
                if "target_deg" in raw:
                    target = tuple(
                        math.radians(value)
                        for value in _numbers(raw["target_deg"], f"{label} target_deg")
                    )
                else:
                    target = tuple(_numbers(raw["target"], f"{label} target"))
            else:
                if "target" not in raw:
                    raise ConfigurationError(f"{label}: allowed fields are {sorted(allowed)}")
                target = tuple(_numbers(raw["target"], f"{label} target"))
            speed = _number(raw, "speed", 0.2 if action == "move_joints" else 20.0)
            acceleration = _number(raw, "acceleration", 0.5 if action == "move_joints" else 100.0)
            dwell = _dwell(raw)
            if action == "move_joints":
                steps.append(JointStep(target, speed, acceleration, dwell))  # type: ignore[arg-type]
            else:
                steps.append(TcpStep(target, speed, acceleration, dwell))  # type: ignore[arg-type]
        else:
            raise ConfigurationError(f"{label}: unknown action {action!r}")
    return MotionScript(tuple(steps))
