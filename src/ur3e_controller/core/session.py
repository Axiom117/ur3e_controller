from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping

import yaml

from ..config import Config
from ..errors import ConfigurationError, SafetyError
from ..units import PoseMm
from .safety import SafetyGate
from .script import MotionScript, TcpStep

RESERVED_COMMANDS = frozenset({"h", "help", "?", "status", "q", "quit", "exit"})


@dataclass(frozen=True, slots=True)
class SessionProcedure:
    waypoints: Mapping[str, TcpStep]
    commands: Mapping[str, tuple[str, ...]]


def _pose_target(value: Any, label: str) -> PoseMm:
    if not isinstance(value, list) or len(value) != 6:
        raise ConfigurationError(f"{label} must be a list of 6 numbers")
    if any(isinstance(item, bool) or not isinstance(item, (int, float)) for item in value):
        raise ConfigurationError(f"{label} must contain only numbers")
    return tuple(float(item) for item in value)  # type: ignore[return-value]


def _number(document: Mapping[str, Any], key: str, default: float, label: str) -> float:
    value = document.get(key, default)
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ConfigurationError(f"{label}.{key} must be a number")
    return float(value)


def load_session(path: str | Path) -> SessionProcedure:
    """Parse a named-waypoint, named-command operator session."""
    try:
        document = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc:
        raise ConfigurationError(f"cannot read session '{path}': {exc}") from exc
    if not isinstance(document, Mapping) or set(document) != {"waypoints", "commands"}:
        raise ConfigurationError("session must be a mapping containing only 'waypoints' and 'commands'")

    raw_waypoints = document["waypoints"]
    if not isinstance(raw_waypoints, Mapping) or not raw_waypoints:
        raise ConfigurationError("waypoints must be a non-empty mapping")
    waypoints: dict[str, TcpStep] = {}
    for raw_name, raw in raw_waypoints.items():
        if not isinstance(raw_name, str) or not raw_name:
            raise ConfigurationError("waypoint names must be non-empty strings")
        label = f"waypoint {raw_name!r}"
        if not isinstance(raw, Mapping):
            raise ConfigurationError(f"{label} must be a mapping")
        allowed = {"target", "speed", "acceleration"}
        unknown = set(raw) - allowed
        if unknown:
            raise ConfigurationError(f"{label}: allowed fields are {sorted(allowed)}")
        if "target" not in raw:
            raise ConfigurationError(f"{label}: target is required")
        waypoints[raw_name] = TcpStep(
            _pose_target(raw["target"], f"{label} target"),
            _number(raw, "speed", 20.0, label),
            _number(raw, "acceleration", 100.0, label),
        )

    raw_commands = document["commands"]
    if not isinstance(raw_commands, Mapping) or not raw_commands:
        raise ConfigurationError("commands must be a non-empty mapping")
    commands: dict[str, tuple[str, ...]] = {}
    for raw_name, raw in raw_commands.items():
        if not isinstance(raw_name, str) or not raw_name or any(ch.isspace() for ch in raw_name):
            raise ConfigurationError("command names must be non-empty strings without whitespace")
        if raw_name.lower() in RESERVED_COMMANDS:
            raise ConfigurationError(f"command name {raw_name!r} is reserved")
        if not isinstance(raw, list) or not raw:
            raise ConfigurationError(f"command {raw_name!r} must be a non-empty list of waypoint names")
        names: list[str] = []
        for index, item in enumerate(raw, 1):
            if not isinstance(item, str) or item not in waypoints:
                raise ConfigurationError(f"command {raw_name!r} step {index}: unknown waypoint {item!r}")
            names.append(item)
        commands[raw_name] = tuple(names)
    return SessionProcedure(waypoints=waypoints, commands=commands)


def validate_session(procedure: SessionProcedure, config: Config) -> None:
    """Validate every waypoint before a session opens a robot connection."""
    gate = SafetyGate(config.limits)
    for name, step in procedure.waypoints.items():
        try:
            gate.pose(step.target)
            gate.tcp_motion(step.speed_mm_s, step.acceleration_mm_s2)
        except SafetyError as exc:
            raise SafetyError(f"waypoint {name!r}: {exc}") from exc


def command_script(procedure: SessionProcedure, name: str) -> MotionScript:
    try:
        names = procedure.commands[name]
    except KeyError as exc:
        raise ConfigurationError(f"unknown session command {name!r}") from exc
    return MotionScript(tuple(procedure.waypoints[waypoint] for waypoint in names))
