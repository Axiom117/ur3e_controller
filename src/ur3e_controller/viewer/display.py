from __future__ import annotations

import math
import re
from pathlib import Path
from typing import Any, Mapping

import yaml

from ..errors import ConfigurationError

DISPLAY_CONFIG_PATH = Path(__file__).with_name("configs") / "display.yaml"
_COLOR_RE = re.compile(r"^#[0-9a-fA-F]{6}$")


def _mapping(value: Any, label: str) -> Mapping[str, Any]:
    if not isinstance(value, Mapping):
        raise ConfigurationError(f"{label} must be a mapping")
    return value


def _fields(document: Mapping[str, Any], allowed: set[str], label: str) -> None:
    unknown = set(document) - allowed
    if unknown:
        raise ConfigurationError(f"{label} has unknown fields: {sorted(unknown)}")
    missing = allowed - set(document)
    if missing:
        raise ConfigurationError(f"{label} is missing fields: {sorted(missing)}")


def _number(
    document: Mapping[str, Any],
    key: str,
    label: str,
    *,
    minimum: float | None = None,
    maximum: float | None = None,
    positive: bool = False,
) -> float:
    value = document.get(key)
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ConfigurationError(f"{label}.{key} must be a number")
    result = float(value)
    if not math.isfinite(result):
        raise ConfigurationError(f"{label}.{key} must be finite")
    if positive and result <= 0:
        raise ConfigurationError(f"{label}.{key} must be greater than zero")
    if minimum is not None and result < minimum:
        raise ConfigurationError(f"{label}.{key} must be >= {minimum}")
    if maximum is not None and result > maximum:
        raise ConfigurationError(f"{label}.{key} must be <= {maximum}")
    return result


def _integer(document: Mapping[str, Any], key: str, label: str, *, minimum: int) -> int:
    value = document.get(key)
    if isinstance(value, bool) or not isinstance(value, int):
        raise ConfigurationError(f"{label}.{key} must be an integer")
    if value < minimum:
        raise ConfigurationError(f"{label}.{key} must be >= {minimum}")
    return value


def _color(document: Mapping[str, Any], key: str, label: str) -> str:
    value = document.get(key)
    if not isinstance(value, str) or not _COLOR_RE.match(value):
        raise ConfigurationError(f"{label}.{key} must be a #rrggbb color")
    return value


def _color_list(value: Any, label: str, *, allow_null: bool) -> list[str | None]:
    if not isinstance(value, list) or not value:
        raise ConfigurationError(f"{label} must be a non-empty list")
    colors: list[str | None] = []
    for index, item in enumerate(value):
        if item is None and allow_null:
            colors.append(None)
        elif isinstance(item, str) and _COLOR_RE.match(item):
            colors.append(item)
        else:
            expected = "#rrggbb or null" if allow_null else "#rrggbb"
            raise ConfigurationError(f"{label}[{index}] must be {expected}")
    return colors


def _vector3(document: Mapping[str, Any], key: str, label: str) -> list[float]:
    value = document.get(key)
    if not isinstance(value, list) or len(value) != 3:
        raise ConfigurationError(f"{label}.{key} must be a list of 3 numbers")
    result = []
    for index, item in enumerate(value):
        if isinstance(item, bool) or not isinstance(item, (int, float)) or not math.isfinite(float(item)):
            raise ConfigurationError(f"{label}.{key}[{index}] must be a finite number")
        result.append(float(item))
    return result


def load_display_config(path: str | Path | None = None) -> dict[str, Any]:
    """Load and validate viewer display settings (colors, ghost overlay, camera)."""
    config_path = Path(path) if path is not None else DISPLAY_CONFIG_PATH
    try:
        document = _mapping(yaml.safe_load(config_path.read_text(encoding="utf-8")), "viewer display")
    except (OSError, yaml.YAMLError) as exc:
        raise ConfigurationError(f"cannot read viewer display config '{config_path}': {exc}") from exc
    sections = {"arm", "ghost", "trail", "grid", "tcp_axes", "world_axes", "camera"}
    _fields(document, sections, "viewer display")

    arm = _mapping(document["arm"], "arm")
    _fields(arm, {"link_colors"}, "arm")
    ghost = _mapping(document["ghost"], "ghost")
    _fields(ghost, {"color", "alpha"}, "ghost")
    trail = _mapping(document["trail"], "trail")
    _fields(
        trail,
        {"color", "max_points", "min_step_m", "width", "min_alpha", "max_alpha"},
        "trail",
    )
    grid = _mapping(document["grid"], "grid")
    _fields(
        grid,
        {"extent", "step", "major_color", "minor_color", "major_width", "minor_width", "alpha"},
        "grid",
    )
    tcp_axes = _mapping(document["tcp_axes"], "tcp_axes")
    _fields(tcp_axes, {"length_m", "width", "x_color", "y_color", "z_color"}, "tcp_axes")
    world_axes = _mapping(document["world_axes"], "world_axes")
    _fields(
        world_axes,
        {
            "radius", "length", "offset_x", "offset_y", "line_width", "label_offset",
            "x_color", "y_color", "z_color",
        },
        "world_axes",
    )
    camera = _mapping(document["camera"], "camera")
    _fields(
        camera,
        {
            "yaw", "pitch", "distance", "target", "min_distance", "max_distance",
            "yaw_sensitivity", "pitch_sensitivity", "pitch_limit", "wheel_sensitivity",
        },
        "camera",
    )

    trail_min_alpha = _number(trail, "min_alpha", "trail", minimum=0.0, maximum=1.0)
    trail_max_alpha = _number(trail, "max_alpha", "trail", minimum=trail_min_alpha, maximum=1.0)
    min_distance = _number(camera, "min_distance", "camera", positive=True)
    max_distance = _number(camera, "max_distance", "camera", minimum=min_distance)
    return {
        "arm": {
            "link_colors": _color_list(arm["link_colors"], "arm.link_colors", allow_null=False),
        },
        "ghost": {
            "color": _color(ghost, "color", "ghost"),
            "alpha": _number(ghost, "alpha", "ghost", minimum=0.0, maximum=1.0),
        },
        "trail": {
            "color": _color(trail, "color", "trail"),
            "max_points": _integer(trail, "max_points", "trail", minimum=2),
            "min_step_m": _number(trail, "min_step_m", "trail", minimum=0.0),
            "width": _number(trail, "width", "trail", positive=True),
            "min_alpha": trail_min_alpha,
            "max_alpha": trail_max_alpha,
        },
        "grid": {
            "extent": _number(grid, "extent", "grid", positive=True),
            "step": _number(grid, "step", "grid", positive=True),
            "major_color": _color(grid, "major_color", "grid"),
            "minor_color": _color(grid, "minor_color", "grid"),
            "major_width": _number(grid, "major_width", "grid", positive=True),
            "minor_width": _number(grid, "minor_width", "grid", positive=True),
            "alpha": _number(grid, "alpha", "grid", minimum=0.0, maximum=1.0),
        },
        "tcp_axes": {
            "length_m": _number(tcp_axes, "length_m", "tcp_axes", positive=True),
            "width": _number(tcp_axes, "width", "tcp_axes", positive=True),
            "x_color": _color(tcp_axes, "x_color", "tcp_axes"),
            "y_color": _color(tcp_axes, "y_color", "tcp_axes"),
            "z_color": _color(tcp_axes, "z_color", "tcp_axes"),
        },
        "world_axes": {
            "radius": _number(world_axes, "radius", "world_axes", positive=True),
            "length": _number(world_axes, "length", "world_axes", positive=True),
            "offset_x": _number(world_axes, "offset_x", "world_axes"),
            "offset_y": _number(world_axes, "offset_y", "world_axes"),
            "line_width": _number(world_axes, "line_width", "world_axes", positive=True),
            "label_offset": _number(world_axes, "label_offset", "world_axes"),
            "x_color": _color(world_axes, "x_color", "world_axes"),
            "y_color": _color(world_axes, "y_color", "world_axes"),
            "z_color": _color(world_axes, "z_color", "world_axes"),
        },
        "camera": {
            "yaw": _number(camera, "yaw", "camera"),
            "pitch": _number(camera, "pitch", "camera"),
            "distance": _number(camera, "distance", "camera", positive=True),
            "target": _vector3(camera, "target", "camera"),
            "min_distance": min_distance,
            "max_distance": max_distance,
            "yaw_sensitivity": _number(camera, "yaw_sensitivity", "camera", positive=True),
            "pitch_sensitivity": _number(camera, "pitch_sensitivity", "camera", positive=True),
            "pitch_limit": _number(camera, "pitch_limit", "camera", positive=True),
            "wheel_sensitivity": _number(camera, "wheel_sensitivity", "camera", positive=True),
        },
    }
