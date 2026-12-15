from __future__ import annotations

import math
import re
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping

import yaml

from ..errors import ConfigurationError

MODEL_MANIFEST_NAME = "manifest.yaml"
_COLOR_RE = re.compile(r"^#[0-9a-fA-F]{6}$")


@dataclass(frozen=True, slots=True)
class ModelLink:
    name: str
    file: str
    frame: int
    translation_m: tuple[float, float, float] = (0.0, 0.0, 0.0)
    rotation_rpy_deg: tuple[float, float, float] = (0.0, 0.0, 0.0)
    color: str | None = None

    def to_payload(self) -> dict[str, object]:
        return {
            "name": self.name,
            "file": self.file,
            "frame": self.frame,
            "translation_m": list(self.translation_m),
            "rotation_rpy_deg": list(self.rotation_rpy_deg),
            "color": self.color,
        }


@dataclass(frozen=True, slots=True)
class ModelConfig:
    name: str
    scale: float
    links: tuple[ModelLink, ...]
    directory: Path

    def to_payload(self) -> dict[str, object]:
        return {
            "name": self.name,
            "scale": self.scale,
            "links": [link.to_payload() for link in self.links],
        }

    def resolve_file(self, relative: str) -> Path:
        if not relative or Path(relative).is_absolute():
            raise ConfigurationError("model file must be a non-empty relative path")
        root = self.directory.resolve()
        candidate = (root / relative).resolve()
        try:
            candidate.relative_to(root)
        except ValueError as exc:
            raise ConfigurationError(f"model file escapes model directory: {relative}") from exc
        if not candidate.is_file():
            raise ConfigurationError(f"model file not found: {relative}")
        return candidate


def _mapping(value: Any, label: str) -> Mapping[str, Any]:
    if not isinstance(value, Mapping):
        raise ConfigurationError(f"{label} must be a mapping")
    return value


def _fields(document: Mapping[str, Any], allowed: set[str], label: str) -> None:
    unknown = set(document) - allowed
    if unknown:
        raise ConfigurationError(f"{label} has unknown fields: {sorted(unknown)}")


def _float(value: Any, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ConfigurationError(f"{label} must be a number")
    result = float(value)
    if not math.isfinite(result):
        raise ConfigurationError(f"{label} must be finite")
    return result


def _vector3(value: Any, label: str) -> tuple[float, float, float]:
    if not isinstance(value, list) or len(value) != 3:
        raise ConfigurationError(f"{label} must be a list of 3 numbers")
    return (
        _float(value[0], f"{label}[0]"),
        _float(value[1], f"{label}[1]"),
        _float(value[2], f"{label}[2]"),
    )


def load_model(directory: str | Path) -> ModelConfig:
    root = Path(directory)
    manifest_path = root / MODEL_MANIFEST_NAME
    if not root.is_dir():
        raise ConfigurationError(f"model directory not found: {root}")
    try:
        document = _mapping(
            yaml.safe_load(manifest_path.read_text(encoding="utf-8")),
            "model manifest",
        )
    except (OSError, yaml.YAMLError) as exc:
        raise ConfigurationError(f"cannot read model manifest {manifest_path}: {exc}") from exc
    _fields(document, {"name", "scale", "links"}, "model manifest")
    name = document.get("name", "UR3e CAD")
    if not isinstance(name, str) or not name:
        raise ConfigurationError("model name must be a non-empty string")
    scale = _float(document.get("scale", 1.0), "model scale")
    if scale <= 0.0:
        raise ConfigurationError("model scale must be greater than zero")
    raw_links = document.get("links")
    if not isinstance(raw_links, list) or not raw_links:
        raise ConfigurationError("model links must be a non-empty list")
    links: list[ModelLink] = []
    for index, raw_link in enumerate(raw_links):
        label = f"model links[{index}]"
        link_doc = _mapping(raw_link, label)
        _fields(
            link_doc,
            {"name", "file", "frame", "translation_m", "rotation_rpy_deg", "color"},
            label,
        )
        file_name = link_doc.get("file")
        if not isinstance(file_name, str) or not file_name:
            raise ConfigurationError(f"{label}.file must be a non-empty relative path")
        frame = link_doc.get("frame")
        if isinstance(frame, bool) or not isinstance(frame, int) or not 0 <= frame <= 6:
            raise ConfigurationError(f"{label}.frame must be an integer in [0, 6]")
        link_name = link_doc.get("name", Path(file_name).stem)
        if not isinstance(link_name, str) or not link_name:
            raise ConfigurationError(f"{label}.name must be a non-empty string")
        translation = _vector3(link_doc.get("translation_m", [0.0, 0.0, 0.0]), f"{label}.translation_m")
        rotation = _vector3(link_doc.get("rotation_rpy_deg", [0.0, 0.0, 0.0]), f"{label}.rotation_rpy_deg")
        color = link_doc.get("color")
        if color is not None and (not isinstance(color, str) or not _COLOR_RE.match(color)):
            raise ConfigurationError(f"{label}.color must be a #rrggbb string")
        root_resolved = root.resolve()
        candidate = (root_resolved / file_name).resolve()
        try:
            candidate.relative_to(root_resolved)
        except ValueError as exc:
            raise ConfigurationError(f"{label}.file escapes model directory: {file_name}") from exc
        if not candidate.is_file():
            raise ConfigurationError(f"{label}.file not found: {file_name}")
        links.append(ModelLink(link_name, file_name, frame, translation, rotation, color))
    return ModelConfig(name, scale, tuple(links), root)
