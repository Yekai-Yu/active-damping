"""TOML profile loader and JSON Schema exporter."""

from __future__ import annotations

import json
import tomllib
from pathlib import Path
from typing import TypeVar

from pydantic import BaseModel

from active_damping.profiles.schemas import (
    ActuatorProfile,
    AppConfig,
    SuspensionProfile,
)

T = TypeVar("T", bound=BaseModel)


def load_toml_model(path: str | Path, model_cls: type[T]) -> T:
    """Load and strictly validate a TOML configuration file against a Pydantic schema."""
    file_path = Path(path)
    if not file_path.exists():
        raise FileNotFoundError(f"Config file not found: {file_path}")
    with file_path.open("rb") as f:
        raw = tomllib.load(f)
    return model_cls.model_validate(raw)


def load_app_config(path: str | Path = "config/app_config.toml") -> AppConfig:
    return load_toml_model(path, AppConfig)


def load_suspension_profile(path: str | Path) -> SuspensionProfile:
    return load_toml_model(path, SuspensionProfile)


def load_actuator_profile(path: str | Path) -> ActuatorProfile:
    return load_toml_model(path, ActuatorProfile)


def export_json_schemas(output_dir: str | Path) -> dict[str, Path]:
    """Export JSON Schemas for editor autocomplete and external validation."""
    out = Path(output_dir)
    out.mkdir(parents=True, exist_ok=True)
    targets: dict[str, type[BaseModel]] = {
        "app_config.schema.json": AppConfig,
        "suspension_profile.schema.json": SuspensionProfile,
        "actuator_profile.schema.json": ActuatorProfile,
    }
    written: dict[str, Path] = {}
    for filename, cls in targets.items():
        dest = out / filename
        dest.write_text(json.dumps(cls.model_json_schema(), indent=2), encoding="utf-8")
        written[filename] = dest
    return written
