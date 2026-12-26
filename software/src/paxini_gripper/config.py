"""Typed YAML configuration loader and safety validation for PaXini Tactile Gripper."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml

ENCODER_MIN_TICK = 0
ENCODER_MAX_TICK = 4095
TICKS_PER_REV = 4096

DEFAULT_CONFIG_PATH = Path(__file__).resolve().parents[2] / "config" / "gripper_v2.yaml"


class ConfigError(ValueError):
    """Raised when configuration values are invalid or unsafe."""


@dataclass
class GeometryConfig:
    min_width_mm: float = 0.0
    max_width_mm: float = 103.05
    export_width_mm: float = 103.05
    pinion_module_mm: float = 1.25
    pinion_teeth: int = 20
    finger_axis_z_mm: float = 152.95
    pad_length_mm: float = 53.0
    pad_width_mm: float = 25.0
    finger_min_deg: float = -160.0
    finger_max_deg: float = 160.0

    @property
    def pitch_diameter_mm(self) -> float:
        return self.pinion_module_mm * self.pinion_teeth

    @property
    def half_stroke_m(self) -> float:
        return (self.max_width_mm / 2.0) / 1000.0


@dataclass
class GripperServoConfig:
    id: int = 1
    min_tick: int = 704
    max_tick: int = 3391
    open_is_higher_tick: bool = True
    soft_margin_ticks: int = 20
    soft_min_width_mm: float = 0.0
    soft_max_width_mm: float = 102.0


@dataclass
class FingerServoConfig:
    id: int = 2
    min_tick: int = 228
    max_tick: int = 3868
    neutral_tick: int | None = None
    direction_sign: int = 1
    soft_margin_ticks: int = 15
    soft_min_deg: float = -158.0
    soft_max_deg: float = 158.0

    @property
    def resolved_neutral_tick(self) -> float:
        if self.neutral_tick is not None:
            return float(self.neutral_tick)
        return 0.5 * (self.min_tick + self.max_tick)


@dataclass
class ServosConfig:
    port: str = "auto"
    baudrate: int = 1_000_000
    timeout_s: float = 0.05
    read_eeprom_limits_on_connect: bool = True
    require_non_wrapping_eeprom: bool = True
    startup_position_tolerance_ticks: int = 40
    default_speed_ticks_s: int = 1200
    default_acc: int = 50
    default_torque_limit: int = 600
    gripper: GripperServoConfig = field(default_factory=GripperServoConfig)
    left_finger: FingerServoConfig = field(default_factory=lambda: FingerServoConfig(id=2, direction_sign=1))
    right_finger: FingerServoConfig = field(default_factory=lambda: FingerServoConfig(id=3, direction_sign=-1))


@dataclass
class TactileConfig:
    port: str = "auto"
    left_channel: str | int | None = None
    right_channel: str | int | None = None
    expected_sensor_model: str = "CP-L5325-Omega"
    tare_on_connect: bool = True
    poll_hz: float = 100.0


@dataclass
class ControlConfig:
    grasp_default_target_force_n: float = 2.0
    max_safe_force_n: float = 8.0
    tactile_stale_timeout_s: float = 0.25
    on_tactile_fault: str = "hold"  # "hold" or "disable"
    grasp_step_mm: float = 1.0
    grasp_loop_hz: float = 50.0
    grasp_stall_load_pct: float = 40.0
    grasp_stall_current_ma: float = 900.0


@dataclass
class GripperConfig:
    version: str = "2.0.0"
    geometry: GeometryConfig = field(default_factory=GeometryConfig)
    servos: ServosConfig = field(default_factory=ServosConfig)
    tactile: TactileConfig = field(default_factory=TactileConfig)
    control: ControlConfig = field(default_factory=ControlConfig)
    source_path: Path | None = None

    def validate(self) -> None:
        ids = [
            self.servos.gripper.id,
            self.servos.left_finger.id,
            self.servos.right_finger.id,
        ]
        if len(set(ids)) != 3:
            raise ConfigError(
                f"All 3 servos on FE-URT-1 must have unique IDs, got "
                f"gripper={ids[0]}, left_finger={ids[1]}, right_finger={ids[2]}."
            )

        for name, sc in [
            ("gripper", self.servos.gripper),
            ("left_finger", self.servos.left_finger),
            ("right_finger", self.servos.right_finger),
        ]:
            validate_single_turn_limits(sc.min_tick, sc.max_tick, label=name)
            if sc.soft_margin_ticks < 0:
                raise ConfigError(f"{name}.soft_margin_ticks must be >= 0")
            if sc.min_tick + sc.soft_margin_ticks >= sc.max_tick - sc.soft_margin_ticks:
                raise ConfigError(
                    f"{name} soft_margin_ticks ({sc.soft_margin_ticks}) leaves no valid range "
                    f"inside [{sc.min_tick}, {sc.max_tick}]."
                )

        if self.servos.default_speed_ticks_s <= 0 or self.servos.default_acc <= 0:
            raise ConfigError(
                "default_speed_ticks_s and default_acc must be > 0 "
                "(0 means unrestricted maximum speed/acceleration on Feetech STS)."
            )

        if self.servos.left_finger.direction_sign not in (-1, 1):
            raise ConfigError("left_finger.direction_sign must be +1 or -1")
        if self.servos.right_finger.direction_sign not in (-1, 1):
            raise ConfigError("right_finger.direction_sign must be +1 or -1")

        if self.geometry.max_width_mm <= self.geometry.min_width_mm:
            raise ConfigError("geometry.max_width_mm must be > geometry.min_width_mm")
        if self.control.on_tactile_fault not in ("hold", "disable"):
            raise ConfigError(
                f"control.on_tactile_fault must be 'hold' or 'disable', got {self.control.on_tactile_fault!r}"
            )


def validate_single_turn_limits(min_tick: int, max_tick: int, label: str = "servo") -> None:
    """Verify servo limits lie strictly inside single-turn encoder range [0, 4095].

    Feetech STS magnetic encoders boot in loop 0 ([0, 4095]) after every power cycle.
    Limits crossing or disabling the 0/4095 boundary allow wrap-around and mechanical crashes.
    """
    if not (ENCODER_MIN_TICK < min_tick < max_tick < ENCODER_MAX_TICK):
        raise ConfigError(
            f"{label} limits [{min_tick}, {max_tick}] violate single-turn safety: "
            f"must satisfy 0 < min_tick < max_tick < 4095 so the encoder never wraps across 0."
        )


def _merge_dataclass(cls: type, data: dict[str, Any] | None):
    if not data:
        return cls()
    valid = {f.name for f in cls.__dataclass_fields__.values()}
    kwargs = {k: v for k, v in data.items() if k in valid}
    return cls(**kwargs)


def load_config(path: str | Path | None = None) -> GripperConfig:
    cfg_path = Path(path) if path is not None else DEFAULT_CONFIG_PATH
    with cfg_path.open("r", encoding="utf-8") as fh:
        raw = yaml.safe_load(fh) or {}

    geom = _merge_dataclass(GeometryConfig, raw.get("geometry"))
    servos_raw = dict(raw.get("servos") or {})
    gripper_s = _merge_dataclass(GripperServoConfig, servos_raw.pop("gripper", None))
    left_s = _merge_dataclass(FingerServoConfig, servos_raw.pop("left_finger", None))
    right_s = _merge_dataclass(FingerServoConfig, servos_raw.pop("right_finger", None))
    servos = _merge_dataclass(ServosConfig, servos_raw)
    servos.gripper = gripper_s
    servos.left_finger = left_s
    servos.right_finger = right_s

    tactile = _merge_dataclass(TactileConfig, raw.get("tactile"))
    control = _merge_dataclass(ControlConfig, raw.get("control"))

    cfg = GripperConfig(
        version=str(raw.get("version", "2.0.0")),
        geometry=geom,
        servos=servos,
        tactile=tactile,
        control=control,
        source_path=cfg_path,
    )
    cfg.validate()
    return cfg


def save_tactile_channels(
    path: str | Path,
    left_channel: str | int,
    right_channel: str | int,
) -> None:
    """Persist bound PaXini sensor board channels back into the YAML config file."""
    cfg_path = Path(path)
    with cfg_path.open("r", encoding="utf-8") as fh:
        raw = yaml.safe_load(fh) or {}
    raw.setdefault("tactile", {})
    raw["tactile"]["left_channel"] = left_channel
    raw["tactile"]["right_channel"] = right_channel
    with cfg_path.open("w", encoding="utf-8") as fh:
        yaml.safe_dump(raw, fh, sort_keys=False)
