"""Strict, versioned configuration contracts for suspension, actuators, and app runtime."""

from __future__ import annotations

from typing import Literal

from pydantic import BaseModel, Field, computed_field, model_validator

from active_damping.models.types import ALL_CORNERS, Corner


def _default_base_clicks() -> dict[Corner, int]:
    return {Corner.FL: 8, Corner.FR: 8, Corner.RL: 6, Corner.RR: 6}


def _default_corner_invert() -> dict[Corner, bool]:
    return {corner: False for corner in ALL_CORNERS}


class PresetConfig(BaseModel):
    """Per-instance damping preset owned by a SuspensionProfile."""

    base_clicks: dict[Corner, int] = Field(default_factory=_default_base_clicks)
    adaptive_enabled: bool = True
    dive_gain: float = Field(default=4.0, ge=0.0, description="Extra front clicks per G of braking (-Gx)")
    squat_gain: float = Field(default=3.0, ge=0.0, description="Extra rear clicks per G of accel (+Gx)")
    roll_gain: float = Field(default=5.0, ge=0.0, description="Extra outer-side clicks per G of cornering (Gy)")
    speed_gain: float = Field(default=2.0, ge=0.0, description="Extra clicks per 100 km/h above 60 km/h")

    @model_validator(mode="after")
    def validate_all_corners_present(self) -> PresetConfig:
        missing = [c.value for c in ALL_CORNERS if c not in self.base_clicks]
        if missing:
            raise ValueError(f"base_clicks missing corners: {missing}")
        return self


class SuspensionProfile(BaseModel):
    """Strict coilover profile contract (shock range + coilover-specific presets)."""

    schema_version: Literal[1] = 1
    profile_id: str = "fortune_auto_500_24"
    display_name: str = "Fortune Auto 500 (24-Click)"
    min_click: int = Field(default=0, ge=0)
    max_click: int = Field(default=24, ge=1)
    usable_min_click: int | None = Field(default=None, ge=0)
    usable_max_click: int | None = Field(default=None, ge=1)
    soft_is_zero: bool = True
    presets: dict[str, PresetConfig] = Field(
        default_factory=lambda: {
            "daily": PresetConfig(
                base_clicks={Corner.FL: 8, Corner.FR: 8, Corner.RL: 6, Corner.RR: 6},
                adaptive_enabled=True,
                dive_gain=4.0,
                squat_gain=3.0,
                roll_gain=5.0,
                speed_gain=2.0,
            ),
            "track": PresetConfig(
                base_clicks={Corner.FL: 16, Corner.FR: 16, Corner.RL: 14, Corner.RR: 14},
                adaptive_enabled=True,
                dive_gain=5.5,
                squat_gain=4.5,
                roll_gain=6.5,
                speed_gain=3.0,
            ),
        }
    )

    @property
    def effective_usable_min(self) -> int:
        return self.min_click if self.usable_min_click is None else self.usable_min_click

    @property
    def effective_usable_max(self) -> int:
        return self.max_click if self.usable_max_click is None else self.usable_max_click

    @model_validator(mode="after")
    def validate_bounds_and_presets(self) -> SuspensionProfile:
        if self.min_click >= self.max_click:
            raise ValueError(f"min_click ({self.min_click}) must be < max_click ({self.max_click})")
        u_min = self.effective_usable_min
        u_max = self.effective_usable_max
        if u_min < self.min_click or u_max > self.max_click or u_min >= u_max:
            raise ValueError(
                f"Usable bounds [{u_min}, {u_max}] must satisfy "
                f"min_click ({self.min_click}) <= usable_min < usable_max <= max_click ({self.max_click})"
            )
        for required in ("daily", "track"):
            if required not in self.presets:
                raise ValueError(f"SuspensionProfile must define required preset '{required}'")
        for preset_name, preset in self.presets.items():
            for corner, click in preset.base_clicks.items():
                if not (u_min <= click <= u_max):
                    raise ValueError(
                        f"Preset '{preset_name}' corner {corner.value} base_click={click} "
                        f"outside usable bounds [{u_min}, {u_max}]"
                    )
        return self

    def clamp_click(self, value: float | int, *, low: int | None = None, high: int | None = None) -> int:
        lo = self.effective_usable_min if low is None else low
        hi = self.effective_usable_max if high is None else high
        return int(max(lo, min(hi, round(value))))


class ActuatorProfile(BaseModel):
    """Motor & mechanical coupling profile (decoupled from coilover presets)."""

    schema_version: Literal[1] = 1
    actuator_id: str = "nema17_tmc2209_direct"
    display_name: str = "NEMA 17 + TMC2209 Direct Coupler"
    clicks_per_turn: float = Field(default=8.0, gt=0.0)
    motor_steps_per_rev: int = Field(default=200, gt=0)
    microsteps: int = Field(default=16, ge=1)
    max_motor_rpm: float = Field(default=60.0, gt=0.0)
    corner_invert: dict[Corner, bool] = Field(default_factory=_default_corner_invert)

    @model_validator(mode="after")
    def validate_corners(self) -> ActuatorProfile:
        missing = [c.value for c in ALL_CORNERS if c not in self.corner_invert]
        if missing:
            raise ValueError(f"corner_invert missing corners: {missing}")
        return self

    @computed_field
    @property
    def steps_per_click(self) -> float:
        return (self.motor_steps_per_rev * self.microsteps) / self.clicks_per_turn

    @computed_field
    @property
    def max_clicks_per_sec(self) -> float:
        return (self.max_motor_rpm / 60.0) * self.clicks_per_turn


class NetworkConfig(BaseModel):
    front_host: str = "127.0.0.1"
    front_port: int = 5101
    rear_host: str = "127.0.0.1"
    rear_port: int = 5102
    web_host: str = "127.0.0.1"
    web_port: int = 8080


class RaceBoxConfig(BaseModel):
    """RaceBox Mini / Mini S / Micro 25 Hz BLE GNSS + 6-axis IMU configuration."""

    device_name_prefix: str = "RaceBox Mini"
    device_address: str | None = None
    known_devices_path: str = "data/known_racebox.json"
    known_connect_timeout_sec: float = Field(default=2.5, ge=0.5)
    scan_timeout_sec: float = Field(default=8.0, ge=1.0)
    reconnect_delay_sec: float = Field(default=1.5, ge=0.2)
    invert_gx: bool = False
    invert_gy: bool = False
    swap_xy: bool = False


class PowerConfig(BaseModel):
    """Hardware power / ignition sense configuration."""

    source: Literal["always_on", "gpio"] = "always_on"
    ignition_gpio_pin: int = 17
    active_low: bool = False
    allow_os_shutdown: bool = False


class WatchdogConfig(BaseModel):
    axle_timeout_ms: int = Field(default=500, ge=50)
    imu_timeout_ms: int = Field(default=250, ge=20)
    gps_timeout_ms: int = Field(default=3000, ge=200)
    actuator_lag_clicks: int = Field(default=2, ge=1)
    actuator_lag_timeout_ms: int = Field(default=2000, ge=200)
    weak_rssi_dbm: int = -78
    high_mcu_temp_c: int = 75
    shutdown_grace_sec: float = Field(default=15.0, ge=0.1)
    hold_healthy_axle_on_peer_fault: bool = False


class AppConfig(BaseModel):
    schema_version: Literal[1] = 1
    suspension_profile: str = "config/profiles/fortune_auto_24.toml"
    actuator_profile: str = "config/actuators/nema17_tmc2209.toml"
    state_db_path: str = "data/state.sqlite3"
    control_hz: float = Field(default=50.0, gt=0.0, le=200.0)
    sensor_source: Literal["racebox", "none"] = "racebox"
    network: NetworkConfig = Field(default_factory=NetworkConfig)
    watchdog: WatchdogConfig = Field(default_factory=WatchdogConfig)
    racebox: RaceBoxConfig = Field(default_factory=RaceBoxConfig)
    power: PowerConfig = Field(default_factory=PowerConfig)
