"""Shared domain data models for the active suspension system."""

from __future__ import annotations

from enum import Enum
from typing import Any

from pydantic import BaseModel, Field


class Corner(str, Enum):
    FL = "FL"
    FR = "FR"
    RL = "RL"
    RR = "RR"


ALL_CORNERS: tuple[Corner, ...] = (Corner.FL, Corner.FR, Corner.RL, Corner.RR)


class AxleName(str, Enum):
    FRONT = "front"
    REAR = "rear"


AXLE_CORNERS: dict[AxleName, tuple[Corner, Corner]] = {
    AxleName.FRONT: (Corner.FL, Corner.FR),
    AxleName.REAR: (Corner.RL, Corner.RR),
}


class AlertSeverity(str, Enum):
    INFO = "INFO"
    WARNING = "WARNING"
    CRITICAL = "CRITICAL"


class IMUReading(BaseModel):
    """Vehicle body accelerations in G.

    Convention:
      - gx > 0: forward acceleration (causes squat -> stiffen rear)
      - gx < 0: braking deceleration (causes dive -> stiffen front)
      - gy > 0: left turn (loads right wheels -> stiffen FR/RR)
      - gy < 0: right turn (loads left wheels -> stiffen FL/RL)
    """

    gx: float = 0.0
    gy: float = 0.0
    gz: float = 1.0
    timestamp_ms: int = 0
    valid: bool = True


class GPSReading(BaseModel):
    speed_kph: float = 0.0
    has_fix: bool = True
    satellites: int = 8
    timestamp_ms: int = 0


class PowerStatus(BaseModel):
    ignition_on: bool = True
    battery_mv: int = 13800
    shutdown_pending: bool = False
    shutdown_remaining_sec: float | None = None


class AxleHealthReport(BaseModel):
    fault_flags: int = 0
    fault_names: list[str] = Field(default_factory=list)
    wifi_rssi_dbm: int = -55
    uptime_sec: int = 0
    mcu_temp_c: int = 38
    supply_mv: int = 5000
    rx_packet_drops: int = 0


class AxleStatus(BaseModel):
    axle: AxleName
    online: bool = False
    configured: bool = False
    lifecycle_state: str = "BOOT_UNCONFIGURED"
    boot_id: int = 0
    rtt_ms: float = 0.0
    actual_left: int = 0
    actual_right: int = 0
    target_left: int = 0
    target_right: int = 0
    moving_left: bool = False
    moving_right: bool = False
    needs_calibration: bool = False
    has_nvs_position: bool = False
    nvs_left: int = 0
    nvs_right: int = 0
    nvs_pos_uncertain: bool = False
    last_ack_ms: int = 0
    health: AxleHealthReport = Field(default_factory=AxleHealthReport)


class Alert(BaseModel):
    id: str
    code: str
    severity: AlertSeverity
    component: str
    message: str
    active: bool = True
    acknowledged: bool = False
    created_ms: int
    updated_ms: int
    resolved_ms: int | None = None


class CornerPipelineState(BaseModel):
    """Per-corner intermediate values exposed for telemetry & UI visualization."""

    base_click: int
    trim: int
    raw_target: float
    envelope: float
    cmd_click: int
    actual_click: int
    moving: bool = False


class ControlSnapshot(BaseModel):
    """Complete live system snapshot broadcast to UI and recorded in simulation."""

    timestamp_ms: int
    sim_time_sec: float = 0.0
    profile_id: str
    min_click: int
    max_click: int
    usable_min_click: int
    usable_max_click: int
    active_preset: str
    adaptive_requested: bool
    adaptive_effective: bool
    failsafe_mode: str = "NORMAL"  # NORMAL | DEGRADED_NO_GPS | FAILSAFE_STATIC | SHUTTING_DOWN
    imu: IMUReading
    imu_filtered_gx: float = 0.0
    imu_filtered_gy: float = 0.0
    gps: GPSReading
    power: PowerStatus
    corners: dict[Corner, CornerPipelineState]
    axles: dict[AxleName, AxleStatus]
    active_alerts: list[Alert] = Field(default_factory=list)
    scenario: str = "manual"
    sim_running: bool = False
    extra: dict[str, Any] = Field(default_factory=dict)


class PersistedState(BaseModel):
    """State persisted atomically on RPi disk across power cycles."""

    profile_id: str
    active_preset: str = "daily"
    adaptive_enabled: bool = True
    usable_min_click: int | None = None
    usable_max_click: int | None = None
    corner_trims: dict[str, dict[Corner, int]] = Field(default_factory=dict)
    last_confirmed_clicks: dict[Corner, int] = Field(
        default_factory=lambda: {
            Corner.FL: 8,
            Corner.FR: 8,
            Corner.RL: 6,
            Corner.RR: 6,
        }
    )
    clean_shutdown: bool = True
    needs_calibration: dict[AxleName, bool] = Field(
        default_factory=lambda: {AxleName.FRONT: False, AxleName.REAR: False}
    )
    updated_ms: int = 0
