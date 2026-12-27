"""Compact Protobuf wire-protocol helpers shared by RPi comms and virtual ESP32 nodes."""

from __future__ import annotations

from active_damping.comms import axle_pb2
from active_damping.models.types import (
    AXLE_CORNERS,
    AxleHealthReport,
    AxleName,
)
from active_damping.profiles.schemas import ActuatorProfile, SuspensionProfile

FAULT_BIT_NAMES: dict[int, str] = {
    axle_pb2.FAULT_LEFT_STALL: "LEFT_STALL",
    axle_pb2.FAULT_RIGHT_STALL: "RIGHT_STALL",
    axle_pb2.FAULT_LEFT_DRIVER: "LEFT_DRIVER",
    axle_pb2.FAULT_RIGHT_DRIVER: "RIGHT_DRIVER",
    axle_pb2.FAULT_UNCONFIGURED: "UNCONFIGURED",
    axle_pb2.FAULT_POS_UNCERTAIN: "POS_UNCERTAIN",
    axle_pb2.FAULT_LOW_VOLTAGE: "LOW_VOLTAGE",
    axle_pb2.FAULT_MCU_OVERTEMP: "MCU_OVERTEMP",
    axle_pb2.FAULT_DRIVER_DISABLED: "DRIVER_DISABLED",
    axle_pb2.FAULT_RPI_TIMEOUT: "RPI_TIMEOUT_FALLBACK",
}

LIFECYCLE_PROTO_TO_STR: dict[int, str] = {
    axle_pb2.LIFECYCLE_BOOT_UNCONFIGURED: "BOOT_UNCONFIGURED",
    axle_pb2.LIFECYCLE_BOOT_UNSYNCED: "BOOT_UNSYNCED",
    axle_pb2.LIFECYCLE_RUNNING: "RUNNING",
}


def decode_fault_flags(mask: int) -> list[str]:
    return [name for bit, name in FAULT_BIT_NAMES.items() if (mask & bit) != 0]


def seq_diff_signed(new_seq: int, old_seq: int) -> int:
    """RFC 1982 signed 32-bit sequence number difference (> 0 means newer)."""
    diff = (new_seq - old_seq) & 0xFFFFFFFF
    if diff >= 0x80000000:
        diff -= 0x100000000
    return diff


def _clamp_u32_click(value: int) -> int:
    return max(0, int(value)) & 0xFFFFFFFF


def axle_name_to_proto(axle: AxleName) -> int:
    return axle_pb2.AXLE_FRONT if axle == AxleName.FRONT else axle_pb2.AXLE_REAR


def proto_to_axle_name(axle_id: int) -> AxleName:
    if axle_id == axle_pb2.AXLE_FRONT:
        return AxleName.FRONT
    if axle_id == axle_pb2.AXLE_REAR:
        return AxleName.REAR
    raise ValueError(f"Unknown proto AxleId: {axle_id}")


def build_move_packet(
    seq_id: int,
    timestamp_ms: int,
    target_left: int,
    target_right: int,
    *,
    fallback_left: int | None = None,
    fallback_right: int | None = None,
    session_id: int = 1,
) -> bytes:
    tl = _clamp_u32_click(target_left)
    tr = _clamp_u32_click(target_right)
    fb_l = tl if fallback_left is None else _clamp_u32_click(fallback_left)
    fb_r = tr if fallback_right is None else _clamp_u32_click(fallback_right)
    msg = axle_pb2.RpiToAxle(
        seq_id=seq_id & 0xFFFFFFFF,
        timestamp_ms=timestamp_ms & 0xFFFFFFFF,
        session_id=session_id & 0xFFFFFFFF,
        move=axle_pb2.MoveCommand(
            target_left=tl,
            target_right=tr,
            fallback_left=fb_l,
            fallback_right=fb_r,
        ),
    )
    return msg.SerializeToString()


def build_config_packet(
    seq_id: int,
    timestamp_ms: int,
    axle: AxleName,
    suspension: SuspensionProfile,
    actuator: ActuatorProfile,
    config_version: int = 1,
    *,
    session_id: int = 1,
) -> bytes:
    left_c, right_c = AXLE_CORNERS[axle]
    msg = axle_pb2.RpiToAxle(
        seq_id=seq_id & 0xFFFFFFFF,
        timestamp_ms=timestamp_ms & 0xFFFFFFFF,
        session_id=session_id & 0xFFFFFFFF,
        config=axle_pb2.ConfigCommand(
            config_version=config_version & 0xFFFFFFFF,
            physical_min_click=_clamp_u32_click(suspension.min_click),
            physical_max_click=_clamp_u32_click(suspension.max_click),
            steps_per_click=float(actuator.steps_per_click),
            max_clicks_per_sec=float(actuator.max_clicks_per_sec),
            invert_left=bool(actuator.corner_invert[left_c]),
            invert_right=bool(actuator.corner_invert[right_c]),
        ),
    )
    return msg.SerializeToString()


def build_sync_pos_packet(
    seq_id: int,
    timestamp_ms: int,
    left_click: int,
    right_click: int,
    *,
    clear_nvs: bool = False,
    session_id: int = 1,
) -> bytes:
    msg = axle_pb2.RpiToAxle(
        seq_id=seq_id & 0xFFFFFFFF,
        timestamp_ms=timestamp_ms & 0xFFFFFFFF,
        session_id=session_id & 0xFFFFFFFF,
        sync_pos=axle_pb2.SyncPositionCommand(
            left_click=_clamp_u32_click(left_click),
            right_click=_clamp_u32_click(right_click),
            clear_nvs=bool(clear_nvs),
        ),
    )
    return msg.SerializeToString()


def build_ping_packet(seq_id: int, timestamp_ms: int, *, session_id: int = 1) -> bytes:
    msg = axle_pb2.RpiToAxle(
        seq_id=seq_id & 0xFFFFFFFF,
        timestamp_ms=timestamp_ms & 0xFFFFFFFF,
        session_id=session_id & 0xFFFFFFFF,
        ping=axle_pb2.HeartbeatPing(),
    )
    return msg.SerializeToString()


def parse_rpi_packet(data: bytes) -> axle_pb2.RpiToAxle:
    msg = axle_pb2.RpiToAxle()
    msg.ParseFromString(data)
    return msg


def parse_axle_packet(data: bytes) -> axle_pb2.AxleToRpi:
    msg = axle_pb2.AxleToRpi()
    msg.ParseFromString(data)
    return msg


def proto_health_to_model(health: axle_pb2.AxleHealth) -> AxleHealthReport:
    return AxleHealthReport(
        fault_flags=health.fault_flags,
        fault_names=decode_fault_flags(health.fault_flags),
        wifi_rssi_dbm=health.wifi_rssi_dbm,
        uptime_sec=health.uptime_sec,
        mcu_temp_c=health.mcu_temp_c,
        supply_mv=health.supply_mv,
        rx_packet_drops=health.rx_packet_drops,
    )
