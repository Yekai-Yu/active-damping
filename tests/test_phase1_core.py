"""Phase 1 unit tests: profiles, Protobuf wire spec, 5-stage control, health, storage."""

from __future__ import annotations

import math
from pathlib import Path

from pydantic import ValidationError
import pytest

from active_damping.comms import (
    axle_pb2,
    build_config_packet,
    build_move_packet,
    build_ping_packet,
    build_sync_pos_packet,
    decode_fault_flags,
    parse_axle_packet,
    parse_rpi_packet,
    proto_health_to_model,
)
from active_damping.control import (
    DampingControlEngine,
    HysteresisQuantizer,
    PresetManager,
)
from active_damping.health import HealthSupervisor
from active_damping.models import (
    AlertSeverity,
    AxleHealthReport,
    AxleName,
    AxleStatus,
    Corner,
    GPSReading,
    IMUReading,
    PersistedState,
    PowerStatus,
)
from active_damping.profiles import (
    ActuatorProfile,
    PresetConfig,
    SuspensionProfile,
    WatchdogConfig,
    export_json_schemas,
    load_actuator_profile,
    load_app_config,
    load_suspension_profile,
)
from active_damping.storage import StateStore


# ---- 1. Config Profiles & Portability ----


def test_load_default_toml_profiles() -> None:
    app_cfg = load_app_config("config/app_config.toml")
    susp = load_suspension_profile(app_cfg.suspension_profile)
    act = load_actuator_profile(app_cfg.actuator_profile)

    assert susp.profile_id == "fortune_auto_500_24"
    assert susp.min_click == 0
    assert susp.max_click == 24
    assert susp.usable_min_click == 4
    assert susp.usable_max_click == 20
    assert "daily" in susp.presets and "track" in susp.presets
    assert susp.presets["daily"].base_clicks[Corner.FL] == 8

    # Derived real-world motor projection: 200 * 16 / 8 = 400 steps/click; 60 RPM * 8 / 60 = 8 clicks/s
    assert act.steps_per_click == pytest.approx(400.0)
    assert act.max_clicks_per_sec == pytest.approx(8.0)


def test_suspension_profile_validation_fails_fast() -> None:
    # Out-of-bounds preset click rejected
    with pytest.raises(ValidationError):
        SuspensionProfile(
            min_click=0,
            max_click=16,
            presets={
                "daily": PresetConfig(base_clicks={Corner.FL: 20, Corner.FR: 8, Corner.RL: 6, Corner.RR: 6}),
                "track": PresetConfig(base_clicks={Corner.FL: 12, Corner.FR: 12, Corner.RL: 10, Corner.RR: 10}),
            },
        )

    # Missing required "track" preset rejected
    with pytest.raises(ValidationError):
        SuspensionProfile(
            presets={"daily": PresetConfig()},
        )


def test_export_json_schemas(tmp_path: Path) -> None:
    files = export_json_schemas(tmp_path)
    assert set(files.keys()) == {
        "app_config.schema.json",
        "suspension_profile.schema.json",
        "actuator_profile.schema.json",
    }
    for path in files.values():
        assert path.exists() and path.stat().st_size > 100


# ---- 2. Compact Protobuf Wire Protocol ----


def test_protobuf_packet_roundtrip_and_compact_size() -> None:
    susp = SuspensionProfile()
    act = ActuatorProfile()

    move_bytes = build_move_packet(seq_id=42, timestamp_ms=123456, target_left=12, target_right=14)
    assert len(move_bytes) <= 20, f"MoveCommand too large: {len(move_bytes)} bytes"
    parsed_move = parse_rpi_packet(move_bytes)
    assert parsed_move.seq_id == 42
    assert parsed_move.WhichOneof("payload") == "move"
    assert parsed_move.move.target_left == 12
    assert parsed_move.move.target_right == 14

    cfg_bytes = build_config_packet(seq_id=1, timestamp_ms=100, axle=AxleName.FRONT, suspension=susp, actuator=act)
    assert len(cfg_bytes) <= 45
    parsed_cfg = parse_rpi_packet(cfg_bytes)
    assert parsed_cfg.WhichOneof("payload") == "config"
    assert parsed_cfg.config.physical_max_click == 24
    assert parsed_cfg.config.steps_per_click == pytest.approx(400.0)

    sync_bytes = build_sync_pos_packet(seq_id=2, timestamp_ms=105, left_click=9, right_click=10)
    assert len(sync_bytes) <= 20
    assert parse_rpi_packet(sync_bytes).sync_pos.right_click == 10

    ping_bytes = build_ping_packet(seq_id=3, timestamp_ms=110)
    assert len(ping_bytes) <= 15
    assert parse_rpi_packet(ping_bytes).WhichOneof("payload") == "ping"

    # Full ESP32 telemetry + health response
    resp = axle_pb2.AxleToRpi(
        ack_seq_id=42,
        echo_timestamp_ms=123456,
        boot_id=0xDEADBEEF,
        axle_id=axle_pb2.AXLE_REAR,
        is_configured=True,
        actual_left=11,
        actual_right=13,
        target_left=12,
        target_right=14,
        moving_left=True,
        moving_right=True,
        health=axle_pb2.AxleHealth(
            fault_flags=axle_pb2.FAULT_LEFT_STALL | axle_pb2.FAULT_MCU_OVERTEMP,
            wifi_rssi_dbm=-62,
            uptime_sec=945,
            mcu_temp_c=52,
            supply_mv=4980,
            rx_packet_drops=2,
        ),
    )
    resp_bytes = resp.SerializeToString()
    assert len(resp_bytes) <= 55, f"AxleToRpi too large: {len(resp_bytes)} bytes"
    decoded = parse_axle_packet(resp_bytes)
    health = proto_health_to_model(decoded.health)
    assert health.wifi_rssi_dbm == -62
    assert set(health.fault_names) == {"LEFT_STALL", "MCU_OVERTEMP"}
    assert decode_fault_flags(0) == []


# ---- 3. 5-Stage Control Engine & Fractional-G Hysteresis ----


def test_hysteresis_quantizer_0_6g_walkthrough() -> None:
    q = HysteresisQuantizer(initial_click=8, min_click=0, max_click=24, hysteresis=0.65)
    # Rising from 8 to 10.4 (0.6G * 4.0 = +2.4) -> cleanly lands on 10
    assert q.update(10.4) == 10
    # Slight bump to 10.60 still holds 10 (no chatter around 10.5!)
    assert q.update(10.60) == 10
    # Braking deepens to 0.68G (10.72) -> steps cleanly to 11
    assert q.update(10.72) == 11
    # Wobble back down to 0.60G (10.40) -> stays rock-solid at 11 (> 10.35)
    assert q.update(10.40) == 11
    # Eases below 10.35 -> steps cleanly down to 10
    assert q.update(10.20) == 10


def test_control_engine_maneuvers_and_peak_hold() -> None:
    profile = SuspensionProfile()
    pm = PresetManager(profile, active_preset="daily", adaptive_enabled=True)
    engine = DampingControlEngine(pm, hold_time_sec=0.5, release_rate_clicks_per_sec=10.0)
    gps = GPSReading(speed_kph=60.0, has_fix=True, timestamp_ms=1000)

    # Settle at 0G cruise
    out = engine.step(IMUReading(gx=0.0, gy=0.0, timestamp_ms=1000), gps, dt=0.02)
    assert out.corners[Corner.FL].cmd_click == 8
    assert out.corners[Corner.RL].cmd_click == 6

    # Hard braking (-1.0G) for 0.3s -> front stiffens (~8 + 4 = 12), rear stays at base 6
    for i in range(15):
        out = engine.step(IMUReading(gx=-1.0, gy=0.0, timestamp_ms=1020 + i * 20), gps, dt=0.02)
    assert out.corners[Corner.FL].cmd_click >= 11
    assert out.corners[Corner.FR].cmd_click >= 11
    assert out.corners[Corner.RL].cmd_click == 6
    assert out.corners[Corner.RR].cmd_click == 6

    # Release brake -> peak-hold should keep front stiff for ~0.5s before smoothly decaying
    peak_fl = out.corners[Corner.FL].cmd_click
    for i in range(10):  # 0.2s < 0.5s hold
        out = engine.step(IMUReading(gx=0.0, gy=0.0, timestamp_ms=1400 + i * 20), gps, dt=0.02)
    assert out.corners[Corner.FL].cmd_click == peak_fl

    # Continue cruising 1.5s -> smoothly returns to base 8
    for i in range(75):
        out = engine.step(IMUReading(gx=0.0, gy=0.0, timestamp_ms=1600 + i * 20), gps, dt=0.02)
    assert out.corners[Corner.FL].cmd_click == 8

    # Left turn (+0.8G lateral) -> right side (FR, RR) stiffens; left side stays near base
    for i in range(20):
        out = engine.step(IMUReading(gx=0.0, gy=0.8, timestamp_ms=3200 + i * 20), gps, dt=0.02)
    assert out.corners[Corner.FR].cmd_click > out.corners[Corner.FL].cmd_click
    assert out.corners[Corner.RR].cmd_click > out.corners[Corner.RL].cmd_click


def test_control_engine_rough_road_chatter_rejection() -> None:
    profile = SuspensionProfile()
    pm = PresetManager(profile, active_preset="daily", adaptive_enabled=True)
    engine = DampingControlEngine(pm)
    gps = GPSReading(speed_kph=50.0, has_fix=True, timestamp_ms=1000)

    # Simulate 25 Hz ±0.25G road buzz (alternating every 20ms tick at 50 Hz)
    moves = 0
    prev_fl = 8
    for i in range(100):
        buzz = 0.25 if (i % 2 == 0) else -0.25
        out = engine.step(IMUReading(gx=buzz, gy=-buzz, timestamp_ms=1000 + i * 20), gps, dt=0.02)
        if out.corners[Corner.FL].cmd_click != prev_fl:
            moves += 1
            prev_fl = out.corners[Corner.FL].cmd_click
    assert moves == 0, f"Rough road buzz caused {moves} unwanted stepper moves"


def test_independent_four_corner_trims_and_clamping() -> None:
    profile = SuspensionProfile()
    pm = PresetManager(profile, active_preset="track", adaptive_enabled=False)
    pm.adjust_corner(Corner.FL, +2)
    pm.adjust_corner(Corner.RR, -3)
    pm.adjust_corner(Corner.FR, +99)  # clamped to max_click=24

    assert pm.effective_base_click(Corner.FL) == 18
    assert pm.effective_base_click(Corner.FR) == 24
    assert pm.effective_base_click(Corner.RL) == 14
    assert pm.effective_base_click(Corner.RR) == 11


def test_usable_click_window_clamps_manual_and_dynamic_adaptation() -> None:
    profile = SuspensionProfile(usable_min_click=5, usable_max_click=19)
    pm = PresetManager(profile, active_preset="track", adaptive_enabled=True)
    engine = DampingControlEngine(pm)

    # Manual trims cannot exceed [5, 19] even though physical range is [0, 24]
    assert pm.adjust_corner(Corner.FL, +99) == 19
    assert pm.adjust_corner(Corner.RR, -99) == 5

    # Extreme braking + cornering + highway speed still stops cleanly at usable_max_click=19
    gps = GPSReading(speed_kph=220.0, has_fix=True, timestamp_ms=1000)
    for i in range(25):
        out = engine.step(IMUReading(gx=-1.4, gy=-1.2, timestamp_ms=1000 + i * 20), gps, dt=0.02)
    assert out.corners[Corner.FL].raw_target == pytest.approx(19.0)
    assert out.corners[Corner.FL].cmd_click == 19
    assert out.corners[Corner.FR].cmd_click <= 19

    # Tightening usable ceiling live immediately pulls quantizers & trims down
    pm.set_usable_bounds(6, 17)
    engine.sync_bounds()
    out2 = engine.step(IMUReading(gx=-1.4, gy=-1.2, timestamp_ms=1600), gps, dt=0.02)
    assert out2.corners[Corner.FL].cmd_click == 17
    assert pm.effective_base_click(Corner.RR) == 6


def test_mid_corner_motor_failure_disables_adaptive_and_proportionally_balances_all_corners() -> None:
    """If FL fails mid-corner on track at click 20 (Track base F=16, R=14 -> 1.25x),
    adaptive mode must immediately turn off and healthy corners adjust to FR=20, RL=18, RR=18."""
    profile = SuspensionProfile(usable_min_click=4, usable_max_click=20)
    pm = PresetManager(profile, active_preset="track", adaptive_enabled=True)
    engine = DampingControlEngine(pm)

    # Simulate FL stuck at 20 during a hard right-hand corner (-0.9G lateral)
    out = engine.step(
        IMUReading(gx=-0.5, gy=-0.9, timestamp_ms=2000),
        GPSReading(speed_kph=150.0, has_fix=True, timestamp_ms=2000),
        dt=0.02,
        actual_clicks={Corner.FL: 20, Corner.FR: 16, Corner.RL: 18, Corner.RR: 14},
        faulted_corners={Corner.FL: 20},
    )
    assert out.adaptive_effective is False
    assert out.corners[Corner.FL].cmd_click == 20  # stuck corner held
    assert out.corners[Corner.FR].cmd_click == 20  # exact L/R front match (16 * 1.25)
    assert out.corners[Corner.RL].cmd_click == 18  # proportional rear balance (round(14 * 1.25) = 18)
    assert out.corners[Corner.RR].cmd_click == 18  # exact L/R rear match


def test_multi_failure_priority_hierarchy_and_over_limit_clamping() -> None:
    profile = SuspensionProfile(usable_min_click=4, usable_max_click=20)
    pm = PresetManager(profile, active_preset="track", adaptive_enabled=True)
    engine = DampingControlEngine(pm)
    imu = IMUReading(gx=-0.6, gy=0.8, timestamp_ms=3000)
    gps = GPSReading(speed_kph=140.0, has_fix=True, timestamp_ms=3000)

    # Case A: Cross-axle dual failure (FL stuck at 20, RR stuck at 10)
    # Same-axle L/R symmetry takes top priority -> FR matches FL (20), RL matches RR (10)!
    out_cross = engine.step(imu, gps, dt=0.02, faulted_corners={Corner.FL: 20, Corner.RR: 10})
    assert out_cross.adaptive_effective is False
    assert out_cross.corners[Corner.FL].cmd_click == 20
    assert out_cross.corners[Corner.FR].cmd_click == 20
    assert out_cross.corners[Corner.RL].cmd_click == 10
    assert out_cross.corners[Corner.RR].cmd_click == 10

    # Case B: Same-axle asymmetric dual failure (FL stuck at 20, FR stuck at 12; avg ratio = 1.0)
    # Healthy rear axle balances to average of front (14 * 1.0 = 14)
    out_same = engine.step(imu, gps, dt=0.02, faulted_corners={Corner.FL: 20, Corner.FR: 12})
    assert out_same.corners[Corner.FL].cmd_click == 20
    assert out_same.corners[Corner.FR].cmd_click == 12
    assert out_same.corners[Corner.RL].cmd_click == 14
    assert out_same.corners[Corner.RR].cmd_click == 14

    # Case C: Runaway motor over-turned beyond usable_max=20 (FL stuck at 23)
    # Healthy corners NEVER step outside usable_max=20, and rear scales from post-clamp 20/16 = 1.25x -> 18!
    out_over = engine.step(imu, gps, dt=0.02, faulted_corners={Corner.FL: 23})
    assert out_over.corners[Corner.FL].cmd_click == 23
    assert out_over.corners[Corner.FR].cmd_click == 20  # capped safely at usable_max=20
    assert out_over.corners[Corner.RL].cmd_click == 18  # 14 * (20/16) = 17.5 -> 18 (preserves F/R ratio!)
    assert out_over.corners[Corner.RR].cmd_click == 18

    # Verify HealthSupervisor raises ASYMMETRIC_AXLE_FRONT, ACTUATOR_OVER_LIMIT_FL & FAILSAFE_MULTI_FAULT
    sup = HealthSupervisor(WatchdogConfig())
    axles = {
        AxleName.FRONT: AxleStatus(
            axle=AxleName.FRONT,
            online=True,
            configured=True,
            last_ack_ms=3000,
            actual_left=23,
            actual_right=12,
            target_left=20,
            target_right=12,
            health=AxleHealthReport(
                fault_flags=axle_pb2.FAULT_LEFT_STALL | axle_pb2.FAULT_RIGHT_STALL | axle_pb2.FAULT_POS_UNCERTAIN
            ),
        ),
        AxleName.REAR: AxleStatus(
            axle=AxleName.REAR, online=True, configured=True, last_ack_ms=3000, actual_left=14, actual_right=14
        ),
    }
    d = sup.evaluate(
        now_ms=3020,
        imu=IMUReading(gx=0.0, gy=0.0, timestamp_ms=3010, valid=False),  # compound IMU fault too!
        gps=gps,
        axles=axles,
        commanded_clicks={Corner.FL: 20, Corner.FR: 12, Corner.RL: 14, Corner.RR: 14},
        power=PowerStatus(ignition_on=True),
        usable_bounds=(4, 20),
    )
    assert d.failsafe_mode == "FAILSAFE_MULTI_FAULT"
    assert d.faulted_corner_positions == {Corner.FL: 23, Corner.FR: 12}
    codes = {a.code for a in sup.active_alerts}
    assert {"IMU_FAULT", "ACTUATOR_FAULT_FL", "ACTUATOR_FAULT_FR", "ACTUATOR_OVER_LIMIT_FL", "ASYMMETRIC_AXLE_FRONT"} <= codes


# ---- 4. Health Supervisor & Fail-Safe Recovery ----


def test_health_supervisor_faults_and_auto_recovery() -> None:
    sup = HealthSupervisor(WatchdogConfig(imu_timeout_ms=200, gps_timeout_ms=1000, axle_timeout_ms=500))
    ok_axles = {
        AxleName.FRONT: AxleStatus(axle=AxleName.FRONT, online=True, configured=True, last_ack_ms=1000, actual_left=8, actual_right=8),
        AxleName.REAR: AxleStatus(axle=AxleName.REAR, online=True, configured=True, last_ack_ms=1000, actual_left=6, actual_right=6),
    }
    cmds = {Corner.FL: 8, Corner.FR: 8, Corner.RL: 6, Corner.RR: 6}

    # Normal state
    d = sup.evaluate(
        now_ms=1050,
        imu=IMUReading(gx=0.1, gy=0.0, timestamp_ms=1040, valid=True),
        gps=GPSReading(speed_kph=80.0, has_fix=True, timestamp_ms=1000),
        axles=ok_axles,
        commanded_clicks=cmds,
        power=PowerStatus(ignition_on=True),
    )
    assert d.failsafe_mode == "NORMAL"
    assert not sup.active_alerts

    # GPS loss -> DEGRADED_NO_GPS, speed gain disabled
    d = sup.evaluate(
        now_ms=1100,
        imu=IMUReading(gx=0.1, gy=0.0, timestamp_ms=1090, valid=True),
        gps=GPSReading(speed_kph=80.0, has_fix=False, timestamp_ms=1000),
        axles=ok_axles,
        commanded_clicks=cmds,
        power=PowerStatus(ignition_on=True),
    )
    assert d.failsafe_mode == "DEGRADED_NO_GPS"
    assert d.use_gps_speed is False
    assert any(a.code == "NO_GPS_FIX" for a in sup.active_alerts)

    # IMU spike > 5G -> FAILSAFE_STATIC
    d = sup.evaluate(
        now_ms=1150,
        imu=IMUReading(gx=9.5, gy=0.0, timestamp_ms=1140, valid=True),
        gps=GPSReading(speed_kph=80.0, has_fix=True, timestamp_ms=1140),
        axles=ok_axles,
        commanded_clicks=cmds,
        power=PowerStatus(ignition_on=True),
    )
    assert d.failsafe_mode == "FAILSAFE_STATIC"
    assert d.force_static is True
    assert any(a.code == "IMU_FAULT" and a.severity == AlertSeverity.CRITICAL for a in sup.active_alerts)
    # GPS auto-recovered!
    assert not any(a.code == "NO_GPS_FIX" for a in sup.active_alerts)

    # ESP32 left stall locks FL corner; valid IMU restores NORMAL
    fault_axles = {
        AxleName.FRONT: AxleStatus(
            axle=AxleName.FRONT,
            online=True,
            configured=True,
            last_ack_ms=1200,
            actual_left=8,
            actual_right=8,
            health=AxleHealthReport(fault_flags=axle_pb2.FAULT_LEFT_STALL, wifi_rssi_dbm=-82, mcu_temp_c=80),
        ),
        AxleName.REAR: AxleStatus(axle=AxleName.REAR, online=True, configured=True, last_ack_ms=1200, actual_left=6, actual_right=6),
    }
    d = sup.evaluate(
        now_ms=1220,
        imu=IMUReading(gx=0.0, gy=0.0, timestamp_ms=1210, valid=True),
        gps=GPSReading(speed_kph=80.0, has_fix=True, timestamp_ms=1200),
        axles=fault_axles,
        commanded_clicks=cmds,
        power=PowerStatus(ignition_on=True),
    )
    assert Corner.FL in d.locked_corners
    active_codes = {a.code for a in sup.active_alerts}
    assert {"ACTUATOR_FAULT_FL", "WEAK_WIFI_FRONT", "AXLE_OVERTEMP_FRONT"} <= active_codes
    assert "IMU_FAULT" not in active_codes

    # NaN IMU protection
    d = sup.evaluate(
        now_ms=1250,
        imu=IMUReading(gx=math.nan, gy=0.0, timestamp_ms=1240, valid=True),
        gps=GPSReading(speed_kph=80.0, has_fix=True, timestamp_ms=1240),
        axles=ok_axles,
        commanded_clicks=cmds,
        power=PowerStatus(ignition_on=True),
    )
    assert d.force_static is True


# ---- 5. Atomic SQLite State Persistence ----


def test_state_store_persistence_and_profile_migration(tmp_path: Path) -> None:
    store = StateStore(tmp_path / "state.sqlite3")
    fa24 = SuspensionProfile()

    state = PersistedState(
        profile_id=fa24.profile_id,
        active_preset="track",
        adaptive_enabled=False,
        corner_trims={"track": {Corner.FL: 2, Corner.FR: 1, Corner.RL: 0, Corner.RR: -1}},
        last_confirmed_clicks={Corner.FL: 20, Corner.FR: 18, Corner.RL: 14, Corner.RR: 12},
        updated_ms=5000,
    )
    store.save_state(state)

    loaded = store.load_state(fa24)
    assert loaded.active_preset == "track"
    assert loaded.adaptive_enabled is False
    assert loaded.last_confirmed_clicks[Corner.FL] == 20
    assert loaded.corner_trims["track"][Corner.FL] == 2

    # Migrating to a 16-click coilover clamps persisted clicks safely to [0, 16]
    coil16 = SuspensionProfile(
        profile_id="ohlins_16",
        display_name="Ohlins 16-Click",
        min_click=0,
        max_click=16,
        presets={
            "daily": PresetConfig(base_clicks={Corner.FL: 6, Corner.FR: 6, Corner.RL: 5, Corner.RR: 5}),
            "track": PresetConfig(base_clicks={Corner.FL: 12, Corner.FR: 12, Corner.RL: 10, Corner.RR: 10}),
        },
    )
    migrated = store.load_state(coil16)
    assert migrated.profile_id == "ohlins_16"
    assert migrated.last_confirmed_clicks[Corner.FL] == 16
    assert migrated.last_confirmed_clicks[Corner.FR] == 16
    assert migrated.last_confirmed_clicks[Corner.RL] == 14
