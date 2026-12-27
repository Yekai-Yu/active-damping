"""Phase 2 integration tests: real localhost UDP Protobuf comms, virtual ESP32s, fault recovery & sim recorder."""

from __future__ import annotations

import asyncio
import json
from pathlib import Path

import pytest

from active_damping.models import AxleName, Corner, PersistedState
from active_damping.profiles import ActuatorProfile, AppConfig, SuspensionProfile, WatchdogConfig
from active_damping.runtime import ActiveDampingRuntime
from active_damping.storage import StateStore


def _make_fast_runtime(tmp_path: Path, scenario: str = "manual") -> ActiveDampingRuntime:
    cfg = AppConfig(
        state_db_path=str(tmp_path / "state.sqlite3"),
        control_hz=50.0,
        watchdog=WatchdogConfig(
            axle_timeout_ms=220,
            imu_timeout_ms=150,
            gps_timeout_ms=300,
            actuator_lag_clicks=2,
            actuator_lag_timeout_ms=400,
            shutdown_grace_sec=0.3,
        ),
    )
    return ActiveDampingRuntime(
        app_config=cfg,
        suspension=SuspensionProfile(),
        actuator=ActuatorProfile(max_motor_rpm=120.0),  # 16 clicks/sec for snappy tests
        mode="sim",
        ephemeral_udp_ports=True,
        initial_scenario=scenario,
    )


async def _wait_until(predicate, timeout_sec: float = 2.5, poll_sec: float = 0.03) -> None:
    deadline = asyncio.get_running_loop().time() + timeout_sec
    while asyncio.get_running_loop().time() < deadline:
        if predicate():
            return
        await asyncio.sleep(poll_sec)
    raise AssertionError("Timed out waiting for condition")


async def test_cold_boot_config_push_and_position_sync(tmp_path: Path) -> None:
    db_path = tmp_path / "state.sqlite3"
    susp = SuspensionProfile()
    # Pre-seed SQLite as if RPi previously shut down in Track mode with custom confirmed clicks
    store = StateStore(db_path)
    store.save_state(
        PersistedState(
            profile_id=susp.profile_id,
            active_preset="track",
            adaptive_enabled=False,
            last_confirmed_clicks={Corner.FL: 16, Corner.FR: 16, Corner.RL: 14, Corner.RR: 14},
            updated_ms=100,
        )
    )

    rt = _make_fast_runtime(tmp_path, scenario="manual")
    await rt.start()
    try:
        await _wait_until(
            lambda: rt.latest_snapshot is not None
            and rt.latest_snapshot.axles[AxleName.FRONT].configured
            and rt.latest_snapshot.axles[AxleName.REAR].configured
            and rt.latest_snapshot.corners[Corner.FL].actual_click == 16
            and rt.latest_snapshot.corners[Corner.RL].actual_click == 14
        )
        snap = rt.latest_snapshot
        assert snap is not None
        assert snap.axles[AxleName.FRONT].online is True
        assert snap.axles[AxleName.REAR].online is True
        assert snap.axles[AxleName.FRONT].health.wifi_rssi_dbm == -54
        assert snap.axles[AxleName.REAR].health.wifi_rssi_dbm == -63
        assert snap.active_alerts == []
    finally:
        await rt.stop()


async def test_rear_esp32_sudden_power_cut_and_reboot_recovery(tmp_path: Path) -> None:
    rt = _make_fast_runtime(tmp_path, scenario="manual")
    await rt.start()
    try:
        # Move to track static so rear is at 14/14
        rt.select_preset("track")
        rt.set_adaptive(False)
        await _wait_until(
            lambda: rt.latest_snapshot is not None
            and rt.latest_snapshot.axles[AxleName.REAR].configured
            and rt.latest_snapshot.corners[Corner.RL].actual_click == 14
            and rt.latest_snapshot.corners[Corner.RR].actual_click == 14
        )
        old_boot_id = rt.latest_snapshot.axles[AxleName.REAR].boot_id  # type: ignore[union-attr]

        # Cut Rear ESP32 power suddenly
        rt.inject_fault("rear_power", False)
        await _wait_until(
            lambda: rt.latest_snapshot is not None
            and not rt.latest_snapshot.axles[AxleName.REAR].online
            and any(a.code == "AXLE_OFFLINE_REAR" for a in rt.latest_snapshot.active_alerts)
        )
        # Front stays healthy
        assert rt.latest_snapshot.axles[AxleName.FRONT].online is True  # type: ignore[union-attr]

        # Restore Rear ESP32 power -> new boot_id, blank RAM -> RPi automatically pushes Config + SyncPos
        rt.inject_fault("rear_power", True)
        await _wait_until(
            lambda: rt.latest_snapshot is not None
            and rt.latest_snapshot.axles[AxleName.REAR].online
            and rt.latest_snapshot.axles[AxleName.REAR].configured
            and rt.latest_snapshot.axles[AxleName.REAR].boot_id != old_boot_id
            and rt.latest_snapshot.corners[Corner.RL].actual_click == 14
            and not any(a.code == "AXLE_OFFLINE_REAR" for a in rt.latest_snapshot.active_alerts)
        )
        # Verify reboot event was logged in alert history and auto-resolved
        reboot_alerts = [a for a in rt.health.alert_history if a.code == "AXLE_REBOOTED_REAR"]
        assert len(reboot_alerts) >= 1
        assert reboot_alerts[0].resolved_ms is not None
    finally:
        await rt.stop()


async def test_sensor_faults_and_actuator_jam_recovery(tmp_path: Path) -> None:
    rt = _make_fast_runtime(tmp_path, scenario="manual")
    await rt.start()
    try:
        rt.set_manual_inputs(gx=-1.0, gy=0.0, speed_kph=120.0)
        await _wait_until(
            lambda: rt.latest_snapshot is not None
            and rt.latest_snapshot.axles[AxleName.FRONT].configured
            and rt.latest_snapshot.corners[Corner.FL].cmd_click >= 12
        )

        # Freeze IMU -> FAILSAFE_STATIC, corners drop back to static daily base (8)
        rt.inject_fault("imu_freeze", True)
        await _wait_until(
            lambda: rt.latest_snapshot is not None
            and rt.latest_snapshot.failsafe_mode == "FAILSAFE_STATIC"
            and rt.latest_snapshot.corners[Corner.FL].cmd_click == 8
            and any(a.code == "IMU_FAULT" for a in rt.latest_snapshot.active_alerts)
        )

        # Unfreeze IMU -> auto-recovers
        rt.inject_fault("imu_freeze", False)
        await _wait_until(
            lambda: rt.latest_snapshot is not None
            and rt.latest_snapshot.failsafe_mode == "NORMAL"
            and rt.latest_snapshot.corners[Corner.FL].cmd_click >= 12
        )

        # Drop GPS -> DEGRADED_NO_GPS, G-force adaptation still active
        rt.inject_fault("gps_drop", True)
        await _wait_until(
            lambda: rt.latest_snapshot is not None
            and rt.latest_snapshot.failsafe_mode == "DEGRADED_NO_GPS"
            and any(a.code == "NO_GPS_FIX" for a in rt.latest_snapshot.active_alerts)
        )
        rt.inject_fault("gps_drop", False)

        # Jam FL stepper while braking (FL elevated e.g. 12 vs Daily base F=8, R=6 -> 1.5x):
        # Adaptive must immediately disable and all healthy corners balance proportionally!
        rt.inject_fault("jam_fl", True)
        await _wait_until(
            lambda: rt.latest_snapshot is not None
            and rt.latest_snapshot.failsafe_mode == "FAILSAFE_ACTUATOR_BALANCE"
            and rt.latest_snapshot.adaptive_effective is False
            and any(a.code == "ACTUATOR_FAULT_FL" for a in rt.latest_snapshot.active_alerts)
            and rt.latest_snapshot.corners[Corner.FR].actual_click
            == rt.latest_snapshot.corners[Corner.FL].actual_click
        )
        snap = rt.latest_snapshot
        assert snap is not None
        stuck_fl = snap.corners[Corner.FL].actual_click
        expected_rear = round(6 * (stuck_fl / 8.0))
        await _wait_until(
            lambda: rt.latest_snapshot is not None
            and rt.latest_snapshot.corners[Corner.RL].actual_click == expected_rear
            and rt.latest_snapshot.corners[Corner.RR].actual_click == expected_rear
        )

        rt.inject_fault("jam_fl", False)
        await _wait_until(
            lambda: rt.latest_snapshot is not None
            and rt.latest_snapshot.failsafe_mode == "NORMAL"
            and not any(a.code == "ACTUATOR_FAULT_FL" for a in rt.latest_snapshot.active_alerts)
        )

        # Over-travel runaway test: FL attempts to step past 24 toward 25+,
        # ESP32 hard-stop fence cuts ENN driver power at physical_max=24 (NEVER 25!),
        # ACTUATOR_OVER_LIMIT_FL fires, and healthy corners cap strictly at usable_max=20!
        rt.set_usable_bounds(4, 20)
        rt.inject_fault("overtravel_fl", True)
        await _wait_until(
            lambda: rt.latest_snapshot is not None
            and rt.latest_snapshot.corners[Corner.FL].actual_click == 24
            and "DRIVER_DISABLED" in rt.latest_snapshot.axles[AxleName.FRONT].health.fault_names
            and any(a.code == "ACTUATOR_OVER_LIMIT_FL" for a in rt.latest_snapshot.active_alerts)
            and rt.latest_snapshot.corners[Corner.FR].actual_click == 20
        )
        assert rt.latest_snapshot.corners[Corner.FL].actual_click <= 24  # never reaches 25!
        assert rt.latest_snapshot.corners[Corner.RL].actual_click <= 20
        rt.inject_fault("clear_all", True)
    finally:
        await rt.stop()


async def test_relayed_ignition_off_shutdown_flushes_state(tmp_path: Path) -> None:
    rt = _make_fast_runtime(tmp_path, scenario="manual")
    await rt.start()
    try:
        rt.select_preset("track")
        rt.set_manual_inputs(gx=0.0, gy=0.0, speed_kph=0.0)  # Car parked before ignition-off
        rt.adjust_corner(Corner.FL, +2)  # FL base -> 18
        await _wait_until(
            lambda: rt.latest_snapshot is not None
            and rt.latest_snapshot.axles[AxleName.FRONT].configured
            and rt.latest_snapshot.corners[Corner.FL].actual_click == 18
        )

        rt.inject_fault("ignition_off", 0.25)
        await _wait_until(lambda: rt.power.shutdown_executed is True, timeout_sec=2.0)

        # Verify SQLite persisted the latest confirmed positions atomically
        reloaded = StateStore(tmp_path / "state.sqlite3").load_state(SuspensionProfile())
        assert reloaded.active_preset == "track"
        assert reloaded.last_confirmed_clicks[Corner.FL] == 18
        assert reloaded.corner_trims["track"][Corner.FL] == 2
    finally:
        await rt.stop()


async def test_simulation_recorder_summary_and_exports(tmp_path: Path) -> None:
    rt = _make_fast_runtime(tmp_path, scenario="hard_braking")
    await rt.start()
    try:
        # Advance through a slice of hard braking
        await asyncio.sleep(0.8)
        summary = rt.recorder.summary()
        assert summary.scenario == "hard_braking"
        assert summary.sample_count >= 20
        assert summary.max_speed_kph >= 75.0
        assert len(rt.recorder.series()) >= 10

        exported_json = json.loads(rt.recorder.to_json())
        assert "summary" in exported_json and "series" in exported_json
        csv_text = rt.recorder.to_csv()
        assert "FL_raw" in csv_text and "FL_env" in csv_text and "FL_cmd" in csv_text and "FL_act" in csv_text
    finally:
        await rt.stop()


async def test_esp32_runtime_strictly_acts_only_on_move_command() -> None:
    """Verify non-MoveCommand packets (Config, SyncPosition, Ping) have ZERO runtime side effects."""
    from active_damping.comms import (
        build_config_packet,
        build_move_packet,
        build_ping_packet,
        build_sync_pos_packet,
    )
    from active_damping.sim.virtual_axle import AxleLifecycleState, VirtualAxleNode

    susp = SuspensionProfile()
    act = ActuatorProfile()
    node = VirtualAxleNode(AxleName.FRONT, host="127.0.0.1", port=0)
    node.faults.latency_ms = 0.0
    await node.start()
    try:
        dummy_addr = ("127.0.0.1", 59999)

        # 1. In BOOT_UNCONFIGURED: MoveCommand and SyncPositionCommand are ignored
        assert node.state == AxleLifecycleState.BOOT_UNCONFIGURED
        node._on_udp_packet(build_move_packet(1, 10, 15, 15), dummy_addr)
        assert node._target_left == 0 and node._pos_left == 0.0

        # 2. ConfigCommand transitions BOOT_UNCONFIGURED -> BOOT_UNSYNCED (zero motor movement)
        node._on_udp_packet(build_config_packet(2, 20, AxleName.FRONT, susp, act), dummy_addr)
        assert node.state == AxleLifecycleState.BOOT_UNSYNCED
        assert node.is_configured is False
        # MoveCommand still rejected before SyncPositionCommand
        node._on_udp_packet(build_move_packet(3, 30, 15, 15), dummy_addr)
        assert node._target_left == 0

        # 3. SyncPositionCommand transitions BOOT_UNSYNCED -> RUNNING with pos == target (zero movement)
        node._on_udp_packet(build_sync_pos_packet(4, 40, 12, 14), dummy_addr)
        assert node.state == AxleLifecycleState.RUNNING
        assert node.is_configured is True
        assert node._pos_left == 12.0 and node._target_left == 12
        assert node._pos_right == 14.0 and node._target_right == 14

        # 4. Once RUNNING: stray SyncPositionCommand, ConfigCommand, and Ping have ZERO side effects!
        node._on_udp_packet(build_sync_pos_packet(5, 50, 0, 0), dummy_addr)
        assert node._pos_left == 12.0 and node._target_left == 12

        bad_susp = SuspensionProfile(min_click=0, max_click=16)
        node._on_udp_packet(build_config_packet(6, 60, AxleName.FRONT, bad_susp, act), dummy_addr)
        assert node.physical_max_click == 24  # untouched!

        node._on_udp_packet(build_ping_packet(7, 70), dummy_addr)
        assert node._pos_left == 12.0 and node._target_left == 12

        # 5. ONLY MoveCommand mutates targets and actuates the steppers!
        node._on_udp_packet(build_move_packet(8, 80, 18, 19, fallback_left=16, fallback_right=16), dummy_addr)
        assert node._target_left == 18 and node._target_right == 19
        assert node._fallback_left == 16 and node._fallback_right == 16
    finally:
        await node.stop()


async def test_rpi_blackout_triggers_esp32_return_to_preset_fallback(tmp_path: Path) -> None:
    """If RPi dies mid-corner while both ESP32s stay alive, ESP32s detect UDP silence
    and return smoothly to the active static preset (base + trim)."""
    rt = _make_fast_runtime(tmp_path, scenario="manual")
    await rt.start()
    try:
        # Shorten ESP32 RPi-timeout for fast test execution
        for node in rt.virtual_axles.values():
            node.rpi_timeout_sec = 0.25

        # Track preset (F=16/16, R=14/14) + FL trim +1 -> preset fallback is FL=17, FR=16, RL=14, RR=14
        rt.select_preset("track")
        rt.adjust_corner(Corner.FL, +1)
        # Hard right cornering + braking pushes FL -> 20, RL -> 18 while FR=16, RR=14
        rt.set_manual_inputs(gx=-0.6, gy=-0.9, speed_kph=140.0)
        await _wait_until(
            lambda: rt.latest_snapshot is not None
            and rt.latest_snapshot.corners[Corner.FL].actual_click >= 20
            and rt.latest_snapshot.corners[Corner.RL].actual_click >= 17
        )

        # Simulate RPi going completely down while both ESP32s stay powered!
        rt.inject_fault("rpi_blackout", True)
        await _wait_until(
            lambda: round(rt.virtual_axles[AxleName.FRONT]._pos_left) == 17
            and round(rt.virtual_axles[AxleName.FRONT]._pos_right) == 16
            and round(rt.virtual_axles[AxleName.REAR]._pos_left) == 14
            and round(rt.virtual_axles[AxleName.REAR]._pos_right) == 14,
            timeout_sec=2.5,
        )
        assert rt.virtual_axles[AxleName.FRONT]._rpi_timeout_active is True
        assert rt.virtual_axles[AxleName.REAR]._rpi_timeout_active is True

        # Bring RPi back online -> seamlessly resumes adaptive control with zero desync!
        rt.inject_fault("rpi_blackout", False)
        await _wait_until(
            lambda: rt.latest_snapshot is not None
            and rt.latest_snapshot.axles[AxleName.FRONT].online
            and rt.latest_snapshot.axles[AxleName.REAR].online
            and rt.virtual_axles[AxleName.FRONT]._rpi_timeout_active is False
        )
    finally:
        await rt.stop()
