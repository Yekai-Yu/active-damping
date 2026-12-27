"""Track-safety regression tests covering all P0/P1 FMEA findings."""

from __future__ import annotations

import asyncio
from pathlib import Path

import pytest

from active_damping.comms import (
    axle_pb2,
    build_config_packet,
    build_move_packet,
    build_ping_packet,
    build_sync_pos_packet,
)
from active_damping.control import DampingControlEngine, PresetManager, apply_deadband
from active_damping.health import HealthSupervisor
from active_damping.models import (
    AxleHealthReport,
    AxleName,
    AxleStatus,
    Corner,
    GPSReading,
    IMUReading,
    PersistedState,
    PowerStatus,
)
from active_damping.profiles import ActuatorProfile, AppConfig, SuspensionProfile, WatchdogConfig
from active_damping.runtime import ActiveDampingRuntime
from active_damping.sim import VirtualAxleNode
from active_damping.storage import StateStore


async def _wait_until(predicate, timeout_sec: float = 3.0, poll_sec: float = 0.03) -> None:
    deadline = asyncio.get_running_loop().time() + timeout_sec
    while asyncio.get_running_loop().time() < deadline:
        if predicate():
            return
        await asyncio.sleep(poll_sec)
    raise AssertionError("Timed out waiting for condition")


def test_actuator_lag_latches_without_oscillation_and_resets_cleanly() -> None:
    sup = HealthSupervisor(WatchdogConfig(actuator_lag_clicks=2, actuator_lag_timeout_ms=200))
    ok_imu = IMUReading(gx=0.0, gy=0.0, gz=1.0, timestamp_ms=1000, valid=True)
    ok_gps = GPSReading(speed_kph=60.0, has_fix=True, satellites=10, timestamp_ms=1000)
    ok_pwr = PowerStatus(ignition_on=True)

    axles = {
        AxleName.FRONT: AxleStatus(
            axle=AxleName.FRONT, online=True, configured=True, lifecycle_state="RUNNING",
            last_ack_ms=1000, actual_left=8, actual_right=16,
        ),
        AxleName.REAR: AxleStatus(
            axle=AxleName.REAR, online=True, configured=True, lifecycle_state="RUNNING",
            last_ack_ms=1000, actual_left=14, actual_right=14,
        ),
    }

    # Stuck FL at 8 while commanded 16 for > 200ms -> trips ACTUATOR_LAG_FL
    sup.evaluate(
        now_ms=1000, imu=ok_imu, gps=ok_gps, axles=axles,
        commanded_clicks={Corner.FL: 16, Corner.FR: 16, Corner.RL: 14, Corner.RR: 14}, power=ok_pwr,
    )
    d1 = sup.evaluate(
        now_ms=1250,
        imu=IMUReading(gx=0.0, gy=0.0, gz=1.0, timestamp_ms=1250, valid=True),
        gps=GPSReading(speed_kph=60.0, has_fix=True, satellites=10, timestamp_ms=1250),
        axles={
            AxleName.FRONT: axles[AxleName.FRONT].model_copy(update={"last_ack_ms": 1250}),
            AxleName.REAR: axles[AxleName.REAR].model_copy(update={"last_ack_ms": 1250}),
        },
        commanded_clicks={Corner.FL: 16, Corner.FR: 16, Corner.RL: 14, Corner.RR: 14},
        power=ok_pwr,
    )
    assert d1.failsafe_mode == "FAILSAFE_ACTUATOR_BALANCE"
    assert d1.faulted_corner_positions == {Corner.FL: 8}

    # Next 10 ticks: RPi commands balanced target FL=8 (err == 0!). Must STAY LATCHED (no 25 Hz oscillation!)
    for step in range(1, 11):
        t = 1250 + step * 20
        d_next = sup.evaluate(
            now_ms=t,
            imu=IMUReading(gx=0.0, gy=0.0, gz=1.0, timestamp_ms=t, valid=True),
            gps=GPSReading(speed_kph=60.0, has_fix=True, satellites=10, timestamp_ms=t),
            axles={
                AxleName.FRONT: axles[AxleName.FRONT].model_copy(update={"last_ack_ms": t}),
                AxleName.REAR: axles[AxleName.REAR].model_copy(update={"last_ack_ms": t}),
            },
            commanded_clicks={Corner.FL: 8, Corner.FR: 8, Corner.RL: 7, Corner.RR: 7},
            power=ok_pwr,
        )
        assert d_next.failsafe_mode == "FAILSAFE_ACTUATOR_BALANCE"
        assert Corner.FL in d_next.faulted_corner_positions

    # Explicit reset clears latched lag fault cleanly
    assert sup.reset_latched_faults(1500) == 1
    assert not any(a.code == "ACTUATOR_LAG_FL" for a in sup.active_alerts)


def test_boot_dead_and_unconfigured_axle_never_reports_normal() -> None:
    sup = HealthSupervisor(WatchdogConfig())
    imu = IMUReading(gx=0.0, gy=0.0, gz=1.0, timestamp_ms=1000, valid=True)
    gps = GPSReading(speed_kph=60.0, has_fix=True, satellites=10, timestamp_ms=1000)
    pwr = PowerStatus(ignition_on=True)

    # Case 1: Rear dead from startup (last_ack_ms == 0) -> MUST NOT report NORMAL!
    axles_dead = {
        AxleName.FRONT: AxleStatus(axle=AxleName.FRONT, online=True, configured=True, lifecycle_state="RUNNING", last_ack_ms=1000, actual_left=16, actual_right=16),
        AxleName.REAR: AxleStatus(axle=AxleName.REAR, online=False, configured=False, last_ack_ms=0),
    }
    d = sup.evaluate(
        now_ms=1020, imu=imu, gps=gps, axles=axles_dead,
        commanded_clicks={Corner.FL: 16, Corner.FR: 16, Corner.RL: 14, Corner.RR: 14}, power=pwr,
    )
    assert d.force_static is True
    assert d.failsafe_mode != "NORMAL"

    # Case 2: Front online but unconfigured (actual=0) -> NEVER triggers ACTUATOR_LAG at 0!
    axles_unconf = {
        AxleName.FRONT: AxleStatus(
            axle=AxleName.FRONT, online=True, configured=False, lifecycle_state="BOOT_UNSYNCED",
            last_ack_ms=1000, actual_left=0, actual_right=0,
            health=AxleHealthReport(fault_flags=axle_pb2.FAULT_UNCONFIGURED),
        ),
        AxleName.REAR: AxleStatus(axle=AxleName.REAR, online=True, configured=True, lifecycle_state="RUNNING", last_ack_ms=1000, actual_left=14, actual_right=14),
    }
    for t in (1000, 2000, 3500):
        d2 = sup.evaluate(
            now_ms=t,
            imu=IMUReading(gx=0.0, gy=0.0, gz=1.0, timestamp_ms=t, valid=True),
            gps=GPSReading(speed_kph=60.0, has_fix=True, satellites=10, timestamp_ms=t),
            axles={
                AxleName.FRONT: axles_unconf[AxleName.FRONT].model_copy(update={"last_ack_ms": t}),
                AxleName.REAR: axles_unconf[AxleName.REAR].model_copy(update={"last_ack_ms": t}),
            },
            commanded_clicks={Corner.FL: 16, Corner.FR: 16, Corner.RL: 14, Corner.RR: 14},
            power=pwr,
        )
    assert d2.force_static is True
    assert Corner.FL not in d2.faulted_corner_positions  # Never balanced against unconfigured 0!
    assert any(a.code == "AXLE_UNCONFIGURED_FRONT" for a in sup.active_alerts)


def test_single_tick_kerb_spike_despiked_and_gps_multipath_rejected() -> None:
    sup = HealthSupervisor(WatchdogConfig())
    axles = {
        AxleName.FRONT: AxleStatus(axle=AxleName.FRONT, online=True, configured=True, lifecycle_state="RUNNING", last_ack_ms=1000, actual_left=16, actual_right=16),
        AxleName.REAR: AxleStatus(axle=AxleName.REAR, online=True, configured=True, lifecycle_state="RUNNING", last_ack_ms=1000, actual_left=14, actual_right=14),
    }
    cmds = {Corner.FL: 16, Corner.FR: 16, Corner.RL: 14, Corner.RR: 14}
    pwr = PowerStatus(ignition_on=True)

    # Establish valid baseline speed = 60 km/h
    sup.evaluate(
        now_ms=1000, imu=IMUReading(gx=0.0, gy=0.0, gz=1.0, timestamp_ms=1000),
        gps=GPSReading(speed_kph=60.0, has_fix=True, satellites=10, timestamp_ms=1000),
        axles=axles, commanded_clicks=cmds, power=pwr,
    )

    # 1-tick 5.5G kerb hit + GPS multipath jump 60 -> 280 km/h in 20ms
    d = sup.evaluate(
        now_ms=1020,
        imu=IMUReading(gx=-0.4, gy=5.5, gz=1.0, timestamp_ms=1020, valid=True),
        gps=GPSReading(speed_kph=280.0, has_fix=True, satellites=10, timestamp_ms=1020),
        axles={k: v.model_copy(update={"last_ack_ms": 1020}) for k, v in axles.items()},
        commanded_clicks=cmds,
        power=pwr,
    )
    # 1-tick kerb spike must NOT trip IMU_FAULT or dump damping!
    assert d.force_static is False
    assert not any(a.code == "IMU_FAULT" for a in sup.active_alerts)
    # GPS multipath spike MUST be rejected!
    assert d.use_gps_speed is False

    # Ignition-off while moving at 100 km/h defers OS shutdown!
    d_ign = sup.evaluate(
        now_ms=2500,
        imu=IMUReading(gx=0.0, gy=0.0, gz=1.0, timestamp_ms=2500),
        gps=GPSReading(speed_kph=100.0, has_fix=True, satellites=10, timestamp_ms=2500),
        axles={k: v.model_copy(update={"last_ack_ms": 2500}) for k, v in axles.items()},
        commanded_clicks=cmds,
        power=PowerStatus(ignition_on=False, shutdown_pending=True, shutdown_remaining_sec=0.0),
    )
    assert d_ign.should_shutdown is False
    assert d_ign.force_static is True
    assert any(a.code == "IGNITION_SENSE_LOST_IN_MOTION" for a in sup.active_alerts)


def test_continuous_deadband_chicane_release_and_high_speed_braking_balance() -> None:
    # Continuous deadband has zero step discontinuity at threshold
    assert apply_deadband(0.08, 0.08) == 0.0
    assert apply_deadband(0.081, 0.08) == pytest.approx(0.001, abs=1e-6)

    profile = SuspensionProfile(usable_min_click=4, usable_max_click=20)
    pm = PresetManager(profile, active_preset="track", adaptive_enabled=True)
    engine = DampingControlEngine(pm, hold_time_sec=0.5, release_rate_clicks_per_sec=10.0)
    gps_fast = GPSReading(speed_kph=200.0, has_fix=True, timestamp_ms=1000)

    # Settle at 200 km/h threshold braking (-1.2G) -> rear speed gain attenuated so rear doesn't match front 20:20!
    for i in range(60):
        out = engine.step(IMUReading(gx=-1.2, gy=0.0, timestamp_ms=1000 + i * 20), gps_fast, dt=0.02)
    assert out.corners[Corner.FL].cmd_click == 20
    assert out.corners[Corner.RL].cmd_click <= 16  # Preserves F/R braking bias!

    # Chicane Left (+1.0G) -> Right (-1.0G): FR/RR hold is released immediately upon sign reversal!
    for i in range(25):
        out = engine.step(IMUReading(gx=0.0, gy=1.0, timestamp_ms=3000 + i * 20), GPSReading(speed_kph=80.0, has_fix=True, timestamp_ms=3000), dt=0.02)
    assert out.corners[Corner.FR].cmd_click >= 19
    # Flip immediately to Right turn (-1.0G) for 0.3s (< 0.5s hold time!)
    for i in range(15):
        out = engine.step(IMUReading(gx=0.0, gy=-1.0, timestamp_ms=3600 + i * 20), GPSReading(speed_kph=80.0, has_fix=True, timestamp_ms=3600), dt=0.02)
    # Without sign-reversal release, FR would still be locked at 20; with release it decays immediately!
    assert out.corners[Corner.FR].envelope < 19.0


async def test_rpi_reboot_live_esp32_and_double_poweroff_nvs_recovery(tmp_path: Path) -> None:
    """Tests BOTH:
      1. RPi dies mid-corner -> ESP32 moves to fallback -> RPi reboots while ESP32 stays alive -> RPi adopts ESP32 state!
      2. RPi dies mid-corner -> ESP32 moves to fallback & saves 1-time NVS -> BOTH lose power -> next cold boot recovers from NVS with 0 desync!
    """
    db_path = tmp_path / "sync_state.sqlite3"
    front = VirtualAxleNode(AxleName.FRONT, host="127.0.0.1", port=0, rpi_timeout_sec=0.25)
    rear = VirtualAxleNode(AxleName.REAR, host="127.0.0.1", port=0, rpi_timeout_sec=0.25)
    await front.start()
    await rear.start()

    try:
        cfg = AppConfig(
            state_db_path=str(db_path),
            control_hz=50.0,
            watchdog=WatchdogConfig(axle_timeout_ms=250, shutdown_grace_sec=0.3),
        )
        # Session 1: Drive in Track mode (fallback F=16/16, R=14/14) to hard corner FL=20, RL=18
        rt1 = ActiveDampingRuntime(
            app_config=cfg,
            suspension=SuspensionProfile(usable_min_click=4, usable_max_click=20),
            actuator=ActuatorProfile(max_motor_rpm=150.0),
            mode="sim",
            initial_scenario="manual",
            external_virtual_axles={AxleName.FRONT: front, AxleName.REAR: rear},
        )
        await rt1.start()
        rt1.select_preset("track")
        rt1.set_manual_inputs(gx=-0.6, gy=-0.9, speed_kph=140.0)
        await _wait_until(
            lambda: rt1.latest_snapshot is not None
            and rt1.latest_snapshot.axles[AxleName.FRONT].configured
            and rt1.latest_snapshot.corners[Corner.FL].actual_click == 20
        )
        # Confirm ZERO flash writes occurred during normal driving!
        assert front.nvs_write_count == 0
        assert rear.nvs_write_count == 0

        # Crash RPi 1 suddenly (unclean stop!) while SQLite still holds FL=20
        rt1.flush_state(clean_shutdown=False)
        await rt1.stop(clean_shutdown=False)

        # Both ESP32s stay alive -> detect RPi timeout -> move to Track fallback (16/16, 14/14) & write 1-time NVS!
        await _wait_until(
            lambda: round(front._pos_left) == 16
            and round(rear._pos_left) == 14
            and front.nvs.valid is True
            and front.nvs.in_progress is False
            and front.nvs.left_click == 16
        )

        # ---- Scenario A: RPi reboots while ESP32s are STILL ALIVE ----
        rt2 = ActiveDampingRuntime(
            app_config=cfg,
            suspension=SuspensionProfile(usable_min_click=4, usable_max_click=20),
            actuator=ActuatorProfile(max_motor_rpm=150.0),
            mode="sim",
            initial_scenario="manual",
            external_virtual_axles={AxleName.FRONT: front, AxleName.REAR: rear},
        )
        await rt2.start()
        await _wait_until(
            lambda: rt2.latest_snapshot is not None
            and rt2.latest_snapshot.axles[AxleName.FRONT].online
            and rt2.latest_snapshot.axles[AxleName.FRONT].configured
            and rt2.persisted.last_confirmed_clicks[Corner.FL] == 16
        )
        assert round(front._pos_left) == 16  # Never overwritten by stale SQLite 20!

        # Drive back up to FL=20, crash RPi again, let ESP32 fallback to 16 & write NVS
        rt2.set_manual_inputs(gx=-0.6, gy=-0.9, speed_kph=140.0)
        await _wait_until(
            lambda: round(front._pos_left) == 20 and rt2.persisted.last_confirmed_clicks[Corner.FL] == 20
        )
        rt2.flush_state(clean_shutdown=False)
        await rt2.stop(clean_shutdown=False)

        await _wait_until(lambda: round(front._pos_left) == 16 and front.nvs.valid and not front.nvs.in_progress)

        # ---- Scenario B: NOW car powers OFF (ESP32s lose RAM too!), then cold boot next morning ----
        front.cut_power()
        rear.cut_power()
        front.restore_power()
        rear.restore_power()
        assert front.is_configured is False
        assert front.nvs.valid is True and front.nvs.left_click == 16

        # SQLite STILL has stale FL=20 from before crash!
        stale_db = StateStore(db_path).load_state(SuspensionProfile(usable_min_click=4, usable_max_click=20))
        assert stale_db.last_confirmed_clicks[Corner.FL] == 20

        rt3 = ActiveDampingRuntime(
            app_config=cfg,
            suspension=SuspensionProfile(usable_min_click=4, usable_max_click=20),
            actuator=ActuatorProfile(max_motor_rpm=150.0),
            mode="sim",
            initial_scenario="manual",
            external_virtual_axles={AxleName.FRONT: front, AxleName.REAR: rear},
        )
        await rt3.start()
        try:
            await _wait_until(
                lambda: rt3.latest_snapshot is not None
                and rt3.latest_snapshot.axles[AxleName.FRONT].configured
                and rt3.persisted.last_confirmed_clicks[Corner.FL] == 16
                and front.nvs.valid is False  # Cleared ONLY after RPi persisted!
            )
            assert round(front._pos_left) == 16
            assert any("RPI_CRASH_FALLBACK_RECOVERED" in a.code for a in rt3.health.alert_history)
        finally:
            await rt3.stop()
    finally:
        await front.stop()
        await rear.stop()


async def test_tightening_usable_bounds_slews_without_over_limit_deadlock(tmp_path: Path) -> None:
    cfg = AppConfig(
        state_db_path=str(tmp_path / "bounds.sqlite3"),
        control_hz=50.0,
        watchdog=WatchdogConfig(axle_timeout_ms=250),
    )
    rt = ActiveDampingRuntime(
        app_config=cfg,
        suspension=SuspensionProfile(usable_min_click=4, usable_max_click=20),
        actuator=ActuatorProfile(max_motor_rpm=120.0),
        mode="sim",
        ephemeral_udp_ports=True,
        initial_scenario="manual",
    )
    await rt.start()
    try:
        rt.select_preset("track")
        rt.set_manual_inputs(gx=-1.0, gy=0.0, speed_kph=120.0)
        await _wait_until(
            lambda: rt.latest_snapshot is not None
            and rt.latest_snapshot.axles[AxleName.FRONT].configured
            and rt.latest_snapshot.corners[Corner.FL].actual_click == 20
        )

        # Tighten usable_max from 20 -> 16 while FL is physically at 20: must slew cleanly without deadlock!
        rt.set_usable_bounds(4, 16)
        await _wait_until(
            lambda: rt.latest_snapshot is not None
            and rt.latest_snapshot.corners[Corner.FL].actual_click == 16
            and rt.latest_snapshot.failsafe_mode == "NORMAL"
            and not any(a.code == "ACTUATOR_OVER_LIMIT_FL" for a in rt.latest_snapshot.active_alerts)
        )
    finally:
        await rt.stop()


def test_hardware_mode_fails_fast_without_hal_and_physical_clicks_not_corrupted(tmp_path: Path) -> None:
    cfg = AppConfig(state_db_path=str(tmp_path / "hw.sqlite3"), sensor_source="none")
    with pytest.raises(NotImplementedError):
        ActiveDampingRuntime(app_config=cfg, suspension=SuspensionProfile(), actuator=ActuatorProfile(), mode="hardware")

    # Verify StateStore preserves physical click 24 even when usable_max=20!
    susp = SuspensionProfile(min_click=0, max_click=24, usable_min_click=4, usable_max_click=20)
    store = StateStore(tmp_path / "phys.sqlite3")
    store.save_state(
        PersistedState(
            profile_id=susp.profile_id,
            usable_min_click=4,
            usable_max_click=20,
            last_confirmed_clicks={Corner.FL: 24, Corner.FR: 20, Corner.RL: 14, Corner.RR: 14},
            updated_ms=100,
        )
    )
    reloaded = store.load_state(susp)
    assert reloaded.last_confirmed_clicks[Corner.FL] == 24  # Physical reality preserved!


async def test_all_sim_scenarios_run_full_cycle_with_zero_false_alerts() -> None:
    from active_damping.sim import ScenarioDriver, SimulatedGPS, SimulatedIMU, SimulatedSensorFaults

    for scen in ("track_lap", "hard_braking", "city_cruise", "rough_road"):
        driver = ScenarioDriver(scenario=scen)
        faults = SimulatedSensorFaults()
        imu = SimulatedIMU(driver, faults)
        gps = SimulatedGPS(driver, faults)
        sup = HealthSupervisor(WatchdogConfig())
        axles = {
            AxleName.FRONT: AxleStatus(axle=AxleName.FRONT, online=True, configured=True, lifecycle_state="RUNNING", last_ack_ms=1000, actual_left=16, actual_right=16),
            AxleName.REAR: AxleStatus(axle=AxleName.REAR, online=True, configured=True, lifecycle_state="RUNNING", last_ack_ms=1000, actual_left=14, actual_right=14),
        }
        cmds = {Corner.FL: 16, Corner.FR: 16, Corner.RL: 14, Corner.RR: 14}
        pwr = PowerStatus(ignition_on=True)

        # Full 32-second cycle (1600 ticks at 50 Hz, crossing loop wrap!) -> ZERO false alerts!
        for i in range(1600):
            t_ms = 1000 + i * 20
            sample = driver.advance(0.02)
            imu.push_sample(sample)
            gps.push_sample(sample)
            r_imu = await imu.read(t_ms)
            r_gps = await gps.read(t_ms)
            d = sup.evaluate(
                now_ms=t_ms,
                imu=r_imu,
                gps=r_gps,
                axles={k: v.model_copy(update={"last_ack_ms": t_ms}) for k, v in axles.items()},
                commanded_clicks=cmds,
                power=pwr,
                check_imu_flatline=True,
            )
            assert d.failsafe_mode == "NORMAL", f"False failsafe in {scen} at tick {i}: {sup.active_alerts}"


def test_advisory_alerts_dismiss_cleanly_while_calibration_and_live_faults_persist() -> None:
    sup = HealthSupervisor(WatchdogConfig())
    sup.on_dirty_boot_detected(1000)
    sup.on_nvs_fallback_recovered(AxleName.FRONT, 16, 16, uncertain=True, now_ms=1010)
    codes = {a.code for a in sup.active_alerts}
    assert {"UNCLEAN_RPI_SHUTDOWN", "RPI_CRASH_FALLBACK_RECOVERED_FRONT", "NEEDS_CALIBRATION_FRONT"} <= codes

    # Dismissing UNCLEAN_RPI_SHUTDOWN removes it from active banner while keeping it in history
    dirty = next(a for a in sup.active_alerts if a.code == "UNCLEAN_RPI_SHUTDOWN")
    assert sup.acknowledge(dirty.id, now_ms=1100) is True
    assert not any(a.code == "UNCLEAN_RPI_SHUTDOWN" for a in sup.active_alerts)
    assert any(a.code == "UNCLEAN_RPI_SHUTDOWN" and not a.active for a in sup.alert_history)

    # Acknowledge All dismisses RPI_CRASH_FALLBACK_RECOVERED_FRONT but keeps NEEDS_CALIBRATION_FRONT active!
    sup.acknowledge_all(now_ms=1200)
    remaining_codes = {a.code for a in sup.active_alerts}
    assert "RPI_CRASH_FALLBACK_RECOVERED_FRONT" not in remaining_codes
    assert "NEEDS_CALIBRATION_FRONT" in remaining_codes


async def test_overtravel_recovery_and_cold_boot_from_physical_24_no_deadlock(tmp_path: Path) -> None:
    """Verify FL at physical 24 recovers cleanly without deadlocking when overtravel clears OR after cold boot."""
    db_path = tmp_path / "cold24.sqlite3"
    susp = SuspensionProfile(min_click=0, max_click=24, usable_min_click=4, usable_max_click=20)
    StateStore(db_path).save_state(
        PersistedState(
            profile_id=susp.profile_id,
            active_preset="daily",
            adaptive_enabled=True,
            usable_min_click=4,
            usable_max_click=20,
            last_confirmed_clicks={Corner.FL: 24, Corner.FR: 20, Corner.RL: 6, Corner.RR: 6},
            clean_shutdown=True,
            updated_ms=100,
        )
    )
    cfg = AppConfig(
        state_db_path=str(db_path),
        control_hz=50.0,
        watchdog=WatchdogConfig(axle_timeout_ms=240),
    )
    rt = ActiveDampingRuntime(
        app_config=cfg,
        suspension=susp,
        actuator=ActuatorProfile(max_motor_rpm=150.0),
        mode="sim",
        ephemeral_udp_ports=True,
        initial_scenario="manual",
    )
    await rt.start()
    try:
        # 1. Cold boot from physical 24 slews smoothly back into [4..20] with zero deadlock!
        await _wait_until(
            lambda: rt.latest_snapshot is not None
            and rt.latest_snapshot.axles[AxleName.FRONT].configured
            and rt.latest_snapshot.corners[Corner.FL].actual_click <= 20
            and rt.latest_snapshot.failsafe_mode == "NORMAL"
            and rt.latest_snapshot.active_alerts == [],
            timeout_sec=3.0,
        )

        # 2. Trigger overtravel_fl -> stops at 24 (never 25), FR capped at 20 -> clear_all recovers cleanly!
        rt.inject_fault("overtravel_fl", True)
        await _wait_until(
            lambda: rt.latest_snapshot is not None
            and rt.latest_snapshot.corners[Corner.FL].actual_click == 24
            and rt.latest_snapshot.corners[Corner.FR].actual_click == 20
            and any(a.code == "ACTUATOR_OVER_LIMIT_FL" for a in rt.latest_snapshot.active_alerts)
            and any(a.code == "ASYMMETRIC_AXLE_FRONT" for a in rt.latest_snapshot.active_alerts),
            timeout_sec=3.0,
        )
        rt.inject_fault("clear_all", True)
        await _wait_until(
            lambda: rt.latest_snapshot is not None
            and rt.latest_snapshot.corners[Corner.FL].actual_click <= 20
            and rt.latest_snapshot.failsafe_mode == "NORMAL"
            and rt.latest_snapshot.active_alerts == [],
            timeout_sec=3.0,
        )
    finally:
        await rt.stop()
