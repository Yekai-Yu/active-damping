"""Phase 4 tests: RaceBox Mini S 25 Hz BLE binary protocol, fragmented reassembly, failsafe & tilt prompt."""

from __future__ import annotations

import asyncio
from pathlib import Path

import pytest

from active_damping.hal.hardware import (
    RaceBoxMiniSProvider,
    RaceBoxStreamParser,
    build_racebox_data_packet,
)
from active_damping.health import HealthSupervisor
from active_damping.models import AxleName, AxleStatus, Corner, GPSReading, IMUReading, PowerStatus
from active_damping.profiles import (
    ActuatorProfile,
    AppConfig,
    RaceBoxConfig,
    SuspensionProfile,
    WatchdogConfig,
)
from active_damping.runtime import ActiveDampingRuntime


async def _wait_until(predicate, timeout_sec: float = 3.0, poll_sec: float = 0.025) -> None:
    deadline = asyncio.get_running_loop().time() + timeout_sec
    while asyncio.get_running_loop().time() < deadline:
        if predicate():
            return
        await asyncio.sleep(poll_sec)
    raise AssertionError("Timed out waiting for condition")


def test_racebox_binary_packet_roundtrip_fragmented_and_corrupt_recovery() -> None:
    pkt1 = build_racebox_data_packet(
        gx=-0.95,
        gy=0.82,
        gz=1.01,
        speed_kph=144.0,
        fix_status=3,
        fix_valid=True,
        satellites=14,
        battery_pct=87,
        charging=True,
        itow_ms=123456,
    )
    pkt2 = build_racebox_data_packet(
        gx=0.45,
        gy=-0.60,
        gz=0.99,
        speed_kph=90.0,
        fix_status=3,
        fix_valid=True,
        satellites=13,
        battery_pct=86,
        charging=False,
        itow_ms=123496,
    )
    assert len(pkt1) == 88

    # Corrupt a copy of pkt1 (flip 1 payload byte -> checksum mismatch must be rejected!)
    bad_pkt = bytearray(pkt1)
    bad_pkt[70] ^= 0xFF

    stream = b"\x00\xFF\x12garbage" + bytes(bad_pkt) + pkt1 + pkt2
    parser = RaceBoxStreamParser()

    # Feed in 20-byte BLE MTU chunks (splits sync bytes, headers, and checksums across chunks!)
    decoded = []
    for i in range(0, len(stream), 20):
        decoded.extend(parser.feed(stream[i : i + 20], now_ms=1000 + i))

    assert parser.checksum_errors == 1
    assert parser.packets_decoded == 2
    assert len(decoded) == 2

    s1, s2 = decoded
    assert s1.gx == pytest.approx(-0.95, abs=0.002)
    assert s1.gy == pytest.approx(0.82, abs=0.002)
    assert s1.gz == pytest.approx(1.01, abs=0.002)
    assert s1.speed_kph == pytest.approx(144.0, abs=0.05)
    assert s1.fix_valid is True
    assert s1.satellites == 14
    assert s1.battery_pct == 87
    assert s1.charging is True

    assert s2.gx == pytest.approx(0.45, abs=0.002)
    assert s2.gy == pytest.approx(-0.60, abs=0.002)
    assert s2.speed_kph == pytest.approx(90.0, abs=0.05)
    assert s2.charging is False


def test_racebox_axis_orientation_flags() -> None:
    pkt = build_racebox_data_packet(gx=0.5, gy=-0.8, gz=1.0)
    parser = RaceBoxStreamParser(swap_xy=True, invert_gx=True, invert_gy=False)
    samples = parser.feed(pkt, now_ms=500)
    assert len(samples) == 1
    # Swapped: gx=-0.8, gy=0.5 -> invert_gx: gx=+0.8, gy=+0.5
    assert samples[0].gx == pytest.approx(0.8, abs=0.002)
    assert samples[0].gy == pytest.approx(0.5, abs=0.002)


async def test_known_racebox_cache_and_fallback_discovery(tmp_path: Path, monkeypatch) -> None:
    """Verify known RaceBox addresses are tried first and automatically fall back to BLE prefix discovery."""
    cache_path = tmp_path / "known_racebox.json"
    cfg = RaceBoxConfig(known_devices_path=str(cache_path), known_connect_timeout_sec=0.5, scan_timeout_sec=1.0)
    rb = RaceBoxMiniSProvider(cfg)
    rb.known_store.remember("AA:BB:CC:DD:EE:01", "RaceBox Mini Old")
    assert rb._candidate_known_addresses() == ["AA:BB:CC:DD:EE:01"]

    class _FakeDevice:
        def __init__(self, address: str, name: str) -> None:
            self.address = address
            self.name = name

    calls: list[tuple[str, str]] = []

    async def fake_find_by_addr(addr: str, timeout: float = 1.0):
        calls.append(("addr", addr))
        return None  # Old RaceBox not present!

    async def fake_find_by_filter(fn, timeout: float = 1.0):
        calls.append(("scan", "RaceBox Mini*"))
        cand = _FakeDevice("AA:BB:CC:DD:EE:02", "RaceBox Mini S 0000000002")
        return cand if fn(cand, None) else None

    import sys
    import types

    fake_bleak = types.SimpleNamespace(
        BleakScanner=types.SimpleNamespace(
            find_device_by_address=staticmethod(fake_find_by_addr),
            find_device_by_filter=staticmethod(fake_find_by_filter),
        )
    )
    monkeypatch.setitem(sys.modules, "bleak", fake_bleak)

    found = await rb._discover_device()
    assert found is not None
    assert found.address == "AA:BB:CC:DD:EE:02"
    assert calls == [("addr", "AA:BB:CC:DD:EE:01"), ("scan", "RaceBox Mini*")]

    # Remembering the newly discovered device promotes it to the top of known_racebox.json
    rb.known_store.remember(found.address, found.name)
    assert rb._candidate_known_addresses() == ["AA:BB:CC:DD:EE:02", "AA:BB:CC:DD:EE:01"]


def test_stationary_skewed_racebox_raises_calibration_advisory_and_dismisses() -> None:
    sup = HealthSupervisor(WatchdogConfig())
    axles = {
        AxleName.FRONT: AxleStatus(axle=AxleName.FRONT, online=True, configured=True, lifecycle_state="RUNNING", last_ack_ms=1000, actual_left=8, actual_right=8),
        AxleName.REAR: AxleStatus(axle=AxleName.REAR, online=True, configured=True, lifecycle_state="RUNNING", last_ack_ms=1000, actual_left=6, actual_right=6),
    }
    cmds = {Corner.FL: 8, Corner.FR: 8, Corner.RL: 6, Corner.RR: 6}
    pwr = PowerStatus(ignition_on=True)

    # Parked (0.0 km/h) with +0.25G resting tilt for 3.2 seconds -> prompts RaceBox calibration!
    for step in range(165):
        t = 1000 + step * 20
        d = sup.evaluate(
            now_ms=t,
            imu=IMUReading(gx=0.25, gy=0.01, gz=0.96, timestamp_ms=t, valid=True),
            gps=GPSReading(speed_kph=0.0, has_fix=True, satellites=11, timestamp_ms=t),
            axles={k: v.model_copy(update={"last_ack_ms": t}) for k, v in axles.items()},
            commanded_clicks=cmds,
            power=pwr,
        )
    # Advisory only: does NOT disable adaptive mode!
    assert d.failsafe_mode == "NORMAL"
    cal_alert = next((a for a in sup.active_alerts if a.code == "RACEBOX_CALIBRATION_CHECK"), None)
    assert cal_alert is not None
    assert "RaceBox app" in cal_alert.message

    # Dismissing removes it cleanly without re-raising immediately
    assert sup.acknowledge(cal_alert.id, now_ms=5000) is True
    assert not any(a.code == "RACEBOX_CALIBRATION_CHECK" for a in sup.active_alerts)

    # Leveling back to 0.00G resets dismissal latch so a future tilt can warn again
    sup.evaluate(
        now_ms=5100,
        imu=IMUReading(gx=0.01, gy=0.0, gz=1.0, timestamp_ms=5100, valid=True),
        gps=GPSReading(speed_kph=0.0, has_fix=True, satellites=11, timestamp_ms=5100),
        axles={k: v.model_copy(update={"last_ack_ms": 5100}) for k, v in axles.items()},
        commanded_clicks=cmds,
        power=pwr,
    )
    assert sup._resting_tilt_dismissed is False


async def test_hardware_mode_racebox_end_to_end_and_ble_dropout_static_failsafe(tmp_path: Path) -> None:
    """Verify real hardware-mode runtime with RaceBoxMiniSProvider:
      1. Streaming 25 Hz RaceBox packets drives live adaptive damping in NORMAL mode.
      2. Losing RaceBox BLE immediately reverts cleanly to static Daily/Track preset (FAILSAFE_STATIC).
      3. Reconnecting RaceBox BLE automatically recovers to NORMAL.
    """
    rb = RaceBoxMiniSProvider(RaceBoxConfig())
    cfg = AppConfig(
        state_db_path=str(tmp_path / "rb_hw.sqlite3"),
        control_hz=50.0,
        sensor_source="racebox",
        watchdog=WatchdogConfig(axle_timeout_ms=250, imu_timeout_ms=250),
    )
    rt = ActiveDampingRuntime(
        app_config=cfg,
        suspension=SuspensionProfile(usable_min_click=4, usable_max_click=20),
        actuator=ActuatorProfile(max_motor_rpm=150.0),
        mode="hardware",
        ephemeral_udp_ports=True,
        use_virtual_axles=True,
        racebox_provider=rb,
    )
    await rt.start()
    try:
        # Simulate RaceBox Mini S connected and streaming 25 Hz heavy braking (-0.95G at 120 km/h)
        rb.connected = True
        stop_feed = asyncio.Event()
        feed_active = True

        async def _feeder() -> None:
            i = 0
            while not stop_feed.is_set():
                if feed_active and rb.connected:
                    # Slight realistic 0.002G jitter so flatline detector stays happy
                    jitter = 0.002 if (i % 2 == 0) else -0.002
                    pkt = build_racebox_data_packet(
                        gx=-0.95 + jitter,
                        gy=0.0 + jitter,
                        gz=1.0,
                        speed_kph=120.0,
                        satellites=12,
                    )
                    rb.ingest_notification(pkt)
                    i += 1
                await asyncio.sleep(0.04)  # 25 Hz!

        feeder_task = asyncio.create_task(_feeder())
        try:
            # 1. Confirm NORMAL mode & braking anti-dive stiffening FL/FR >= 12 (Daily base = 8)
            await _wait_until(
                lambda: rt.latest_snapshot is not None
                and rt.latest_snapshot.failsafe_mode == "NORMAL"
                and rt.latest_snapshot.corners[Corner.FL].actual_click >= 12
                and rt.latest_snapshot.corners[Corner.FR].actual_click >= 12,
                timeout_sec=3.0,
            )

            # 2. Drop RaceBox BLE -> must immediately enter FAILSAFE_STATIC and revert to Daily base (8/8/6/6)!
            rb.mark_disconnected()
            await _wait_until(
                lambda: rt.latest_snapshot is not None
                and rt.latest_snapshot.failsafe_mode == "FAILSAFE_STATIC"
                and any(a.code == "IMU_FAULT" for a in rt.latest_snapshot.active_alerts)
                and rt.latest_snapshot.corners[Corner.FL].actual_click == 8
                and rt.latest_snapshot.corners[Corner.RL].actual_click == 6,
                timeout_sec=3.0,
            )

            # Switch to Track preset while RaceBox is disconnected -> reverts to Track static (16/16/14/14)!
            rt.select_preset("track")
            await _wait_until(
                lambda: rt.latest_snapshot is not None
                and rt.latest_snapshot.corners[Corner.FL].actual_click == 16
                and rt.latest_snapshot.corners[Corner.RL].actual_click == 14,
                timeout_sec=3.0,
            )

            # 3. Reconnect RaceBox BLE -> auto-recovers back to NORMAL and resumes adaptive damping!
            rb.connected = True
            await _wait_until(
                lambda: rt.latest_snapshot is not None
                and rt.latest_snapshot.failsafe_mode == "NORMAL"
                and rt.latest_snapshot.corners[Corner.FL].actual_click >= 19,
                timeout_sec=3.0,
            )
        finally:
            stop_feed.set()
            await feeder_task
    finally:
        await rt.stop()
