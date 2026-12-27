"""Unified active suspension runtime orchestrating control, health, UDP comms, persistence, and simulation."""

from __future__ import annotations

import asyncio
import logging
from pathlib import Path
import time
from typing import Any

from active_damping.comms.udp_transport import UDPAxleTransport
from active_damping.control import DampingControlEngine, PresetManager
from active_damping.hal.base import GPSProvider, IMUProvider, PowerMonitor
from active_damping.hal.hardware import AlwaysOnPowerMonitor, GPIOPowerMonitor, RaceBoxMiniSProvider
from active_damping.health import HealthSupervisor
from active_damping.models import (
    ALL_CORNERS,
    AXLE_CORNERS,
    AxleName,
    ControlSnapshot,
    Corner,
    PersistedState,
)
from active_damping.profiles import (
    ActuatorProfile,
    AppConfig,
    SuspensionProfile,
    load_actuator_profile,
    load_app_config,
    load_suspension_profile,
)
from active_damping.sim import (
    AVAILABLE_SCENARIOS,
    ScenarioDriver,
    SimulatedGPS,
    SimulatedIMU,
    SimulatedPowerMonitor,
    SimulatedSensorFaults,
    SimulationRecorder,
    VirtualAxleNode,
)
from active_damping.storage import StateStore

logger = logging.getLogger(__name__)


class ActiveDampingRuntime:
    """Central service used by CLI, automated tests, and the FastAPI Web UI."""

    MAX_CONSECUTIVE_LOOP_ERRORS = 5

    def __init__(
        self,
        *,
        app_config: AppConfig,
        suspension: SuspensionProfile,
        actuator: ActuatorProfile,
        mode: str = "sim",
        ephemeral_udp_ports: bool = False,
        initial_scenario: str = "track_lap",
        use_virtual_axles: bool | None = None,
        external_virtual_axles: dict[AxleName, VirtualAxleNode] | None = None,
        racebox_provider: RaceBoxMiniSProvider | None = None,
        imu_provider: IMUProvider | None = None,
        gps_provider: GPSProvider | None = None,
        power_monitor: PowerMonitor | None = None,
    ) -> None:
        self.app_config = app_config
        self.suspension = suspension
        self.actuator = actuator
        self.mode = mode
        self._ephemeral_udp_ports = ephemeral_udp_ports
        self._external_virtual_axles = external_virtual_axles
        self._use_virtual_axles = (mode == "sim") if use_virtual_axles is None else bool(use_virtual_axles)

        self.store = StateStore(app_config.state_db_path)
        self.persisted: PersistedState = self.store.load_state(suspension)
        self._prev_dirty_shutdown: bool = not self.persisted.clean_shutdown

        self.presets = PresetManager(
            profile=suspension,
            active_preset=self.persisted.active_preset,
            adaptive_enabled=self.persisted.adaptive_enabled,
            trims=self.persisted.corner_trims,
            usable_min_click=self.persisted.usable_min_click,
            usable_max_click=self.persisted.usable_max_click,
        )
        self.engine = DampingControlEngine(self.presets)
        self.health = HealthSupervisor(app_config.watchdog)

        # Simulation helpers (active in sim mode only; never silently used in hardware mode)
        self.scenario_driver = ScenarioDriver(scenario=initial_scenario)
        self.sensor_faults = SimulatedSensorFaults()
        self.racebox: RaceBoxMiniSProvider | None = None
        self._owns_racebox: bool = False

        if mode == "hardware":
            if imu_provider is not None and gps_provider is not None:
                self.imu: IMUProvider = imu_provider
                self.gps: GPSProvider = gps_provider
            elif racebox_provider is not None:
                self.racebox = racebox_provider
                self.imu = racebox_provider.imu_provider
                self.gps = racebox_provider.gps_provider
            elif app_config.sensor_source == "racebox":
                self.racebox = RaceBoxMiniSProvider(app_config.racebox, now_ms_fn=self._now_ms)
                self._owns_racebox = True
                self.imu = self.racebox.imu_provider
                self.gps = self.racebox.gps_provider
            else:
                raise NotImplementedError(
                    f"Unsupported hardware sensor_source='{app_config.sensor_source}'. "
                    "Configure sensor_source = 'racebox' or inject hardware IMU/GPS providers."
                )

            if power_monitor is not None:
                self.power: PowerMonitor = power_monitor
            elif app_config.power.source == "gpio":
                self.power = GPIOPowerMonitor(
                    gpio_pin=app_config.power.ignition_gpio_pin,
                    active_low=app_config.power.active_low,
                    grace_sec=app_config.watchdog.shutdown_grace_sec,
                    allow_os_shutdown=app_config.power.allow_os_shutdown,
                )
            else:
                self.power = AlwaysOnPowerMonitor()
        else:
            self.imu = imu_provider or SimulatedIMU(self.scenario_driver, self.sensor_faults)
            self.gps = gps_provider or SimulatedGPS(self.scenario_driver, self.sensor_faults)
            self.power = power_monitor or SimulatedPowerMonitor(grace_sec=app_config.watchdog.shutdown_grace_sec)

        self.recorder = SimulationRecorder(max_series_points=600, series_stride=2)
        self.recorder.reset(
            scenario=("racebox" if mode == "hardware" else initial_scenario),
            active_preset=self.presets.active_preset_name,
        )

        self.virtual_axles: dict[AxleName, VirtualAxleNode] = {}
        self._owns_virtual_axles: bool = external_virtual_axles is None and self._use_virtual_axles
        self.transport: UDPAxleTransport | None = None

        self._running = False
        self._sim_paused = False
        self._rpi_blackout = False
        self._loop_task: asyncio.Task[None] | None = None
        self._last_cmd_clicks: dict[Corner, int] = dict(self.persisted.last_confirmed_clicks)
        self._last_persist_ms: int = 0
        self._dirty_persist: bool = False
        self._tick_count: int = 0
        self._consecutive_errors: int = 0
        self.latest_snapshot: ControlSnapshot | None = None
        self._subscribers: set[asyncio.Queue[ControlSnapshot]] = set()
        self._logged_alert_states: dict[str, int | None] = {}

    @classmethod
    def from_config_files(
        cls,
        config_path: str | Path = "config/app_config.toml",
        *,
        mode: str = "sim",
        ephemeral_udp_ports: bool = False,
        initial_scenario: str = "track_lap",
        use_virtual_axles: bool | None = None,
        racebox_address: str | None = None,
        state_db_override: str | Path | None = None,
    ) -> ActiveDampingRuntime:
        app_cfg = load_app_config(config_path)
        if state_db_override is not None:
            app_cfg.state_db_path = str(state_db_override)
        if racebox_address is not None:
            app_cfg.racebox.device_address = racebox_address
        susp = load_suspension_profile(app_cfg.suspension_profile)
        act = load_actuator_profile(app_cfg.actuator_profile)
        return cls(
            app_config=app_cfg,
            suspension=susp,
            actuator=act,
            mode=mode,
            ephemeral_udp_ports=ephemeral_udp_ports,
            initial_scenario=initial_scenario,
            use_virtual_axles=use_virtual_axles,
        )

    @staticmethod
    def _now_ms() -> int:
        return int(time.monotonic() * 1000)

    def _get_persisted_axle_clicks(self, axle: AxleName) -> tuple[int, int]:
        left_c, right_c = AXLE_CORNERS[axle]
        return (
            self.persisted.last_confirmed_clicks[left_c],
            self.persisted.last_confirmed_clicks[right_c],
        )

    def _on_live_position(self, axle: AxleName, left_click: int, right_click: int, _now_ms: int) -> None:
        """Immediately capture authoritative live positions on every RUNNING ACK."""
        left_c, right_c = AXLE_CORNERS[axle]
        clamped_l = self.suspension.clamp_click(
            left_click, low=self.suspension.min_click, high=self.suspension.max_click
        )
        clamped_r = self.suspension.clamp_click(
            right_click, low=self.suspension.min_click, high=self.suspension.max_click
        )
        if self.persisted.last_confirmed_clicks[left_c] != clamped_l:
            self.persisted.last_confirmed_clicks[left_c] = clamped_l
            self._dirty_persist = True
        if self.persisted.last_confirmed_clicks[right_c] != clamped_r:
            self.persisted.last_confirmed_clicks[right_c] = clamped_r
            self._dirty_persist = True

    def _on_nvs_position_recovered(
        self, axle: AxleName, left_click: int, right_click: int, uncertain: bool, now_ms: int
    ) -> None:
        """Adopt ESP32's post-crash NVS position as authoritative over stale SQLite and flush BEFORE clearing NVS."""
        left_c, right_c = AXLE_CORNERS[axle]
        self.persisted.last_confirmed_clicks[left_c] = self.suspension.clamp_click(
            left_click, low=self.suspension.min_click, high=self.suspension.max_click
        )
        self.persisted.last_confirmed_clicks[right_c] = self.suspension.clamp_click(
            right_click, low=self.suspension.min_click, high=self.suspension.max_click
        )
        if uncertain:
            self.persisted.needs_calibration[axle] = True
        self.flush_state(clean_shutdown=False)
        self.health.on_nvs_fallback_recovered(axle, left_click, right_click, uncertain, now_ms)

    def _on_axle_reboot(self, axle: AxleName, was_moving: bool, now_ms: int) -> None:
        if was_moving:
            self.persisted.needs_calibration[axle] = True
            self._dirty_persist = True
        self.health.on_axle_reboot(axle, was_moving, now_ms)

    async def start(self) -> None:
        if self._running:
            return

        now_ms = self._now_ms()
        if self._prev_dirty_shutdown:
            self.health.on_dirty_boot_detected(now_ms)
        for axle, needs_cal in self.persisted.needs_calibration.items():
            if needs_cal:
                self.health.on_axle_reboot(axle, was_moving=True, now_ms=now_ms)
                self.health.on_axle_resynced(axle, now_ms)

        # Mark session active (clean_shutdown=False until graceful stop/shutdown)
        self.flush_state(clean_shutdown=False)

        net = self.app_config.network
        if self._external_virtual_axles is not None:
            self.virtual_axles = dict(self._external_virtual_axles)
            endpoints = {
                AxleName.FRONT: (self.virtual_axles[AxleName.FRONT].host, self.virtual_axles[AxleName.FRONT].bound_port),
                AxleName.REAR: (self.virtual_axles[AxleName.REAR].host, self.virtual_axles[AxleName.REAR].bound_port),
            }
        elif self._use_virtual_axles:
            front_port = 0 if self._ephemeral_udp_ports else net.front_port
            rear_port = 0 if self._ephemeral_udp_ports else net.rear_port
            front_node = VirtualAxleNode(AxleName.FRONT, host="127.0.0.1", port=front_port)
            rear_node = VirtualAxleNode(AxleName.REAR, host="127.0.0.1", port=rear_port)
            bound_front = await front_node.start()
            bound_rear = await rear_node.start()
            self.virtual_axles = {
                AxleName.FRONT: front_node,
                AxleName.REAR: rear_node,
            }
            endpoints = {
                AxleName.FRONT: ("127.0.0.1", bound_front),
                AxleName.REAR: ("127.0.0.1", bound_rear),
            }
        else:
            endpoints = {
                AxleName.FRONT: (net.front_host, net.front_port),
                AxleName.REAR: (net.rear_host, net.rear_port),
            }

        if self.racebox is not None and self._owns_racebox:
            await self.racebox.start()

        self.transport = UDPAxleTransport(
            endpoints=endpoints,
            suspension=self.suspension,
            actuator=self.actuator,
            watchdog=self.app_config.watchdog,
            get_persisted_axle_clicks=self._get_persisted_axle_clicks,
            on_axle_reboot=self._on_axle_reboot,
            on_axle_resynced=self.health.on_axle_resynced,
            on_live_position=self._on_live_position,
            on_nvs_position_recovered=self._on_nvs_position_recovered,
            now_ms_fn=self._now_ms,
        )
        await self.transport.start()

        # Bootstrap discovery ping (never sends MoveCommand until ESP32 replies with live state!)
        await self.transport.send_ping(AxleName.FRONT, now_ms)
        await self.transport.send_ping(AxleName.REAR, now_ms)

        self._running = True
        self._sim_paused = False
        self._consecutive_errors = 0
        self._loop_task = asyncio.create_task(self._control_loop())

    async def stop(self, *, clean_shutdown: bool = True) -> None:
        self._running = False
        if self._loop_task is not None:
            self._loop_task.cancel()
            try:
                await self._loop_task
            except asyncio.CancelledError:
                pass
            self._loop_task = None
        self.flush_state(clean_shutdown=clean_shutdown)
        if self.racebox is not None and self._owns_racebox:
            await self.racebox.stop()
        if self.transport is not None:
            await self.transport.stop()
            self.transport = None
        if self._owns_virtual_axles:
            for node in self.virtual_axles.values():
                await node.stop()
        self.virtual_axles.clear()

    # ---- Persistence ----

    def flush_state(self, *, clean_shutdown: bool = False) -> None:
        """Persist state atomically. CRITICAL: last_confirmed_clicks clamped ONLY to physical [0..24] bounds!"""
        self.persisted = PersistedState(
            profile_id=self.suspension.profile_id,
            active_preset=self.presets.active_preset_name,
            adaptive_enabled=self.presets.adaptive_enabled,
            usable_min_click=self.presets.usable_min_click,
            usable_max_click=self.presets.usable_max_click,
            corner_trims=self.presets.trims,
            last_confirmed_clicks={
                c: self.suspension.clamp_click(
                    v,
                    low=self.suspension.min_click,
                    high=self.suspension.max_click,
                )
                for c, v in self.persisted.last_confirmed_clicks.items()
            },
            clean_shutdown=clean_shutdown,
            needs_calibration=dict(self.persisted.needs_calibration),
            updated_ms=self._now_ms(),
        )
        self.store.save_state(self.persisted)
        self._last_persist_ms = self.persisted.updated_ms
        self._dirty_persist = False

    def _is_under_dynamic_load(self) -> bool:
        if self.latest_snapshot is None:
            return False
        s = self.latest_snapshot
        return abs(s.imu_filtered_gx) > 0.20 or abs(s.imu_filtered_gy) > 0.20

    # ---- Control & Setup Commands (used by UI / API / Knob) ----

    def select_preset(self, preset_name: str) -> None:
        self.presets.select_preset(preset_name)
        if self._is_under_dynamic_load():
            self.engine.release_all_holds()
        else:
            self.engine.snap_to_base()
        self.flush_state(clean_shutdown=False)

    def set_adaptive(self, enabled: bool) -> None:
        self.presets.set_adaptive(enabled)
        if not enabled:
            if self._is_under_dynamic_load():
                self.engine.release_all_holds()
            else:
                self.engine.snap_to_base()
        self.flush_state(clean_shutdown=False)

    def adjust_corner(self, corner: Corner, delta: int) -> int:
        new_base = self.presets.adjust_corner(corner, delta)
        if self._is_under_dynamic_load():
            self.engine.release_all_holds()
        else:
            self.engine.snap_to_base()
        self.flush_state(clean_shutdown=False)
        return new_base

    def reset_trims(self) -> None:
        self.presets.reset_trims()
        if self._is_under_dynamic_load():
            self.engine.release_all_holds()
        else:
            self.engine.snap_to_base()
        self.flush_state(clean_shutdown=False)

    def set_usable_bounds(self, usable_min: int, usable_max: int) -> tuple[int, int]:
        bounds = self.presets.set_usable_bounds(usable_min, usable_max)
        self.health.notify_bounds_changed(self._now_ms())
        self.engine.sync_bounds()
        self.flush_state(clean_shutdown=False)
        return bounds

    def reset_usable_bounds(self) -> tuple[int, int]:
        bounds = self.presets.reset_usable_bounds()
        self.health.notify_bounds_changed(self._now_ms())
        self.engine.sync_bounds()
        self.flush_state(clean_shutdown=False)
        return bounds

    def reset_faults(self) -> int:
        now_ms = self._now_ms()
        self.health.notify_bounds_changed(now_ms)
        return self.health.reset_latched_faults(now_ms)

    def acknowledge_alert(self, alert_id: str) -> bool:
        return self.health.acknowledge(alert_id, self._now_ms())

    def acknowledge_all_alerts(self) -> int:
        return self.health.acknowledge_all(self._now_ms())

    def mark_axle_calibrated(self, axle: AxleName) -> None:
        self.persisted.needs_calibration[axle] = False
        if self.transport is not None:
            self.transport.clear_calibration_flag(axle)
        self.health.clear_calibration_warning(axle, self._now_ms())
        self.flush_state(clean_shutdown=False)

    # ---- Simulation & Fault Injection Commands ----

    def set_scenario(self, scenario: str, *, reset_recorder: bool = True) -> None:
        self.scenario_driver.set_scenario(scenario)
        self.engine.reset_filters()
        self.health.reset_gps_slew()
        if reset_recorder:
            self.recorder.reset(scenario=scenario, active_preset=self.presets.active_preset_name)

    def set_manual_inputs(
        self,
        *,
        gx: float | None = None,
        gy: float | None = None,
        speed_kph: float | None = None,
    ) -> None:
        if self.scenario_driver.scenario != "manual":
            self.scenario_driver.set_scenario("manual")
        if speed_kph is not None:
            self.health.reset_gps_slew()
        self.scenario_driver.set_manual(gx=gx, gy=gy, speed_kph=speed_kph)

    def set_sim_paused(self, paused: bool) -> None:
        self._sim_paused = bool(paused)

    def reset_simulation_run(self) -> None:
        self.scenario_driver.sim_time_sec = 0.0
        self.recorder.reset(
            scenario=("racebox_ble" if self.mode == "hardware" else self.scenario_driver.scenario),
            active_preset=self.presets.active_preset_name,
        )

    def inject_fault(self, action: str, value: Any = True) -> dict[str, Any]:
        """Unified fault-injection entrypoint for tests and Web UI."""
        now_ms = self._now_ms()
        sim_t = self.scenario_driver.sim_time_sec

        if action == "front_power":
            node = self.virtual_axles[AxleName.FRONT]
            if value:
                node.restore_power()
            else:
                node.cut_power()
        elif action == "rear_power":
            node = self.virtual_axles[AxleName.REAR]
            if value:
                node.restore_power()
            else:
                node.cut_power()
        elif action == "rear_reboot":
            self.virtual_axles[AxleName.REAR].reboot()
        elif action == "front_reboot":
            self.virtual_axles[AxleName.FRONT].reboot()
        elif action == "imu_freeze":
            self.sensor_faults.imu_frozen = bool(value)
        elif action == "imu_spike":
            self.sensor_faults.imu_spike = bool(value)
        elif action == "gps_drop":
            self.sensor_faults.gps_no_fix = bool(value)
        elif action == "jam_fl":
            self.virtual_axles[AxleName.FRONT].faults.jam_left = bool(value)
        elif action == "jam_fr":
            self.virtual_axles[AxleName.FRONT].faults.jam_right = bool(value)
        elif action == "jam_rl":
            self.virtual_axles[AxleName.REAR].faults.jam_left = bool(value)
        elif action == "jam_rr":
            self.virtual_axles[AxleName.REAR].faults.jam_right = bool(value)
        elif action == "overtravel_fl":
            self.virtual_axles[AxleName.FRONT].faults.overtravel_left = bool(value)
            if not value:
                self.virtual_axles[AxleName.FRONT]._driver_disabled_left = False
                self.health.notify_bounds_changed(now_ms)
        elif action == "rpi_blackout":
            self._rpi_blackout = bool(value)
        elif action == "rear_packet_drop":
            self.virtual_axles[AxleName.REAR].faults.packet_drop_rate = max(0.0, min(1.0, float(value)))
        elif action == "rear_weak_wifi":
            self.virtual_axles[AxleName.REAR].faults.weak_wifi = bool(value)
        elif action == "rear_overtemp":
            self.virtual_axles[AxleName.REAR].faults.overtemp = bool(value)
        elif action == "ignition_off":
            grace = float(value) if isinstance(value, (int, float)) and not isinstance(value, bool) else None
            self.power.trigger_ignition_off(now_ms, grace_sec=grace)
        elif action == "ignition_on":
            self.power.restore_ignition()
            self._sim_paused = False
        elif action == "clear_all":
            self.sensor_faults.imu_frozen = False
            self.sensor_faults.imu_spike = False
            self.sensor_faults.gps_no_fix = False
            self.power.restore_ignition()
            self._sim_paused = False
            self._rpi_blackout = False
            self.health.notify_bounds_changed(now_ms)
            self.health.reset_latched_faults(now_ms)
            for axle in AxleName:
                self.persisted.needs_calibration[axle] = False
                if self.transport is not None:
                    self.transport.clear_calibration_flag(axle)
                self.health.clear_calibration_warning(axle, now_ms)
            for node in self.virtual_axles.values():
                node.restore_power()
                node.faults.packet_drop_rate = 0.0
                node.faults.jam_left = False
                node.faults.jam_right = False
                node.faults.overtravel_left = False
                node._driver_disabled_left = False
                node.faults.weak_wifi = False
                node.faults.overtemp = False
                node.faults.low_voltage = False
        else:
            raise ValueError(f"Unknown fault action: {action}")

        self.recorder.record_custom_event(
            sim_time_sec=sim_t,
            timestamp_ms=now_ms,
            event_type="FAULT_INJECTED",
            code=action.upper(),
            severity="INFO",
            message=f"Simulation fault action '{action}' -> {value}",
        )
        return self.fault_state()

    def fault_state(self) -> dict[str, Any]:
        front = self.virtual_axles.get(AxleName.FRONT)
        rear = self.virtual_axles.get(AxleName.REAR)
        return {
            "front_power": front.faults.powered_on if front else True,
            "rear_power": rear.faults.powered_on if rear else True,
            "imu_freeze": self.sensor_faults.imu_frozen,
            "imu_spike": self.sensor_faults.imu_spike,
            "gps_drop": self.sensor_faults.gps_no_fix,
            "jam_fl": front.faults.jam_left if front else False,
            "jam_fr": front.faults.jam_right if front else False,
            "jam_rl": rear.faults.jam_left if rear else False,
            "jam_rr": rear.faults.jam_right if rear else False,
            "overtravel_fl": front.faults.overtravel_left if front else False,
            "rpi_blackout": self._rpi_blackout,
            "rear_packet_drop": rear.faults.packet_drop_rate if rear else 0.0,
            "rear_weak_wifi": rear.faults.weak_wifi if rear else False,
            "rear_overtemp": rear.faults.overtemp if rear else False,
            "ignition_on": getattr(self.power, "ignition_on", True),
            "shutdown_executed": getattr(self.power, "shutdown_executed", False),
        }

    # ---- Pub/Sub for WebSocket UI ----

    def subscribe(self) -> asyncio.Queue[ControlSnapshot]:
        q: asyncio.Queue[ControlSnapshot] = asyncio.Queue(maxsize=4)
        self._subscribers.add(q)
        return q

    def unsubscribe(self, q: asyncio.Queue[ControlSnapshot]) -> None:
        self._subscribers.discard(q)

    def _broadcast(self, snap: ControlSnapshot) -> None:
        for q in list(self._subscribers):
            if q.full():
                try:
                    q.get_nowait()
                except asyncio.QueueEmpty:
                    pass
            try:
                q.put_nowait(snap)
            except asyncio.QueueFull:
                pass

    # ---- Main 50 Hz Control Loop (with Exception Circuit Breaker) ----

    async def _control_loop(self) -> None:
        nominal_dt = 1.0 / self.app_config.control_hz
        last_t = time.monotonic()
        while self._running:
            loop_start = time.monotonic()
            actual_dt = max(0.005, min(0.1, loop_start - last_t))
            last_t = loop_start
            try:
                await self._step_once(actual_dt)
                self._consecutive_errors = 0
            except Exception:
                self._consecutive_errors += 1
                logger.exception(
                    "Error in control loop tick (%d/%d)",
                    self._consecutive_errors,
                    self.MAX_CONSECUTIVE_LOOP_ERRORS,
                )
                if self._consecutive_errors >= self.MAX_CONSECUTIVE_LOOP_ERRORS:
                    logger.critical("Control loop circuit breaker tripped — halting UDP so ESP32s enter preset fallback!")
                    self._rpi_blackout = True
                    await asyncio.sleep(0.25)
                    continue
            elapsed = time.monotonic() - loop_start
            sleep_for = max(0.001, nominal_dt - elapsed)
            await asyncio.sleep(sleep_for)

    async def _step_once(self, dt: float) -> ControlSnapshot:
        assert self.transport is not None
        now_ms = self._now_ms()
        self._tick_count += 1

        if self.mode == "sim" and not self._sim_paused:
            sample = self.scenario_driver.advance(dt)
            self.imu.push_sample(sample)
            self.gps.push_sample(sample)

        imu_reading = await self.imu.read(now_ms)
        gps_reading = await self.gps.read(now_ms)
        power_status = await self.power.read(now_ms)

        front_st = self.transport.get_status(AxleName.FRONT)
        rear_st = self.transport.get_status(AxleName.REAR)
        axles = {AxleName.FRONT: front_st, AxleName.REAR: rear_st}

        # Evaluate health & fail-safe directives
        directives = self.health.evaluate(
            now_ms=now_ms,
            imu=imu_reading,
            gps=gps_reading,
            axles=axles,
            commanded_clicks=self._last_cmd_clicks,
            power=power_status,
            usable_bounds=(self.presets.usable_min_click, self.presets.usable_max_click),
            persisted_clicks=self.persisted.last_confirmed_clicks,
            check_imu_flatline=(self.mode == "hardware" or self.scenario_driver.scenario != "manual"),
        )

        # Only use live ESP32 clicks when online AND configured (RUNNING); never display unconfigured 0!
        v_front = self.virtual_axles.get(AxleName.FRONT)
        v_rear = self.virtual_axles.get(AxleName.REAR)
        front_ready = front_st.online and front_st.configured
        rear_ready = rear_st.online and rear_st.configured

        actual_map = {
            Corner.FL: (
                front_st.actual_left
                if front_ready
                else (
                    int(round(v_front._pos_left))
                    if (self._rpi_blackout and v_front and v_front.faults.powered_on)
                    else self.persisted.last_confirmed_clicks[Corner.FL]
                )
            ),
            Corner.FR: (
                front_st.actual_right
                if front_ready
                else (
                    int(round(v_front._pos_right))
                    if (self._rpi_blackout and v_front and v_front.faults.powered_on)
                    else self.persisted.last_confirmed_clicks[Corner.FR]
                )
            ),
            Corner.RL: (
                rear_st.actual_left
                if rear_ready
                else (
                    int(round(v_rear._pos_left))
                    if (self._rpi_blackout and v_rear and v_rear.faults.powered_on)
                    else self.persisted.last_confirmed_clicks[Corner.RL]
                )
            ),
            Corner.RR: (
                rear_st.actual_right
                if rear_ready
                else (
                    int(round(v_rear._pos_right))
                    if (self._rpi_blackout and v_rear and v_rear.faults.powered_on)
                    else self.persisted.last_confirmed_clicks[Corner.RR]
                )
            ),
        }
        moving_map = {
            Corner.FL: front_st.moving_left if front_ready else False,
            Corner.FR: front_st.moving_right if front_ready else False,
            Corner.RL: rear_st.moving_left if rear_ready else False,
            Corner.RR: rear_st.moving_right if rear_ready else False,
        }

        eng_out = self.engine.step(
            imu=imu_reading,
            gps=gps_reading,
            dt=dt,
            actual_clicks=actual_map,
            moving_flags=moving_map,
            force_static=directives.force_static,
            use_gps_speed=directives.use_gps_speed,
            locked_corners=directives.locked_corners,
            faulted_corners=directives.faulted_corner_positions,
            smooth_static_transition=(
                (self.mode == "hardware" or self.scenario_driver.scenario != "manual")
                and not directives.faulted_corner_positions
                and power_status.ignition_on
            ),
        )

        self._last_cmd_clicks = {c: eng_out.corners[c].cmd_click for c in ALL_CORNERS}
        eff_bases = self.presets.all_effective_base_clicks()

        # CRITICAL SAFETY: During fault balancing, send balanced static targets as fallback
        # so a subsequent RPi blackout never creates a 10+ click L/R split!
        if directives.faulted_corner_positions:
            fb_map = {c: eng_out.corners[c].cmd_click for c in ALL_CORNERS}
        else:
            fb_map = eff_bases

        if not self._rpi_blackout:
            await self.transport.send_move(
                AxleName.FRONT,
                eng_out.corners[Corner.FL].cmd_click,
                eng_out.corners[Corner.FR].cmd_click,
                now_ms,
                fallback_left=fb_map[Corner.FL],
                fallback_right=fb_map[Corner.FR],
            )
            await self.transport.send_move(
                AxleName.REAR,
                eng_out.corners[Corner.RL].cmd_click,
                eng_out.corners[Corner.RR].cmd_click,
                now_ms,
                fallback_left=fb_map[Corner.RL],
                fallback_right=fb_map[Corner.RR],
            )

        # Debounced state persistence (~1 Hz when dirty)
        if self._dirty_persist and (now_ms - self._last_persist_ms) >= 1000:
            self.flush_state(clean_shutdown=False)

        # Persist ALL alert state transitions into SQLite alert_log
        for alert in self.health.alert_history:
            prev_res = self._logged_alert_states.get(alert.id, -1)
            if prev_res != alert.resolved_ms:
                self.store.log_alert(alert)
                self._logged_alert_states[alert.id] = alert.resolved_ms

        # Handle graceful relayed RPi shutdown (after motors have settled during grace period)
        if directives.should_shutdown and not getattr(self.power, "shutdown_executed", False):
            self.flush_state(clean_shutdown=True)
            await self.power.execute_shutdown()
            self._sim_paused = True
            self.recorder.record_custom_event(
                sim_time_sec=self.scenario_driver.sim_time_sec,
                timestamp_ms=now_ms,
                event_type="SHUTDOWN",
                code="RPI_RELAY_SHUTDOWN",
                severity="INFO",
                message="State flushed atomically to disk (clean_shutdown=true); RPi relay shutdown completed.",
            )

        snap = ControlSnapshot(
            timestamp_ms=now_ms,
            sim_time_sec=round(self.scenario_driver.sim_time_sec, 3),
            profile_id=self.suspension.profile_id,
            min_click=self.suspension.min_click,
            max_click=self.suspension.max_click,
            usable_min_click=self.presets.usable_min_click,
            usable_max_click=self.presets.usable_max_click,
            active_preset=self.presets.active_preset_name,
            adaptive_requested=self.presets.adaptive_enabled,
            adaptive_effective=eng_out.adaptive_effective,
            failsafe_mode=directives.failsafe_mode,
            imu=imu_reading,
            imu_filtered_gx=eng_out.filtered_gx,
            imu_filtered_gy=eng_out.filtered_gy,
            gps=gps_reading,
            power=power_status,
            corners=eng_out.corners,
            axles=axles,
            active_alerts=self.health.active_alerts,
            scenario=("racebox_ble" if self.mode == "hardware" else self.scenario_driver.scenario),
            sim_running=not self._sim_paused,
        )
        self.latest_snapshot = snap

        if not self._sim_paused:
            self.recorder.record(snap)

        # Broadcast to WebSocket UI at ~16 Hz
        if self._tick_count % 3 == 0:
            self._broadcast(snap)

        return snap

    def metadata(self) -> dict[str, Any]:
        return {
            "mode": self.mode,
            "sensor_source": self.app_config.sensor_source if self.mode == "hardware" else "sim",
            "virtual_axles": self._use_virtual_axles,
            "suspension_profile": self.suspension.model_dump(),
            "actuator_profile": self.actuator.model_dump(),
            "scenarios": AVAILABLE_SCENARIOS,
            "faults": self.fault_state(),
        }
