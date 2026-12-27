"""Health supervisor: fault detection, structured alerts, latched fail-safe degradation & recovery."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
import time

from active_damping.comms import axle_pb2
from active_damping.models.types import (
    ALL_CORNERS,
    AXLE_CORNERS,
    Alert,
    AlertSeverity,
    AxleName,
    AxleStatus,
    Corner,
    GPSReading,
    IMUReading,
    PowerStatus,
)
from active_damping.profiles.schemas import WatchdogConfig


@dataclass
class FailSafeDirectives:
    failsafe_mode: str = "NORMAL"  # NORMAL | DEGRADED_NO_GPS | FAILSAFE_STATIC | FAILSAFE_ACTUATOR_BALANCE | FAILSAFE_MULTI_FAULT | SHUTTING_DOWN
    force_static: bool = False
    use_gps_speed: bool = True
    locked_corners: set[Corner] = field(default_factory=set)
    faulted_corner_positions: dict[Corner, int] = field(default_factory=dict)
    should_shutdown: bool = False


class HealthSupervisor:
    """Monitors sensors, ESP32 axle health, actuator progress, and power state."""

    MAX_VALID_G = 5.0
    MAX_VALID_SPEED_KPH = 350.0
    MAX_SPEED_SLEW_KPH_PER_SEC = 100.0  # ~2.8G max plausible acceleration
    MAX_HISTORY = 200
    BOUNDS_GRACE_MS = 2500
    UNCONFIGURED_GRACE_MS = 800
    IMU_SPIKE_CONSECUTIVE_LIMIT = 3     # 60ms at 50Hz -> ignores single-tick kerb spikes
    IMU_FLATLINE_MS = 1500
    RESTING_TILT_OFFSET_G = 0.15
    RESTING_TILT_GZ_DEV = 0.25
    RESTING_TILT_DURATION_MS = 3000

    def __init__(self, watchdog: WatchdogConfig) -> None:
        self.watchdog = watchdog
        self._boot_tag = f"{int(time.time()) & 0xFFFF:04X}"
        self._active_by_code: dict[str, Alert] = {}
        self._history: list[Alert] = []
        self._counter = 0

        # Progress-based lag tracking + latched lag faults (prevents 25 Hz oscillation!)
        self._lag_start_ms: dict[Corner, int | None] = {c: None for c in ALL_CORNERS}
        self._last_actual_seen: dict[Corner, int | None] = {c: None for c in ALL_CORNERS}
        self._latched_lag_corners: dict[Corner, int] = {}

        # Grace windows & despike/flatline trackers
        self._bounds_changed_ms: int = -100_000
        self._over_limit_return_since_ms: dict[Corner, int | None] = {c: None for c in ALL_CORNERS}
        self._cal_cleared_ms: dict[AxleName, int] = {a: -100_000 for a in AxleName}
        self._unconfigured_since_ms: dict[AxleName, int | None] = {a: None for a in AxleName}
        self._gps_lost_since_ms: int | None = None
        self._last_valid_speed_kph: float | None = None
        self._last_valid_speed_ms: int | None = None
        self._imu_spike_streak: int = 0
        self._last_imu_tuple: tuple[float, float] | None = None
        self._imu_flatline_since_ms: int | None = None
        self._resting_tilt_since_ms: int | None = None
        self._resting_tilt_dismissed: bool = False

    @property
    def active_alerts(self) -> list[Alert]:
        severity_rank = {
            AlertSeverity.CRITICAL: 0,
            AlertSeverity.WARNING: 1,
            AlertSeverity.INFO: 2,
        }
        return sorted(
            self._active_by_code.values(),
            key=lambda a: (severity_rank[a.severity], -a.created_ms),
        )

    @property
    def alert_history(self) -> list[Alert]:
        return list(reversed(self._history))

    def _raise_alert(
        self,
        code: str,
        severity: AlertSeverity,
        component: str,
        message: str,
        now_ms: int,
    ) -> Alert:
        existing = self._active_by_code.get(code)
        if existing is not None:
            existing.message = message
            existing.severity = severity
            existing.updated_ms = now_ms
            return existing

        self._counter += 1
        alert = Alert(
            id=f"ALT-{self._boot_tag}-{self._counter:04d}",
            code=code,
            severity=severity,
            component=component,
            message=message,
            active=True,
            acknowledged=False,
            created_ms=now_ms,
            updated_ms=now_ms,
        )
        self._active_by_code[code] = alert
        self._history.append(alert)
        if len(self._history) > self.MAX_HISTORY:
            self._history = self._history[-self.MAX_HISTORY :]
        return alert

    def _resolve_alert(self, code: str, now_ms: int) -> Alert | None:
        existing = self._active_by_code.pop(code, None)
        if existing is not None:
            existing.active = False
            existing.resolved_ms = now_ms
            existing.updated_ms = now_ms
        return existing

    @staticmethod
    def _is_dismissible_advisory(code: str) -> bool:
        return (
            code == "UNCLEAN_RPI_SHUTDOWN"
            or code == "RACEBOX_CALIBRATION_CHECK"
            or code.startswith("RPI_CRASH_FALLBACK_RECOVERED_")
        )

    def acknowledge(self, alert_id: str, now_ms: int | None = None) -> bool:
        ts = now_ms if now_ms is not None else int(time.monotonic() * 1000)
        for alert in self._history:
            if alert.id == alert_id:
                alert.acknowledged = True
                if self._is_dismissible_advisory(alert.code):
                    if alert.code == "RACEBOX_CALIBRATION_CHECK":
                        self._resting_tilt_dismissed = True
                    self._resolve_alert(alert.code, ts)
                return True
        return False

    def acknowledge_all(self, now_ms: int | None = None) -> int:
        ts = now_ms if now_ms is not None else int(time.monotonic() * 1000)
        count = 0
        for code, alert in list(self._active_by_code.items()):
            if not alert.acknowledged:
                alert.acknowledged = True
                count += 1
            if self._is_dismissible_advisory(code):
                if code == "RACEBOX_CALIBRATION_CHECK":
                    self._resting_tilt_dismissed = True
                self._resolve_alert(code, ts)
        return count

    def notify_bounds_changed(self, now_ms: int) -> None:
        """Start transition grace window so motors slewing into tightened bounds don't trigger over-limit deadlock."""
        self._bounds_changed_ms = now_ms

    def reset_gps_slew(self) -> None:
        """Reset GPS slew baseline (used when switching sim scenarios or dragging manual speed slider)."""
        self._last_valid_speed_kph = None
        self._last_valid_speed_ms = None

    def reset_latched_faults(self, now_ms: int) -> int:
        """Clear latched actuator lag faults & dismissible boot advisories (on explicit reset or sim clear_all)."""
        cleared = len(self._latched_lag_corners)
        for corner in list(self._latched_lag_corners.keys()):
            self._latched_lag_corners.pop(corner, None)
            self._lag_start_ms[corner] = None
            self._resolve_alert(f"ACTUATOR_LAG_{corner.value}", now_ms)
        for code in list(self._active_by_code.keys()):
            if self._is_dismissible_advisory(code):
                self._resolve_alert(code, now_ms)
                cleared += 1
        return cleared

    def clear_calibration_warning(self, axle: AxleName, now_ms: int) -> None:
        self._cal_cleared_ms[axle] = now_ms
        self._resolve_alert(f"NEEDS_CALIBRATION_{axle.value.upper()}", now_ms)

    def on_dirty_boot_detected(self, now_ms: int) -> None:
        self._raise_alert(
            code="UNCLEAN_RPI_SHUTDOWN",
            severity=AlertSeverity.WARNING,
            component="power",
            message="Previous session ended without graceful shutdown — verify click calibration if shocks feel offset.",
            now_ms=now_ms,
        )

    def on_nvs_fallback_recovered(
        self, axle: AxleName, left_click: int, right_click: int, uncertain: bool, now_ms: int
    ) -> None:
        tag = axle.value.upper()
        self._raise_alert(
            code=f"RPI_CRASH_FALLBACK_RECOVERED_{tag}",
            severity=AlertSeverity.INFO,
            component=f"esp32_{axle.value}",
            message=(
                f"{axle.value.title()} ESP32 reported authoritative post-crash fallback position "
                f"({left_click}/{right_click}) from NVS — RPi memory synchronized."
            ),
            now_ms=now_ms,
        )
        if uncertain:
            self._raise_alert(
                code=f"NEEDS_CALIBRATION_{tag}",
                severity=AlertSeverity.WARNING,
                component=f"esp32_{axle.value}",
                message=f"{axle.value.title()} ESP32 lost power mid-fallback — calibration recommended.",
                now_ms=now_ms,
            )

    def on_axle_reboot(self, axle: AxleName, was_moving: bool, now_ms: int) -> None:
        tag = axle.value.upper()
        self._raise_alert(
            code=f"AXLE_REBOOTED_{tag}",
            severity=AlertSeverity.WARNING,
            component=f"esp32_{axle.value}",
            message=f"{axle.value.title()} ESP32 rebooted; pushing config & syncing persisted position.",
            now_ms=now_ms,
        )
        if was_moving:
            self._raise_alert(
                code=f"NEEDS_CALIBRATION_{tag}",
                severity=AlertSeverity.WARNING,
                component=f"esp32_{axle.value}",
                message=(
                    f"{axle.value.title()} ESP32 lost power mid-move; position synced from RPi memory "
                    "but bench/homing calibration is recommended."
                ),
                now_ms=now_ms,
            )

    def on_axle_resynced(self, axle: AxleName, now_ms: int) -> None:
        tag = axle.value.upper()
        self._resolve_alert(f"AXLE_REBOOTED_{tag}", now_ms)

    def evaluate(
        self,
        *,
        now_ms: int,
        imu: IMUReading,
        gps: GPSReading,
        axles: dict[AxleName, AxleStatus],
        commanded_clicks: dict[Corner, int],
        power: PowerStatus,
        usable_bounds: tuple[int, int] | None = None,
        persisted_clicks: dict[Corner, int] | None = None,
        check_imu_flatline: bool = False,
    ) -> FailSafeDirectives:
        directives = FailSafeDirectives()

        # 1. IMU checks (validity, NaN/Inf on gx/gy/gz, debounced >5G spike, staleness, optional flatline)
        imu_bad_reason: str | None = None
        if not imu.valid:
            imu_bad_reason = "IMU reported invalid/frozen state"
            self._imu_spike_streak = 0
        elif (
            not math.isfinite(imu.gx)
            or not math.isfinite(imu.gy)
            or not math.isfinite(imu.gz)
        ):
            imu_bad_reason = "IMU produced NaN/Inf acceleration"
            self._imu_spike_streak = 0
        elif abs(imu.gx) > self.MAX_VALID_G or abs(imu.gy) > self.MAX_VALID_G or abs(imu.gz) > self.MAX_VALID_G:
            # Despike isolated 1-2 tick kerb strikes; fault only on sustained >5G or huge >6G error
            self._imu_spike_streak += 1
            if self._imu_spike_streak >= self.IMU_SPIKE_CONSECUTIVE_LIMIT or max(abs(imu.gx), abs(imu.gy)) > 6.5:
                imu_bad_reason = f"IMU out-of-range spike (Gx={imu.gx:.2f}G, Gy={imu.gy:.2f}G, Gz={imu.gz:.2f}G)"
        elif imu.timestamp_ms > 0 and (now_ms - imu.timestamp_ms) > self.watchdog.imu_timeout_ms:
            imu_bad_reason = f"IMU stale ({now_ms - imu.timestamp_ms} ms > {self.watchdog.imu_timeout_ms} ms)"
            self._imu_spike_streak = 0
        else:
            self._imu_spike_streak = 0

        # Stuck-value MEMS flatline detector (enabled in driving/hardware modes, not manual sliders)
        if imu_bad_reason is None and check_imu_flatline:
            cur_pair = (round(imu.gx, 4), round(imu.gy, 4))
            moving_fast = gps.has_fix and math.isfinite(gps.speed_kph) and gps.speed_kph > 10.0
            non_zero_g = abs(imu.gx) > 0.12 or abs(imu.gy) > 0.12
            if moving_fast and non_zero_g and self._last_imu_tuple == cur_pair:
                if self._imu_flatline_since_ms is None:
                    self._imu_flatline_since_ms = now_ms
                elif (now_ms - self._imu_flatline_since_ms) >= self.IMU_FLATLINE_MS:
                    imu_bad_reason = f"IMU stuck/flatlined at Gx={imu.gx:.2f}G, Gy={imu.gy:.2f}G"
            else:
                self._imu_flatline_since_ms = None
            self._last_imu_tuple = cur_pair
        else:
            self._imu_flatline_since_ms = None

        if imu_bad_reason is not None:
            self._raise_alert(
                code="IMU_FAULT",
                severity=AlertSeverity.CRITICAL,
                component="imu",
                message=f"{imu_bad_reason} — falling back to static base preset.",
                now_ms=now_ms,
            )
            directives.force_static = True
            self._resting_tilt_since_ms = None
        else:
            self._resolve_alert("IMU_FAULT", now_ms)
            # Stationary IMU tilt/calibration advisory (prompts user to calibrate in RaceBox app if skewed)
            parked = gps.has_fix and math.isfinite(gps.speed_kph) and gps.speed_kph < 1.0
            skewed = (
                abs(imu.gx) > self.RESTING_TILT_OFFSET_G
                or abs(imu.gy) > self.RESTING_TILT_OFFSET_G
                or abs(imu.gz - 1.0) > self.RESTING_TILT_GZ_DEV
            )
            level_ok = abs(imu.gx) < 0.08 and abs(imu.gy) < 0.08 and abs(imu.gz - 1.0) < 0.15
            if parked and skewed:
                if self._resting_tilt_since_ms is None:
                    self._resting_tilt_since_ms = now_ms
                elif (
                    not self._resting_tilt_dismissed
                    and (now_ms - self._resting_tilt_since_ms) >= self.RESTING_TILT_DURATION_MS
                ):
                    self._raise_alert(
                        code="RACEBOX_CALIBRATION_CHECK",
                        severity=AlertSeverity.WARNING,
                        component="imu",
                        message=(
                            f"Resting G-force offset detected while stationary "
                            f"(Gx={imu.gx:+.2f}G, Gy={imu.gy:+.2f}G, Gz={imu.gz:+.2f}G) — "
                            "calibrate in the RaceBox app or check mounting."
                        ),
                        now_ms=now_ms,
                    )
            else:
                self._resting_tilt_since_ms = None
                if parked and level_ok:
                    self._resting_tilt_dismissed = False
                    self._resolve_alert("RACEBOX_CALIBRATION_CHECK", now_ms)

        # 2. GPS checks (fix, satellites, finite bounds, multipath slew-rate plausibility)
        gps_speed_ok = (
            gps.has_fix
            and gps.satellites >= 4
            and math.isfinite(gps.speed_kph)
            and 0.0 <= gps.speed_kph <= self.MAX_VALID_SPEED_KPH
        )
        if gps_speed_ok and self._last_valid_speed_kph is not None and self._last_valid_speed_ms is not None:
            dt_gps = max(0.02, (now_ms - self._last_valid_speed_ms) / 1000.0)
            if abs(gps.speed_kph - self._last_valid_speed_kph) / dt_gps > self.MAX_SPEED_SLEW_KPH_PER_SEC:
                # Reject impossible multipath speed jump (e.g. 60 -> 280 km/h in 20ms)
                gps_speed_ok = False

        gps_stale = gps.timestamp_ms > 0 and (now_ms - gps.timestamp_ms) > self.watchdog.gps_timeout_ms
        gps_bad = (not gps_speed_ok) or gps_stale

        if gps_bad:
            if self._gps_lost_since_ms is None:
                self._gps_lost_since_ms = now_ms
            directives.use_gps_speed = False
            if (not gps.has_fix) or (not gps_speed_ok) or (now_ms - self._gps_lost_since_ms >= self.watchdog.gps_timeout_ms):
                self._raise_alert(
                    code="NO_GPS_FIX",
                    severity=AlertSeverity.WARNING,
                    component="gps",
                    message="GPS invalid/lost — speed-sensitive gain paused; G-force adaptation remains active.",
                    now_ms=now_ms,
                )
        else:
            self._gps_lost_since_ms = None
            self._last_valid_speed_kph = gps.speed_kph
            self._last_valid_speed_ms = now_ms
            self._resolve_alert("NO_GPS_FIX", now_ms)

        # 3. Axle connectivity, lifecycle state, ESP32 health flags, over-limit & latched lag checks
        offline_axles: set[AxleName] = set()
        unconfigured_axles: set[AxleName] = set()
        in_bounds_grace = (now_ms - self._bounds_changed_ms) < self.BOUNDS_GRACE_MS

        for axle_name, status in axles.items():
            tag = axle_name.value.upper()
            comp = f"esp32_{axle_name.value}"
            left_c, right_c = AXLE_CORNERS[axle_name]

            is_timed_out = (not status.online) or (
                status.last_ack_ms > 0 and (now_ms - status.last_ack_ms) > self.watchdog.axle_timeout_ms
            )
            if is_timed_out:
                offline_axles.add(axle_name)
                self._raise_alert(
                    code=f"AXLE_OFFLINE_{tag}",
                    severity=AlertSeverity.CRITICAL,
                    component=comp,
                    message=f"{axle_name.value.title()} ESP32 offline (heartbeat timeout > {self.watchdog.axle_timeout_ms} ms).",
                    now_ms=now_ms,
                )
                # ANY offline axle disables adaptive mode! If dropped mid-session, balance against frozen clicks.
                directives.force_static = True
                if status.last_ack_ms > 0 and persisted_clicks is not None:
                    for c in (left_c, right_c):
                        directives.locked_corners.add(c)
                        directives.faulted_corner_positions[c] = persisted_clicks[c]
                self._lag_start_ms[left_c] = None
                self._lag_start_ms[right_c] = None
                self._unconfigured_since_ms[axle_name] = None
                continue
            else:
                self._resolve_alert(f"AXLE_OFFLINE_{tag}", now_ms)

            # CRITICAL GUARD: Never feed unconfigured ESP32 actual=0 into lag or balance math!
            if not status.configured or (status.health.fault_flags & axle_pb2.FAULT_UNCONFIGURED):
                unconfigured_axles.add(axle_name)
                directives.force_static = True
                self._lag_start_ms[left_c] = None
                self._lag_start_ms[right_c] = None
                if self._unconfigured_since_ms[axle_name] is None:
                    self._unconfigured_since_ms[axle_name] = now_ms
                elif (now_ms - self._unconfigured_since_ms[axle_name]) >= self.UNCONFIGURED_GRACE_MS:
                    self._raise_alert(
                        code=f"AXLE_UNCONFIGURED_{tag}",
                        severity=AlertSeverity.CRITICAL,
                        component=comp,
                        message=f"{axle_name.value.title()} ESP32 stuck in {status.lifecycle_state} — adaptive disabled.",
                        now_ms=now_ms,
                    )
                continue
            else:
                self._unconfigured_since_ms[axle_name] = None
                self._resolve_alert(f"AXLE_UNCONFIGURED_{tag}", now_ms)

            flags = status.health.fault_flags
            driver_cut = bool(flags & axle_pb2.FAULT_DRIVER_DISABLED)
            right_side_bit = bool(flags & (axle_pb2.FAULT_RIGHT_STALL | axle_pb2.FAULT_RIGHT_DRIVER))
            left_hw_fault = bool(flags & (axle_pb2.FAULT_LEFT_STALL | axle_pb2.FAULT_LEFT_DRIVER)) or (
                driver_cut and not right_side_bit
            )
            right_hw_fault = right_side_bit

            for corner, hw_fault, actual in (
                (left_c, left_hw_fault, status.actual_left),
                (right_c, right_hw_fault, status.actual_right),
            ):
                code = f"ACTUATOR_FAULT_{corner.value}"
                if hw_fault:
                    self._raise_alert(
                        code=code,
                        severity=AlertSeverity.CRITICAL,
                        component=f"actuator_{corner.value}",
                        message=(
                            f"{corner.value} actuator fault at click {actual} — adaptive mode disabled; "
                            "balancing corners to preserve L/R & F/R handling."
                        ),
                        now_ms=now_ms,
                    )
                    directives.locked_corners.add(corner)
                    directives.faulted_corner_positions[corner] = actual
                    directives.force_static = True
                else:
                    self._resolve_alert(code, now_ms)

            # Unconditional FAULT_POS_UNCERTAIN & FAULT_RPI_TIMEOUT handling
            # Ignore stale/in-flight packets from before the user clicked Mark Calibrated / Clear All
            if (flags & axle_pb2.FAULT_POS_UNCERTAIN) and status.last_ack_ms > (self._cal_cleared_ms[axle_name] + 50):
                self._raise_alert(
                    code=f"NEEDS_CALIBRATION_{tag}",
                    severity=AlertSeverity.WARNING,
                    component=comp,
                    message=f"{axle_name.value.title()} ESP32 reported uncertain shaft position — calibration advised.",
                    now_ms=now_ms,
                )
            if flags & axle_pb2.FAULT_RPI_TIMEOUT:
                self._raise_alert(
                    code=f"ESP32_RPI_TIMEOUT_FALLBACK_{tag}",
                    severity=AlertSeverity.INFO,
                    component=comp,
                    message=f"{axle_name.value.title()} ESP32 returned to preset fallback during RPi outage.",
                    now_ms=now_ms,
                )
            else:
                self._resolve_alert(f"ESP32_RPI_TIMEOUT_FALLBACK_{tag}", now_ms)

            # Over-rotated / beyond usable-window check (allows clean slew-back after fault clears or cold boot!)
            if usable_bounds is not None:
                u_min, u_max = usable_bounds
                for corner, actual, target, is_moving in (
                    (left_c, status.actual_left, status.target_left, status.moving_left),
                    (right_c, status.actual_right, status.target_right, status.moving_right),
                ):
                    over_code = f"ACTUATOR_OVER_LIMIT_{corner.value}"
                    out_of_window = actual < u_min or actual > u_max
                    hard_fault_present = (
                        bool(flags & (axle_pb2.FAULT_DRIVER_DISABLED | axle_pb2.FAULT_POS_UNCERTAIN))
                        or (corner in directives.faulted_corner_positions)
                    )
                    if not out_of_window:
                        self._over_limit_return_since_ms[corner] = None
                        self._resolve_alert(over_code, now_ms)
                        continue

                    if hard_fault_present:
                        self._over_limit_return_since_ms[corner] = None
                        drv_cut = " (ESP32 cut motor power at hard-stop fence)" if driver_cut else ""
                        self._raise_alert(
                            code=over_code,
                            severity=AlertSeverity.CRITICAL,
                            component=f"actuator_{corner.value}",
                            message=(
                                f"{corner.value} over-rotated beyond usable limit (actual={actual}, "
                                f"allowed {u_min}–{u_max}){drv_cut} — adaptive disabled & healthy corners capped safely."
                            ),
                            now_ms=now_ms,
                        )
                        directives.locked_corners.add(corner)
                        directives.faulted_corner_positions[corner] = actual
                        directives.force_static = True
                        continue

                    # No active hardware fault: allow motor to slew safely back inside [u_min, u_max]
                    # without deadlocking (covers bounds tightening, fault recovery, and post-repair cold boot).
                    if self._over_limit_return_since_ms[corner] is None:
                        self._over_limit_return_since_ms[corner] = now_ms
                    return_grace = in_bounds_grace or (
                        (now_ms - self._over_limit_return_since_ms[corner]) < self.BOUNDS_GRACE_MS
                    )
                    returning = (is_moving and (u_min <= target <= u_max)) or return_grace
                    if returning:
                        directives.force_static = True
                        self._resolve_alert(over_code, now_ms)
                    else:
                        self._raise_alert(
                            code=over_code,
                            severity=AlertSeverity.CRITICAL,
                            component=f"actuator_{corner.value}",
                            message=(
                                f"{corner.value} failed to return inside usable limit (actual={actual}, "
                                f"allowed {u_min}–{u_max}) — adaptive disabled & healthy corners capped safely."
                            ),
                            now_ms=now_ms,
                        )
                        directives.locked_corners.add(corner)
                        directives.faulted_corner_positions[corner] = actual
                        directives.force_static = True

            # MCU temperature warning
            if (flags & axle_pb2.FAULT_MCU_OVERTEMP) or status.health.mcu_temp_c >= self.watchdog.high_mcu_temp_c:
                self._raise_alert(
                    code=f"AXLE_OVERTEMP_{tag}",
                    severity=AlertSeverity.WARNING,
                    component=comp,
                    message=f"{axle_name.value.title()} ESP32 high temp ({status.health.mcu_temp_c} °C).",
                    now_ms=now_ms,
                )
            else:
                self._resolve_alert(f"AXLE_OVERTEMP_{tag}", now_ms)

            # Weak Wi-Fi RSSI warning
            if status.health.wifi_rssi_dbm < self.watchdog.weak_rssi_dbm:
                self._raise_alert(
                    code=f"WEAK_WIFI_{tag}",
                    severity=AlertSeverity.WARNING,
                    component=comp,
                    message=f"{axle_name.value.title()} ESP32 weak Wi-Fi signal ({status.health.wifi_rssi_dbm} dBm).",
                    now_ms=now_ms,
                )
            else:
                self._resolve_alert(f"WEAK_WIFI_{tag}", now_ms)

            # Low voltage warning
            if flags & axle_pb2.FAULT_LOW_VOLTAGE:
                self._raise_alert(
                    code=f"AXLE_LOW_VOLTAGE_{tag}",
                    severity=AlertSeverity.WARNING,
                    component=comp,
                    message=f"{axle_name.value.title()} ESP32 supply voltage low ({status.health.supply_mv} mV).",
                    now_ms=now_ms,
                )
            else:
                self._resolve_alert(f"AXLE_LOW_VOLTAGE_{tag}", now_ms)

            # Progress-based Actuator Lag check with LATCHING (prevents 25 Hz oscillation!)
            for corner, actual in ((left_c, status.actual_left), (right_c, status.actual_right)):
                if corner in self._latched_lag_corners:
                    # Keep latched safely in balanced mode until explicit reset!
                    self._latched_lag_corners[corner] = actual
                    directives.locked_corners.add(corner)
                    directives.faulted_corner_positions[corner] = actual
                    directives.force_static = True
                    continue

                if corner in directives.faulted_corner_positions:
                    self._lag_start_ms[corner] = None
                    self._last_actual_seen[corner] = actual
                    continue

                cmd = commanded_clicks.get(corner, actual)
                err = abs(cmd - actual)
                prev_actual = self._last_actual_seen[corner]
                made_progress = prev_actual is not None and abs(cmd - actual) < abs(cmd - prev_actual)
                self._last_actual_seen[corner] = actual

                if err > self.watchdog.actuator_lag_clicks and not made_progress:
                    if self._lag_start_ms[corner] is None:
                        self._lag_start_ms[corner] = now_ms
                    elif (now_ms - self._lag_start_ms[corner]) >= self.watchdog.actuator_lag_timeout_ms:
                        self._latched_lag_corners[corner] = actual
                        self._raise_alert(
                            code=f"ACTUATOR_LAG_{corner.value}",
                            severity=AlertSeverity.CRITICAL,
                            component=f"actuator_{corner.value}",
                            message=(
                                f"{corner.value} actuator stuck at click {actual} (cmd={cmd} "
                                f"for > {self.watchdog.actuator_lag_timeout_ms} ms) — latched in balanced static mode."
                            ),
                            now_ms=now_ms,
                        )
                        directives.locked_corners.add(corner)
                        directives.faulted_corner_positions[corner] = actual
                        directives.force_static = True
                else:
                    self._lag_start_ms[corner] = None

        # Universal L/R Asymmetry Warning (covers 2-corner jams, 1-corner over-limit runaway, AND offline axles!)
        for axle_name, (left_c, right_c) in AXLE_CORNERS.items():
            asym_code = f"ASYMMETRIC_AXLE_{axle_name.value.upper()}"
            u_min_eff, u_max_eff = usable_bounds if usable_bounds is not None else (0, 24)
            f_left = directives.faulted_corner_positions.get(left_c)
            f_right = directives.faulted_corner_positions.get(right_c)
            eff_l: int | None = None
            eff_r: int | None = None
            if f_left is not None and f_right is not None:
                eff_l, eff_r = f_left, f_right
            elif f_left is not None:
                eff_l = f_left
                eff_r = max(u_min_eff, min(u_max_eff, f_left))
            elif f_right is not None:
                eff_r = f_right
                eff_l = max(u_min_eff, min(u_max_eff, f_right))

            if eff_l is not None and eff_r is not None and abs(eff_l - eff_r) >= 2:
                self._raise_alert(
                    code=asym_code,
                    severity=AlertSeverity.CRITICAL,
                    component=f"esp32_{axle_name.value}",
                    message=(
                        f"{axle_name.value.title()} axle has uncorrectable L/R asymmetry "
                        f"({left_c.value}={eff_l}, {right_c.value}={eff_r}) — reduce speed!"
                    ),
                    now_ms=now_ms,
                )
            else:
                self._resolve_alert(asym_code, now_ms)

        # 4. Ignition / Power Relay checks (park immediately at start of grace; motion-interlock OS halt!)
        if not power.ignition_on:
            directives.force_static = True  # Settle steppers cleanly BEFORE power cuts!
            rem = power.shutdown_remaining_sec
            rem_txt = f"{rem:.1f}s" if rem is not None else "pending"
            vehicle_moving = gps.has_fix and math.isfinite(gps.speed_kph) and gps.speed_kph > 5.0
            if vehicle_moving:
                self._raise_alert(
                    code="IGNITION_SENSE_LOST_IN_MOTION",
                    severity=AlertSeverity.CRITICAL,
                    component="power",
                    message=(
                        f"Ignition sense lost while moving ({gps.speed_kph:.0f} km/h) — "
                        "switched to static preset; OS shutdown deferred until stopped!"
                    ),
                    now_ms=now_ms,
                )
            else:
                self._resolve_alert("IGNITION_SENSE_LOST_IN_MOTION", now_ms)
                self._raise_alert(
                    code="IGNITION_OFF",
                    severity=AlertSeverity.INFO,
                    component="power",
                    message=f"Ignition OFF — parking to static base; relayed RPi shutdown in {rem_txt}.",
                    now_ms=now_ms,
                )
                if power.shutdown_pending and rem is not None and rem <= 0.0:
                    directives.should_shutdown = True
        else:
            self._resolve_alert("IGNITION_OFF", now_ms)
            self._resolve_alert("IGNITION_SENSE_LOST_IN_MOTION", now_ms)

        # 5. Strict Compound Fail-Safe Priority Hierarchy
        has_imu_fault = imu_bad_reason is not None
        num_faulted_corners = len(directives.faulted_corner_positions)
        multi_fault = (
            num_faulted_corners >= 2
            or len(offline_axles) >= 2
            or (num_faulted_corners >= 1 and (has_imu_fault or gps_bad))
            or (len(offline_axles) >= 1 and has_imu_fault)
        )

        if directives.should_shutdown:
            directives.failsafe_mode = "SHUTTING_DOWN"
        elif multi_fault:
            directives.force_static = True
            directives.failsafe_mode = "FAILSAFE_MULTI_FAULT"
        elif num_faulted_corners == 1:
            directives.force_static = True
            directives.failsafe_mode = "FAILSAFE_ACTUATOR_BALANCE"
        elif has_imu_fault or bool(offline_axles) or bool(unconfigured_axles):
            directives.force_static = True
            directives.failsafe_mode = "FAILSAFE_STATIC"
        elif gps_bad and "NO_GPS_FIX" in self._active_by_code:
            directives.failsafe_mode = "DEGRADED_NO_GPS"
        else:
            directives.failsafe_mode = "NORMAL"

        return directives
