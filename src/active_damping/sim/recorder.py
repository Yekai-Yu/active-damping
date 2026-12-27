"""Simulation telemetry recorder & run summary analyzer for UI results and CSV/JSON export."""

from __future__ import annotations

from collections import deque
import csv
import io
import json
from typing import Any

from pydantic import BaseModel, Field

from active_damping.models.types import ALL_CORNERS, AxleName, ControlSnapshot, Corner


class TimelineEvent(BaseModel):
    sim_time_sec: float
    timestamp_ms: int
    event_type: str  # ALERT_RAISED | ALERT_RESOLVED | FAULT_INJECTED | SHUTDOWN
    code: str
    severity: str
    message: str


class SimRunSummary(BaseModel):
    scenario: str
    active_preset: str
    duration_sec: float = 0.0
    sample_count: int = 0
    peak_braking_g: float = 0.0
    peak_accel_g: float = 0.0
    peak_lateral_g: float = 0.0
    max_speed_kph: float = 0.0
    mean_tracking_error_clicks: float = 0.0
    max_tracking_error_clicks: int = 0
    total_command_changes: int = 0
    total_actual_moves: int = 0
    avg_front_rtt_ms: float = 0.0
    avg_rear_rtt_ms: float = 0.0
    faults_triggered: int = 0
    faults_recovered: int = 0
    events: list[TimelineEvent] = Field(default_factory=list)


class SimulationRecorder:
    """Captures rolling time-series data and computes structured simulation run metrics."""

    def __init__(self, max_series_points: int = 600, series_stride: int = 2) -> None:
        self.max_series_points = max_series_points
        self.series_stride = max(1, series_stride)
        self._series: deque[dict[str, Any]] = deque(maxlen=max_series_points)
        self._events: list[TimelineEvent] = []
        self._seen_active_alerts: dict[str, str] = {}
        self.reset(scenario="manual", active_preset="daily")

    def reset(self, scenario: str = "manual", active_preset: str = "daily") -> None:
        self._series.clear()
        self._events.clear()
        self._seen_active_alerts.clear()
        self._scenario = scenario
        self._active_preset = active_preset
        self._start_sim_time: float | None = None
        self._last_sim_time: float = 0.0
        self._sample_count = 0
        self._peak_brake_g = 0.0
        self._peak_accel_g = 0.0
        self._peak_lat_g = 0.0
        self._max_speed = 0.0
        self._sum_abs_err = 0.0
        self._err_samples = 0
        self._max_err = 0
        self._cmd_changes = 0
        self._actual_moves = 0
        self._prev_cmd: dict[Corner, int] | None = None
        self._prev_actual: dict[Corner, int] | None = None
        self._front_rtt_sum = 0.0
        self._front_rtt_n = 0
        self._rear_rtt_sum = 0.0
        self._rear_rtt_n = 0
        self._faults_triggered = 0
        self._faults_recovered = 0

    def record_custom_event(
        self,
        *,
        sim_time_sec: float,
        timestamp_ms: int,
        event_type: str,
        code: str,
        severity: str,
        message: str,
    ) -> None:
        self._events.append(
            TimelineEvent(
                sim_time_sec=round(sim_time_sec, 2),
                timestamp_ms=timestamp_ms,
                event_type=event_type,
                code=code,
                severity=severity,
                message=message,
            )
        )

    def record(self, snap: ControlSnapshot) -> None:
        self._scenario = snap.scenario
        self._active_preset = snap.active_preset
        if self._start_sim_time is None:
            self._start_sim_time = snap.sim_time_sec
        self._last_sim_time = snap.sim_time_sec
        self._sample_count += 1

        if snap.imu.valid:
            self._peak_brake_g = max(self._peak_brake_g, max(0.0, -snap.imu.gx))
            self._peak_accel_g = max(self._peak_accel_g, max(0.0, snap.imu.gx))
            self._peak_lat_g = max(self._peak_lat_g, abs(snap.imu.gy))
        if snap.gps.has_fix:
            self._max_speed = max(self._max_speed, snap.gps.speed_kph)

        for c in ALL_CORNERS:
            cs = snap.corners[c]
            err = abs(cs.cmd_click - cs.actual_click)
            self._sum_abs_err += err
            self._err_samples += 1
            if err > self._max_err:
                self._max_err = err
            if self._prev_cmd is not None and cs.cmd_click != self._prev_cmd[c]:
                self._cmd_changes += 1
            if self._prev_actual is not None and cs.actual_click != self._prev_actual[c]:
                self._actual_moves += 1

        self._prev_cmd = {c: snap.corners[c].cmd_click for c in ALL_CORNERS}
        self._prev_actual = {c: snap.corners[c].actual_click for c in ALL_CORNERS}

        front = snap.axles[AxleName.FRONT]
        rear = snap.axles[AxleName.REAR]
        if front.online:
            self._front_rtt_sum += front.rtt_ms
            self._front_rtt_n += 1
        if rear.online:
            self._rear_rtt_sum += rear.rtt_ms
            self._rear_rtt_n += 1

        # Track alert lifecycle transitions
        current_codes = {a.code: a for a in snap.active_alerts}
        for code, alert in current_codes.items():
            if code not in self._seen_active_alerts:
                self._seen_active_alerts[code] = alert.severity.value
                self._faults_triggered += 1
                self.record_custom_event(
                    sim_time_sec=snap.sim_time_sec,
                    timestamp_ms=snap.timestamp_ms,
                    event_type="ALERT_RAISED",
                    code=code,
                    severity=alert.severity.value,
                    message=alert.message,
                )
        for code in list(self._seen_active_alerts.keys()):
            if code not in current_codes:
                sev = self._seen_active_alerts.pop(code)
                self._faults_recovered += 1
                self.record_custom_event(
                    sim_time_sec=snap.sim_time_sec,
                    timestamp_ms=snap.timestamp_ms,
                    event_type="ALERT_RESOLVED",
                    code=code,
                    severity=sev,
                    message=f"{code} recovered and cleared.",
                )

        if self._sample_count % self.series_stride == 0:
            point: dict[str, Any] = {
                "t": round(snap.sim_time_sec, 2),
                "gx": round(snap.imu.gx, 3),
                "gy": round(snap.imu.gy, 3),
                "gx_f": round(snap.imu_filtered_gx, 3),
                "gy_f": round(snap.imu_filtered_gy, 3),
                "speed": round(snap.gps.speed_kph, 1),
                "failsafe": snap.failsafe_mode,
            }
            for c in ALL_CORNERS:
                cs = snap.corners[c]
                k = c.value
                point[f"{k}_raw"] = cs.raw_target
                point[f"{k}_env"] = cs.envelope
                point[f"{k}_cmd"] = cs.cmd_click
                point[f"{k}_act"] = cs.actual_click
            self._series.append(point)

    def summary(self) -> SimRunSummary:
        dur = 0.0 if self._start_sim_time is None else max(0.0, self._last_sim_time - self._start_sim_time)
        mean_err = (self._sum_abs_err / self._err_samples) if self._err_samples > 0 else 0.0
        avg_f_rtt = (self._front_rtt_sum / self._front_rtt_n) if self._front_rtt_n > 0 else 0.0
        avg_r_rtt = (self._rear_rtt_sum / self._rear_rtt_n) if self._rear_rtt_n > 0 else 0.0
        return SimRunSummary(
            scenario=self._scenario,
            active_preset=self._active_preset,
            duration_sec=round(dur, 2),
            sample_count=self._sample_count,
            peak_braking_g=round(self._peak_brake_g, 3),
            peak_accel_g=round(self._peak_accel_g, 3),
            peak_lateral_g=round(self._peak_lat_g, 3),
            max_speed_kph=round(self._max_speed, 1),
            mean_tracking_error_clicks=round(mean_err, 3),
            max_tracking_error_clicks=self._max_err,
            total_command_changes=self._cmd_changes,
            total_actual_moves=self._actual_moves,
            avg_front_rtt_ms=round(avg_f_rtt, 2),
            avg_rear_rtt_ms=round(avg_r_rtt, 2),
            faults_triggered=self._faults_triggered,
            faults_recovered=self._faults_recovered,
            events=list(self._events[-100:]),
        )

    def series(self) -> list[dict[str, Any]]:
        return list(self._series)

    def to_json(self) -> str:
        payload = {
            "summary": self.summary().model_dump(),
            "series": self.series(),
        }
        return json.dumps(payload, indent=2)

    def to_csv(self) -> str:
        rows = self.series()
        if not rows:
            return ""
        buf = io.StringIO()
        writer = csv.DictWriter(buf, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)
        return buf.getvalue()
