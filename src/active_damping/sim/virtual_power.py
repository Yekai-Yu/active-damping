"""Simulated RPi 5 ignition sense and relayed graceful shutdown monitor."""

from __future__ import annotations

from active_damping.hal.base import PowerMonitor
from active_damping.models.types import PowerStatus


class SimulatedPowerMonitor(PowerMonitor):
    def __init__(self, grace_sec: float = 15.0) -> None:
        self.grace_sec = grace_sec
        self.ignition_on: bool = True
        self.battery_mv: int = 13800
        self._off_since_ms: int | None = None
        self.shutdown_executed: bool = False
        self.shutdown_count: int = 0

    def trigger_ignition_off(self, now_ms: int, grace_sec: float | None = None) -> None:
        if grace_sec is not None:
            self.grace_sec = max(0.1, float(grace_sec))
        self.ignition_on = False
        self.battery_mv = 12400
        self._off_since_ms = now_ms
        self.shutdown_executed = False

    def restore_ignition(self) -> None:
        self.ignition_on = True
        self.battery_mv = 13800
        self._off_since_ms = None
        self.shutdown_executed = False

    async def read(self, now_ms: int) -> PowerStatus:
        if self.ignition_on or self._off_since_ms is None:
            return PowerStatus(
                ignition_on=True,
                battery_mv=self.battery_mv,
                shutdown_pending=False,
                shutdown_remaining_sec=None,
            )
        elapsed_sec = max(0.0, (now_ms - self._off_since_ms) / 1000.0)
        remaining = max(0.0, self.grace_sec - elapsed_sec)
        return PowerStatus(
            ignition_on=False,
            battery_mv=self.battery_mv,
            shutdown_pending=True,
            shutdown_remaining_sec=round(remaining, 2),
        )

    async def execute_shutdown(self) -> None:
        self.shutdown_executed = True
        self.shutdown_count += 1
