"""Hardware power / ignition monitors for bench testing and RPi 5 Supercap UPS GPIO."""

from __future__ import annotations

import logging
import subprocess

from active_damping.hal.base import PowerMonitor
from active_damping.models.types import PowerStatus

logger = logging.getLogger(__name__)


class AlwaysOnPowerMonitor(PowerMonitor):
    """Bench-safe power monitor when running without a car ignition sense / UPS HAT."""

    def __init__(self) -> None:
        self.shutdown_executed: bool = False

    async def read(self, now_ms: int) -> PowerStatus:
        return PowerStatus(
            ignition_on=True,
            battery_mv=12000,
            shutdown_pending=False,
            shutdown_remaining_sec=None,
        )

    async def execute_shutdown(self) -> None:
        self.shutdown_executed = True
        logger.info("AlwaysOnPowerMonitor.execute_shutdown() called (no-op on bench).")


class GPIOPowerMonitor(PowerMonitor):
    """RPi 5 GPIO ignition/UPS power-loss monitor with guarded OS shutdown."""

    def __init__(
        self,
        *,
        gpio_pin: int = 17,
        active_low: bool = False,
        grace_sec: float = 15.0,
        allow_os_shutdown: bool = False,
        chip_path: str = "/dev/gpiochip4",
    ) -> None:
        self.gpio_pin = gpio_pin
        self.active_low = active_low
        self.grace_sec = max(0.5, float(grace_sec))
        self.allow_os_shutdown = allow_os_shutdown
        self.chip_path = chip_path
        self._off_since_ms: int | None = None
        self.shutdown_executed: bool = False
        self._request = None

    def _read_pin_high(self) -> bool:
        try:
            import gpiod
            from gpiod.line import Direction, Value
        except ImportError as exc:
            raise RuntimeError(
                "GPIOPowerMonitor requires 'gpiod' on Raspberry Pi 5. "
                "Use power.source = 'always_on' for bench testing without a UPS HAT."
            ) from exc

        if self._request is None:
            self._request = gpiod.request_lines(
                self.chip_path,
                consumer="active-damping-ign",
                config={self.gpio_pin: gpiod.LineSettings(direction=Direction.INPUT)},
            )
        val = self._request.get_value(self.gpio_pin)
        return bool(val == Value.ACTIVE)

    async def read(self, now_ms: int) -> PowerStatus:
        pin_high = self._read_pin_high()
        ignition_on = (not pin_high) if self.active_low else pin_high
        if ignition_on:
            self._off_since_ms = None
            return PowerStatus(
                ignition_on=True,
                battery_mv=13800,
                shutdown_pending=False,
                shutdown_remaining_sec=None,
            )

        if self._off_since_ms is None:
            self._off_since_ms = now_ms
        elapsed_sec = max(0.0, (now_ms - self._off_since_ms) / 1000.0)
        remaining = max(0.0, self.grace_sec - elapsed_sec)
        return PowerStatus(
            ignition_on=False,
            battery_mv=12400,
            shutdown_pending=True,
            shutdown_remaining_sec=round(remaining, 2),
        )

    async def execute_shutdown(self) -> None:
        self.shutdown_executed = True
        if not self.allow_os_shutdown:
            logger.warning(
                "Graceful shutdown triggered, but power.allow_os_shutdown=false — skipping OS poweroff."
            )
            return
        logger.critical("Executing graceful Raspberry Pi 5 OS poweroff after state flush.")
        subprocess.Popen(["sudo", "systemctl", "poweroff"])
