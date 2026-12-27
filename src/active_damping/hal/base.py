"""Hardware Abstraction Layer (HAL) interfaces shared by simulation and real RPi hardware."""

from __future__ import annotations

from abc import ABC, abstractmethod

from active_damping.models.types import (
    AxleName,
    AxleStatus,
    GPSReading,
    IMUReading,
    PowerStatus,
)


class IMUProvider(ABC):
    @abstractmethod
    async def read(self, now_ms: int) -> IMUReading:
        """Return latest vehicle body G-force reading."""


class GPSProvider(ABC):
    @abstractmethod
    async def read(self, now_ms: int) -> GPSReading:
        """Return latest GPS speed & fix reading."""


class PowerMonitor(ABC):
    @abstractmethod
    async def read(self, now_ms: int) -> PowerStatus:
        """Return ignition sense & shutdown grace state."""

    @abstractmethod
    async def execute_shutdown(self) -> None:
        """Perform final platform shutdown (simulated or OS halt)."""


class AxleTransport(ABC):
    @abstractmethod
    async def start(self) -> None:
        """Open transport and prepare for communication."""

    @abstractmethod
    async def stop(self) -> None:
        """Cleanly shut down transport."""

    @abstractmethod
    async def send_move(
        self,
        axle: AxleName,
        target_left: int,
        target_right: int,
        now_ms: int,
        *,
        fallback_left: int | None = None,
        fallback_right: int | None = None,
    ) -> None:
        """Send target detent clicks (plus RPi-lost static preset fallback clicks) to the specified axle."""

    @abstractmethod
    async def send_ping(self, axle: AxleName, now_ms: int) -> None:
        """Send keepalive heartbeat ping."""

    @abstractmethod
    def get_status(self, axle: AxleName) -> AxleStatus:
        """Return latest known telemetry and health status for the axle."""
