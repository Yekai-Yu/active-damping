"""Simulated IMU and GPS providers with fault injection hooks."""

from __future__ import annotations

import random

from active_damping.hal.base import GPSProvider, IMUProvider
from active_damping.models.types import GPSReading, IMUReading
from active_damping.sim.scenarios import DrivingSample, ScenarioDriver


class SimulatedSensorFaults:
    def __init__(self) -> None:
        self.imu_frozen: bool = False
        self.imu_spike: bool = False
        self.gps_no_fix: bool = False


class SimulatedIMU(IMUProvider):
    def __init__(self, driver: ScenarioDriver, faults: SimulatedSensorFaults, rng_seed: int = 42) -> None:
        self.driver = driver
        self.faults = faults
        self._rng = random.Random(rng_seed)
        self._last_sample: DrivingSample = DrivingSample(0.0, 0.0, 0.0)
        self._last_good_ts_ms: int = 0

    def push_sample(self, sample: DrivingSample) -> None:
        self._last_sample = sample

    async def read(self, now_ms: int) -> IMUReading:
        if self.faults.imu_frozen:
            return IMUReading(
                gx=self._last_sample.gx,
                gy=self._last_sample.gy,
                gz=1.0,
                timestamp_ms=self._last_good_ts_ms,
                valid=False,
            )
        self._last_good_ts_ms = now_ms
        if self.faults.imu_spike:
            return IMUReading(gx=7.5, gy=-6.2, gz=1.0, timestamp_ms=now_ms, valid=True)

        # Add tiny realistic MEMS sensor noise floor (~±0.003G, well inside 0.08G deadband)
        # during driving scenarios so constant-G straights don't look like a frozen I2C register.
        if self.driver.scenario != "manual":
            nx = self._rng.gauss(0.0, 0.003)
            ny = self._rng.gauss(0.0, 0.003)
            nz = self._rng.gauss(0.0, 0.003)
        else:
            nx = ny = nz = 0.0

        return IMUReading(
            gx=round(self._last_sample.gx + nx, 4),
            gy=round(self._last_sample.gy + ny, 4),
            gz=round(1.0 + nz, 4),
            timestamp_ms=now_ms,
            valid=True,
        )


class SimulatedGPS(GPSProvider):
    def __init__(self, driver: ScenarioDriver, faults: SimulatedSensorFaults) -> None:
        self.driver = driver
        self.faults = faults
        self._last_sample: DrivingSample = DrivingSample(0.0, 0.0, 0.0)
        self._last_good_ts_ms: int = 0

    def push_sample(self, sample: DrivingSample) -> None:
        self._last_sample = sample

    async def read(self, now_ms: int) -> GPSReading:
        if self.faults.gps_no_fix:
            return GPSReading(
                speed_kph=0.0,
                has_fix=False,
                satellites=0,
                timestamp_ms=self._last_good_ts_ms,
            )
        self._last_good_ts_ms = now_ms
        return GPSReading(
            speed_kph=round(self._last_sample.speed_kph, 2),
            has_fix=True,
            satellites=11,
            timestamp_ms=now_ms,
        )
