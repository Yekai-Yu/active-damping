"""Signal conditioning, slew-limited peak-hold envelope, and hysteresis quantizer."""

from __future__ import annotations

import math


class LowPassFilter:
    """First-order exponential low-pass filter for IMU axes and GPS speed."""

    def __init__(self, cutoff_hz: float = 5.0, initial: float = 0.0) -> None:
        if cutoff_hz <= 0.0:
            raise ValueError("cutoff_hz must be > 0")
        self.cutoff_hz = cutoff_hz
        self.value = initial

    def reset(self, value: float = 0.0) -> None:
        self.value = value

    def update(self, sample: float, dt: float) -> float:
        if dt <= 0.0:
            return self.value
        rc = 1.0 / (2.0 * math.pi * self.cutoff_hz)
        alpha = dt / (rc + dt)
        self.value = self.value + alpha * (sample - self.value)
        return self.value


def apply_deadband(value: float, deadband: float) -> float:
    """Continuous soft-threshold deadband (zero discontinuity at ±deadband)."""
    mag = abs(value)
    if mag <= deadband:
        return 0.0
    return math.copysign(mag - deadband, value)


class PeakHoldEnvelope:
    """Slew-limited attack, peak-hold, smooth-release envelope (in floating-point clicks).

    - max_attack_rate prevents short 40ms kerb impulses from instantly teleporting
      and latching the envelope to max stiffness.
    - release_hold() lets rapid chicane sign reversals drop the newly unloaded
      inside wheels smoothly instead of staying rebound-locked.
    """

    def __init__(
        self,
        initial: float = 0.0,
        hold_time_sec: float = 0.5,
        release_rate_clicks_per_sec: float = 6.0,
        max_attack_rate_clicks_per_sec: float = 24.0,
    ) -> None:
        self.hold_time_sec = hold_time_sec
        self.release_rate = release_rate_clicks_per_sec
        self.max_attack_rate = max_attack_rate_clicks_per_sec
        self.value = initial
        self._hold_remaining = 0.0

    def reset(self, value: float) -> None:
        self.value = value
        self._hold_remaining = 0.0

    def release_hold(self) -> None:
        """Clear hold timer immediately (e.g., on rapid chicane lateral sign reversal)."""
        self._hold_remaining = 0.0

    def update(self, target: float, dt: float) -> float:
        if dt <= 0.0:
            return self.value

        if target > self.value + 0.02:
            # Slew-limited fast attack (blocks single-tick kerb latching while beating stepper speed)
            max_up = self.max_attack_rate * dt
            self.value = min(target, self.value + max_up)
            self._hold_remaining = self.hold_time_sec
            return self.value

        if target >= self.value - 0.02:
            # Flat plateau: hold steady without endlessly re-arming the hold timer
            return self.value

        if self._hold_remaining > 0.0:
            self._hold_remaining = max(0.0, self._hold_remaining - dt)
            return self.value

        self.value = max(target, self.value - self.release_rate * dt)
        return self.value


class HysteresisQuantizer:
    """Schmitt-trigger quantizer converting continuous float clicks to integer detents.

    With hysteresis=0.65:
      - Stepping UP from N to N+1 requires value >= N + 0.65
      - Stepping DOWN from N to N-1 requires value <= N - 0.65
    """

    def __init__(
        self,
        initial_click: int,
        min_click: int,
        max_click: int,
        hysteresis: float = 0.65,
    ) -> None:
        if not (0.5 < hysteresis < 1.0):
            raise ValueError("hysteresis must be in (0.5, 1.0)")
        self.min_click = min_click
        self.max_click = max_click
        self.hysteresis = hysteresis
        self.click = self._clamp(initial_click)

    def _clamp(self, value: int) -> int:
        return max(self.min_click, min(self.max_click, value))

    def reset(self, click: int) -> None:
        self.click = self._clamp(click)

    def set_bounds(self, min_click: int, max_click: int) -> None:
        if min_click >= max_click:
            raise ValueError("min_click must be < max_click")
        self.min_click = min_click
        self.max_click = max_click
        self.click = self._clamp(self.click)

    def update(self, continuous_value: float) -> int:
        while continuous_value >= self.click + self.hysteresis and self.click < self.max_click:
            self.click += 1
        while continuous_value <= self.click - self.hysteresis and self.click > self.min_click:
            self.click -= 1
        return self.click
