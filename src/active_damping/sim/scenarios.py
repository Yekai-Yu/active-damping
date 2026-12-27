"""Synthetic driving scenario profiles for pure software simulation."""

from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class DrivingSample:
    gx: float       # Longitudinal G (+accel, -brake)
    gy: float       # Lateral G (+left turn, -right turn)
    speed_kph: float


AVAILABLE_SCENARIOS: dict[str, str] = {
    "manual": "Manual Sliders (Direct G-force & Speed Control)",
    "city_cruise": "City Cruise (Traffic stops, gentle turns, 0-65 km/h)",
    "hard_braking": "Hard Braking & 0.6G Hysteresis Check (130 -> 30 km/h)",
    "track_lap": "Track Lap (180 km/h straight, trail-brake, chicane, WOT exit)",
    "rough_road": "Rough Road Chatter Test (High-freq road buzz + real corner)",
}


class ScenarioDriver:
    """Generates repeatable time-based IMU G-forces and GPS speed for simulation."""

    def __init__(self, scenario: str = "track_lap") -> None:
        self.scenario = scenario if scenario in AVAILABLE_SCENARIOS else "manual"
        self.manual_gx: float = 0.0
        self.manual_gy: float = 0.0
        self.manual_speed_kph: float = 60.0
        self.sim_time_sec: float = 0.0

    def set_scenario(self, scenario: str) -> None:
        if scenario not in AVAILABLE_SCENARIOS:
            raise ValueError(f"Unknown scenario '{scenario}'. Available: {list(AVAILABLE_SCENARIOS)}")
        self.scenario = scenario
        self.sim_time_sec = 0.0

    def set_manual(self, *, gx: float | None = None, gy: float | None = None, speed_kph: float | None = None) -> None:
        if gx is not None:
            self.manual_gx = max(-2.5, min(2.5, float(gx)))
        if gy is not None:
            self.manual_gy = max(-2.5, min(2.5, float(gy)))
        if speed_kph is not None:
            self.manual_speed_kph = max(0.0, min(300.0, float(speed_kph)))

    def advance(self, dt: float) -> DrivingSample:
        self.sim_time_sec += max(0.0, dt)
        return self.sample_at(self.sim_time_sec)

    def sample_at(self, t: float) -> DrivingSample:
        if self.scenario == "manual":
            return DrivingSample(self.manual_gx, self.manual_gy, self.manual_speed_kph)
        if self.scenario == "city_cruise":
            return self._city_cruise(t)
        if self.scenario == "hard_braking":
            return self._hard_braking(t)
        if self.scenario == "track_lap":
            return self._track_lap(t)
        if self.scenario == "rough_road":
            return self._rough_road(t)
        return DrivingSample(0.0, 0.0, 0.0)

    @staticmethod
    def _city_cruise(t: float) -> DrivingSample:
        p = t % 20.0
        if p < 4.0:
            # Accelerate away from traffic light: 0 -> 60 km/h
            return DrivingSample(gx=0.35, gy=0.0, speed_kph=15.0 * p)
        if p < 9.0:
            # Steady 60 km/h cruise with gentle left curve
            gy = 0.30 * math.sin(math.pi * (p - 4.0) / 5.0)
            return DrivingSample(gx=0.0, gy=gy, speed_kph=60.0)
        if p < 13.0:
            # Smooth braking for next stop: 60 -> 0 km/h
            return DrivingSample(gx=-0.42, gy=0.0, speed_kph=max(0.0, 60.0 - 15.0 * (p - 9.0)))
        if p < 16.0:
            # Stopped at light: 0 km/h
            return DrivingSample(gx=0.0, gy=0.0, speed_kph=0.0)
        if p < 18.0:
            # Right turn accelerating: 0 -> 20 km/h
            gy = -0.40 * math.sin(math.pi * (p - 16.0) / 2.0)
            return DrivingSample(gx=0.25, gy=gy, speed_kph=10.0 * (p - 16.0))
        # Decel back to 0 km/h seamlessly before loop wrap
        return DrivingSample(gx=-0.25, gy=0.0, speed_kph=max(0.0, 20.0 - 10.0 * (p - 18.0)))

    @staticmethod
    def _hard_braking(t: float) -> DrivingSample:
        """Continuous speed profile testing threshold braking AND 0.60G -> 0.68G -> 0.60G hysteresis."""
        p = t % 16.0
        if p < 3.0:
            # Accelerate 70 -> 130 km/h
            return DrivingSample(gx=0.40, gy=0.0, speed_kph=70.0 + 20.0 * p)
        if p < 5.5:
            # Hard threshold brake (-1.05G): 130 -> 40 km/h
            frac = (p - 3.0) / 2.5
            return DrivingSample(gx=-1.05, gy=0.0, speed_kph=130.0 - 90.0 * frac)
        if p < 8.5:
            # Re-accelerate: 40 -> 100 km/h
            frac = (p - 5.5) / 3.0
            return DrivingSample(gx=0.55, gy=0.0, speed_kph=40.0 + 60.0 * frac)
        if p < 10.5:
            # Steady 0.60G braking: 100 -> 80 km/h
            frac = (p - 8.5) / 2.0
            return DrivingSample(gx=-0.60, gy=0.0, speed_kph=100.0 - 20.0 * frac)
        if p < 12.0:
            # Slightly deeper 0.68G braking: 80 -> 65 km/h
            frac = (p - 10.5) / 1.5
            return DrivingSample(gx=-0.68, gy=0.0, speed_kph=80.0 - 15.0 * frac)
        if p < 13.5:
            # Slight wobble back to 0.60G: 65 -> 55 km/h
            frac = (p - 12.0) / 1.5
            return DrivingSample(gx=-0.60, gy=0.0, speed_kph=65.0 - 10.0 * frac)
        # Smooth recovery: 55 -> 70 km/h seamlessly before wrap
        frac = (p - 13.5) / 2.5
        return DrivingSample(gx=0.20, gy=0.0, speed_kph=55.0 + 15.0 * frac)

    @staticmethod
    def _track_lap(t: float) -> DrivingSample:
        """30-second repeating circuit lap with continuous speed across all segments."""
        p = t % 30.0
        if p < 5.0:
            # Main straight WOT acceleration: 100 -> 185 km/h
            return DrivingSample(gx=0.55, gy=0.0, speed_kph=100.0 + 17.0 * p)
        if p < 8.0:
            # Heavy braking zone into Turn 1 (-1.15G): 185 -> 80 km/h
            frac = (p - 5.0) / 3.0
            return DrivingSample(gx=-1.15, gy=0.0, speed_kph=185.0 - 105.0 * frac)
        if p < 12.5:
            # Trail-braking into fast right-hand sweeper (-0.95G lateral): 80 -> 105 km/h
            frac = (p - 8.0) / 4.5
            gx = -0.35 * (1.0 - frac) + 0.25 * frac
            gy = -0.95 * math.sin(math.pi * frac)
            return DrivingSample(gx=gx, gy=gy, speed_kph=80.0 + 25.0 * frac)
        if p < 16.0:
            # Short chute acceleration: 105 -> 140 km/h
            frac = (p - 12.5) / 3.5
            return DrivingSample(gx=0.60, gy=0.0, speed_kph=105.0 + 35.0 * frac)
        if p < 22.0:
            # High-speed Left-Right chicane: 140 -> 110 km/h smoothly
            frac = (p - 16.0) / 6.0
            gy = 0.95 * math.sin(2.0 * math.pi * frac)
            gx = -0.30 if frac < 0.35 else 0.15
            return DrivingSample(gx=gx, gy=gy, speed_kph=140.0 - 30.0 * frac)
        if p < 26.5:
            # Long sweeping left-hander onto main straight (+0.85G): 110 -> 130 km/h
            frac = (p - 22.0) / 4.5
            gy = 0.85 * math.sin(math.pi * frac)
            return DrivingSample(gx=0.30 * frac, gy=gy, speed_kph=110.0 + 20.0 * frac)
        # Brief lift/brake before main straight loop wrap: 130 -> 100 km/h
        frac = (p - 26.5) / 3.5
        return DrivingSample(gx=-0.25, gy=0.0, speed_kph=130.0 - 30.0 * frac)

    @staticmethod
    def _rough_road(t: float) -> DrivingSample:
        """Tests high-frequency road buzz rejection while preserving response to a real corner."""
        # 22 Hz ±0.24G road chatter
        buzz_x = 0.24 * math.sin(2.0 * math.pi * 22.0 * t)
        buzz_y = 0.22 * math.cos(2.0 * math.pi * 21.0 * t)
        p = t % 12.0
        # Real sustained left turn between t=5..9s
        real_gy = 0.70 * math.sin(math.pi * (p - 5.0) / 4.0) if 5.0 <= p <= 9.0 else 0.0
        return DrivingSample(gx=buzz_x, gy=real_gy + buzz_y, speed_kph=65.0)
