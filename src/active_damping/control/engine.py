"""5-stage active suspension damping control engine (pure logic, zero hardware deps).

Track-hardened enhancements:
  - Continuous soft-threshold deadband (no step jump at 0.08 G).
  - Slew-limited attack + chicane lateral sign-reversal hold release (prevents S-bend cross-locking & kerb latching).
  - Filtered GPS speed with capped speed_add + rear braking attenuation (preserves high-speed braking F/R balance).
  - Direct same-axle L/R emergency click matching & post-clamp cross-axle F/R scaling on single/multi faults.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

from active_damping.control.filters import (
    HysteresisQuantizer,
    LowPassFilter,
    PeakHoldEnvelope,
    apply_deadband,
)
from active_damping.control.presets import PresetManager
from active_damping.models.types import (
    ALL_CORNERS,
    Corner,
    CornerPipelineState,
    GPSReading,
    IMUReading,
)


@dataclass(frozen=True)
class EngineOutput:
    corners: dict[Corner, CornerPipelineState]
    filtered_gx: float
    filtered_gy: float
    filtered_speed_kph: float
    adaptive_effective: bool


class DampingControlEngine:
    """5-stage floating-point -> hysteresis-quantized damping controller."""

    MAX_SPEED_ADD_CLICKS = 2.5
    MAX_SINGLE_TICK_G = 3.5

    def __init__(
        self,
        preset_manager: PresetManager,
        imu_cutoff_hz: float = 5.0,
        deadband_g: float = 0.08,
        hold_time_sec: float = 0.45,
        release_rate_clicks_per_sec: float = 6.0,
        max_attack_rate_clicks_per_sec: float = 24.0,
        hysteresis: float = 0.65,
        speed_threshold_kph: float = 60.0,
    ) -> None:
        self.presets = preset_manager
        self.profile = preset_manager.profile
        self.deadband_g = deadband_g
        self.speed_threshold_kph = speed_threshold_kph

        self._gx_filter = LowPassFilter(cutoff_hz=imu_cutoff_hz, initial=0.0)
        self._gy_filter = LowPassFilter(cutoff_hz=imu_cutoff_hz, initial=0.0)
        self._speed_filter = LowPassFilter(cutoff_hz=1.0, initial=0.0)
        self._prev_gy_sign: int = 0

        bases = self.presets.all_effective_base_clicks()
        self._envelopes: dict[Corner, PeakHoldEnvelope] = {
            c: PeakHoldEnvelope(
                initial=float(bases[c]),
                hold_time_sec=hold_time_sec,
                release_rate_clicks_per_sec=release_rate_clicks_per_sec,
                max_attack_rate_clicks_per_sec=max_attack_rate_clicks_per_sec,
            )
            for c in ALL_CORNERS
        }
        self._quantizers: dict[Corner, HysteresisQuantizer] = {
            c: HysteresisQuantizer(
                initial_click=bases[c],
                min_click=self.presets.usable_min_click,
                max_click=self.presets.usable_max_click,
                hysteresis=hysteresis,
            )
            for c in ALL_CORNERS
        }

    def sync_bounds(self) -> None:
        """Sync quantizers & envelopes when usable click bounds are updated live."""
        u_min = self.presets.usable_min_click
        u_max = self.presets.usable_max_click
        for c in ALL_CORNERS:
            self._quantizers[c].set_bounds(u_min, u_max)
            clamped_env = max(float(u_min), min(float(u_max), self._envelopes[c].value))
            self._envelopes[c].value = clamped_env

    def snap_to_base(self) -> None:
        """Immediately align envelopes and quantizers to current base + trim (used when stationary/setup)."""
        bases = self.presets.all_effective_base_clicks()
        for c in ALL_CORNERS:
            self._envelopes[c].reset(float(bases[c]))
            self._quantizers[c].reset(bases[c])

    def release_all_holds(self) -> None:
        """Release peak holds so transitions ramp smoothly instead of teleporting mid-corner."""
        for c in ALL_CORNERS:
            self._envelopes[c].release_hold()

    def reset_filters(self) -> None:
        self._gx_filter.reset(0.0)
        self._gy_filter.reset(0.0)
        self._speed_filter.reset(0.0)
        self._prev_gy_sign = 0

    def _compute_balanced_targets(self, faulted_corners: dict[Corner, int]) -> dict[Corner, int]:
        """Compute static safe targets across single or multiple corner/axle failures.

        Priority hierarchy:
          1. Same-axle L/R symmetry (direct click match): if 1 corner on an axle is stuck at S,
             the healthy same-axle partner matches clamp(S, u_min, u_max) directly (prevents
             trim amplification from causing L/R braking pull).
          2. Cross-axle F/R balance (post-clamp proportional): if an entire axle is healthy,
             both corners scale from the post-clamp average ratio of the faulted axle.
          3. Healthy corners strictly clamp to [usable_min_click, usable_max_click].
        """
        eff_bases = self.presets.all_effective_base_clicks()
        u_min = self.presets.usable_min_click
        u_max = self.presets.usable_max_click
        p_min = self.profile.min_click
        p_max = self.profile.max_click
        targets: dict[Corner, int] = {}

        axle_pairs = ((Corner.FL, Corner.FR), (Corner.RL, Corner.RR))

        # Pass 1: Resolve all axles that have 1 or 2 faulted corners first
        faulted_axle_pairs: list[tuple[Corner, Corner]] = []
        healthy_axle_pairs: list[tuple[Corner, Corner]] = []

        for left_c, right_c in axle_pairs:
            pair = (left_c, right_c)
            axle_faults = [c for c in pair if c in faulted_corners]
            if len(axle_faults) == 2:
                for c in pair:
                    targets[c] = self.profile.clamp_click(faulted_corners[c], low=p_min, high=p_max)
                faulted_axle_pairs.append(pair)
            elif len(axle_faults) == 1:
                fc = axle_faults[0]
                hc = right_c if fc == left_c else left_c
                stuck_phys = self.profile.clamp_click(faulted_corners[fc], low=p_min, high=p_max)
                targets[fc] = stuck_phys
                # Direct click match on same axle guarantees L/R symmetry regardless of trims
                targets[hc] = self.profile.clamp_click(stuck_phys, low=u_min, high=u_max)
                faulted_axle_pairs.append(pair)
            else:
                healthy_axle_pairs.append(pair)

        # Pass 2: Scale any fully-healthy axle proportionally from the post-clamp effective level of the faulted axle(s)
        if healthy_axle_pairs and faulted_axle_pairs:
            ratios: list[float] = []
            deltas: list[float] = []
            for left_c, right_c in faulted_axle_pairs:
                for c in (left_c, right_c):
                    # Use usable-capped value so a runaway corner at 24 doesn't over-scale the healthy axle
                    eff_val = self.profile.clamp_click(targets[c], low=u_min, high=u_max)
                    base_c = eff_bases[c]
                    if base_c > 0:
                        ratios.append(eff_val / float(base_c))
                    else:
                        deltas.append(float(eff_val - base_c))

            for left_c, right_c in healthy_axle_pairs:
                for c in (left_c, right_c):
                    if ratios:
                        scale = sum(ratios) / len(ratios)
                        targets[c] = self.profile.clamp_click(eff_bases[c] * scale, low=u_min, high=u_max)
                    else:
                        avg_d = (sum(deltas) / len(deltas)) if deltas else 0.0
                        targets[c] = self.profile.clamp_click(eff_bases[c] + avg_d, low=u_min, high=u_max)

        return targets

    def step(
        self,
        imu: IMUReading,
        gps: GPSReading,
        dt: float,
        *,
        actual_clicks: dict[Corner, int] | None = None,
        moving_flags: dict[Corner, bool] | None = None,
        force_static: bool = False,
        use_gps_speed: bool = True,
        locked_corners: set[Corner] | None = None,
        faulted_corners: dict[Corner, int] | None = None,
        smooth_static_transition: bool = False,
    ) -> EngineOutput:
        preset = self.presets.current_preset
        has_motor_fault = bool(faulted_corners)
        adaptive_effective = self.presets.adaptive_enabled and (not force_static) and (not has_motor_fault)

        # Stage 1: Signal conditioning (despike isolated >3.5G kerb hits before LPF)
        if imu.valid and not force_static and math.isfinite(imu.gx) and math.isfinite(imu.gy):
            gx_in = max(-self.MAX_SINGLE_TICK_G, min(self.MAX_SINGLE_TICK_G, imu.gx))
            gy_in = max(-self.MAX_SINGLE_TICK_G, min(self.MAX_SINGLE_TICK_G, imu.gy))
            gx_filt = self._gx_filter.update(gx_in, dt)
            gy_filt = self._gy_filter.update(gy_in, dt)
        else:
            gx_filt = self._gx_filter.update(0.0, dt)
            gy_filt = self._gy_filter.update(0.0, dt)

        gx_eff = apply_deadband(gx_filt, self.deadband_g)
        gy_eff = apply_deadband(gy_filt, self.deadband_g)

        # Chicane lateral sign-reversal hold release: prevents inside-wheel rebound cross-locking!
        curr_gy_sign = 1 if gy_eff > 0.05 else (-1 if gy_eff < -0.05 else 0)
        if curr_gy_sign != 0 and self._prev_gy_sign != 0 and curr_gy_sign != self._prev_gy_sign:
            if curr_gy_sign < 0:
                # Switched Left (+Gy) -> Right (-Gy): FR/RR are now unloaded inside wheels
                self._envelopes[Corner.FR].release_hold()
                self._envelopes[Corner.RR].release_hold()
            else:
                # Switched Right (-Gy) -> Left (+Gy): FL/RL are now unloaded inside wheels
                self._envelopes[Corner.FL].release_hold()
                self._envelopes[Corner.RL].release_hold()
        if curr_gy_sign != 0:
            self._prev_gy_sign = curr_gy_sign

        # Filter GPS speed smoothly (prevents instant +4 click jumps on GPS tunnel re-acquisition)
        raw_speed = (
            gps.speed_kph
            if (use_gps_speed and gps.has_fix and math.isfinite(gps.speed_kph) and 0.0 <= gps.speed_kph <= 350.0)
            else 0.0
        )
        speed_filt = self._speed_filter.update(raw_speed, dt)

        # Stage 2: Continuous additive float targets
        if adaptive_effective:
            brake_g = max(0.0, -gx_eff)
            dive_add = brake_g * preset.dive_gain
            squat_add = max(0.0, gx_eff) * preset.squat_gain
            roll_right_add = max(0.0, gy_eff) * preset.roll_gain   # left turn -> right side
            roll_left_add = max(0.0, -gy_eff) * preset.roll_gain   # right turn -> left side

            speed_add_raw = max(0.0, (speed_filt - self.speed_threshold_kph) / 100.0) * preset.speed_gain
            front_speed_add = min(self.MAX_SPEED_ADD_CLICKS, speed_add_raw)
            # Attenuate rear speed stiffness during hard braking so rear rebound doesn't jack/hop
            brake_atten = max(0.0, min(1.0, 1.0 - max(0.0, brake_g - 0.25) / 0.55))
            rear_speed_add = front_speed_add * brake_atten
        else:
            dive_add = squat_add = roll_right_add = roll_left_add = front_speed_add = rear_speed_add = 0.0

        dynamic_by_corner: dict[Corner, float] = {
            Corner.FL: dive_add + roll_left_add + front_speed_add,
            Corner.FR: dive_add + roll_right_add + front_speed_add,
            Corner.RL: squat_add + roll_left_add + rear_speed_add,
            Corner.RR: squat_add + roll_right_add + rear_speed_add,
        }

        locked = locked_corners or set()
        balanced_targets = self._compute_balanced_targets(faulted_corners) if faulted_corners else None
        results: dict[Corner, CornerPipelineState] = {}

        for corner in ALL_CORNERS:
            base_click = preset.base_clicks[corner]
            trim = self.presets.get_trim(corner)
            eff_base = self.presets.effective_base_click(corner)

            if balanced_targets is not None:
                target_int = balanced_targets[corner]
                raw_target = float(target_int)
                self._envelopes[corner].reset(raw_target)
                envelope = raw_target
                self._quantizers[corner].reset(target_int)
                cmd_click = target_int
            elif corner in locked or not adaptive_effective:
                raw_target = float(eff_base)
                if smooth_static_transition:
                    self._envelopes[corner].release_hold()
                    envelope = self._envelopes[corner].update(raw_target, dt)
                    cmd_click = self._quantizers[corner].update(envelope)
                else:
                    self._envelopes[corner].reset(raw_target)
                    envelope = raw_target
                    self._quantizers[corner].reset(eff_base)
                    cmd_click = eff_base
            else:
                raw_unclamped = float(eff_base) + dynamic_by_corner[corner]
                raw_target = max(
                    float(self.presets.usable_min_click),
                    min(float(self.presets.usable_max_click), raw_unclamped),
                )
                envelope = self._envelopes[corner].update(raw_target, dt)
                cmd_click = self._quantizers[corner].update(envelope)

            actual = (actual_clicks or {}).get(corner, cmd_click)
            moving = (moving_flags or {}).get(corner, False)

            results[corner] = CornerPipelineState(
                base_click=base_click,
                trim=trim,
                raw_target=round(raw_target, 3),
                envelope=round(envelope, 3),
                cmd_click=cmd_click,
                actual_click=actual,
                moving=moving,
            )

        return EngineOutput(
            corners=results,
            filtered_gx=round(gx_filt, 4),
            filtered_gy=round(gy_filt, 4),
            filtered_speed_kph=round(speed_filt, 2),
            adaptive_effective=adaptive_effective,
        )
