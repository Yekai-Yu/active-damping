"""Preset, independent 4-corner trim, and operating click-window manager."""

from __future__ import annotations

from active_damping.models.types import ALL_CORNERS, Corner
from active_damping.profiles.schemas import PresetConfig, SuspensionProfile


class PresetManager:
    """Manages active preset selection, adaptive toggle, usable click bounds, and per-corner trims."""

    def __init__(
        self,
        profile: SuspensionProfile,
        active_preset: str = "daily",
        adaptive_enabled: bool | None = None,
        trims: dict[str, dict[Corner, int]] | None = None,
        usable_min_click: int | None = None,
        usable_max_click: int | None = None,
    ) -> None:
        self.profile = profile
        if active_preset not in profile.presets:
            active_preset = "daily"
        self.active_preset_name = active_preset

        init_min = profile.effective_usable_min if usable_min_click is None else int(usable_min_click)
        init_max = profile.effective_usable_max if usable_max_click is None else int(usable_max_click)
        self.usable_min_click = profile.min_click
        self.usable_max_click = profile.max_click

        self.trims: dict[str, dict[Corner, int]] = {}
        for name in profile.presets:
            src = (trims or {}).get(name, {})
            self.trims[name] = {c: int(src.get(c, 0)) for c in ALL_CORNERS}

        self.set_usable_bounds(init_min, init_max)

        if adaptive_enabled is None:
            self.adaptive_enabled = self.current_preset.adaptive_enabled
        else:
            self.adaptive_enabled = adaptive_enabled

    @property
    def current_preset(self) -> PresetConfig:
        return self.profile.presets[self.active_preset_name]

    def available_presets(self) -> list[str]:
        return list(self.profile.presets.keys())

    def set_usable_bounds(self, usable_min: int, usable_max: int) -> tuple[int, int]:
        """Set operating lower & upper click bounds inside physical [min_click, max_click]."""
        u_min = int(usable_min)
        u_max = int(usable_max)
        if u_min < self.profile.min_click or u_max > self.profile.max_click or u_min >= u_max:
            raise ValueError(
                f"Usable bounds [{u_min}, {u_max}] must satisfy "
                f"{self.profile.min_click} <= usable_min < usable_max <= {self.profile.max_click}"
            )
        self.usable_min_click = u_min
        self.usable_max_click = u_max
        # Re-clamp trims across all presets so base+trim stays within the new usable window
        for name, preset in self.profile.presets.items():
            for c in ALL_CORNERS:
                base = preset.base_clicks[c]
                min_trim = self.usable_min_click - base
                max_trim = self.usable_max_click - base
                self.trims[name][c] = max(min_trim, min(max_trim, self.trims[name][c]))
        return (self.usable_min_click, self.usable_max_click)

    def reset_usable_bounds(self) -> tuple[int, int]:
        return self.set_usable_bounds(self.profile.effective_usable_min, self.profile.effective_usable_max)

    def select_preset(self, name: str) -> PresetConfig:
        if name not in self.profile.presets:
            raise KeyError(f"Unknown preset '{name}'. Available: {self.available_presets()}")
        self.active_preset_name = name
        return self.current_preset

    def set_adaptive(self, enabled: bool) -> None:
        self.adaptive_enabled = bool(enabled)

    def get_trim(self, corner: Corner) -> int:
        return self.trims[self.active_preset_name][corner]

    def set_trim(self, corner: Corner, trim: int) -> int:
        base = self.current_preset.base_clicks[corner]
        min_trim = self.usable_min_click - base
        max_trim = self.usable_max_click - base
        clamped = max(min_trim, min(max_trim, int(trim)))
        self.trims[self.active_preset_name][corner] = clamped
        return clamped

    def adjust_corner(self, corner: Corner, delta: int) -> int:
        """Adjust an individual corner's effective base click by delta (+/-) within usable bounds."""
        new_trim = self.get_trim(corner) + int(delta)
        self.set_trim(corner, new_trim)
        return self.effective_base_click(corner)

    def reset_trims(self) -> None:
        self.trims[self.active_preset_name] = {c: 0 for c in ALL_CORNERS}
        # Ensure zero-trim still respects tightened usable bounds
        self.set_usable_bounds(self.usable_min_click, self.usable_max_click)

    def effective_base_click(self, corner: Corner) -> int:
        base = self.current_preset.base_clicks[corner]
        trim = self.get_trim(corner)
        return self.profile.clamp_click(base + trim, low=self.usable_min_click, high=self.usable_max_click)

    def all_effective_base_clicks(self) -> dict[Corner, int]:
        return {c: self.effective_base_click(c) for c in ALL_CORNERS}
