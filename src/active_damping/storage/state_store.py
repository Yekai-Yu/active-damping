"""SQLite WAL-mode atomic state persistence for presets, trims, positions, and alert logs."""

from __future__ import annotations

from contextlib import closing
from pathlib import Path
import sqlite3

from active_damping.models.types import Alert, AxleName, Corner, PersistedState
from active_damping.profiles.schemas import SuspensionProfile


class StateStore:
    """Persists active damping state atomically so RPi survives power cycles cleanly."""

    def __init__(self, db_path: str | Path) -> None:
        self.db_path = Path(db_path)
        self.db_path.parent.mkdir(parents=True, exist_ok=True)
        self._init_db()

    def _connect(self) -> sqlite3.Connection:
        conn = sqlite3.connect(self.db_path, timeout=5.0)
        conn.execute("PRAGMA journal_mode=WAL;")
        conn.execute("PRAGMA synchronous=NORMAL;")
        return conn

    def _init_db(self) -> None:
        with closing(self._connect()) as conn, conn:
            conn.execute(
                """
                CREATE TABLE IF NOT EXISTS kv_state (
                    key TEXT PRIMARY KEY,
                    payload TEXT NOT NULL,
                    updated_ms INTEGER NOT NULL
                )
                """
            )
            conn.execute(
                """
                CREATE TABLE IF NOT EXISTS alert_log (
                    id TEXT PRIMARY KEY,
                    code TEXT NOT NULL,
                    severity TEXT NOT NULL,
                    component TEXT NOT NULL,
                    message TEXT NOT NULL,
                    created_ms INTEGER NOT NULL,
                    resolved_ms INTEGER
                )
                """
            )

    def load_state(self, profile: SuspensionProfile) -> PersistedState:
        """Load persisted state, clamping physical positions strictly to PHYSICAL bounds [min_click, max_click]."""
        default_clicks = dict(profile.presets["daily"].base_clicks)
        with closing(self._connect()) as conn:
            row = conn.execute(
                "SELECT payload FROM kv_state WHERE key = 'persisted_state'"
            ).fetchone()
        if row is None:
            return PersistedState(
                profile_id=profile.profile_id,
                active_preset="daily",
                adaptive_enabled=profile.presets["daily"].adaptive_enabled,
                usable_min_click=profile.effective_usable_min,
                usable_max_click=profile.effective_usable_max,
                corner_trims={},
                last_confirmed_clicks=default_clicks,
                clean_shutdown=True,
                needs_calibration={AxleName.FRONT: False, AxleName.REAR: False},
            )

        state = PersistedState.model_validate_json(row[0])
        if state.profile_id != profile.profile_id:
            state.profile_id = profile.profile_id
            state.corner_trims = {}
            state.usable_min_click = profile.effective_usable_min
            state.usable_max_click = profile.effective_usable_max

        u_min = state.usable_min_click if state.usable_min_click is not None else profile.effective_usable_min
        u_max = state.usable_max_click if state.usable_max_click is not None else profile.effective_usable_max
        u_min = max(profile.min_click, min(profile.max_click - 1, u_min))
        u_max = max(u_min + 1, min(profile.max_click, u_max))
        state.usable_min_click = u_min
        state.usable_max_click = u_max

        # CRITICAL: last_confirmed_clicks represents physical damper shaft reality ->
        # clamp ONLY to PHYSICAL [min_click, max_click], NEVER to soft usable bounds!
        state.last_confirmed_clicks = {
            c: profile.clamp_click(
                state.last_confirmed_clicks.get(c, default_clicks[c]),
                low=profile.min_click,
                high=profile.max_click,
            )
            for c in Corner
        }
        if state.active_preset not in profile.presets:
            state.active_preset = "daily"
        for axle in AxleName:
            state.needs_calibration.setdefault(axle, False)
        return state

    def save_state(self, state: PersistedState) -> None:
        payload = state.model_dump_json()
        with closing(self._connect()) as conn, conn:
            conn.execute(
                """
                INSERT INTO kv_state (key, payload, updated_ms)
                VALUES ('persisted_state', ?, ?)
                ON CONFLICT(key) DO UPDATE SET
                    payload = excluded.payload,
                    updated_ms = excluded.updated_ms
                """,
                (payload, state.updated_ms),
            )

    def log_alert(self, alert: Alert) -> None:
        with closing(self._connect()) as conn, conn:
            conn.execute(
                """
                INSERT INTO alert_log (id, code, severity, component, message, created_ms, resolved_ms)
                VALUES (?, ?, ?, ?, ?, ?, ?)
                ON CONFLICT(id) DO UPDATE SET
                    message = excluded.message,
                    resolved_ms = excluded.resolved_ms
                """,
                (
                    alert.id,
                    alert.code,
                    alert.severity.value,
                    alert.component,
                    alert.message,
                    alert.created_ms,
                    alert.resolved_ms,
                ),
            )

    def recent_alerts(self, limit: int = 50) -> list[dict[str, object]]:
        with closing(self._connect()) as conn:
            rows = conn.execute(
                """
                SELECT id, code, severity, component, message, created_ms, resolved_ms
                FROM alert_log
                ORDER BY created_ms DESC
                LIMIT ?
                """,
                (limit,),
            ).fetchall()
        return [
            {
                "id": r[0],
                "code": r[1],
                "severity": r[2],
                "component": r[3],
                "message": r[4],
                "created_ms": r[5],
                "resolved_ms": r[6],
            }
            for r in rows
        ]
