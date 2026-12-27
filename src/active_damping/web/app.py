"""FastAPI + WebSocket backend for live damping control, health alerts, and simulation results."""

from __future__ import annotations

import asyncio
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Any

from fastapi import FastAPI, HTTPException, Query, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, PlainTextResponse, Response
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field

from active_damping.models import AxleName, Corner
from active_damping.runtime import ActiveDampingRuntime

STATIC_DIR = Path(__file__).resolve().parent / "static"


class PresetRequest(BaseModel):
    preset: str


class AdaptiveRequest(BaseModel):
    enabled: bool


class CornerAdjustRequest(BaseModel):
    corner: Corner
    delta: int = Field(ge=-2, le=2)


class UsableBoundsRequest(BaseModel):
    usable_min_click: int
    usable_max_click: int


class AlertAckRequest(BaseModel):
    alert_id: str | None = None


class ScenarioRequest(BaseModel):
    scenario: str
    reset_recorder: bool = True


class ManualInputRequest(BaseModel):
    gx: float | None = None
    gy: float | None = None
    speed_kph: float | None = None


class PauseRequest(BaseModel):
    paused: bool


class FaultRequest(BaseModel):
    action: str
    value: Any = True


def create_app(runtime: ActiveDampingRuntime, *, manage_lifecycle: bool = True) -> FastAPI:
    @asynccontextmanager
    async def lifespan(_app: FastAPI):
        if manage_lifecycle:
            await runtime.start()
        try:
            yield
        finally:
            if manage_lifecycle:
                await runtime.stop()

    app = FastAPI(
        title="Active Suspension Damping Controller",
        version="0.1.0",
        lifespan=lifespan,
    )
    app.state.runtime = runtime

    @app.middleware("http")
    async def no_cache_static(request: Request, call_next):
        response = await call_next(request)
        if request.url.path == "/" or request.url.path.startswith("/static/"):
            response.headers["Cache-Control"] = "no-cache, no-store, must-revalidate"
            response.headers["Pragma"] = "no-cache"
            response.headers["Expires"] = "0"
        return response

    if STATIC_DIR.exists():
        app.mount("/static", StaticFiles(directory=str(STATIC_DIR)), name="static")

    @app.get("/", include_in_schema=False)
    async def index() -> FileResponse:
        return FileResponse(STATIC_DIR / "index.html")

    @app.get("/api/meta")
    async def get_meta() -> dict[str, Any]:
        return runtime.metadata()

    @app.get("/api/state")
    async def get_state() -> dict[str, Any]:
        if runtime.latest_snapshot is None:
            return {"status": "initializing"}
        return runtime.latest_snapshot.model_dump()

    @app.post("/api/preset")
    async def set_preset(req: PresetRequest) -> dict[str, Any]:
        try:
            runtime.select_preset(req.preset)
        except KeyError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        return {"active_preset": runtime.presets.active_preset_name}

    @app.post("/api/adaptive")
    async def set_adaptive(req: AdaptiveRequest) -> dict[str, Any]:
        runtime.set_adaptive(req.enabled)
        return {"adaptive_enabled": runtime.presets.adaptive_enabled}

    @app.post("/api/corner")
    async def adjust_corner(req: CornerAdjustRequest) -> dict[str, Any]:
        new_base = runtime.adjust_corner(req.corner, req.delta)
        return {
            "corner": req.corner.value,
            "trim": runtime.presets.get_trim(req.corner),
            "effective_base_click": new_base,
        }

    @app.post("/api/trims/reset")
    async def reset_trims() -> dict[str, Any]:
        runtime.reset_trims()
        return {"base_clicks": {c.value: v for c, v in runtime.presets.all_effective_base_clicks().items()}}

    @app.post("/api/bounds")
    async def set_bounds(req: UsableBoundsRequest) -> dict[str, Any]:
        try:
            u_min, u_max = runtime.set_usable_bounds(req.usable_min_click, req.usable_max_click)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        return {
            "usable_min_click": u_min,
            "usable_max_click": u_max,
            "min_click": runtime.suspension.min_click,
            "max_click": runtime.suspension.max_click,
        }

    @app.post("/api/bounds/reset")
    async def reset_bounds() -> dict[str, Any]:
        u_min, u_max = runtime.reset_usable_bounds()
        return {
            "usable_min_click": u_min,
            "usable_max_click": u_max,
            "min_click": runtime.suspension.min_click,
            "max_click": runtime.suspension.max_click,
        }

    @app.get("/api/alerts")
    async def get_alerts() -> dict[str, Any]:
        return {
            "active": [a.model_dump() for a in runtime.health.active_alerts],
            "history": [a.model_dump() for a in runtime.health.alert_history],
        }

    @app.post("/api/alerts/ack")
    async def ack_alerts(req: AlertAckRequest) -> dict[str, Any]:
        if req.alert_id:
            ok = runtime.acknowledge_alert(req.alert_id)
            return {"acknowledged": 1 if ok else 0}
        return {"acknowledged": runtime.acknowledge_all_alerts()}

    @app.post("/api/axles/{axle}/calibrated")
    async def mark_calibrated(axle: AxleName) -> dict[str, Any]:
        runtime.mark_axle_calibrated(axle)
        return {"axle": axle.value, "calibrated": True}

    def _require_sim_mode() -> None:
        if runtime.mode != "sim":
            raise HTTPException(status_code=403, detail="Simulation endpoints are disabled in hardware mode.")

    @app.post("/api/faults/reset")
    async def reset_faults() -> dict[str, Any]:
        return {"cleared": runtime.reset_faults()}

    @app.post("/api/sim/scenario")
    async def set_scenario(req: ScenarioRequest) -> dict[str, Any]:
        _require_sim_mode()
        try:
            runtime.set_scenario(req.scenario, reset_recorder=req.reset_recorder)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        return {"scenario": runtime.scenario_driver.scenario}

    @app.post("/api/sim/manual")
    async def set_manual(req: ManualInputRequest) -> dict[str, Any]:
        _require_sim_mode()
        runtime.set_manual_inputs(gx=req.gx, gy=req.gy, speed_kph=req.speed_kph)
        return {
            "scenario": runtime.scenario_driver.scenario,
            "gx": runtime.scenario_driver.manual_gx,
            "gy": runtime.scenario_driver.manual_gy,
            "speed_kph": runtime.scenario_driver.manual_speed_kph,
        }

    @app.post("/api/sim/pause")
    async def set_pause(req: PauseRequest) -> dict[str, Any]:
        _require_sim_mode()
        runtime.set_sim_paused(req.paused)
        return {"paused": req.paused}

    @app.post("/api/sim/reset")
    async def reset_sim() -> dict[str, Any]:
        _require_sim_mode()
        runtime.reset_simulation_run()
        return {"reset": True}

    @app.post("/api/sim/fault")
    async def inject_fault(req: FaultRequest) -> dict[str, Any]:
        _require_sim_mode()
        try:
            state = runtime.inject_fault(req.action, req.value)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        return {"faults": state}

    @app.get("/api/sim/results")
    async def get_sim_results() -> dict[str, Any]:
        return {
            "summary": runtime.recorder.summary().model_dump(),
            "series": runtime.recorder.series(),
            "faults": runtime.fault_state(),
        }

    @app.get("/api/sim/export")
    async def export_sim(fmt: str = Query(default="json", pattern="^(json|csv)$")) -> Response:
        if fmt == "csv":
            return PlainTextResponse(
                content=runtime.recorder.to_csv(),
                media_type="text/csv",
                headers={"Content-Disposition": "attachment; filename=active_damping_sim.csv"},
            )
        return Response(
            content=runtime.recorder.to_json(),
            media_type="application/json",
            headers={"Content-Disposition": "attachment; filename=active_damping_sim.json"},
        )

    @app.websocket("/ws/telemetry")
    async def ws_telemetry(ws: WebSocket) -> None:
        await ws.accept()
        queue = runtime.subscribe()
        last_sent_ts = -1
        try:
            if runtime.latest_snapshot is not None:
                last_sent_ts = runtime.latest_snapshot.timestamp_ms
                await ws.send_json(runtime.latest_snapshot.model_dump())
            while True:
                try:
                    snap = await asyncio.wait_for(queue.get(), timeout=1.0)
                    last_sent_ts = snap.timestamp_ms
                    await ws.send_json(snap.model_dump())
                except asyncio.TimeoutError:
                    # Only send keepalive if a fresher snapshot arrived (never mask a frozen loop!)
                    if runtime.latest_snapshot is not None and runtime.latest_snapshot.timestamp_ms != last_sent_ts:
                        last_sent_ts = runtime.latest_snapshot.timestamp_ms
                        await ws.send_json(runtime.latest_snapshot.model_dump())
        except WebSocketDisconnect:
            pass
        finally:
            runtime.unsubscribe(queue)

    return app
