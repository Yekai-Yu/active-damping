"""Phase 3 tests: FastAPI REST endpoints, live WebSocket telemetry, fault API, and simulation exports."""

from __future__ import annotations

from pathlib import Path
import time

from fastapi.testclient import TestClient

from active_damping.profiles import ActuatorProfile, AppConfig, SuspensionProfile, WatchdogConfig
from active_damping.runtime import ActiveDampingRuntime
from active_damping.web import create_app


def _make_test_app(tmp_path: Path):
    cfg = AppConfig(
        state_db_path=str(tmp_path / "web_state.sqlite3"),
        control_hz=50.0,
        watchdog=WatchdogConfig(
            axle_timeout_ms=250,
            imu_timeout_ms=150,
            gps_timeout_ms=300,
            shutdown_grace_sec=0.5,
        ),
    )
    rt = ActiveDampingRuntime(
        app_config=cfg,
        suspension=SuspensionProfile(),
        actuator=ActuatorProfile(max_motor_rpm=120.0),
        mode="sim",
        ephemeral_udp_ports=True,
        initial_scenario="track_lap",
    )
    return create_app(rt, manage_lifecycle=True)


def test_web_dashboard_rest_and_websocket(tmp_path: Path) -> None:
    app = _make_test_app(tmp_path)
    with TestClient(app) as client:
        # Static UI assets
        res_html = client.get("/")
        assert res_html.status_code == 200
        assert "ACTIVE DAMPING" in res_html.text
        assert client.get("/static/styles.css").status_code == 200
        assert client.get("/static/app.js").status_code == 200

        # Metadata
        meta = client.get("/api/meta").json()
        assert meta["suspension_profile"]["profile_id"] == "fortune_auto_500_24"
        assert "track_lap" in meta["scenarios"]

        # Let simulation tick for a moment
        time.sleep(0.25)

        # WebSocket telemetry streaming
        with client.websocket_connect("/ws/telemetry") as ws:
            snap = ws.receive_json()
            assert snap["profile_id"] == "fortune_auto_500_24"
            assert set(snap["corners"].keys()) == {"FL", "FR", "RL", "RR"}
            assert "front" in snap["axles"] and "rear" in snap["axles"]

        # Switch preset, toggle adaptive, adjust independent corners
        assert client.post("/api/preset", json={"preset": "track"}).json()["active_preset"] == "track"
        assert client.post("/api/adaptive", json={"enabled": False}).json()["adaptive_enabled"] is False
        adj = client.post("/api/corner", json={"corner": "FL", "delta": 2}).json()
        assert adj["effective_base_click"] == 18
        assert client.post("/api/trims/reset").status_code == 200

        # Usable click bounds update & validation
        b_res = client.post("/api/bounds", json={"usable_min_click": 5, "usable_max_click": 18}).json()
        assert b_res["usable_min_click"] == 5 and b_res["usable_max_click"] == 18
        # Single huge delta (+10) rejected by API guardrail ([-2, +2])
        assert client.post("/api/corner", json={"corner": "FL", "delta": 10}).status_code == 422
        # Valid +2 steps clamp cleanly at usable_max_click=18
        assert client.post("/api/corner", json={"corner": "FL", "delta": 2}).json()["effective_base_click"] == 18
        assert client.post("/api/corner", json={"corner": "FL", "delta": 2}).json()["effective_base_click"] == 18
        # Invalid bounds rejected
        assert client.post("/api/bounds", json={"usable_min_click": 20, "usable_max_click": 10}).status_code == 400
        assert client.post("/api/bounds/reset").status_code == 200
        assert client.post("/api/trims/reset").status_code == 200

        # Manual override & fault injection + alert acknowledgement
        assert client.post("/api/adaptive", json={"enabled": True}).status_code == 200
        man = client.post("/api/sim/manual", json={"gx": -0.60, "gy": 0.0, "speed_kph": 80.0}).json()
        assert man["scenario"] == "manual"

        client.post("/api/sim/fault", json={"action": "imu_freeze", "value": True})
        time.sleep(0.15)
        alerts = client.get("/api/alerts").json()
        assert any(a["code"] == "IMU_FAULT" for a in alerts["active"])
        ack = client.post("/api/alerts/ack", json={}).json()
        assert ack["acknowledged"] >= 1
        client.post("/api/sim/fault", json={"action": "clear_all", "value": True})

        # Simulation results & JSON/CSV export
        results = client.get("/api/sim/results").json()
        assert results["summary"]["sample_count"] > 0
        assert len(results["series"]) > 0

        exp_json = client.get("/api/sim/export?fmt=json")
        assert exp_json.status_code == 200
        assert "summary" in exp_json.json()

        exp_csv = client.get("/api/sim/export?fmt=csv")
        assert exp_csv.status_code == 200
        assert "FL_raw,FL_env,FL_cmd,FL_act" in exp_csv.text
