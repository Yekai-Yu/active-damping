"""CLI entrypoint for the Active Car Suspension Damping Control System."""

from __future__ import annotations

import argparse
import logging
from pathlib import Path

import uvicorn

from active_damping.profiles import export_json_schemas
from active_damping.runtime import ActiveDampingRuntime
from active_damping.web import create_app


def cli() -> None:
    parser = argparse.ArgumentParser(description="Active Car Suspension Damping Control System")
    parser.add_argument("--config", default="config/app_config.toml", help="Path to app_config.toml")
    parser.add_argument("--mode", choices=["sim", "hardware"], default="sim", help="Execution mode")
    parser.add_argument("--scenario", default="track_lap", help="Initial simulation scenario")
    parser.add_argument(
        "--virtual-axles",
        action="store_true",
        help="Use virtual localhost ESP32s even in hardware mode (great for testing a real RaceBox Mini S on your desk!)",
    )
    parser.add_argument(
        "--racebox-address",
        default=None,
        help="Optional RaceBox Mini S BLE MAC/UUID address to skip scanning",
    )
    parser.add_argument("--host", default=None, help="Override Web UI host (e.g. 0.0.0.0 for phone access)")
    parser.add_argument("--port", type=int, default=None, help="Override Web UI port")
    parser.add_argument(
        "--export-schemas",
        default=None,
        help="Export JSON Schemas to directory and exit",
    )
    args = parser.parse_args()

    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s %(levelname)-7s %(name)s: %(message)s",
    )

    if args.export_schemas:
        written = export_json_schemas(Path(args.export_schemas))
        for name, path in written.items():
            print(f"Exported {name} -> {path}")
        return

    runtime = ActiveDampingRuntime.from_config_files(
        config_path=args.config,
        mode=args.mode,
        initial_scenario=args.scenario,
        use_virtual_axles=True if args.virtual_axles else None,
        racebox_address=args.racebox_address,
    )
    app = create_app(runtime, manage_lifecycle=True)

    host = args.host or runtime.app_config.network.web_host
    port = args.port or runtime.app_config.network.web_port
    uvicorn.run(app, host=host, port=port, log_level="info")


if __name__ == "__main__":
    cli()
