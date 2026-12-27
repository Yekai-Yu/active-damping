"""Standalone live 25 Hz RaceBox Mini S BLE tester (works on Windows, macOS, Linux, and RPi 5).

Usage:
    pip install bleak
    python scripts/test_racebox.py
    python scripts/test_racebox.py --address AA:BB:CC:DD:EE:FF
"""

from __future__ import annotations

import argparse
import asyncio
import logging

from active_damping.hal.hardware import RaceBoxMiniSProvider
from active_damping.profiles import RaceBoxConfig, load_app_config


async def main() -> None:
    parser = argparse.ArgumentParser(description="Live 25 Hz RaceBox Mini S BLE telemetry viewer")
    parser.add_argument("--config", default="config/app_config.toml", help="Path to app_config.toml")
    parser.add_argument("--prefix", default=None, help="BLE advertisement name prefix")
    parser.add_argument("--address", default=None, help="Optional BLE MAC/UUID address")
    parser.add_argument("--scan", action="store_true", help="Ignore saved address in app_config.toml and scan by name")
    parser.add_argument("--invert-gx", action="store_true", help="Invert longitudinal G sign")
    parser.add_argument("--invert-gy", action="store_true", help="Invert lateral G sign")
    parser.add_argument("--swap-xy", action="store_true", help="Swap X and Y axes")
    args = parser.parse_args()

    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)-7s %(message)s")

    try:
        base_cfg = load_app_config(args.config).racebox
    except Exception:
        base_cfg = RaceBoxConfig()

    cfg = RaceBoxConfig(
        device_name_prefix=args.prefix or base_cfg.device_name_prefix,
        device_address=None if args.scan else (args.address or base_cfg.device_address),
        known_devices_path=base_cfg.known_devices_path,
        known_connect_timeout_sec=base_cfg.known_connect_timeout_sec,
        invert_gx=args.invert_gx or base_cfg.invert_gx,
        invert_gy=args.invert_gy or base_cfg.invert_gy,
        swap_xy=args.swap_xy or base_cfg.swap_xy,
    )
    provider = RaceBoxMiniSProvider(cfg)
    await provider.start()
    print("Waiting for RaceBox Mini S BLE connection (press Ctrl+C to quit)...")
    try:
        while True:
            await asyncio.sleep(0.2)
            s = provider.last_sample
            if not provider.connected or s is None:
                print("\r[DISCONNECTED] Scanning / waiting for packets...                          ", end="", flush=True)
            else:
                fix = f"3D ({s.satellites} sat)" if s.fix_status >= 3 else (f"2D ({s.satellites} sat)" if s.fix_status == 2 else "NO FIX")
                chg = "+" if s.charging else ""
                print(
                    f"\r[CONNECTED {provider.device_name or provider.device_address}] "
                    f"Gx={s.gx:+.3f}G  Gy={s.gy:+.3f}G  Gz={s.gz:+.3f}G  |  "
                    f"Speed={s.speed_kph:5.1f} km/h  |  {fix:12s}  |  "
                    f"Batt={s.battery_pct}%{chg}  pkts={provider.packets_received}  err={provider.checksum_errors}  ",
                    end="",
                    flush=True,
                )
    except KeyboardInterrupt:
        print("\nStopping RaceBox BLE...")
    finally:
        await provider.stop()


if __name__ == "__main__":
    asyncio.run(main())
