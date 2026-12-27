# Active Car Suspension Damping Control System

A modular Raspberry Pi 5 active suspension damping controller with dual Wi-Fi UDP ESP32 axle controllers (Front: `FL`/`FR`, Rear: `RL`/`RR`), compact Protobuf wire protocol, fault alerting/recovery, and a full software-only simulation + offline-ready Web UI.

## Quick Start (Simulation Mode)

1. **Activate virtual environment**:
   ```powershell
   .\.venv\Scripts\Activate.ps1
   ```
2. **Start the simulator + Web Dashboard**:
   ```powershell
   active-damping --mode sim --scenario track_lap
   ```
   Open **http://127.0.0.1:8080** in your browser.

   To view from your phone on the same Wi-Fi network:
   ```powershell
   active-damping --mode sim --host 0.0.0.0 --port 8080
   ```
3. **Run the automated test suite (Phases 1–4)**:
   ```powershell
   pytest -v
   ```

## Phase 4: Live RaceBox Mini S Bench Testing (25 Hz BLE GNSS + IMU)

1. **Install BLE dependency**:
   ```powershell
   pip install bleak
   ```
2. **Verify your RaceBox Mini S live stream in the terminal**:
   ```powershell
   python scripts/test_racebox.py
   ```
3. **Run the real RaceBox Mini S with Virtual ESP32s in the Web UI (before ESP32 hardware arrives)**:
   ```powershell
   active-damping --mode hardware --virtual-axles --host 0.0.0.0 --port 8080
   ```
   Tilt or move your RaceBox Mini S and watch live 25 Hz G-forces and 4-corner damping respond in the dashboard. Turning off RaceBox automatically triggers `IMU_FAULT` (`FAILSAFE_STATIC`) and reverts cleanly to your active Daily/Track preset.
4. **Full Hardware Mode (real RaceBox Mini S + real Front/Rear ESP32s)**:
   Update `front_host` / `rear_host` in `config/app_config.toml` and run:
   ```powershell
   active-damping --mode hardware --host 0.0.0.0 --port 8080
   ```

## Architecture Highlights

- **Separated Config Contracts (`config/`)**:
  - `config/profiles/fortune_auto_24.toml` — `SuspensionProfile` (0–24 clicks + coilover-specific `daily` & `track` presets).
  - `config/actuators/nema17_tmc2209.toml` — `ActuatorProfile` (`clicks_per_turn`, `motor_steps_per_rev`, `microsteps`, `max_motor_rpm`, per-corner direction invert).
  - Exported JSON Schemas live in `config/schemas/`.
- **Compact Protobuf Wire Protocol (`protocol/axle.proto`)**:
  - Separate `RpiToAxle` (~14 bytes hot-path `MoveCommand`, plus `ConfigCommand`, `SyncPositionCommand`, `HeartbeatPing`) and `AxleToRpi` (~35 bytes position ack + `AxleHealth` bitmask, Wi-Fi RSSI, MCU temp, supply mV, packet drops, `boot_id`).
  - Recompile bindings with `python scripts/compile_proto.py`.
- **5-Stage Anti-Chatter Control Engine (`src/active_damping/control/`)**:
  - IMU low-pass filter (~5 Hz) + deadband → continuous float additive targets (Dive/Squat/Roll/Speed) → fast-attack / peak-hold / smooth-release envelope → Schmitt-trigger hysteresis quantizer (`±0.65` clicks) → bounds clamping & fail-safe overrides.
- **Health Supervisor & Automated Recovery (`src/active_damping/health/`)**:
  - Detects GPS loss & multipath spikes (`DEGRADED_NO_GPS`), IMU freeze/flatline/sustained spike (`FAILSAFE_STATIC`, despiking isolated 1-tick kerb hits), ESP32 offline/unconfigured/reboot (`AXLE_OFFLINE`, `AXLE_REBOOTED`), stepper stall/over-limit/latched lag (`FAILSAFE_ACTUATOR_BALANCE`, `FAILSAFE_MULTI_FAULT`), weak Wi-Fi RSSI, MCU overtemp, and motion-interlocked relayed ignition-off shutdown.
  - **Authoritative ESP32 State Sync**: Uses per-boot `session_id` + RFC 1982 sequence filtering, strict 3-state boot handshake (`BOOT_UNCONFIGURED → BOOT_UNSYNCED → RUNNING`), live ESP32 position adoption on RPi reboot, and 1-time ESP32 NVS crash-fallback memory (zero flash writes during normal driving).
- **Atomic SQLite State Store (`src/active_damping/storage/`)**:
  - Persists active preset, adaptive toggle, 4-corner trims, and last-confirmed click positions in WAL mode across power cycles.
