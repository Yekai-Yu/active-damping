"""RaceBox Mini / Mini S / Micro official 25 Hz BLE protocol provider (GNSS + 6-axis IMU).

Implements the open RaceBox Nordic UART Service (NUS) binary protocol:
  - Service UUID: 6E400001-B5A3-F393-E0A9-E50E24DCCA9E
  - TX Notify:    6E400003-B5A3-F393-E0A9-E50E24DCCA9E
  - Frame format: UBX-style [0xB5, 0x62, class=0xFF, id=0x01, len_lo=80, len_hi=0, <80-byte payload>, CK_A, CK_B]
  - Streams BOTH 25 Hz GNSS (speed, fix status, satellites) AND 25 Hz 6-axis IMU (Gx/Gy/Gz in milli-g + gyro).
"""

from __future__ import annotations

import asyncio
from collections.abc import Callable
from dataclasses import dataclass
import json
import logging
from pathlib import Path
import struct
import time

from active_damping.hal.base import GPSProvider, IMUProvider
from active_damping.models.types import GPSReading, IMUReading
from active_damping.profiles.schemas import RaceBoxConfig

logger = logging.getLogger(__name__)

RACEBOX_UART_SERVICE_UUID = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
RACEBOX_UART_RX_UUID = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
RACEBOX_UART_TX_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"

RACEBOX_SYNC = b"\xb5\x62"
RACEBOX_DATA_CLASS = 0xFF
RACEBOX_DATA_ID = 0x01
RACEBOX_DATA_LEN = 80
RACEBOX_FRAME_LEN = 6 + RACEBOX_DATA_LEN + 2  # 88 bytes total


def ubx_checksum(body: bytes | bytearray | memoryview) -> tuple[int, int]:
    """Compute standard 8-bit UBX Fletcher checksum (CK_A, CK_B) over class..payload."""
    ck_a = 0
    ck_b = 0
    for byte in body:
        ck_a = (ck_a + byte) & 0xFF
        ck_b = (ck_b + ck_a) & 0xFF
    return ck_a, ck_b


@dataclass(frozen=True)
class RaceBoxSample:
    """Decoded 25 Hz RaceBox Data Message (0xFF 0x01)."""

    itow_ms: int
    fix_status: int       # 0=no fix, 2=2D, 3=3D
    fix_valid: bool       # bit 0 of fix_flags
    satellites: int
    lat_deg: float
    lon_deg: float
    speed_kph: float
    gx: float             # Longitudinal G (+accel, -brake)
    gy: float             # Lateral G
    gz: float             # Vertical G (~+1.0G flat)
    gyro_x_dps: float
    gyro_y_dps: float
    gyro_z_dps: float
    battery_pct: int
    charging: bool
    received_ms: int


def build_racebox_data_packet(
    *,
    gx: float = 0.0,
    gy: float = 0.0,
    gz: float = 1.0,
    speed_kph: float = 0.0,
    fix_status: int = 3,
    fix_valid: bool = True,
    satellites: int = 12,
    lat_deg: float = 37.3382,
    lon_deg: float = -121.8863,
    gyro_x_dps: float = 0.0,
    gyro_y_dps: float = 0.0,
    gyro_z_dps: float = 0.0,
    battery_pct: int = 95,
    charging: bool = False,
    itow_ms: int = 1000,
) -> bytes:
    """Build a spec-compliant 88-byte RaceBox Data Message (for unit tests & offline replay)."""
    payload = bytearray(RACEBOX_DATA_LEN)
    struct.pack_into("<I", payload, 0, itow_ms & 0xFFFFFFFF)
    struct.pack_into("<H", payload, 4, 2026)
    payload[6] = 12
    payload[7] = 4
    payload[20] = fix_status & 0xFF
    payload[21] = 0x01 if fix_valid else 0x00
    payload[23] = max(0, min(255, satellites))
    struct.pack_into("<i", payload, 24, int(round(lon_deg * 1e7)))
    struct.pack_into("<i", payload, 28, int(round(lat_deg * 1e7)))
    speed_mm_s = int(round(speed_kph / 0.0036))
    struct.pack_into("<i", payload, 48, speed_mm_s)
    batt_byte = (max(0, min(100, battery_pct)) & 0x7F) | (0x80 if charging else 0x00)
    payload[67] = batt_byte
    struct.pack_into("<h", payload, 68, max(-32768, min(32767, int(round(gx * 1000.0)))))
    struct.pack_into("<h", payload, 70, max(-32768, min(32767, int(round(gy * 1000.0)))))
    struct.pack_into("<h", payload, 72, max(-32768, min(32767, int(round(gz * 1000.0)))))
    struct.pack_into("<h", payload, 74, max(-32768, min(32767, int(round(gyro_x_dps * 100.0)))))
    struct.pack_into("<h", payload, 76, max(-32768, min(32767, int(round(gyro_y_dps * 100.0)))))
    struct.pack_into("<h", payload, 78, max(-32768, min(32767, int(round(gyro_z_dps * 100.0)))))

    header_body = struct.pack("<BBH", RACEBOX_DATA_CLASS, RACEBOX_DATA_ID, RACEBOX_DATA_LEN) + bytes(payload)
    ck_a, ck_b = ubx_checksum(header_body)
    return RACEBOX_SYNC + header_body + bytes((ck_a, ck_b))


class RaceBoxStreamParser:
    """Stateful BLE notification byte-stream reassembler & UBX frame validator."""

    MAX_BUFFER_BYTES = 4096

    def __init__(
        self,
        *,
        swap_xy: bool = False,
        invert_gx: bool = False,
        invert_gy: bool = False,
    ) -> None:
        self.swap_xy = swap_xy
        self.invert_gx = invert_gx
        self.invert_gy = invert_gy
        self._buf = bytearray()
        self.packets_decoded: int = 0
        self.checksum_errors: int = 0

    def reset(self) -> None:
        self._buf.clear()

    def feed(self, chunk: bytes | bytearray, now_ms: int) -> list[RaceBoxSample]:
        """Append incoming BLE notification bytes and return all valid decoded RaceBox samples."""
        self._buf.extend(chunk)
        if len(self._buf) > self.MAX_BUFFER_BYTES:
            del self._buf[: len(self._buf) - self.MAX_BUFFER_BYTES]

        samples: list[RaceBoxSample] = []
        while True:
            sync_idx = self._buf.find(RACEBOX_SYNC)
            if sync_idx < 0:
                # Keep trailing 0xB5 if split across BLE MTU chunks
                if self._buf and self._buf[-1] == 0xB5:
                    del self._buf[:-1]
                else:
                    self._buf.clear()
                break
            if sync_idx > 0:
                del self._buf[:sync_idx]

            # Need at least 6-byte UBX header
            if len(self._buf) < 6:
                break

            msg_class = self._buf[2]
            msg_id = self._buf[3]
            payload_len = struct.unpack_from("<H", self._buf, 4)[0]

            # Guard against bogus lengths from random 0xB5 0x62 collisions
            if payload_len > 512:
                del self._buf[:2]
                continue

            total_len = 6 + payload_len + 2
            if len(self._buf) < total_len:
                break

            body = bytes(self._buf[2 : 6 + payload_len])
            exp_a, exp_b = ubx_checksum(body)
            got_a = self._buf[6 + payload_len]
            got_b = self._buf[6 + payload_len + 1]

            if got_a != exp_a or got_b != exp_b:
                self.checksum_errors += 1
                # Re-sync past the sync header in case 0xB5 0x62 appeared inside payload noise
                del self._buf[:2]
                continue

            if msg_class == RACEBOX_DATA_CLASS and msg_id == RACEBOX_DATA_ID and payload_len >= RACEBOX_DATA_LEN:
                payload = bytes(self._buf[6 : 6 + payload_len])
                samples.append(self._decode_data_payload(payload, now_ms))
                self.packets_decoded += 1

            del self._buf[:total_len]

        return samples

    def _decode_data_payload(self, payload: bytes, now_ms: int) -> RaceBoxSample:
        itow_ms = struct.unpack_from("<I", payload, 0)[0]
        fix_status = payload[20]
        fix_flags = payload[21]
        satellites = payload[23]
        lon_raw, lat_raw = struct.unpack_from("<ii", payload, 24)
        speed_mm_s = struct.unpack_from("<i", payload, 48)[0]
        batt_byte = payload[67]
        gx_mg, gy_mg, gz_mg, rx_cdps, ry_cdps, rz_cdps = struct.unpack_from("<hhhhhh", payload, 68)

        gx = gx_mg / 1000.0
        gy = gy_mg / 1000.0
        gz = gz_mg / 1000.0
        if self.swap_xy:
            gx, gy = gy, gx
        if self.invert_gx:
            gx = -gx
        if self.invert_gy:
            gy = -gy

        speed_kph = max(0.0, speed_mm_s * 0.0036)
        return RaceBoxSample(
            itow_ms=itow_ms,
            fix_status=fix_status,
            fix_valid=bool(fix_flags & 0x01) and fix_status >= 2,
            satellites=satellites,
            lat_deg=round(lat_raw / 1e7, 7),
            lon_deg=round(lon_raw / 1e7, 7),
            speed_kph=round(speed_kph, 2),
            gx=round(gx, 4),
            gy=round(gy, 4),
            gz=round(gz, 4),
            gyro_x_dps=round(rx_cdps / 100.0, 2),
            gyro_y_dps=round(ry_cdps / 100.0, 2),
            gyro_z_dps=round(rz_cdps / 100.0, 2),
            battery_pct=batt_byte & 0x7F,
            charging=bool(batt_byte & 0x80),
            received_ms=now_ms,
        )


class _RaceBoxIMUView(IMUProvider):
    def __init__(self, parent: RaceBoxMiniSProvider) -> None:
        self._parent = parent

    async def read(self, now_ms: int) -> IMUReading:
        return self._parent.read_imu(now_ms)


class _RaceBoxGPSView(GPSProvider):
    def __init__(self, parent: RaceBoxMiniSProvider) -> None:
        self._parent = parent

    async def read(self, now_ms: int) -> GPSReading:
        return self._parent.read_gps(now_ms)


class KnownRaceBoxStore:
    """Persists previously seen RaceBox BLE addresses (like a BLE known_hosts cache)."""

    def __init__(self, path: str | Path) -> None:
        self.path = Path(path)

    def load(self) -> list[dict[str, str]]:
        if not self.path.exists():
            return []
        try:
            raw = json.loads(self.path.read_text(encoding="utf-8"))
            if isinstance(raw, list):
                return [
                    {"address": str(item["address"]), "name": str(item.get("name", ""))}
                    for item in raw
                    if isinstance(item, dict) and item.get("address")
                ]
        except Exception as exc:
            logger.warning("Failed to read known RaceBox cache %s: %s", self.path, exc)
        return []

    def remember(self, address: str, name: str = "") -> list[dict[str, str]]:
        """Insert or promote a RaceBox device to most-recently-used and save atomically."""
        entries = [e for e in self.load() if e["address"].lower() != address.lower()]
        entries.insert(0, {"address": address, "name": name})
        entries = entries[:8]
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            tmp = self.path.with_suffix(".tmp")
            tmp.write_text(json.dumps(entries, indent=2), encoding="utf-8")
            tmp.replace(self.path)
        except Exception as exc:
            logger.warning("Failed to save known RaceBox cache %s: %s", self.path, exc)
        return entries


class RaceBoxMiniSProvider:
    """Async BLE client for RaceBox Mini / Mini S / Micro supplying BOTH IMUProvider & GPSProvider."""

    def __init__(
        self,
        config: RaceBoxConfig | None = None,
        *,
        now_ms_fn: Callable[[], int] | None = None,
    ) -> None:
        self.config = config or RaceBoxConfig()
        self._now_ms = now_ms_fn or (lambda: int(time.monotonic() * 1000))
        self.known_store = KnownRaceBoxStore(self.config.known_devices_path)
        self.parser = RaceBoxStreamParser(
            swap_xy=self.config.swap_xy,
            invert_gx=self.config.invert_gx,
            invert_gy=self.config.invert_gy,
        )
        self.imu_provider: IMUProvider = _RaceBoxIMUView(self)
        self.gps_provider: GPSProvider = _RaceBoxGPSView(self)

        self.connected: bool = False
        self.device_name: str | None = None
        self.device_address: str | None = self.config.device_address
        self.last_sample: RaceBoxSample | None = None
        self._last_rx_ms: int = 0
        self._running: bool = False
        self._task: asyncio.Task[None] | None = None
        self._disconnect_event: asyncio.Event | None = None

    @property
    def packets_received(self) -> int:
        return self.parser.packets_decoded

    @property
    def checksum_errors(self) -> int:
        return self.parser.checksum_errors

    def ingest_notification(self, data: bytes | bytearray, now_ms: int | None = None) -> list[RaceBoxSample]:
        """Process raw BLE notification bytes (also callable directly in tests/offline replay)."""
        ts = self._now_ms() if now_ms is None else now_ms
        samples = self.parser.feed(data, ts)
        if samples:
            self.last_sample = samples[-1]
            self._last_rx_ms = ts
        return samples

    def mark_disconnected(self) -> None:
        self.connected = False
        self.parser.reset()
        if self._disconnect_event is not None:
            self._disconnect_event.set()

    def read_imu(self, now_ms: int) -> IMUReading:
        sample = self.last_sample
        if not self.connected or sample is None:
            return IMUReading(gx=0.0, gy=0.0, gz=1.0, timestamp_ms=self._last_rx_ms, valid=False)
        return IMUReading(
            gx=sample.gx,
            gy=sample.gy,
            gz=sample.gz,
            timestamp_ms=sample.received_ms,
            valid=True,
        )

    def read_gps(self, now_ms: int) -> GPSReading:
        sample = self.last_sample
        if not self.connected or sample is None:
            return GPSReading(speed_kph=0.0, has_fix=False, satellites=0, timestamp_ms=self._last_rx_ms)
        return GPSReading(
            speed_kph=sample.speed_kph,
            has_fix=sample.fix_valid,
            satellites=sample.satellites,
            timestamp_ms=sample.received_ms,
        )

    async def start(self) -> None:
        """Start background BLE scan/connect/reconnect loop (requires optional 'bleak' package)."""
        if self._running:
            return
        try:
            import bleak  # noqa: F401
        except ImportError as exc:
            raise RuntimeError(
                "RaceBox Mini S BLE support requires the 'bleak' package. "
                "Install it with: pip install bleak (or pip install -e '.[hardware]')"
            ) from exc

        self._running = True
        self._task = asyncio.create_task(self._ble_loop())

    async def stop(self) -> None:
        self._running = False
        if self._disconnect_event is not None:
            self._disconnect_event.set()
        if self._task is not None:
            self._task.cancel()
            try:
                await self._task
            except asyncio.CancelledError:
                pass
            self._task = None
        self.connected = False

    def _candidate_known_addresses(self) -> list[str]:
        """Return ordered unique known addresses: explicit config override first, then persisted known cache."""
        candidates: list[str] = []
        if self.config.device_address:
            candidates.append(self.config.device_address)
        for entry in self.known_store.load():
            addr = entry["address"]
            if all(addr.lower() != c.lower() for c in candidates):
                candidates.append(addr)
        return candidates

    async def _discover_device(self):
        """Try persisted/known RaceBox addresses first for fast connect, then fall back to full BLE discovery."""
        from bleak import BleakScanner

        prefix = self.config.device_name_prefix
        for known_addr in self._candidate_known_addresses():
            logger.info("Checking known RaceBox Mini S (%s)...", known_addr)
            found = await BleakScanner.find_device_by_address(
                known_addr,
                timeout=self.config.known_connect_timeout_sec,
            )
            if found is not None:
                return found
            logger.info("Known RaceBox (%s) not advertising — falling back to discovery...", known_addr)

        logger.info("Scanning for BLE device matching '%s*'...", prefix)
        return await BleakScanner.find_device_by_filter(
            lambda d, _adv: bool(d.name and d.name.startswith(prefix)),
            timeout=self.config.scan_timeout_sec,
        )

    async def _ble_loop(self) -> None:
        from bleak import BleakClient

        cached_device = None

        while self._running:
            try:
                device = cached_device
                if device is None:
                    device = await self._discover_device()
                    if device is None:
                        logger.warning(
                            "RaceBox Mini S not found during scan; retrying in %.1fs...",
                            self.config.reconnect_delay_sec,
                        )
                        await asyncio.sleep(self.config.reconnect_delay_sec)
                        continue

                    cached_device = device
                    self.device_name = device.name or self.device_name
                    self.device_address = device.address

                self._disconnect_event = asyncio.Event()

                def _on_disconnect(_client) -> None:
                    logger.warning(
                        "RaceBox Mini S BLE disconnected (%s) — failing safe to static preset",
                        device.address,
                    )
                    self.mark_disconnected()

                def _on_notify(_sender, data: bytearray) -> None:
                    self.ingest_notification(data)

                logger.info("Connecting to RaceBox Mini S (%s)...", device.address)
                # Pass the discovered BLEDevice object directly (avoids a redundant 5-6s second OS scan!)
                async with BleakClient(device, disconnected_callback=_on_disconnect, timeout=10.0) as client:
                    self.parser.reset()
                    await client.start_notify(RACEBOX_UART_TX_UUID, _on_notify)
                    self.connected = True
                    self.known_store.remember(device.address, device.name or self.device_name or "")
                    logger.info(
                        "RaceBox Mini S connected and streaming 25 Hz GNSS + IMU (%s)",
                        device.address,
                    )
                    while self._running and not self._disconnect_event.is_set():
                        await asyncio.sleep(0.25)
                    try:
                        await client.stop_notify(RACEBOX_UART_TX_UUID)
                    except Exception:
                        pass
            except asyncio.CancelledError:
                break
            except Exception as exc:
                cached_device = None
                logger.warning("RaceBox BLE error: %s — retrying in %.1fs", exc, self.config.reconnect_delay_sec)
            finally:
                self.connected = False

            if self._running:
                await asyncio.sleep(self.config.reconnect_delay_sec)
