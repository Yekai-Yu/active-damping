"""Virtual ESP32 axle node speaking the exact Protobuf UDP protocol with stepper physics,
strict 3-state boot handshake, RFC 1982 seq/session ordering, and 1-time NVS crash-fallback memory."""

from __future__ import annotations

import asyncio
from dataclasses import dataclass
from enum import Enum
import logging
import random
import time

from active_damping.comms import axle_pb2
from active_damping.comms.codec import (
    axle_name_to_proto,
    parse_rpi_packet,
    seq_diff_signed,
)
from active_damping.models.types import AxleName

logger = logging.getLogger(__name__)


class AxleLifecycleState(str, Enum):
    BOOT_UNCONFIGURED = "BOOT_UNCONFIGURED"
    BOOT_UNSYNCED = "BOOT_UNSYNCED"
    RUNNING = "RUNNING"


_STATE_TO_PROTO: dict[AxleLifecycleState, int] = {
    AxleLifecycleState.BOOT_UNCONFIGURED: axle_pb2.LIFECYCLE_BOOT_UNCONFIGURED,
    AxleLifecycleState.BOOT_UNSYNCED: axle_pb2.LIFECYCLE_BOOT_UNSYNCED,
    AxleLifecycleState.RUNNING: axle_pb2.LIFECYCLE_RUNNING,
}


@dataclass
class _NvsCrashRecord:
    """Simulated ESP32 NVS slot written ONLY once on rare RPI_TIMEOUT fallback (0 writes in normal driving)."""

    valid: bool = False
    in_progress: bool = False
    left_click: int = 0
    right_click: int = 0


@dataclass
class VirtualAxleFaults:
    powered_on: bool = True
    packet_drop_rate: float = 0.0
    latency_ms: float = 1.5
    jam_left: bool = False
    jam_right: bool = False
    overtravel_left: bool = False
    weak_wifi: bool = False
    overtemp: bool = False
    low_voltage: bool = False


class _VirtualAxleProtocol(asyncio.DatagramProtocol):
    def __init__(self, node: VirtualAxleNode) -> None:
        self._node = node

    def datagram_received(self, data: bytes, addr: tuple[str, int]) -> None:
        self._node._on_udp_packet(data, addr)


class VirtualAxleNode:
    """Simulates a Front or Rear ESP32 + dual TMC2209 stepper controllers over localhost UDP."""

    def __init__(
        self,
        axle: AxleName,
        host: str = "127.0.0.1",
        port: int = 0,
        *,
        initial_left: int = 0,
        initial_right: int = 0,
        rpi_timeout_sec: float = 1.5,
        rng_seed: int | None = None,
    ) -> None:
        self.axle = axle
        self.host = host
        self.requested_port = port
        self.bound_port: int = port
        self.rpi_timeout_sec = rpi_timeout_sec
        self._rng = random.Random(rng_seed)

        self.faults = VirtualAxleFaults()

        # Non-volatile crash-fallback record (survives cut_power / restore_power!)
        self.nvs = _NvsCrashRecord()
        self.nvs_write_count: int = 0

        # Boot/lifecycle state (starts BOOT_UNCONFIGURED just like real ESP32 on cold power-up)
        self.boot_id: int = self._new_boot_id()
        self.boot_time: float = time.monotonic()
        self._last_rx_time: float = time.monotonic()
        self._rpi_timeout_active: bool = False
        self._rpi_timeout_latched_flag: bool = False
        self.state: AxleLifecycleState = AxleLifecycleState.BOOT_UNCONFIGURED
        self.physical_min_click: int = 0
        self.physical_max_click: int = 24
        self.max_clicks_per_sec: float = 8.0
        self._driver_disabled_left: bool = False

        # Continuous motor positions (float clicks), latched targets & static preset fallbacks
        self._pos_left: float = float(initial_left)
        self._pos_right: float = float(initial_right)
        self._target_left: int = initial_left
        self._target_right: int = initial_right
        self._fallback_left: int = initial_left
        self._fallback_right: int = initial_right

        # Session + monotonic sequence tracking
        self._active_session_id: int = 0
        self._retired_session_id: int = 0
        self._last_seq_id: int = 0
        self._rx_drops: int = 0

        self._transport: asyncio.DatagramTransport | None = None
        self._physics_task: asyncio.Task[None] | None = None
        self._running = False

    @property
    def is_configured(self) -> bool:
        """True ONLY when both ConfigCommand and SyncPositionCommand have completed (RUNNING)."""
        return self.state == AxleLifecycleState.RUNNING

    def _new_boot_id(self) -> int:
        return self._rng.randint(1, 0x7FFFFFFF)

    async def start(self) -> int:
        if self._running:
            return self.bound_port
        loop = asyncio.get_running_loop()
        transport, _ = await loop.create_datagram_endpoint(
            lambda: _VirtualAxleProtocol(self),
            local_addr=(self.host, self.requested_port),
        )
        self._transport = transport
        sock = transport.get_extra_info("socket")
        if sock is not None:
            self.bound_port = int(sock.getsockname()[1])
        self._running = True
        self._physics_task = asyncio.create_task(self._physics_loop())
        return self.bound_port

    async def stop(self) -> None:
        self._running = False
        if self._physics_task is not None:
            self._physics_task.cancel()
            try:
                await self._physics_task
            except asyncio.CancelledError:
                pass
            self._physics_task = None
        if self._transport is not None:
            self._transport.close()
            self._transport = None

    # ---- Fault Injection Controls ----

    def cut_power(self) -> None:
        """Simulate sudden ESP32 power cut (RAM lost; NVS crash record persists)."""
        self.faults.powered_on = False

    def restore_power(self) -> None:
        """Simulate cold reboot: fresh boot_id, wiped RAM, NVS crash record preserved."""
        if not self.faults.powered_on:
            self.faults.powered_on = True
            self.boot_id = self._new_boot_id()
            self.boot_time = time.monotonic()
            self._last_rx_time = time.monotonic()
            self._rpi_timeout_active = False
            self._rpi_timeout_latched_flag = False
            self.state = AxleLifecycleState.BOOT_UNCONFIGURED
            self._driver_disabled_left = False
            self._active_session_id = 0
            self._retired_session_id = 0
            self._last_seq_id = 0
            self._rx_drops = 0
            self._pos_left = 0.0
            self._pos_right = 0.0
            self._target_left = 0
            self._target_right = 0
            self._fallback_left = 0
            self._fallback_right = 0

    def reboot(self) -> None:
        self.cut_power()
        self.restore_power()

    # ---- Stepper Physics Loop ----

    async def _physics_loop(self) -> None:
        dt = 0.02  # 50 Hz stepper kinematics
        while self._running:
            if self.faults.powered_on and self.state == AxleLifecycleState.RUNNING:
                # If RPi goes completely silent past rpi_timeout_sec, return smoothly to
                # active static preset fallback AND save 1-time NVS crash record!
                if (time.monotonic() - self._last_rx_time) >= self.rpi_timeout_sec:
                    if not self._rpi_timeout_active:
                        self._rpi_timeout_active = True
                        self._rpi_timeout_latched_flag = True
                        self._target_left = self._fallback_left
                        self._target_right = self._fallback_right
                        need_move = (
                            abs(self._pos_left - self._fallback_left) > 0.05
                            or abs(self._pos_right - self._fallback_right) > 0.05
                        )
                        # Write 1-time NVS record before moving (marks in_progress if moving)
                        self.nvs = _NvsCrashRecord(
                            valid=True,
                            in_progress=need_move,
                            left_click=int(round(self._pos_left)),
                            right_click=int(round(self._pos_right)),
                        )
                        self.nvs_write_count += 1

                step_delta = self.max_clicks_per_sec * dt
                if self.faults.overtravel_left:
                    if not self._driver_disabled_left:
                        next_pos = self._pos_left + step_delta * 2.0
                        if next_pos >= float(self.physical_max_click):
                            self._pos_left = float(self.physical_max_click)
                            self._driver_disabled_left = True
                        else:
                            self._pos_left = next_pos
                else:
                    self._driver_disabled_left = False
                    if not self.faults.jam_left:
                        self._pos_left = self._advance(self._pos_left, float(self._target_left), step_delta)
                        self._pos_left = max(
                            float(self.physical_min_click), min(float(self.physical_max_click), self._pos_left)
                        )
                if not self.faults.jam_right:
                    self._pos_right = self._advance(self._pos_right, float(self._target_right), step_delta)
                    self._pos_right = max(
                        float(self.physical_min_click), min(float(self.physical_max_click), self._pos_right)
                    )

                # Once RPi-timeout fallback finishes settling, finalize NVS record cleanly (1 final write)
                if self._rpi_timeout_active and self.nvs.valid and self.nvs.in_progress:
                    settled_l = abs(self._pos_left - self._fallback_left) <= 0.05 or self.faults.jam_left
                    settled_r = abs(self._pos_right - self._fallback_right) <= 0.05 or self.faults.jam_right
                    if settled_l and settled_r:
                        self.nvs = _NvsCrashRecord(
                            valid=True,
                            in_progress=False,
                            left_click=int(round(self._pos_left)),
                            right_click=int(round(self._pos_right)),
                        )
                        self.nvs_write_count += 1
            await asyncio.sleep(dt)

    @staticmethod
    def _advance(current: float, target: float, max_step: float) -> float:
        diff = target - current
        if abs(diff) <= max_step:
            return target
        return current + (max_step if diff > 0 else -max_step)

    # ---- UDP Packet Handling (Strict Session/Seq Ordering + 3-State Lifecycle Gate) ----

    def _on_udp_packet(self, data: bytes, addr: tuple[str, int]) -> None:
        if not self.faults.powered_on:
            return
        if self.faults.packet_drop_rate > 0.0 and self._rng.random() < self.faults.packet_drop_rate:
            return

        try:
            msg = parse_rpi_packet(data)
        except Exception as exc:
            logger.warning("Virtual %s failed to parse RpiToAxle: %s", self.axle.value, exc)
            return

        payload_type = msg.WhichOneof("payload")
        if msg.seq_id == 0 or payload_type is None:
            # Reject empty/corrupt packets before touching watchdog or sequence state
            return

        # Session & RFC 1982 monotonic sequence guard
        pkt_session = msg.session_id
        if pkt_session != 0 and pkt_session != self._active_session_id:
            if pkt_session == self._retired_session_id:
                # Stale packet from a retired pre-reboot RPi session -> drop
                return
            # New RPi boot session detected -> accept session switch cleanly!
            self._retired_session_id = self._active_session_id
            self._active_session_id = pkt_session
            self._last_seq_id = msg.seq_id
        else:
            if self._last_seq_id != 0:
                diff = seq_diff_signed(msg.seq_id, self._last_seq_id)
                if diff <= 0:
                    # Out-of-order or duplicate UDP packet -> drop silently
                    return
                if diff > 1:
                    self._rx_drops += diff - 1
            self._last_seq_id = msg.seq_id

        self._last_rx_time = time.monotonic()
        self._rpi_timeout_active = False

        # Snapshot whether RPi-timeout fallback occurred so this reply actually reports it!
        report_timeout_flag = self._rpi_timeout_latched_flag

        if self.state == AxleLifecycleState.BOOT_UNCONFIGURED:
            if payload_type == "config":
                cfg = msg.config
                self.physical_min_click = cfg.physical_min_click
                self.physical_max_click = cfg.physical_max_click
                self.max_clicks_per_sec = max(1.0, float(cfg.max_clicks_per_sec))
                self.state = AxleLifecycleState.BOOT_UNSYNCED

        elif self.state == AxleLifecycleState.BOOT_UNSYNCED:
            if payload_type == "config":
                cfg = msg.config
                self.physical_min_click = cfg.physical_min_click
                self.physical_max_click = cfg.physical_max_click
                self.max_clicks_per_sec = max(1.0, float(cfg.max_clicks_per_sec))
            elif payload_type == "sync_pos":
                left_ref = self._clamp_physical(msg.sync_pos.left_click)
                right_ref = self._clamp_physical(msg.sync_pos.right_click)
                self._pos_left = float(left_ref)
                self._pos_right = float(right_ref)
                self._target_left = left_ref
                self._target_right = right_ref
                self._fallback_left = left_ref
                self._fallback_right = right_ref
                if msg.sync_pos.clear_nvs:
                    self.nvs = _NvsCrashRecord()
                self.state = AxleLifecycleState.RUNNING

        elif self.state == AxleLifecycleState.RUNNING:
            # STRICT RUNTIME INVARIANT: ONLY MoveCommand mutates targets or actuates motors!
            if payload_type == "move":
                self._target_left = self._clamp_physical(msg.move.target_left)
                self._target_right = self._clamp_physical(msg.move.target_right)
                self._fallback_left = self._clamp_physical(msg.move.fallback_left)
                self._fallback_right = self._clamp_physical(msg.move.fallback_right)
                # Clear latched RPi-timeout flag & any NVS crash record once RPi actively resumes control
                self._rpi_timeout_latched_flag = False
                if self.nvs.valid:
                    self.nvs = _NvsCrashRecord()

        resp_bytes = self._build_response(
            ack_seq_id=msg.seq_id,
            echo_ts=msg.timestamp_ms,
            echo_session_id=pkt_session,
            report_timeout_flag=report_timeout_flag,
        )
        delay_sec = max(0.0, self.faults.latency_ms / 1000.0)
        if delay_sec <= 0.0:
            self._send_reply(resp_bytes, addr)
        else:
            loop = asyncio.get_running_loop()
            loop.call_later(delay_sec, self._send_reply, resp_bytes, addr)

    def _send_reply(self, payload: bytes, addr: tuple[str, int]) -> None:
        if self._transport is not None and self.faults.powered_on:
            self._transport.sendto(payload, addr)

    def _clamp_physical(self, click: int) -> int:
        return max(self.physical_min_click, min(self.physical_max_click, int(click)))

    def _build_response(
        self,
        *,
        ack_seq_id: int,
        echo_ts: int,
        echo_session_id: int,
        report_timeout_flag: bool,
    ) -> bytes:
        flags = axle_pb2.FAULT_NONE
        if not self.is_configured:
            flags |= axle_pb2.FAULT_UNCONFIGURED
        if self.faults.jam_left or self._driver_disabled_left:
            flags |= axle_pb2.FAULT_LEFT_STALL
        if self._driver_disabled_left:
            flags |= axle_pb2.FAULT_DRIVER_DISABLED
        if self.faults.overtravel_left:
            flags |= axle_pb2.FAULT_POS_UNCERTAIN
        if self.faults.jam_right:
            flags |= axle_pb2.FAULT_RIGHT_STALL
        if self.faults.low_voltage:
            flags |= axle_pb2.FAULT_LOW_VOLTAGE
        if self.faults.overtemp:
            flags |= axle_pb2.FAULT_MCU_OVERTEMP
        if report_timeout_flag or self._rpi_timeout_active:
            flags |= axle_pb2.FAULT_RPI_TIMEOUT

        rssi = -86 if self.faults.weak_wifi else (-54 if self.axle == AxleName.FRONT else -63)
        temp_c = 84 if self.faults.overtemp else (41 if self.axle == AxleName.FRONT else 46)
        supply_mv = 4350 if self.faults.low_voltage else 5010
        uptime = int(max(0.0, time.monotonic() - self.boot_time))

        moving_left = (
            self.is_configured
            and abs(self._target_left - self._pos_left) > 0.05
            and not self.faults.jam_left
            and not self._driver_disabled_left
        )
        moving_right = (
            self.is_configured
            and abs(self._target_right - self._pos_right) > 0.05
            and not self.faults.jam_right
        )

        resp = axle_pb2.AxleToRpi(
            ack_seq_id=ack_seq_id & 0xFFFFFFFF,
            echo_timestamp_ms=echo_ts & 0xFFFFFFFF,
            boot_id=self.boot_id,
            axle_id=axle_name_to_proto(self.axle),
            is_configured=self.is_configured,
            actual_left=int(round(self._pos_left)),
            actual_right=int(round(self._pos_right)),
            target_left=self._target_left,
            target_right=self._target_right,
            moving_left=moving_left,
            moving_right=moving_right,
            echo_session_id=echo_session_id & 0xFFFFFFFF,
            lifecycle_state=_STATE_TO_PROTO[self.state],
            has_nvs_position=self.nvs.valid,
            nvs_left=self.nvs.left_click if self.nvs.valid else 0,
            nvs_right=self.nvs.right_click if self.nvs.valid else 0,
            nvs_pos_uncertain=self.nvs.in_progress if self.nvs.valid else False,
            health=axle_pb2.AxleHealth(
                fault_flags=flags,
                wifi_rssi_dbm=rssi,
                uptime_sec=uptime,
                mcu_temp_c=temp_c,
                supply_mv=supply_mv,
                rx_packet_drops=self._rx_drops,
            ),
        )
        return resp.SerializeToString()
