"""Async UDP Protobuf transport between RPi 5 and Front/Rear ESP32 axle controllers.

Hardened guarantees:
  - Per-RPi-boot random session_id + RFC 1982 signed 32-bit sequence filtering (rejects stale/reordered ACKs).
  - Source peer IP/port validation (rejects spoofed or mis-flashed axle packets).
  - Strict sequential, rate-limited 1-step boot handshake (PING -> CONFIG -> SYNC_POS -> MOVE);
    NEVER sends MoveCommand before ESP32 reports RUNNING state!
  - Authoritative ESP32 -> RPi state adoption on RPi reboot (both live RUNNING telemetry AND 1-time NVS crash record).
"""

from __future__ import annotations

import asyncio
from collections.abc import Callable
import logging
import random
import time

from active_damping.comms import axle_pb2
from active_damping.comms.codec import (
    LIFECYCLE_PROTO_TO_STR,
    build_config_packet,
    build_move_packet,
    build_ping_packet,
    build_sync_pos_packet,
    parse_axle_packet,
    proto_health_to_model,
    proto_to_axle_name,
    seq_diff_signed,
)
from active_damping.hal.base import AxleTransport
from active_damping.models.types import AxleName, AxleStatus
from active_damping.profiles.schemas import ActuatorProfile, SuspensionProfile, WatchdogConfig

logger = logging.getLogger(__name__)


class _UDPClientProtocol(asyncio.DatagramProtocol):
    def __init__(self, on_datagram: Callable[[bytes, tuple[str, int]], None]) -> None:
        self._on_datagram = on_datagram

    def datagram_received(self, data: bytes, addr: tuple[str, int]) -> None:
        self._on_datagram(data, addr)

    def error_received(self, exc: Exception) -> None:
        logger.debug("UDP socket error (expected when peer offline): %s", exc)


class UDPAxleTransport(AxleTransport):
    """Manages hardened UDP Protobuf links to Front and Rear ESP32 nodes."""

    HANDSHAKE_INTERVAL_MS = 60

    def __init__(
        self,
        *,
        endpoints: dict[AxleName, tuple[str, int]],
        suspension: SuspensionProfile,
        actuator: ActuatorProfile,
        watchdog: WatchdogConfig,
        get_persisted_axle_clicks: Callable[[AxleName], tuple[int, int]],
        on_axle_reboot: Callable[[AxleName, bool, int], None] | None = None,
        on_axle_resynced: Callable[[AxleName, int], None] | None = None,
        on_live_position: Callable[[AxleName, int, int, int], None] | None = None,
        on_nvs_position_recovered: Callable[[AxleName, int, int, bool, int], None] | None = None,
        now_ms_fn: Callable[[], int] | None = None,
    ) -> None:
        self.endpoints = dict(endpoints)
        self.suspension = suspension
        self.actuator = actuator
        self.watchdog = watchdog
        self._get_persisted = get_persisted_axle_clicks
        self._on_reboot = on_axle_reboot
        self._on_resynced = on_axle_resynced
        self._on_live_position = on_live_position
        self._on_nvs_recovered = on_nvs_position_recovered
        self._now_ms = now_ms_fn or (lambda: int(time.monotonic() * 1000))

        self.session_id: int = random.randint(1, 0x7FFFFFFF)
        self._transport: asyncio.DatagramTransport | None = None
        self._seq: dict[AxleName, int] = {AxleName.FRONT: 0, AxleName.REAR: 0}
        self._last_ack_seq: dict[AxleName, int] = {AxleName.FRONT: 0, AxleName.REAR: 0}
        self._last_handshake_ms: dict[AxleName, int] = {AxleName.FRONT: -1000, AxleName.REAR: -1000}
        self._last_cmd_sent: dict[AxleName, tuple[int, int] | None] = {AxleName.FRONT: None, AxleName.REAR: None}
        self._config_version = 1
        self._awaiting_resync: dict[AxleName, bool] = {AxleName.FRONT: False, AxleName.REAR: False}
        self._status: dict[AxleName, AxleStatus] = {
            axle: AxleStatus(axle=axle) for axle in AxleName
        }

    async def start(self) -> None:
        if self._transport is not None:
            return
        loop = asyncio.get_running_loop()
        transport, _ = await loop.create_datagram_endpoint(
            lambda: _UDPClientProtocol(self._handle_datagram),
            local_addr=("0.0.0.0", 0),
        )
        self._transport = transport

    async def stop(self) -> None:
        if self._transport is not None:
            self._transport.close()
            self._transport = None

    def _next_seq(self, axle: AxleName) -> int:
        nxt = (self._seq[axle] + 1) & 0xFFFFFFFF
        if nxt == 0:
            nxt = 1
        self._seq[axle] = nxt
        return nxt

    def _send_raw(self, axle: AxleName, payload: bytes) -> None:
        if self._transport is None:
            return
        addr = self.endpoints[axle]
        self._transport.sendto(payload, addr)

    async def send_config(self, axle: AxleName, now_ms: int) -> None:
        seq = self._next_seq(axle)
        pkt = build_config_packet(
            seq_id=seq,
            timestamp_ms=now_ms,
            axle=axle,
            suspension=self.suspension,
            actuator=self.actuator,
            config_version=self._config_version,
            session_id=self.session_id,
        )
        self._send_raw(axle, pkt)

    async def send_sync_position(
        self,
        axle: AxleName,
        left_click: int,
        right_click: int,
        now_ms: int,
        *,
        clear_nvs: bool = False,
    ) -> None:
        seq = self._next_seq(axle)
        pkt = build_sync_pos_packet(
            seq_id=seq,
            timestamp_ms=now_ms,
            left_click=left_click,
            right_click=right_click,
            clear_nvs=clear_nvs,
            session_id=self.session_id,
        )
        self._send_raw(axle, pkt)

    async def send_ping(self, axle: AxleName, now_ms: int) -> None:
        seq = self._next_seq(axle)
        pkt = build_ping_packet(seq_id=seq, timestamp_ms=now_ms, session_id=self.session_id)
        self._send_raw(axle, pkt)

    async def send_move(
        self,
        axle: AxleName,
        target_left: int,
        target_right: int,
        now_ms: int,
        *,
        fallback_left: int | None = None,
        fallback_right: int | None = None,
    ) -> None:
        """Send MoveCommand ONLY when axle is online AND RUNNING; otherwise advance 1-step handshake safely."""
        st = self.get_status(axle)

        if not st.online:
            # Never send blind MoveCommand before discovering live ESP32 state/faults!
            if now_ms - self._last_handshake_ms[axle] >= self.HANDSHAKE_INTERVAL_MS:
                self._last_handshake_ms[axle] = now_ms
                await self.send_ping(axle, now_ms)
            return

        if not st.configured:
            if now_ms - self._last_handshake_ms[axle] < self.HANDSHAKE_INTERVAL_MS:
                return
            self._last_handshake_ms[axle] = now_ms

            if st.lifecycle_state == "BOOT_UNCONFIGURED":
                await self.send_config(axle, now_ms)
            elif st.lifecycle_state == "BOOT_UNSYNCED":
                if st.has_nvs_position:
                    # ESP32 crash-fallback NVS is authoritative over stale RPi SQLite!
                    if self._on_nvs_recovered is not None:
                        self._on_nvs_recovered(axle, st.nvs_left, st.nvs_right, st.nvs_pos_uncertain, now_ms)
                    await self.send_sync_position(axle, st.nvs_left, st.nvs_right, now_ms, clear_nvs=True)
                else:
                    left_pos, right_pos = self._get_persisted(axle)
                    await self.send_sync_position(axle, left_pos, right_pos, now_ms, clear_nvs=False)
            return

        # Axle is online AND RUNNING -> send MoveCommand
        self._last_cmd_sent[axle] = (target_left, target_right)
        seq = self._next_seq(axle)
        pkt = build_move_packet(
            seq_id=seq,
            timestamp_ms=now_ms,
            target_left=target_left,
            target_right=target_right,
            fallback_left=fallback_left,
            fallback_right=fallback_right,
            session_id=self.session_id,
        )
        self._send_raw(axle, pkt)

    def _handle_datagram(self, data: bytes, addr: tuple[str, int]) -> None:
        try:
            msg = parse_axle_packet(data)
            axle = proto_to_axle_name(msg.axle_id)
        except Exception as exc:
            logger.warning("Failed to parse AxleToRpi packet: %s", exc)
            return

        # Validate peer endpoint to prevent spoofed or mis-flashed axle cross-talk
        expected_host, expected_port = self.endpoints[axle]
        if addr[0] != expected_host or addr[1] != expected_port:
            logger.warning(
                "Rejected UDP packet claiming %s from unexpected peer %s (expected %s:%d)",
                axle.value,
                addr,
                expected_host,
                expected_port,
            )
            return

        # Drop packets belonging to a previous RPi session
        if msg.echo_session_id != 0 and msg.echo_session_id != self.session_id:
            return

        now_ms = self._now_ms()
        prev = self._status[axle]
        prev_boot_id = prev.boot_id
        rebooted = prev_boot_id != 0 and msg.boot_id != prev_boot_id

        # Reject stale/reordered ACKs within the same boot_id
        if not rebooted and self._last_ack_seq[axle] != 0 and msg.ack_seq_id != 0:
            if seq_diff_signed(msg.ack_seq_id, self._last_ack_seq[axle]) <= 0:
                return
        if msg.ack_seq_id != 0:
            self._last_ack_seq[axle] = msg.ack_seq_id

        # Unsigned 32-bit RTT diff (safe across 49.7-day rollover)
        rtt_ms = float(((now_ms & 0xFFFFFFFF) - msg.echo_timestamp_ms) & 0xFFFFFFFF)
        if rtt_ms > 10000:
            rtt_ms = 0.0

        health = proto_health_to_model(msg.health)
        lifecycle_str = LIFECYCLE_PROTO_TO_STR.get(msg.lifecycle_state, "BOOT_UNCONFIGURED")
        is_running = bool(msg.is_configured) and lifecycle_str == "RUNNING"

        # Detect mid-move reboot accurately (including in-flight commands before last ACK)
        last_cmd = self._last_cmd_sent[axle]
        cmd_in_flight = (
            last_cmd is not None
            and (last_cmd[0] != prev.actual_left or last_cmd[1] != prev.actual_right)
        )
        was_moving = (
            prev.moving_left
            or prev.moving_right
            or prev.actual_left != prev.target_left
            or prev.actual_right != prev.target_right
            or cmd_in_flight
        )
        needs_cal = prev.needs_calibration or (rebooted and was_moving) or bool(msg.nvs_pos_uncertain)

        self._status[axle] = AxleStatus(
            axle=axle,
            online=True,
            configured=is_running,
            lifecycle_state=lifecycle_str,
            boot_id=msg.boot_id,
            rtt_ms=round(rtt_ms, 2),
            actual_left=msg.actual_left,
            actual_right=msg.actual_right,
            target_left=msg.target_left,
            target_right=msg.target_right,
            moving_left=bool(msg.moving_left),
            moving_right=bool(msg.moving_right),
            needs_calibration=needs_cal,
            has_nvs_position=bool(msg.has_nvs_position),
            nvs_left=msg.nvs_left,
            nvs_right=msg.nvs_right,
            nvs_pos_uncertain=bool(msg.nvs_pos_uncertain),
            last_ack_ms=now_ms,
            health=health,
        )

        # Immediately record authoritative live position when RUNNING (avoid 1-tick stale loss on rapid reboot!)
        if is_running and not (msg.health.fault_flags & axle_pb2.FAULT_POS_UNCERTAIN):
            if self._on_live_position is not None:
                self._on_live_position(axle, msg.actual_left, msg.actual_right, now_ms)

        if rebooted:
            self._awaiting_resync[axle] = True
            self._last_handshake_ms[axle] = -1000  # Allow immediate next-step handshake
            if self._on_reboot is not None:
                self._on_reboot(axle, was_moving, now_ms)

        if not is_running:
            # Advance single step of boot handshake (rate-limited, never storms!)
            if now_ms - self._last_handshake_ms[axle] >= self.HANDSHAKE_INTERVAL_MS:
                self._last_handshake_ms[axle] = now_ms
                if lifecycle_str == "BOOT_UNCONFIGURED":
                    seq_cfg = self._next_seq(axle)
                    self._send_raw(
                        axle,
                        build_config_packet(
                            seq_id=seq_cfg,
                            timestamp_ms=now_ms,
                            axle=axle,
                            suspension=self.suspension,
                            actuator=self.actuator,
                            config_version=self._config_version,
                            session_id=self.session_id,
                        ),
                    )
                elif lifecycle_str == "BOOT_UNSYNCED":
                    if msg.has_nvs_position:
                        if self._on_nvs_recovered is not None:
                            self._on_nvs_recovered(
                                axle, msg.nvs_left, msg.nvs_right, bool(msg.nvs_pos_uncertain), now_ms
                            )
                        seq_sync = self._next_seq(axle)
                        self._send_raw(
                            axle,
                            build_sync_pos_packet(
                                seq_id=seq_sync,
                                timestamp_ms=now_ms,
                                left_click=msg.nvs_left,
                                right_click=msg.nvs_right,
                                clear_nvs=True,
                                session_id=self.session_id,
                            ),
                        )
                    else:
                        left_pos, right_pos = self._get_persisted(axle)
                        seq_sync = self._next_seq(axle)
                        self._send_raw(
                            axle,
                            build_sync_pos_packet(
                                seq_id=seq_sync,
                                timestamp_ms=now_ms,
                                left_click=left_pos,
                                right_click=right_pos,
                                clear_nvs=False,
                                session_id=self.session_id,
                            ),
                        )
        elif self._awaiting_resync[axle]:
            self._awaiting_resync[axle] = False
            if self._on_resynced is not None:
                self._on_resynced(axle, now_ms)

    def clear_calibration_flag(self, axle: AxleName) -> None:
        self._status[axle].needs_calibration = False

    def get_status(self, axle: AxleName) -> AxleStatus:
        st = self._status[axle]
        now_ms = self._now_ms()
        if st.online and st.last_ack_ms > 0 and (now_ms - st.last_ack_ms) > self.watchdog.axle_timeout_ms:
            st = st.model_copy(update={"online": False})
            self._status[axle] = st
        return st
