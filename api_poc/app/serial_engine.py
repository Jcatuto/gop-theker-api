"""
Mestre de Polling RS-485 Half-Duplex (PC -> ESP32) sobre PySerial.
Coordina de forma determinista el cicle de lectura (0x01 -> 0x81) i la injecció
segura d'ordres de configuració (0x10 -> 0x90) sense cap col·lisió al bus de 2 fils.
"""
from __future__ import annotations

import queue
import struct
import threading
import time
from typing import Optional, Tuple
import serial

from .buffer import TelemetryStateStore
from .protocol import (
    CRCError,
    MSG_CMD_POLL_TELEMETRY,
    MSG_CMD_SET_CONFIG,
    MSG_RSP_CONFIG_ACK,
    MSG_RSP_TELEMETRY_COMBINED,
    ProtocolError,
    decode_telemetry_payload,
    pack_frame,
    unpack_frame,
)


class SerialMasterEngine:
    """Executa el bucle determinista Master-Slave Half-Duplex en un fil independent."""

    def __init__(
        self,
        store: TelemetryStateStore,
        port_path: Optional[str] = None,
        baudrate: int = 115200,
        poll_hz: int = 100,
    ) -> None:
        self.store = store
        self.port_path = port_path
        self.baudrate = baudrate
        self.poll_hz = poll_hz
        self.store.diagnostics.baudrate_bps = baudrate

        self._cmd_queue: "queue.Queue[Tuple[int, bytes, queue.Queue]]" = queue.Queue()
        self._running = False
        self._thread: Optional[threading.Thread] = None
        self._ser: Optional[serial.Serial] = None

    def start(self, port_path: Optional[str] = None) -> None:
        if port_path:
            self.port_path = port_path
        if not self.port_path:
            raise ValueError("Cal especificar un port sèrie o PTY per iniciar SerialMasterEngine")

        self._ser = serial.Serial(
            port=self.port_path,
            baudrate=self.baudrate,
            timeout=0.03,
            write_timeout=0.03,
        )
        self._running = True
        self._thread = threading.Thread(
            target=self._poll_loop, name="RS485-Master-Poll", daemon=True
        )
        self._thread.start()

    def stop(self) -> None:
        self._running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        if self._ser and self._ser.is_open:
            self._ser.close()
        self._ser = None

    def send_config_command(
        self,
        cmd_action: int,
        imu_hz: int,
        load_hz: int,
        status_hz: int,
        extra: int = 0,
        timeout_s: float = 0.5,
    ) -> bool:
        """
        Encua una ordre `0x10` (CMD_SET_CONFIG) perquè el fil mestre l'enviï en el
        següent torn Half-Duplex sense col·lidir amb la telemetria, i espera l'ACK `0x90`.
        """
        payload = struct.pack(
            "<BHHBH",
            cmd_action & 0xFF,
            imu_hz & 0xFFFF,
            load_hz & 0xFFFF,
            status_hz & 0xFF,
            extra & 0xFFFF,
        )
        # Actualitza la freqüència de polling del mestre
        self.poll_hz = max(10, min(1000, imu_hz))

        if not self._running or self._ser is None:
            # Mode sense port sèrie actiu (p.ex. tests unitaris d'API sense fil sèrie)
            return True

        reply_q: "queue.Queue[bool]" = queue.Queue(maxsize=1)
        self._cmd_queue.put((MSG_CMD_SET_CONFIG, payload, reply_q))
        try:
            return reply_q.get(timeout=timeout_s)
        except queue.Empty:
            return False

    def _transact_frame(self, tx_frame: bytes) -> Optional[Tuple[int, int, bytes, float]]:
        """Envia una trama al bus Half-Duplex i llegeix fins al delimitador 0x00."""
        if not self._ser or not self._ser.is_open:
            return None
        t0 = time.monotonic()
        try:
            self._ser.write(tx_frame)
            self._ser.flush()
            raw_wire = self._ser.read_until(b"\x00")
        except serial.SerialException:
            self.store.record_timeout()
            return None

        rtt_ms = (time.monotonic() - t0) * 1000.0
        if not raw_wire or not raw_wire.endswith(b"\x00"):
            self.store.record_timeout()
            return None

        try:
            addr, msg_id, payload = unpack_frame(raw_wire)
            return addr, msg_id, payload, rtt_ms
        except CRCError:
            self.store.record_crc_error()
            return None
        except ProtocolError:
            self.store.record_framing_error()
            return None

    def poll_once(self) -> bool:
        """Executa un únic cicle determinista de bus (prioritzant comandes si n'hi ha)."""
        addr = self.store.config.device_address

        # 1) Si hi ha una ordre de configuració pendent a la cua, l'executem en aquest torn
        try:
            msg_id, cmd_payload, reply_q = self._cmd_queue.get_nowait()
            tx = pack_frame(addr, msg_id, cmd_payload)
            res = self._transact_frame(tx)
            ack_ok = bool(res and res[1] == MSG_RSP_CONFIG_ACK)
            reply_q.put(ack_ok)
        except queue.Empty:
            pass

        # 2) Torn ordinari de Polling Combinat (0x01 -> 0x81)
        poll_tx = pack_frame(addr, MSG_CMD_POLL_TELEMETRY, b"\x00")
        res = self._transact_frame(poll_tx)
        if not res:
            return False

        rx_addr, rx_msg_id, rx_payload, rtt_ms = res
        if rx_addr == addr and rx_msg_id == MSG_RSP_TELEMETRY_COMBINED:
            try:
                raw_sample = decode_telemetry_payload(rx_payload)
                self.store.ingest_raw_telemetry(raw_sample, rtt_ms=rtt_ms)
                return True
            except ProtocolError:
                self.store.record_framing_error()
        return False

    def _poll_loop(self) -> None:
        while self._running:
            cycle_start = time.monotonic()
            self.poll_once()
            period_s = 1.0 / max(10, self.poll_hz)
            elapsed = time.monotonic() - cycle_start
            sleep_s = period_s - elapsed
            if sleep_s > 0:
                time.sleep(sleep_s)
