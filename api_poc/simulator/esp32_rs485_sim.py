"""
Emulador de la PCB Sensor ZYQORA-THEKER (ESP32-WROOM-32E + ISM6HG256X + ADS1220)
sobre port sèrie virtual POSIX (`pty`) o canal en memòria per a la validació Fita 4 (Etapes G i K).

Comportament Half-Duplex Master-Slave:
- Escolta trames COBS+CRC16 del PC Mestre (`0x01` POLL_TELEMETRY, `0x03` GET_STATUS, `0x10` SET_CONFIG).
- Genera dades cinemàtiques realistes (gravetat + oscil·lació de braç robòtic + quaternions SFLP unitaris
  + pic High-g quan es simula un impacte + força de cèl·lula de càrrega ADS1220 24 bits).
- Permet injectar per programari errors de CRC, trames COBS corruptes, salts de seqüència o pics High-g
  per validar la resiliència de l'API (Etapa K).
"""
from __future__ import annotations

import math
import os
import select
import struct
import threading
import time
from typing import Optional, Tuple

from app.protocol import (
    CFG_ACTION_REBOOT,
    CFG_ACTION_TARE,
    FLAG_HIGH_G_IMPACT,
    FLAG_LOADCELL_CALIBRATED,
    FLAG_SFLP_VALID,
    MSG_CMD_GET_STATUS,
    MSG_CMD_POLL_TELEMETRY,
    MSG_CMD_SET_CONFIG,
    MSG_RSP_CONFIG_ACK,
    MSG_RSP_DEVICE_STATUS,
    MSG_RSP_TELEMETRY_COMBINED,
     ProtocolError,
    RawTelemetryPayload,
    encode_telemetry_payload,
    pack_frame,
    unpack_frame,
)

GRAVITY_MS2 = 9.80665


class ESP32SensorSimulator:
    """Simulador determinista de la placa de canell robòtic sobre un descriptor PTY."""

    def __init__(self, device_address: int = 1) -> None:
        self.device_address = device_address
        self.seq: int = 0
        self._start_mono = time.monotonic()

        # Estat físic simulat del braç i la càrrega
        self.simulated_mass_kg: float = 15.0  # Paquet estàndard de 15 kg (~147.1 N)
        self.tare_adc_zero: int = 8_388_608
        self.adc_codes_per_newton: float = 1000.0  # scale = 0.001 N/code
        self.simulated_high_g_peak: float = 1.25
        self.simulated_v_bus_v: float = 48.10
        self.simulated_temp_c: float = 35.8
        self.status_flags: int = FLAG_LOADCELL_CALIBRATED | FLAG_SFLP_VALID

        # Injecció de fallades per a proves de l'Etapa K
        self.inject_crc_corruption_count: int = 0
        self.inject_sequence_jump: int = 0
        self.silence_responses: bool = False
        self.crc_err_counter_mcu: int = 0

        # Config rebuda del PC
        self.imu_hz: int = 100
        self.load_hz: int = 100
        self.status_hz: int = 1
        self.reboots_count: int = 0

        self._master_fd: Optional[int] = None
        self._slave_fd: Optional[int] = None
        self._slave_name: Optional[str] = None
        self._running = False
        self._thread: Optional[threading.Thread] = None

    @property
    def slave_port_path(self) -> str:
        if not self._slave_name:
            raise RuntimeError("El PTY del simulador no està obert")
        return self._slave_name

    def start_pty(self) -> str:
        """Crea un parell PTY (master per al simulador ESP32, slave per a PySerial del servidor)."""
        master_fd, slave_fd = os.openpty()
        self._master_fd = master_fd
        self._slave_fd = slave_fd
        self._slave_name = os.ttyname(slave_fd)
        self._running = True
        self._thread = threading.Thread(
            target=self._pty_loop, name="ESP32-RS485-Sim", daemon=True
        )
        self._thread.start()
        return self._slave_name

    def stop_pty(self) -> None:
        self._running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        for fd in (self._master_fd, self._slave_fd):
            if fd is not None:
                try:
                    os.close(fd)
                except OSError:
                    pass
        self._master_fd = None
        self._slave_fd = None

    def generate_telemetry_sample(self) -> RawTelemetryPayload:
        """Genera una mostra física coherent d'IMU (ISM6HG256X) i Cèl·lula (ADS1220)."""
        elapsed = time.monotonic() - self._start_mono
        if self.inject_sequence_jump > 0:
            self.seq = (self.seq + self.inject_sequence_jump) & 0xFFFF
            self.inject_sequence_jump = 0
        self.seq = (self.seq + 1) & 0xFFFF
        mcu_us = int(elapsed * 1_000_000) & 0xFFFFFFFF

        # Moviment suau sinusoidal del braç robòtic
        omega = 2.0 * math.pi * 0.5  # 0.5 Hz
        ax = 0.35 * math.sin(omega * elapsed)
        ay = 0.25 * math.cos(omega * elapsed)
        az = GRAVITY_MS2 + 0.15 * math.sin(2.0 * omega * elapsed)

        wx = 0.08 * math.cos(omega * elapsed)
        wy = -0.06 * math.sin(omega * elapsed)
        wz = 0.12 * math.sin(0.5 * omega * elapsed)

        # Quaternió unitari d'inclinació lleugera
        half_angle = 0.05 * math.sin(omega * elapsed)
        qw = math.cos(half_angle)
        qx = math.sin(half_angle) * 0.6
        qy = math.sin(half_angle) * 0.8
        qz = 0.0
        norm = math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz)
        qw, qx, qy, qz = qw / norm, qx / norm, qy / norm, qz / norm

        # Força a la cèl·lula de càrrega
        force_n = self.simulated_mass_kg * GRAVITY_MS2
        raw_adc = int(round(self.tare_adc_zero + force_n * self.adc_codes_per_newton))

        flags = self.status_flags
        if self.simulated_high_g_peak >= 8.0:
            flags |= FLAG_HIGH_G_IMPACT
        else:
            flags &= ~FLAG_HIGH_G_IMPACT

        return RawTelemetryPayload(
            seq=self.seq,
            mcu_timestamp_us=mcu_us,
            status_flags=flags,
            ax_ms2=ax,
            ay_ms2=ay,
            az_ms2=az,
            high_g_peak_g=self.simulated_high_g_peak,
            wx_rads=wx,
            wy_rads=wy,
            wz_rads=wz,
            qw=qw,
            qx=qx,
            qy=qy,
            qz=qz,
            raw_adc=raw_adc,
            v_bus_v=self.simulated_v_bus_v,
            temp_c=self.simulated_temp_c,
        )

    def handle_command_frame(self, wire_frame: bytes) -> Optional[bytes]:
        """Processa una trama rebuda del PC Mestre i retorna la trama de resposta Half-Duplex."""
        if self.silence_responses:
            return None

        try:
            addr, msg_id, payload = unpack_frame(wire_frame)
        except ProtocolError:
            self.crc_err_counter_mcu += 1
            return None

        if addr != self.device_address:
            return None

        if msg_id == MSG_CMD_POLL_TELEMETRY:
            sample = self.generate_telemetry_sample()
            rsp_payload = encode_telemetry_payload(sample)
            frame = bytearray(
                pack_frame(self.device_address, MSG_RSP_TELEMETRY_COMBINED, rsp_payload)
            )
            if self.inject_crc_corruption_count > 0 and len(frame) > 4:
                self.inject_crc_corruption_count -= 1
                # Corromp un byte abans del 0x00 per forçar fallada de CRC al receptor
                frame[-3] = (frame[-3] ^ 0x55) or 0x01
            return bytes(frame)

        if msg_id == MSG_CMD_GET_STATUS:
            rsp_payload = struct.pack(
                "<HHhHHBB",
                self.seq & 0xFFFF,
                int(round(self.simulated_v_bus_v * 1000.0)),
                int(round(self.simulated_temp_c * 100.0)),
                self.crc_err_counter_mcu & 0xFFFF,
                0,
                1,
                self.status_flags & 0xFF,
            )
            return pack_frame(self.device_address, MSG_RSP_DEVICE_STATUS, rsp_payload)

        if msg_id == MSG_CMD_SET_CONFIG and len(payload) == 8:
            cmd_action, imu_hz, load_hz, status_hz, _extra = struct.unpack(
                "<BHHBH", payload
            )
            self.imu_hz = imu_hz
            self.load_hz = load_hz
            self.status_hz = status_hz
            if cmd_action == CFG_ACTION_REBOOT:
                self.reboots_count += 1
                self.seq = 0
            ack_payload = struct.pack("<BBB", cmd_action, 0x00, self.status_flags & 0xFF)
            return pack_frame(self.device_address, MSG_RSP_CONFIG_ACK, ack_payload)

        return None

    def _pty_loop(self) -> None:
        rx_buf = bytearray()
        while self._running and self._master_fd is not None:
            try:
                rlist, _, _ = select.select([self._master_fd], [], [], 0.02)
                if not rlist:
                    continue
                chunk = os.read(self._master_fd, 256)
                if not chunk:
                    continue
                rx_buf.extend(chunk)
                while b"\x00" in rx_buf:
                    idx = rx_buf.index(0)
                    raw_frame = bytes(rx_buf[: idx + 1])
                    del rx_buf[: idx + 1]
                    rsp = self.handle_command_frame(raw_frame)
                    if rsp and self._master_fd is not None:
                        os.write(self._master_fd, rsp)
            except OSError:
                break
