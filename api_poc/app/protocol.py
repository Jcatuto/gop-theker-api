"""
Protocol binari RS-485 Half-Duplex (Master-Slave Polling) per a ZYQORA-THEKER.
Inclou:
- Codificació/descodificació COBS (Consistent Overhead Byte Stuffing, delimitador 0x00).
- Càlcul i verificació CRC-16-CCITT (polinomi 0x1021, init 0xFFFF).
- Serialització/deserialització de trames binàries (Polling Combinat 0x01 -> 0x81,
  Consulta d'Estat 0x03 -> 0x83, i Ordre de Configuració/Tara 0x10 -> 0x90).
"""
from __future__ import annotations

from dataclasses import dataclass
import struct
from typing import Tuple

# Identificadors de missatge
MSG_CMD_POLL_TELEMETRY = 0x01
MSG_RSP_TELEMETRY_COMBINED = 0x81

MSG_CMD_GET_STATUS = 0x03
MSG_RSP_DEVICE_STATUS = 0x83

MSG_CMD_SET_CONFIG = 0x10
MSG_RSP_CONFIG_ACK = 0x90

# Accions de configuració (cmd_action dins 0x10)
CFG_ACTION_UPDATE_RATES = 0x01
CFG_ACTION_TARE = 0x02
CFG_ACTION_CALIBRATE_SCALE = 0x03
CFG_ACTION_REBOOT = 0x04

# Bits de status_flags de la PCB
FLAG_LOADCELL_CALIBRATED = 1 << 0
FLAG_HIGH_G_IMPACT = 1 << 1
FLAG_SFLP_VALID = 1 << 2
FLAG_SENSOR_FAULT = 1 << 3

# Escales físiques de codificació en coma fixa (ISM6HG256X + ADS1220)
ACCEL_LOW_G_SCALE = 1000.0        # ax, ay, az enviats en mm/s^2 (1 LSB = 0.001 m/s^2, rang ±32.7 m/s^2)
HIGH_G_PEAK_SCALE = 100.0         # pic High-g enviat en centèsimes de g (1 LSB = 0.01 g, rang ±327.67 g)
GYRO_RAD_S_SCALE = 1000.0         # wx, wy, wz enviats en mrad/s (1 LSB = 0.001 rad/s)
QUAT_SCALE = 16384.0              # quaternió q_i * 16384 (rang [-1.0, +1.0])


class ProtocolError(Exception):
    """Error d'enquadrament COBS, longitud o estructura de trama."""


class CRCError(ProtocolError):
    """Error d'integritat CRC-16-CCITT."""


def crc16_ccitt(data: bytes, poly: int = 0x1021, init: int = 0xFFFF) -> int:
    """Calcula el CRC-16-CCITT (0x1021, init 0xFFFF) sobre una seqüència de bytes."""
    crc = init
    for byte in data:
        crc ^= (byte << 8) & 0xFFFF
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ poly) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc & 0xFFFF


def cobs_encode(data: bytes) -> bytes:
    """Codifica un bloc arbitrari de bytes amb COBS (sense cap byte 0x00 al resultat)."""
    if not data:
        return b"\x01"
    out = bytearray()
    code_idx = 0
    out.append(0)  # placeholder per al primer codi
    code = 1

    for b in data:
        if b == 0:
            out[code_idx] = code
            code_idx = len(out)
            out.append(0)
            code = 1
        else:
            out.append(b)
            code += 1
            if code == 0xFF:
                out[code_idx] = code
                code_idx = len(out)
                out.append(0)
                code = 1

    out[code_idx] = code
    return bytes(out)


def cobs_decode(encoded: bytes) -> bytes:
    """Descodifica un bloc COBS (sense el delimitador 0x00 final)."""
    if not encoded:
        raise ProtocolError("Trama COBS buida")
    if 0 in encoded:
        raise ProtocolError("Byte 0x00 il·legal dins d'un bloc COBS")

    out = bytearray()
    idx = 0
    n = len(encoded)

    while idx < n:
        code = encoded[idx]
        if code == 0 or idx + code > n + 1:
            raise ProtocolError("Codi de salt COBS invàlid o truncat")
        idx += 1
        for _ in range(1, code):
            if idx >= n:
                raise ProtocolError("Desbordament de lectura COBS")
            out.append(encoded[idx])
            idx += 1
        if code < 0xFF and idx < n:
            out.append(0)

    return bytes(out)


def pack_frame(addr: int, msg_id: int, payload: bytes = b"") -> bytes:
    """
    Construeix una trama RS-485 completa:
    [ADDR:u8][MSG_ID:u8][LEN:u8][PAYLOAD...][CRC16:u16_le] -> COBS -> + 0x00
    """
    header_and_payload = struct.pack("<BBB", addr & 0xFF, msg_id & 0xFF, len(payload) & 0xFF) + payload
    crc = crc16_ccitt(header_and_payload)
    raw_frame = header_and_payload + struct.pack("<H", crc)
    return cobs_encode(raw_frame) + b"\x00"


def unpack_frame(wire_frame: bytes) -> Tuple[int, int, bytes]:
    """
    Desempaqueta una trama rebuda pel cable (amb o sense el 0x00 final),
    valida COBS, longitud i CRC-16-CCITT, i retorna (addr, msg_id, payload).
    """
    if wire_frame.endswith(b"\x00"):
        wire_frame = wire_frame[:-1]
    raw = cobs_decode(wire_frame)
    if len(raw) < 5:
        raise ProtocolError(f"Trama massa curta ({len(raw)} bytes)")

    addr, msg_id, length = struct.unpack("<BBB", raw[:3])
    if len(raw) != 3 + length + 2:
        raise ProtocolError(f"Longitud inconsistent: capçalera={length}, real={len(raw) - 5}")

    payload = raw[3 : 3 + length]
    rx_crc = struct.unpack("<H", raw[-2:])[0]
    calc_crc = crc16_ccitt(raw[:-2])
    if rx_crc != calc_crc:
        raise CRCError(f"CRC-16 invàlid: rebut=0x{rx_crc:04X}, esperat=0x{calc_crc:04X}")

    return addr, msg_id, payload


@dataclass
class RawTelemetryPayload:
    """Estructura descodificada de la trama combinada 0x81 (34 bytes)."""
    seq: int
    mcu_timestamp_us: int
    status_flags: int
    ax_ms2: float
    ay_ms2: float
    az_ms2: float
    high_g_peak_g: float
    wx_rads: float
    wy_rads: float
    wz_rads: float
    qw: float
    qx: float
    qy: float
    qz: float
    raw_adc: int
    v_bus_v: float
    temp_c: float

    # Format struct: <H I B 3h h 3h 4h i H h  (2+4+1 + 6+2+6+8 + 4+2+2 = 37 bytes)
    STRUCT_FMT = "<HIBhhhhhhhbhhhhihh".replace("b", "")  # exactament <HIB3hh3h4hiHh = 37 bytes


TELEMETRY_STRUCT = struct.Struct("<HIB3hh3h4hiHh")  # 37 bytes


def encode_telemetry_payload(sample: RawTelemetryPayload) -> bytes:
    """Serialitza les mesures físiques a la trama binària compacta de l'ESP32."""
    return TELEMETRY_STRUCT.pack(
        sample.seq & 0xFFFF,
        sample.mcu_timestamp_us & 0xFFFFFFFF,
        sample.status_flags & 0xFF,
        int(round(sample.ax_ms2 * ACCEL_LOW_G_SCALE)),
        int(round(sample.ay_ms2 * ACCEL_LOW_G_SCALE)),
        int(round(sample.az_ms2 * ACCEL_LOW_G_SCALE)),
        int(round(sample.high_g_peak_g * HIGH_G_PEAK_SCALE)),
        int(round(sample.wx_rads * GYRO_RAD_S_SCALE)),
        int(round(sample.wy_rads * GYRO_RAD_S_SCALE)),
        int(round(sample.wz_rads * GYRO_RAD_S_SCALE)),
        int(round(max(-1.0, min(1.0, sample.qw)) * QUAT_SCALE)),
        int(round(max(-1.0, min(1.0, sample.qx)) * QUAT_SCALE)),
        int(round(max(-1.0, min(1.0, sample.qy)) * QUAT_SCALE)),
        int(round(max(-1.0, min(1.0, sample.qz)) * QUAT_SCALE)),
        int(sample.raw_adc),
        int(round(sample.v_bus_v * 1000.0)),
        int(round(sample.temp_c * 100.0)),
    )


def decode_telemetry_payload(payload: bytes) -> RawTelemetryPayload:
    """Deserialitza la trama binària 0x81 a magnituds físiques en coma flotant."""
    if len(payload) != TELEMETRY_STRUCT.size:
        raise ProtocolError(
            f"Payload 0x81 de mida incorrecta: {len(payload)} != {TELEMETRY_STRUCT.size}"
        )
    (
        seq,
        mcu_t_us,
        flags,
        ax_i,
        ay_i,
        az_i,
        high_g_i,
        wx_i,
        wy_i,
        wz_i,
        qw_i,
        qx_i,
        qy_i,
        qz_i,
        raw_adc,
        v_bus_mv,
        temp_c_x100,
    ) = TELEMETRY_STRUCT.unpack(payload)

    return RawTelemetryPayload(
        seq=seq,
        mcu_timestamp_us=mcu_t_us,
        status_flags=flags,
        ax_ms2=round(ax_i / ACCEL_LOW_G_SCALE, 4),
        ay_ms2=round(ay_i / ACCEL_LOW_G_SCALE, 4),
        az_ms2=round(az_i / ACCEL_LOW_G_SCALE, 4),
        high_g_peak_g=round(high_g_i / HIGH_G_PEAK_SCALE, 3),
        wx_rads=round(wx_i / GYRO_RAD_S_SCALE, 4),
        wy_rads=round(wy_i / GYRO_RAD_S_SCALE, 4),
        wz_rads=round(wz_i / GYRO_RAD_S_SCALE, 4),
        qw=round(qw_i / QUAT_SCALE, 6),
        qx=round(qx_i / QUAT_SCALE, 6),
        qy=round(qy_i / QUAT_SCALE, 6),
        qz=round(qz_i / QUAT_SCALE, 6),
        raw_adc=raw_adc,
        v_bus_v=round(v_bus_mv / 1000.0, 3),
        temp_c=round(temp_c_x100 / 100.0, 2),
    )
