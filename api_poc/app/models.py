"""
Models de dades Pydantic i màquina d'estats de salut per a l'API ZYQORA-THEKER.
"""
from __future__ import annotations

from enum import Enum
import math
from typing import List, Optional
from pydantic import BaseModel, Field


class DataHealthStatus(str, Enum):
    OK = "ok"
    STALE = "stale"
    DEGRADED = "degraded"
    UNCALIBRATED = "uncalibrated"
    FAULT = "fault"


class HighGImpactInfo(BaseModel):
    peak_g: float = Field(..., description="Pic màxim d'acceleració (canal High-g ±256 g) expressat en g")
    peak_ms2: float = Field(..., description="Pic màxim d'acceleració expressat en m/s²")
    impact_detected: bool = Field(..., description="Cert si el pic supera el llindar d'impacte configurat")
    threshold_g: float = Field(8.0, description="Llindar d'alerta d'impacte en g")


class AccelerationResponse(BaseModel):
    timestamp_ms: int = Field(..., description="Marca temporal UTC del PC receptor (ms)")
    mcu_timestamp_us: int = Field(..., description="Marca temporal interna del microcontrolador ESP32 (µs)")
    seq: int = Field(..., description="Número de seqüència monotònic de la trama RS-485")
    ax: float = Field(..., description="Acceleració lineal eix X (canal Low-g ±16 g) en m/s²")
    ay: float = Field(..., description="Acceleració lineal eix Y (canal Low-g ±16 g) en m/s²")
    az: float = Field(..., description="Acceleració lineal eix Z (canal Low-g ±16 g) en m/s²")
    norm_ms2: float = Field(..., description="Mòdul del vector acceleració en m/s²")
    unit: str = Field("m/s^2", description="Unitat de mesura física")
    high_g: HighGImpactInfo = Field(..., description="Telemetria del canal d'impactes High-g (±256 g)")
    status: DataHealthStatus = Field(..., description="Estat de salut de la lectura")


class Quaternion3D(BaseModel):
    qw: float = Field(..., description="Component escalar w del quaternió unitari")
    qx: float = Field(..., description="Component vectorial x del quaternió")
    qy: float = Field(..., description="Component vectorial y del quaternió")
    qz: float = Field(..., description="Component vectorial z del quaternió")


class EulerAnglesDeg(BaseModel):
    roll: float = Field(..., description="Angle de balanceig (roll) en graus")
    pitch: float = Field(..., description="Angle de capcineig (pitch) en graus")
    yaw: float = Field(..., description="Angle de guinyada (yaw) en graus")


class AngularVelocityRadS(BaseModel):
    wx: float = Field(..., description="Velocitat angular al voltant de l'eix X en rad/s")
    wy: float = Field(..., description="Velocitat angular al voltant de l'eix Y en rad/s")
    wz: float = Field(..., description="Velocitat angular al voltant de l'eix Z en rad/s")


class OrientationResponse(BaseModel):
    timestamp_ms: int = Field(..., description="Marca temporal UTC del PC receptor (ms)")
    mcu_timestamp_us: int = Field(..., description="Marca temporal interna del microcontrolador ESP32 (µs)")
    seq: int = Field(..., description="Número de seqüència monotònic de la trama RS-485")
    quaternion: Quaternion3D = Field(..., description="Orientació 3D en quaternió (coprocessador SFLP)")
    euler_deg: EulerAnglesDeg = Field(..., description="Angles d'Euler equivalents en graus")
    angular_velocity_rad_s: AngularVelocityRadS = Field(..., description="Velocitat angular triaxial en rad/s")
    status: DataHealthStatus = Field(..., description="Estat de salut de la lectura")


class ForceResponse(BaseModel):
    timestamp_ms: int = Field(..., description="Marca temporal UTC del PC receptor (ms)")
    mcu_timestamp_us: int = Field(..., description="Marca temporal interna del microcontrolador ESP32 (µs)")
    seq: int = Field(..., description="Número de seqüència monotònic de la trama RS-485")
    force_n: float = Field(..., description="Força neta aplicada a la pinça en Newtons (N)")
    estimated_mass_kg: float = Field(..., description="Massa equivalent estimada en kg (g = 9,80665 m/s²)")
    raw_adc: int = Field(..., description="Codi enter signat de 24 bits llegit de l'ADC TI ADS1220")
    tare_offset_adc: int = Field(..., description="Offset de tara vigent en codis ADC")
    scale_n_per_code: float = Field(..., description="Factor de conversió calibrat en Newtons per codi ADC")
    calibrated: bool = Field(..., description="Indica si la cèl·lula de càrrega té un calibratge vàlid")
    overload_warning: bool = Field(..., description="Avís de sobrecàrrega si |force_n| > 220 N")
    status: DataHealthStatus = Field(..., description="Estat de salut de la lectura")


class BusDiagnostics(BaseModel):
    baudrate_bps: int = Field(115200, description="Velocitat del bus RS-485 en bits/segon")
    mode: str = Field("half_duplex_master_slave", description="Mode d'accés al bus RS-485")
    crc_errors: int = Field(0, description="Comptador d'errors de suma de verificació CRC-16-CCITT")
    cobs_framing_errors: int = Field(0, description="Comptador d'errors d'enquadrament COBS")
    packet_timeouts: int = Field(0, description="Comptador de temps d'espera exhaurits al bus")
    sequence_gaps: int = Field(0, description="Mostres perdudes detectades per salts de seqüència")
    total_packets_received: int = Field(0, description="Total de trames vàlides rebudes des de l'arranc")
    last_rtt_ms: float = Field(0.0, description="Temps d'anada i tornada (RTT) de l'últim cicle de polling en ms")


class ResilienceBufferStatus(BaseModel):
    capacity_seconds: int = Field(3600, description="Capacitat temporal nominal del buffer circular (1 hora)")
    max_samples: int = Field(360000, description="Capacitat màxima de mostres en memòria RAM")
    stored_samples: int = Field(0, description="Nombre de mostres emmagatzemades actualment")
    occupancy_pct: float = Field(0.0, description="Percentatge d'ocupació del buffer (%)")
    oldest_timestamp_ms: Optional[int] = Field(None, description="Marca temporal de la mostra més antiga en RAM")
    newest_timestamp_ms: Optional[int] = Field(None, description="Marca temporal de la mostra més recent en RAM")


class DeviceStatusResponse(BaseModel):
    timestamp_ms: int = Field(..., description="Marca temporal UTC de la consulta (ms)")
    device_address: int = Field(..., description="Adreça del node esclau al bus RS-485")
    firmware_version: str = Field(..., description="Versió del firmware a l'ESP32-WROOM-32E")
    link_up: bool = Field(..., description="Cert si hi ha comunicació activa (< 100 ms sense pèrdua)")
    bus_voltage_v: float = Field(..., description="Tensió mesurada del bus d'alimentació de 48 V")
    voltage_in_range: bool = Field(..., description="Cert si la tensió es troba dins del rang segur [40 V, 56 V]")
    pcb_temperature_c: float = Field(..., description="Temperatura interna de la placa PCB en °C")
    bus_diagnostics: BusDiagnostics = Field(..., description="Mètriques d'integritat del bus RS-485")
    resilience_buffer: ResilienceBufferStatus = Field(..., description="Estat del buffer de resiliència d'1 hora")
    status: DataHealthStatus = Field(..., description="Estat global de salut del dispositiu")


class SamplingRatesConfig(BaseModel):
    imu_hz: int = Field(100, ge=10, le=1000, description="Freqüència de mostreig/polling de l'IMU en Hz")
    load_cell_hz: int = Field(100, ge=10, le=1000, description="Freqüència de mostreig de la cèl·lula de càrrega en Hz")
    status_hz: int = Field(1, ge=1, le=50, description="Freqüència de diagnòstic d'estat estès en Hz")


class DeviceActionsRequest(BaseModel):
    tare_load_cell: bool = Field(False, description="Executa una tara (posa a 0 N la lectura actual)")
    calibrate_known_force_n: Optional[float] = Field(
        None,
        gt=0.0,
        le=500.0,
        description="Força patró coneguda en Newtons (ex. 196,13 N per 20 kg) per recalibrar l'escala",
    )
    reboot_device: bool = Field(False, description="Sol·licita el reinici controlat de l'ESP32")
    confirm_reboot: bool = Field(False, description="Confirmació explícita obligatòria per reiniciar la PCB")
    force_override: bool = Field(False, description="Força la tara encara que la pinça tingui càrrega activa")


class DeviceConfigRequest(BaseModel):
    sampling_rates: Optional[SamplingRatesConfig] = Field(None, description="Noves freqüències de funcionament")
    high_g_threshold_g: Optional[float] = Field(None, ge=2.0, le=256.0, description="Nou llindar d'alerta d'impacte en g")
    safe_tare_max_force_n: Optional[float] = Field(None, ge=0.5, le=50.0, description="Llindar màxim de força (N) que permet tara sense override")
    actions: Optional[DeviceActionsRequest] = Field(None, description="Accions operatives (tara, calibratge, reinici)")


class DeviceConfigState(BaseModel):
    device_address: int = Field(1, description="Adreça del node RS-485")
    sampling_rates: SamplingRatesConfig = Field(default_factory=SamplingRatesConfig, description="Freqüències actives")
    high_g_threshold_g: float = Field(8.0, description="Llindar d'alerta d'impacte High-g en g")
    safe_tare_max_force_n: float = Field(5.0, description="Llindar de seguretat per bloquejar la tara amb càrrega")
    tare_offset_adc: int = Field(8388608, description="Offset de tara vigent en codis ADC")
    scale_n_per_code: float = Field(0.001, description="Factor d'escala vigent en N/codi")
    calibrated: bool = Field(True, description="Estat de calibratge de la cèl·lula")


class DeviceConfigApplyResponse(BaseModel):
    applied: bool = Field(..., description="Cert si els canvis s'han aplicat correctament")
    message: str = Field(..., description="Resum en text de l'operació executada")
    mcu_ack_received: bool = Field(..., description="Cert si la PCB ESP32 ha retornat confirmació ACK (0x90)")
    current_config: DeviceConfigState = Field(..., description="Estat resultant de la configuració")


class CombinedTelemetrySample(BaseModel):
    timestamp_ms: int = Field(..., description="Marca temporal UTC del PC receptor (ms)")
    mcu_timestamp_us: int = Field(..., description="Marca temporal del microcontrolador (µs)")
    seq: int = Field(..., description="Número de seqüència de la mostra sincronitzada")
    acceleration: AccelerationResponse
    orientation: OrientationResponse
    force: ForceResponse
    status: DataHealthStatus = Field(..., description="Estat agregat de salut")


class HistoryPageResponse(BaseModel):
    count: int = Field(..., description="Nombre de mostres retornades en aquesta pàgina")
    next_since_seq: Optional[int] = Field(None, description="Cursor per demanar la pàgina següent via ?since_seq=")
    items: List[dict] = Field(..., description="Llista ordenada de mostres recuperades del buffer d'1 hora")


def quaternion_to_euler_deg(qw: float, qx: float, qy: float, qz: float) -> EulerAnglesDeg:
    """Converteix un quaternió (qw, qx, qy, qz) a angles d'Euler (roll, pitch, yaw) en graus."""
    norm = math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz)
    if norm > 1e-9:
        qw, qx, qy, qz = qw / norm, qx / norm, qy / norm, qz / norm

    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.degrees(math.atan2(sinr_cosp, cosr_cosp))

    sinp = 2.0 * (qw * qy - qz * qx)
    if abs(sinp) >= 1.0:
        pitch = math.degrees(math.copysign(math.pi / 2.0, sinp))
    else:
        pitch = math.degrees(math.asin(sinp))

    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.degrees(math.atan2(siny_cosp, cosy_cosp))

    return EulerAnglesDeg(roll=round(roll, 2), pitch=round(pitch, 2), yaw=round(yaw, 2))
