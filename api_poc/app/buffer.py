"""
Memòria Cau d'Estat (Snapshot State Cache O(1)) i Buffer Circular de Resiliència d'1 Hora en RAM.
Inclou la màquina d'estats de salut de la dada i la persistència local de calibratge.
"""
from __future__ import annotations

from collections import deque
import json
import math
from pathlib import Path
import threading
import time
from typing import Callable, Deque, List, Optional

from .models import (
    AccelerationResponse,
    AngularVelocityRadS,
    BusDiagnostics,
    CombinedTelemetrySample,
    DataHealthStatus,
    DeviceConfigState,
    DeviceStatusResponse,
    ForceResponse,
    HighGImpactInfo,
    OrientationResponse,
    Quaternion3D,
    ResilienceBufferStatus,
    quaternion_to_euler_deg,
)
from .protocol import (
    FLAG_HIGH_G_IMPACT,
    FLAG_LOADCELL_CALIBRATED,
    FLAG_SENSOR_FAULT,
    RawTelemetryPayload,
)

GRAVITY_MS2 = 9.80665
STALE_TIMEOUT_MS = 100


class TelemetryStateStore:
    """
    Emmagatzema de forma thread-safe:
    1) L'últim snapshot descodificat per als 5 endpoints REST (accés O(1)).
    2) El buffer circular d'1 hora en memòria RAM (fins a 360.000 mostres a 100 Hz).
    3) Les mètriques de diagnòstic del bus RS-485 i l'estat de configuració/calibratge.
    """

    def __init__(
        self,
        max_buffer_samples: int = 360_000,
        config_path: Optional[Path] = None,
    ) -> None:
        self._lock = threading.RLock()
        self._max_samples = max_buffer_samples
        self._ring: Deque[CombinedTelemetrySample] = deque(maxlen=max_buffer_samples)
        self._config_path = config_path

        self.config = DeviceConfigState()
        if self._config_path and self._config_path.exists():
            try:
                data = json.loads(self._config_path.read_text(encoding="utf-8"))
                self.config = DeviceConfigState(**data)
            except Exception:
                pass

        self.diagnostics = BusDiagnostics()
        self.firmware_version = "v1.2.0-esp32-zyqora"
        self.bus_voltage_v: float = 48.0
        self.pcb_temperature_c: float = 34.5
        self.last_rx_monotonic_ms: Optional[float] = None
        self.last_seq: Optional[int] = None
        self.recent_crc_error_window: int = 0
        self.sensor_fault_active: bool = False

        self._latest_sample: Optional[CombinedTelemetrySample] = None
        self._subscribers: List[Callable[[CombinedTelemetrySample], None]] = []

    def save_config(self) -> None:
        with self._lock:
            if self._config_path:
                self._config_path.parent.mkdir(parents=True, exist_ok=True)
                self._config_path.write_text(
                    self.config.model_dump_json(indent=2), encoding="utf-8"
                )

    def register_subscriber(self, callback: Callable[[CombinedTelemetrySample], None]) -> None:
        with self._lock:
            self._subscribers.append(callback)

    def unregister_subscriber(self, callback: Callable[[CombinedTelemetrySample], None]) -> None:
        with self._lock:
            if callback in self._subscribers:
                self._subscribers.remove(callback)

    def record_crc_error(self) -> None:
        with self._lock:
            self.diagnostics.crc_errors += 1
            self.recent_crc_error_window = min(10, self.recent_crc_error_window + 3)

    def record_framing_error(self) -> None:
        with self._lock:
            self.diagnostics.cobs_framing_errors += 1
            self.recent_crc_error_window = min(10, self.recent_crc_error_window + 2)

    def record_timeout(self) -> None:
        with self._lock:
            self.diagnostics.packet_timeouts += 1

    def _compute_health_status(
        self,
        now_mono_ms: float,
        for_load_cell: bool = False,
    ) -> DataHealthStatus:
        if self.last_rx_monotonic_ms is None:
            return DataHealthStatus.STALE
        if (now_mono_ms - self.last_rx_monotonic_ms) > STALE_TIMEOUT_MS:
            return DataHealthStatus.STALE
        if (
            self.sensor_fault_active
            or not (40.0 <= self.bus_voltage_v <= 56.0)
            or self.pcb_temperature_c > 85.0
        ):
            return DataHealthStatus.FAULT
        if for_load_cell and not self.config.calibrated:
            return DataHealthStatus.UNCALIBRATED
        if self.recent_crc_error_window > 0:
            return DataHealthStatus.DEGRADED
        return DataHealthStatus.OK

    def ingest_raw_telemetry(
        self,
        raw: RawTelemetryPayload,
        rtt_ms: float = 2.5,
        now_epoch_ms: Optional[int] = None,
    ) -> CombinedTelemetrySample:
        """
        Converteix la trama binària descodificada del bus RS-485 en els models d'API,
        actualitza el Snapshot Cache O(1) i insereix la mostra al Buffer Circular d'1h.
        """
        now_ms = now_epoch_ms if now_epoch_ms is not None else int(time.time() * 1000)
        mono_ms = time.monotonic() * 1000.0

        with self._lock:
            # Comprovació de continuïtat de seqüència (u16 rollover 65536)
            if self.last_seq is not None:
                expected_seq = (self.last_seq + 1) & 0xFFFF
                if raw.seq != expected_seq:
                    gap = (raw.seq - expected_seq) & 0xFFFF
                    if 0 < gap < 32768:
                        self.diagnostics.sequence_gaps += gap
                        self.recent_crc_error_window = min(10, self.recent_crc_error_window + 2)
            self.last_seq = raw.seq

            self.diagnostics.total_packets_received += 1
            self.diagnostics.last_rtt_ms = round(rtt_ms, 2)
            if self.recent_crc_error_window > 0:
                self.recent_crc_error_window -= 1

            self.last_rx_monotonic_ms = mono_ms
            self.bus_voltage_v = raw.v_bus_v
            self.pcb_temperature_c = raw.temp_c
            self.sensor_fault_active = bool(raw.status_flags & FLAG_SENSOR_FAULT)

            imu_status = self._compute_health_status(mono_ms, for_load_cell=False)
            load_status = self._compute_health_status(mono_ms, for_load_cell=True)

            norm_ms2 = round(
                math.sqrt(raw.ax_ms2**2 + raw.ay_ms2**2 + raw.az_ms2**2), 4
            )
            impact_detected = (
                abs(raw.high_g_peak_g) >= self.config.high_g_threshold_g
                or bool(raw.status_flags & FLAG_HIGH_G_IMPACT)
            )
            accel = AccelerationResponse(
                timestamp_ms=now_ms,
                mcu_timestamp_us=raw.mcu_timestamp_us,
                seq=raw.seq,
                ax=raw.ax_ms2,
                ay=raw.ay_ms2,
                az=raw.az_ms2,
                norm_ms2=norm_ms2,
                unit="m/s^2",
                high_g=HighGImpactInfo(
                    peak_g=raw.high_g_peak_g,
                    peak_ms2=round(raw.high_g_peak_g * GRAVITY_MS2, 2),
                    impact_detected=impact_detected,
                    threshold_g=self.config.high_g_threshold_g,
                ),
                status=imu_status,
            )

            euler = quaternion_to_euler_deg(raw.qw, raw.qx, raw.qy, raw.qz)
            orient = OrientationResponse(
                timestamp_ms=now_ms,
                mcu_timestamp_us=raw.mcu_timestamp_us,
                seq=raw.seq,
                quaternion=Quaternion3D(qw=raw.qw, qx=raw.qx, qy=raw.qy, qz=raw.qz),
                euler_deg=euler,
                angular_velocity_rad_s=AngularVelocityRadS(
                    wx=raw.wx_rads, wy=raw.wy_rads, wz=raw.wz_rads
                ),
                status=imu_status,
            )

            net_codes = raw.raw_adc - self.config.tare_offset_adc
            force_n = round(net_codes * self.config.scale_n_per_code, 3)
            mass_kg = round(force_n / GRAVITY_MS2, 3)
            calibrated = self.config.calibrated and bool(
                raw.status_flags & FLAG_LOADCELL_CALIBRATED
            )
            if not calibrated and load_status == DataHealthStatus.OK:
                load_status = DataHealthStatus.UNCALIBRATED

            force = ForceResponse(
                timestamp_ms=now_ms,
                mcu_timestamp_us=raw.mcu_timestamp_us,
                seq=raw.seq,
                force_n=force_n,
                estimated_mass_kg=mass_kg,
                raw_adc=raw.raw_adc,
                tare_offset_adc=self.config.tare_offset_adc,
                scale_n_per_code=self.config.scale_n_per_code,
                calibrated=calibrated,
                overload_warning=abs(force_n) > 220.0,
                status=load_status,
            )

            overall_status = (
                load_status if load_status != DataHealthStatus.OK else imu_status
            )
            combined = CombinedTelemetrySample(
                timestamp_ms=now_ms,
                mcu_timestamp_us=raw.mcu_timestamp_us,
                seq=raw.seq,
                acceleration=accel,
                orientation=orient,
                force=force,
                status=overall_status,
            )

            self._latest_sample = combined
            self._ring.append(combined)
            subscribers = list(self._subscribers)

        for sub in subscribers:
            try:
                sub(combined)
            except Exception:
                pass

        return combined

    def get_latest_combined(self) -> CombinedTelemetrySample:
        """Retorna l'últim snapshot amb reavaluació del watchdog (100 ms -> stale)."""
        mono_ms = time.monotonic() * 1000.0
        with self._lock:
            if self._latest_sample is None:
                now_ms = int(time.time() * 1000)
                empty_accel = AccelerationResponse(
                    timestamp_ms=now_ms,
                    mcu_timestamp_us=0,
                    seq=0,
                    ax=0.0,
                    ay=0.0,
                    az=0.0,
                    norm_ms2=0.0,
                    high_g=HighGImpactInfo(
                        peak_g=0.0,
                        peak_ms2=0.0,
                        impact_detected=False,
                        threshold_g=self.config.high_g_threshold_g,
                    ),
                    status=DataHealthStatus.STALE,
                )
                empty_orient = OrientationResponse(
                    timestamp_ms=now_ms,
                    mcu_timestamp_us=0,
                    seq=0,
                    quaternion=Quaternion3D(qw=1.0, qx=0.0, qy=0.0, qz=0.0),
                    euler_deg=quaternion_to_euler_deg(1.0, 0.0, 0.0, 0.0),
                    angular_velocity_rad_s=AngularVelocityRadS(wx=0.0, wy=0.0, wz=0.0),
                    status=DataHealthStatus.STALE,
                )
                empty_force = ForceResponse(
                    timestamp_ms=now_ms,
                    mcu_timestamp_us=0,
                    seq=0,
                    force_n=0.0,
                    estimated_mass_kg=0.0,
                    raw_adc=self.config.tare_offset_adc,
                    tare_offset_adc=self.config.tare_offset_adc,
                    scale_n_per_code=self.config.scale_n_per_code,
                    calibrated=self.config.calibrated,
                    overload_warning=False,
                    status=DataHealthStatus.STALE,
                )
                return CombinedTelemetrySample(
                    timestamp_ms=now_ms,
                    mcu_timestamp_us=0,
                    seq=0,
                    acceleration=empty_accel,
                    orientation=empty_orient,
                    force=empty_force,
                    status=DataHealthStatus.STALE,
                )

            sample = self._latest_sample.model_copy(deep=True)
            imu_health = self._compute_health_status(mono_ms, for_load_cell=False)
            load_health = self._compute_health_status(mono_ms, for_load_cell=True)
            if imu_health == DataHealthStatus.STALE:
                sample.acceleration.status = DataHealthStatus.STALE
                sample.orientation.status = DataHealthStatus.STALE
                sample.force.status = DataHealthStatus.STALE
                sample.status = DataHealthStatus.STALE
            else:
                sample.acceleration.status = imu_health
                sample.orientation.status = imu_health
                sample.force.status = load_health
            return sample

    def get_device_status(self) -> DeviceStatusResponse:
        mono_ms = time.monotonic() * 1000.0
        now_ms = int(time.time() * 1000)
        with self._lock:
            health = self._compute_health_status(mono_ms, for_load_cell=False)
            link_up = health != DataHealthStatus.STALE
            stored = len(self._ring)
            oldest = self._ring[0].timestamp_ms if stored > 0 else None
            newest = self._ring[-1].timestamp_ms if stored > 0 else None
            occ_pct = round((stored / self._max_samples) * 100.0, 4)

            return DeviceStatusResponse(
                timestamp_ms=now_ms,
                device_address=self.config.device_address,
                firmware_version=self.firmware_version,
                link_up=link_up,
                bus_voltage_v=self.bus_voltage_v,
                voltage_in_range=(40.0 <= self.bus_voltage_v <= 56.0),
                pcb_temperature_c=self.pcb_temperature_c,
                bus_diagnostics=self.diagnostics.model_copy(deep=True),
                resilience_buffer=ResilienceBufferStatus(
                    capacity_seconds=3600,
                    max_samples=self._max_samples,
                    stored_samples=stored,
                    occupancy_pct=occ_pct,
                    oldest_timestamp_ms=oldest,
                    newest_timestamp_ms=newest,
                ),
                status=health,
            )

    def query_history(
        self,
        since_seq: Optional[int] = None,
        from_ms: Optional[int] = None,
        to_ms: Optional[int] = None,
        limit: int = 200,
    ) -> List[CombinedTelemetrySample]:
        """Filtra mostres del buffer circular d'1h en RAM sense bloquejar el fil sèrie."""
        with self._lock:
            snapshot_list = list(self._ring)

        filtered: List[CombinedTelemetrySample] = []
        for item in snapshot_list:
            if since_seq is not None and item.seq <= since_seq:
                continue
            if from_ms is not None and item.timestamp_ms < from_ms:
                continue
            if to_ms is not None and item.timestamp_ms > to_ms:
                continue
            filtered.append(item)
            if len(filtered) >= limit:
                break
        return filtered
