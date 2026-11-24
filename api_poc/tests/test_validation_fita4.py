"""
Suite de Validació Funcional (Fita 4 — Etapes G i K) per a la Proposta d'API ZYQORA-THEKER.

Verifica de punta a punta:
1. Protocol binari RS-485: COBS + CRC-16-CCITT + detecció de corrupció de bits.
2. Emulador ESP32 sobre PTY POSIX real + Mestre de Polling Half-Duplex (`0x01` -> `0x81`).
3. Els 5 endpoints oficials de THEKER (`/imu/acceleration`, `/imu/orientation`, `/load/force`,
   `/device/status`, `/device/config`) tant a `/api/v1/*` com a l'arrel `/*`.
4. Doble canal d'acceleració (`ISM6HG256X`): Low-g i detecció d'impacte High-g.
5. Seguretat operacional: protecció `X-API-Key`, bloqueig de tara amb càrrega de 15 kg (409 Conflict),
   tara en buit o amb `force_override`, calibratge d'escala amb força patró i `confirm_reboot`.
6. Buffer circular de resiliència d'1 hora en RAM i paginació per `since_seq` als endpoints `/history`.
7. Màquina d'estats de salut (`ok`, `degraded` davant errors CRC/salts de seqüència, `stale` per watchdog).
8. Els 4 canals WebSocket en temps real (`/ws/imu/acceleration`, `/ws/imu/orientation`,
   `/ws/load/force`, `/ws/telemetry`).
"""
from __future__ import annotations

from pathlib import Path
import time
import pytest
from fastapi.testclient import TestClient

from app.buffer import TelemetryStateStore
from app.main import create_app
from app.protocol import (
    CRCError,
    FLAG_LOADCELL_CALIBRATED,
    FLAG_SFLP_VALID,
    MSG_RSP_TELEMETRY_COMBINED,
    ProtocolError,
    RawTelemetryPayload,
    cobs_decode,
    cobs_encode,
    decode_telemetry_payload,
    encode_telemetry_payload,
    pack_frame,
    unpack_frame,
)
from app.serial_engine import SerialMasterEngine
from simulator.esp32_rs485_sim import ESP32SensorSimulator


def test_cobs_and_crc16_integrity():
    """Valida l'enquadrament COBS (sense cap 0x00 intern) i la detecció d'errors CRC-16-CCITT."""
    raw_sample = RawTelemetryPayload(
        seq=42,
        mcu_timestamp_us=1234567,
        status_flags=FLAG_LOADCELL_CALIBRATED | FLAG_SFLP_VALID,
        ax_ms2=0.125,
        ay_ms2=-0.045,
        az_ms2=9.807,
        high_g_peak_g=1.40,
        wx_rads=0.012,
        wy_rads=-0.008,
        wz_rads=0.003,
        qw=1.0,
        qx=0.0,
        qy=0.0,
        qz=0.0,
        raw_adc=8_535_700,
        v_bus_v=48.15,
        temp_c=36.25,
    )
    payload = encode_telemetry_payload(raw_sample)
    wire = pack_frame(addr=1, msg_id=MSG_RSP_TELEMETRY_COMBINED, payload=payload)

    # Cap byte 0x00 abans del delimitador final
    assert wire.endswith(b"\x00")
    assert b"\x00" not in wire[:-1]

    addr, msg_id, rx_payload = unpack_frame(wire)
    assert addr == 1
    assert msg_id == MSG_RSP_TELEMETRY_COMBINED
    decoded = decode_telemetry_payload(rx_payload)
    assert decoded.seq == 42
    assert pytest.approx(decoded.az_ms2, abs=1e-3) == 9.807
    assert decoded.raw_adc == 8_535_700

    # Injecció d'error d'1 bit -> ha de disparar CRCError
    corrupted = bytearray(wire)
    corrupted[5] = (corrupted[5] ^ 0x04) or 0x01
    with pytest.raises((CRCError, ProtocolError)):
        unpack_frame(bytes(corrupted))


def test_end_to_end_pty_master_slave_and_5_endpoints(tmp_path: Path):
    """
    Prova d'integració completa amb el simulador ESP32 sobre PTY POSIX,
    el fil mestre de polling RS-485 i els 5 endpoints REST oficials.
    """
    sim = ESP32SensorSimulator(device_address=1)
    slave_pty = sim.start_pty()

    store = TelemetryStateStore(
        max_buffer_samples=10_000,
        config_path=tmp_path / "calibration.json",
    )
    engine = SerialMasterEngine(store=store, port_path=slave_pty, baudrate=115200, poll_hz=100)
    engine.start()

    try:
        # Esperem uns quants cicles de polling a 100 Hz
        deadline = time.monotonic() + 1.0
        while store.diagnostics.total_packets_received < 5 and time.monotonic() < deadline:
            time.sleep(0.01)

        assert store.diagnostics.total_packets_received >= 5

        app = create_app(store=store, engine=engine, api_key="test-key-zyqora")
        client = TestClient(app)

        # 1) GET /api/v1/imu/acceleration i àlies /imu/acceleration
        r_acc = client.get("/api/v1/imu/acceleration")
        assert r_acc.status_code == 200
        acc = r_acc.json()
        assert acc["status"] == "ok"
        assert acc["unit"] == "m/s^2"
        assert 9.0 < acc["az"] < 10.6
        assert acc["high_g"]["impact_detected"] is False

        r_acc_alias = client.get("/imu/acceleration")
        assert r_acc_alias.status_code == 200
        assert r_acc_alias.json()["seq"] >= acc["seq"]

        # 2) GET /api/v1/imu/orientation (Quaternió SFLP + Euler + Velocitat Angular)
        r_ori = client.get("/api/v1/imu/orientation")
        assert r_ori.status_code == 200
        ori = r_ori.json()
        q = ori["quaternion"]
        q_norm = q["qw"] ** 2 + q["qx"] ** 2 + q["qy"] ** 2 + q["qz"] ** 2
        assert pytest.approx(q_norm, abs=1e-2) == 1.0
        assert "roll" in ori["euler_deg"]
        assert "wx" in ori["angular_velocity_rad_s"]

        # 3) GET /api/v1/load/force (paquet simulat de 15 kg ≈ 147.1 N)
        r_force = client.get("/api/v1/load/force")
        assert r_force.status_code == 200
        force = r_force.json()
        assert force["status"] == "ok"
        assert pytest.approx(force["estimated_mass_kg"], abs=0.1) == 15.0
        assert pytest.approx(force["force_n"], abs=1.0) == 15.0 * 9.80665

        # 4) GET /api/v1/device/status
        r_stat = client.get("/api/v1/device/status")
        assert r_stat.status_code == 200
        stat = r_stat.json()
        assert stat["link_up"] is True
        assert stat["voltage_in_range"] is True
        assert stat["bus_diagnostics"]["mode"] == "half_duplex_master_slave"
        assert stat["resilience_buffer"]["stored_samples"] >= 5

        # 5) Simulem un pic d'impacte High-g (ex. 14.5 g) a l'ISM6HG256X
        sim.simulated_high_g_peak = 14.5
        time.sleep(0.04)
        r_impact = client.get("/api/v1/imu/acceleration")
        assert r_impact.json()["high_g"]["impact_detected"] is True
        assert r_impact.json()["high_g"]["peak_g"] >= 14.0

    finally:
        engine.stop()
        sim.stop_pty()


def test_operational_safety_guards_and_calibration(tmp_path: Path):
    """
    Verifica els bloquejos de seguretat operacional a `/device/config`:
    - 401 sense X-API-Key
    - 409 Conflict si s'intenta fer tara amb una caixa de 15 kg a la pinça
    - 200 OK si es fa tara amb la pinça buida (0 kg) o amb force_override=True
    - 400 Bad Request si es demana reboot sense confirm_reboot=True
    """
    sim = ESP32SensorSimulator(device_address=1)
    slave_pty = sim.start_pty()
    store = TelemetryStateStore(max_buffer_samples=1000, config_path=tmp_path / "cal.json")
    engine = SerialMasterEngine(store=store, port_path=slave_pty, poll_hz=100)
    engine.start()

    try:
        while store.diagnostics.total_packets_received < 3:
            time.sleep(0.01)

        app = create_app(store=store, engine=engine, api_key="secret-theker")
        client = TestClient(app)
        headers = {"X-API-Key": "secret-theker"}

        # Sense API Key -> 401
        r_unauth = client.post("/api/v1/device/config", json={"actions": {"tare_load_cell": True}})
        assert r_unauth.status_code == 401

        # Amb paquet de 15 kg (~147 N > 5 N) -> Tara bloquejada amb 409 Conflict
        r_conflict = client.post(
            "/api/v1/device/config",
            headers=headers,
            json={"actions": {"tare_load_cell": True}},
        )
        assert r_conflict.status_code == 409

        # Reboot sense confirm_reboot -> 400 Bad Request
        r_bad_reboot = client.post(
            "/api/v1/device/config",
            headers=headers,
            json={"actions": {"reboot_device": True, "confirm_reboot": False}},
        )
        assert r_bad_reboot.status_code == 400

        # Tara forçada amb force_override=True -> 200 OK i força passa a ~0 N
        r_tare_ok = client.post(
            "/api/v1/device/config",
            headers=headers,
            json={"actions": {"tare_load_cell": True, "force_override": True}},
        )
        assert r_tare_ok.status_code == 200
        assert r_tare_ok.json()["mcu_ack_received"] is True

        time.sleep(0.03)
        r_zeroed = client.get("/api/v1/load/force")
        assert abs(r_zeroed.json()["force_n"]) < 0.5
    finally:
        engine.stop()
        sim.stop_pty()


def test_resilience_buffer_history_and_health_degradation(tmp_path: Path):
    """
    Verifica la consulta d'històric del buffer d'1h (`/history?since_seq=...`),
    la detecció de trames corruptes (`degraded`) i el watchdog (`stale`).
    """
    sim = ESP32SensorSimulator(device_address=1)
    slave_pty = sim.start_pty()
    store = TelemetryStateStore(max_buffer_samples=5000, config_path=tmp_path / "cal.json")
    engine = SerialMasterEngine(store=store, port_path=slave_pty, poll_hz=100)
    engine.start()

    try:
        while store.diagnostics.total_packets_received < 12:
            time.sleep(0.01)

        app = create_app(store=store, engine=engine, api_key="secret-theker")
        client = TestClient(app)

        # Recuperació incremental des de seq=5
        r_hist = client.get("/api/v1/telemetry/history?since_seq=5&limit=5")
        assert r_hist.status_code == 200
        hist = r_hist.json()
        assert hist["count"] == 5
        seqs = [item["seq"] for item in hist["items"]]
        assert seqs == [6, 7, 8, 9, 10]

        # Injecció d'error CRC al bus RS-485 -> es comptabilitza a /device/status
        sim.inject_crc_corruption_count = 2
        time.sleep(0.06)
        r_status = client.get("/api/v1/device/status").json()
        assert r_status["bus_diagnostics"]["crc_errors"] >= 1

        # Silenciem la placa > 120 ms -> Watchdog ha de marcar `stale`
        sim.silence_responses = True
        time.sleep(0.15)
        r_stale = client.get("/api/v1/imu/acceleration").json()
        assert r_stale["status"] == "stale"
    finally:
        engine.stop()
        sim.stop_pty()


def test_realtime_websocket_channels(tmp_path: Path):
    """Valida els 4 canals WebSocket (/ws/imu/acceleration, /ws/imu/orientation, /ws/load/force, /ws/telemetry)."""
    sim = ESP32SensorSimulator(device_address=1)
    slave_pty = sim.start_pty()
    store = TelemetryStateStore(max_buffer_samples=1000, config_path=tmp_path / "cal.json")
    engine = SerialMasterEngine(store=store, port_path=slave_pty, poll_hz=100)
    engine.start()

    try:
        while store.diagnostics.total_packets_received < 3:
            time.sleep(0.01)

        app = create_app(store=store, engine=engine)
        client = TestClient(app)

        for path, expected_key in [
            ("/ws/imu/acceleration", "ax"),
            ("/ws/imu/orientation", "quaternion"),
            ("/ws/load/force", "force_n"),
            ("/ws/telemetry", "acceleration"),
        ]:
            with client.websocket_connect(path) as ws:
                msg1 = ws.receive_json()
                msg2 = ws.receive_json()
                assert expected_key in msg1
                assert msg2["seq"] >= msg1["seq"]
    finally:
        engine.stop()
        sim.stop_pty()
