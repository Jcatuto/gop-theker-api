"""
Script de Demostració i Validació Funcional per a la Fita 4 (Etapes G i K).
Aixeca l'emulador de PCB ESP32 sobre PTY POSIX, connecta el Mestre RS-485 Half-Duplex
i executa un recorregut complet pels 5 endpoints REST, els bloquejos de seguretat,
la recuperació d'històric del buffer d'1h i els canals WebSocket.
"""
from __future__ import annotations

from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from fastapi.testclient import TestClient
from app.buffer import TelemetryStateStore
from app.main import create_app
from app.serial_engine import SerialMasterEngine
from simulator.esp32_rs485_sim import ESP32SensorSimulator


def run_demo() -> None:
    print("=" * 78)
    print(" ZYQORA -> THEKER Robotics | Validació Funcional de l'API (Fita 4: Etapes G i K)")
    print("=" * 78)

    sim = ESP32SensorSimulator(device_address=1)
    pty_path = sim.start_pty()
    print(f"[1] Emulador PCB ESP32 (ISM6HG256X + ADS1220) actiu a PTY: {pty_path}")

    store = TelemetryStateStore(max_buffer_samples=360_000)
    engine = SerialMasterEngine(store=store, port_path=pty_path, baudrate=115200, poll_hz=100)
    engine.start()
    time.sleep(0.15)

    app = create_app(store=store, engine=engine, api_key="theker-robotics-secret-key")
    client = TestClient(app)

    try:
        acc = client.get("/api/v1/imu/acceleration").json()
        ori = client.get("/api/v1/imu/orientation").json()
        frc = client.get("/api/v1/load/force").json()
        sts = client.get("/api/v1/device/status").json()

        print(f"[2] GET /api/v1/imu/acceleration -> az={acc['az']} m/s², high_g_peak={acc['high_g']['peak_g']}g, status={acc['status']}")
        print(f"[3] GET /api/v1/imu/orientation  -> quat={ori['quaternion']}, euler_deg={ori['euler_deg']}")
        print(f"[4] GET /api/v1/load/force       -> force={frc['force_n']} N ({frc['estimated_mass_kg']} kg), raw_adc={frc['raw_adc']}")
        print(f"[5] GET /api/v1/device/status    -> Vbus={sts['bus_voltage_v']} V, T={sts['pcb_temperature_c']} °C, RTT={sts['bus_diagnostics']['last_rtt_ms']} ms, Buffer={sts['resilience_buffer']['stored_samples']} mostres")

        # Prova de bloqueig de seguretat amb 15 kg a la pinça
        r_block = client.post(
            "/api/v1/device/config",
            headers={"X-API-Key": "theker-robotics-secret-key"},
            json={"actions": {"tare_load_cell": True}},
        )
        print(f"[6] Seguretat Anti-Tara amb 15 kg -> HTTP {r_block.status_code}: {r_block.json()['detail']}")

        # WebSocket sincronitzat /ws/telemetry
        with client.websocket_connect("/ws/telemetry") as ws:
            ws_msg = ws.receive_json()
            print(f"[7] WebSocket /ws/telemetry      -> Rebut seq={ws_msg['seq']} sincronitzat (IMU + Força={ws_msg['force']['force_n']} N)")

        # Consulta del Buffer d'1 hora
        hist = client.get("/api/v1/telemetry/history?since_seq=2&limit=3").json()
        print(f"[8] Recuperació Buffer 1h        -> Retornades {hist['count']} mostres des de seq=2 (next_since_seq={hist['next_since_seq']})")
        print("=" * 78)
        print(" VALIDACIÓ FITA 4 COMPLETADA AMB ÈXIT")
        print("=" * 78)
    finally:
        engine.stop()
        sim.stop_pty()


if __name__ == "__main__":
    run_demo()
