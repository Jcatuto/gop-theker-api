"""
Servei de Referència FastAPI per a la Proposta d'API ZYQORA-THEKER (Fites 3 i 4).

Implementa en català tant el contracte OpenAPI/Swagger UI com els missatges de resposta:
- Els 5 endpoints oficials sota `/api/v1/*` i a l'arrel `/*`:
  1) GET /imu/acceleration  (Low-g m/s² + pic High-g ±256 g)
  2) GET /imu/orientation   (Quaternió SFLP + Euler + Velocitat Angular rad/s)
  3) GET /load/force        (Força N + Massa kg + estat calibratge ADS1220)
  4) GET /device/status     (48 V, temperatura PCB, diagnòstic RS-485, ocupació buffer 1h)
  5) GET/POST/PATCH /device/config (amb API Key + protecció anti-tara amb càrrega + confirm_reboot)
- Endpoints `/history` per consultar el Buffer Circular de Resiliència d'1 Hora en RAM.
- 4 Canals WebSocket en temps real (`/ws/imu/acceleration`, `/ws/imu/orientation`,
  `/ws/load/force`, i el canal sincronitzat per a ROS 2 `/ws/telemetry`).
"""
from __future__ import annotations

import asyncio
from contextlib import asynccontextmanager
import os
from pathlib import Path
from typing import Callable, Optional

from fastapi import APIRouter, Depends, FastAPI, Header, HTTPException, Query, Request, WebSocket, WebSocketDisconnect
from fastapi.exceptions import RequestValidationError
from fastapi.openapi.docs import get_swagger_ui_html
from fastapi.responses import HTMLResponse, JSONResponse

from .buffer import TelemetryStateStore
from .models import (
    AccelerationResponse,
    CombinedTelemetrySample,
    DeviceConfigApplyResponse,
    DeviceConfigRequest,
    DeviceConfigState,
    DeviceStatusResponse,
    ForceResponse,
    HistoryPageResponse,
    OrientationResponse,
)
from .protocol import (
    CFG_ACTION_CALIBRATE_SCALE,
    CFG_ACTION_REBOOT,
    CFG_ACTION_TARE,
    CFG_ACTION_UPDATE_RATES,
)
from .serial_engine import SerialMasterEngine

DEFAULT_API_KEY = os.environ.get("THEKER_API_KEY", "theker-robotics-secret-key")

TAGS_METADATA = [
    {
        "name": "IMU",
        "description": "Mesures inercials de l'IMU **STMicroelectronics ISM6HG256X** (acceleració triaxial Low-g ±16 g, detecció d'impactes High-g ±256 g i orientació 3D per maquinari SFLP).",
    },
    {
        "name": "Cèl·lula de Càrrega",
        "description": "Mesura de força a la pinça robòtica (ADC **TI ADS1220** de 24 bits, rang 0–200 N per a paquets de fins a 20 kg).",
    },
    {
        "name": "Dispositiu",
        "description": "Estat elèctric del bus de 48 V, temperatura PCB, diagnòstic RS-485 i configuració segura amb protecció operacional.",
    },
    {
        "name": "Buffer de Resiliència",
        "description": "Recuperació paginada de mostres recents des del **buffer circular d'1 hora en memòria RAM** en cas de microtalls del client.",
    },
]

SWAGGER_CATALAN_SCRIPT = """
<script>
(function () {
  const dict = {
    "Authorize": "Autoritza",
    "Available authorizations": "Autoritzacions disponibles",
    "Servers": "Servidors",
    "Try it out": "Prova-ho",
    "Cancel": "Cancel·la",
    "Execute": "Executa",
    "Clear": "Neteja",
    "Reset": "Restableix",
    "Parameters": "Paràmetres",
    "No parameters": "Sense paràmetres",
    "Name": "Nom",
    "Description": "Descripció",
    "Request body": "Cos de la petició",
    "Example Value": "Valor d'exemple",
    "Schema": "Esquema",
    "Schemas": "Esquemes",
    "Responses": "Respostes",
    "Code": "Codi",
    "Links": "Enllaços",
    "No links": "Sense enllaços",
    "Curl": "Comanda curl",
    "Request URL": "URL de la petició",
    "Server response": "Resposta del servidor",
    "Response body": "Cos de la resposta",
    "Response headers": "Capçaleres de la resposta",
    "Download": "Descarrega",
    "Copy to clipboard": "Copia al porta-retalls",
    "Close": "Tanca",
    "Logout": "Tanca sessió",
    "Value:": "Valor:",
    "Authorized": "Autoritzat",
    "Media type": "Tipus de contingut",
    "Loading...": "Carregant...",
    "required": "obligatori"
  };

  function translateTextNodes(root) {
    if (!root) return;
    const walker = document.createTreeWalker(root, NodeFilter.SHOW_TEXT, {
      acceptNode: function (node) {
        const parent = node.parentElement;
        if (!parent) return NodeFilter.FILTER_REJECT;
        const tag = parent.tagName;
        if (tag === "SCRIPT" || tag === "STYLE" || tag === "PRE" || tag === "CODE" || tag === "TEXTAREA") {
          return NodeFilter.FILTER_REJECT;
        }
        if (parent.closest("pre, code, .microlight, .highlight-code, .model-title")) {
          return NodeFilter.FILTER_REJECT;
        }
        return NodeFilter.FILTER_ACCEPT;
      }
    });
    let n;
    while ((n = walker.nextNode())) {
      const raw = n.nodeValue;
      const trimmed = raw.trim();
      if (trimmed && Object.prototype.hasOwnProperty.call(dict, trimmed)) {
        n.nodeValue = raw.replace(trimmed, dict[trimmed]);
      }
    }
  }

  window.addEventListener("load", function () {
    const target = document.getElementById("swagger-ui");
    if (!target) return;
    translateTextNodes(target);
    const observer = new MutationObserver(function () {
      translateTextNodes(target);
    });
    observer.observe(target, { childList: true, subtree: true });
  });
})();
</script>
"""


def create_app(
    store: Optional[TelemetryStateStore] = None,
    engine: Optional[SerialMasterEngine] = None,
    api_key: str = DEFAULT_API_KEY,
    auto_start_pty_sim: bool = False,
) -> FastAPI:
    """Factoria d'aplicació FastAPI per facilitar tant l'execució real com els tests de Fita 4."""
    state_store = store or TelemetryStateStore(
        max_buffer_samples=360_000,
        config_path=Path("/tmp/theker_zyqora_calibration.json"),
    )
    serial_engine = engine or SerialMasterEngine(store=state_store)

    @asynccontextmanager
    async def lifespan(app: FastAPI):
        sim = None
        if auto_start_pty_sim or os.environ.get("THEKER_AUTO_SIM") == "1":
            from simulator.esp32_rs485_sim import ESP32SensorSimulator

            sim = ESP32SensorSimulator()
            slave_path = sim.start_pty()
            serial_engine.start(port_path=slave_path)
        yield
        serial_engine.stop()
        if sim is not None:
            sim.stop_pty()

    app = FastAPI(
        title="API de Telemetria i Control del Sensor de Canell — THEKER Robotics (Proposta ZYQORA)",
        summary="Proposta d'arquitectura i prototip de validació funcional (Fites 3 i 4) per al braç robòtic de THEKER.",
        version="1.0.0",
        description=(
            "Implementació de referència i banc de validació funcional (**Etapes G i K**) proposat per **ZYQORA Enginyeria** per a **THEKER Robotics, S.L.**\n\n"
            "### Característiques principals\n"
            "- **5 endpoints oficials**: `/imu/acceleration`, `/imu/orientation`, `/load/force`, `/device/status` i `/device/config`.\n"
            "- **Doble canal d'acceleració (`ISM6HG256X`)**: lectura Low-g (±16 g) i detecció d'impactes High-g (±256 g).\n"
            "- **Buffer de Resiliència d'1 hora en RAM**: recuperació incremental per finestra temporal o seqüència via `/history`.\n"
            "- **Seguretat operacional**: protecció per `X-API-Key`, bloqueig de tara amb càrrega activa (`409 Conflict`) i confirmació de reinici.\n"
            "- **Canals WebSocket en temps real**: `/ws/imu/acceleration`, `/ws/imu/orientation`, `/ws/load/force` i `/ws/telemetry` (sincronitzat per a ROS 2)."
        ),
        openapi_tags=TAGS_METADATA,
        docs_url=None,
        redoc_url=None,
        lifespan=lifespan,
    )
    app.state.store = state_store
    app.state.engine = serial_engine
    app.state.api_key = api_key

    @app.exception_handler(RequestValidationError)
    async def validation_exception_handler(request: Request, exc: RequestValidationError) -> JSONResponse:
        return JSONResponse(
            status_code=422,
            content={
                "detail": "Error de validació dels paràmetres d'entrada.",
                "errors": exc.errors(),
            },
        )

    @app.get("/docs", include_in_schema=False)
    async def custom_swagger_ui_html() -> HTMLResponse:
        base_html = get_swagger_ui_html(
            openapi_url=app.openapi_url or "/openapi.json",
            title=f"{app.title} — Documentació Interactiva",
            swagger_ui_parameters={
                "defaultModelsExpandDepth": 1,
                "docExpansion": "list",
                "displayRequestDuration": True,
                "filter": True,
            },
        )
        body = base_html.body.decode("utf-8")
        body = body.replace("<html", '<html lang="ca"', 1)
        body = body.replace("</body>", f"{SWAGGER_CATALAN_SCRIPT}\n</body>", 1)
        return HTMLResponse(content=body, status_code=200)

    def verify_api_key(x_api_key: Optional[str] = Header(default=None, alias="X-API-Key")) -> None:
        if x_api_key != app.state.api_key:
            raise HTTPException(
                status_code=401,
                detail="Operació protegida: cal proporcionar una capçalera 'X-API-Key' vàlida.",
            )

    def build_router() -> APIRouter:
        r = APIRouter()

        @r.get(
            "/imu/acceleration",
            response_model=AccelerationResponse,
            tags=["IMU"],
            summary="Obté l'acceleració triaxial (Low-g) i l'estat d'impacte (High-g)",
            description="Retorna l'últim snapshot d'acceleració lineal en m/s² (canal Low-g ±16 g) juntament amb el pic d'impacte del canal High-g (±256 g) de l'IMU ISM6HG256X.",
            response_description="Lectura instantània d'acceleració",
        )
        async def get_imu_acceleration() -> AccelerationResponse:
            return app.state.store.get_latest_combined().acceleration

        @r.get(
            "/imu/orientation",
            response_model=OrientationResponse,
            tags=["IMU"],
            summary="Obté l'orientació 3D (quaternió SFLP + Euler) i velocitat angular",
            description="Retorna l'últim quaternió unitari calculat pel coprocessador SFLP de l'IMU, els angles d'Euler equivalents en graus i la velocitat angular en rad/s.",
            response_description="Lectura instantània d'orientació i gir",
        )
        async def get_imu_orientation() -> OrientationResponse:
            return app.state.store.get_latest_combined().orientation

        @r.get(
            "/load/force",
            response_model=ForceResponse,
            tags=["Cèl·lula de Càrrega"],
            summary="Obté la força aplicada a la pinça (N) i la massa estimada (kg)",
            description="Retorna la força neta mesurada per la cèl·lula de càrrega i l'ADC ADS1220 de 24 bits, amb el valor brut ADC, la tara vigent i l'avís de sobrecàrrega.",
            response_description="Lectura instantània de força",
        )
        async def get_load_force() -> ForceResponse:
            return app.state.store.get_latest_combined().force

        @r.get(
            "/device/status",
            response_model=DeviceStatusResponse,
            tags=["Dispositiu"],
            summary="Obté l'estat elèctric (48 V), diagnòstic RS-485 i buffer d'1 hora",
            description="Informa sobre la tensió d'alimentació del bus de 48 V, temperatura de la PCB, comptadors d'errors CRC/COBS/salts de seqüència i ocupació del buffer circular en RAM.",
            response_description="Estat integral i diagnòstic del dispositiu",
        )
        async def get_device_status() -> DeviceStatusResponse:
            return app.state.store.get_device_status()

        @r.get(
            "/device/config",
            response_model=DeviceConfigState,
            tags=["Dispositiu"],
            summary="Consulta la configuració activa i paràmetres de calibratge",
            description="Retorna les freqüències de polling configurades, el llindar High-g, la tara actual i el factor d'escala de la galga.",
            response_description="Configuració vigent del sistema",
        )
        async def get_device_config() -> DeviceConfigState:
            return app.state.store.config

        @r.post(
            "/device/config",
            response_model=DeviceConfigApplyResponse,
            dependencies=[Depends(verify_api_key)],
            tags=["Dispositiu"],
            summary="Modifica la configuració, executa tara, calibra escala o reinicia la PCB",
            description=(
                "Operació protegida amb `X-API-Key`. Incorpora bloqueig de seguretat (`409 Conflict`) si s'intenta fer una tara "
                "mentre hi ha càrrega activa a la pinça sense `force_override: true`, i exigeix `confirm_reboot: true` per reiniciar."
            ),
            response_description="Confirmació dels canvis aplicats i ACK de l'ESP32",
        )
        @r.patch(
            "/device/config",
            response_model=DeviceConfigApplyResponse,
            dependencies=[Depends(verify_api_key)],
            tags=["Dispositiu"],
            summary="Actualització parcial de configuració, tara o calibratge",
            description="Equivalent parcial (PATCH) per ajustar paràmetres o executar accions protegides sobre el dispositiu.",
            response_description="Confirmació dels canvis aplicats",
        )
        async def update_device_config(req: DeviceConfigRequest) -> DeviceConfigApplyResponse:
            st: TelemetryStateStore = app.state.store
            eng: SerialMasterEngine = app.state.engine
            latest = st.get_latest_combined()
            cmd_action = CFG_ACTION_UPDATE_RATES
            actions_msg = []

            # 1) Validació de seguretat abans de tocar la configuració
            if req.actions:
                if req.actions.reboot_device and not req.actions.confirm_reboot:
                    raise HTTPException(
                        status_code=400,
                        detail="Seguretat operacional: per reiniciar la PCB cal enviar explícitament 'confirm_reboot': true.",
                    )

                if req.actions.tare_load_cell:
                    current_force = abs(latest.force.force_n)
                    max_safe = (
                        req.safe_tare_max_force_n
                        if req.safe_tare_max_force_n is not None
                        else st.config.safe_tare_max_force_n
                    )
                    if current_force > max_safe and not req.actions.force_override:
                        raise HTTPException(
                            status_code=409,
                            detail=(
                                f"Bloqueig de seguretat operacional: força actual ({current_force:.2f} N) "
                                f"supera el llindar segur de tara ({max_safe:.2f} N). "
                                "Retireu la càrrega de la pinça o indiqueu 'force_override': true."
                            ),
                        )

            # 2) Aplicació de paràmetres de mostreig i llindars
            if req.sampling_rates is not None:
                st.config.sampling_rates = req.sampling_rates
                actions_msg.append(
                    f"freqüències={req.sampling_rates.imu_hz}/{req.sampling_rates.load_cell_hz}/{req.sampling_rates.status_hz} Hz"
                )
            if req.high_g_threshold_g is not None:
                st.config.high_g_threshold_g = req.high_g_threshold_g
                actions_msg.append(f"llindar_high_g={req.high_g_threshold_g} g")
            if req.safe_tare_max_force_n is not None:
                st.config.safe_tare_max_force_n = req.safe_tare_max_force_n

            # 3) Execució d'accions de calibratge / tara / reinici
            if req.actions:
                if req.actions.tare_load_cell:
                    st.config.tare_offset_adc = latest.force.raw_adc
                    st.config.calibrated = True
                    cmd_action = CFG_ACTION_TARE
                    actions_msg.append(f"offset_tara_adc={st.config.tare_offset_adc}")

                if req.actions.calibrate_known_force_n is not None:
                    delta_codes = latest.force.raw_adc - st.config.tare_offset_adc
                    if abs(delta_codes) < 100:
                        raise HTTPException(
                            status_code=400,
                            detail="Diferència de codis ADC insuficient respecte a la tara per calibrar el factor d'escala.",
                        )
                    st.config.scale_n_per_code = round(
                        req.actions.calibrate_known_force_n / float(delta_codes), 8
                    )
                    st.config.calibrated = True
                    cmd_action = CFG_ACTION_CALIBRATE_SCALE
                    actions_msg.append(f"escala_n_per_codi={st.config.scale_n_per_code}")

                if req.actions.reboot_device and req.actions.confirm_reboot:
                    cmd_action = CFG_ACTION_REBOOT
                    actions_msg.append("reinici_pcb=confirmat")

            st.save_config()

            ack = await asyncio.to_thread(
                eng.send_config_command,
                cmd_action,
                st.config.sampling_rates.imu_hz,
                st.config.sampling_rates.load_cell_hz,
                st.config.sampling_rates.status_hz,
            )

            summary = ", ".join(actions_msg) if actions_msg else "configuració_actualitzada"
            return DeviceConfigApplyResponse(
                applied=True,
                message=f"Configuració aplicada ({summary})",
                mcu_ack_received=ack,
                current_config=st.config,
            )

        # Endpoints de recuperació del Buffer Circular d'1 Hora (/history)
        @r.get(
            "/imu/acceleration/history",
            response_model=HistoryPageResponse,
            tags=["Buffer de Resiliència", "IMU"],
            summary="Recupera l'històric d'acceleració des del buffer d'1 hora",
            description="Consulta mostres d'acceleració emmagatzemades en RAM filtrant per seqüència (`since_seq`) o finestra temporal (`from_ms`, `to_ms`).",
            response_description="Pàgina de mostres històriques d'acceleració",
        )
        async def get_acceleration_history(
            since_seq: Optional[int] = Query(default=None, ge=0, description="Retorna mostres amb seq > since_seq"),
            from_ms: Optional[int] = Query(default=None, description="Marca temporal inicial (epoch ms UTC)"),
            to_ms: Optional[int] = Query(default=None, description="Marca temporal final (epoch ms UTC)"),
            limit: int = Query(default=200, ge=1, le=5000, description="Nombre màxim de mostres a retornar (1–5000)"),
        ) -> HistoryPageResponse:
            samples = app.state.store.query_history(
                since_seq=since_seq, from_ms=from_ms, to_ms=to_ms, limit=limit
            )
            items = [s.acceleration.model_dump() for s in samples]
            next_seq = samples[-1].seq if samples else since_seq
            return HistoryPageResponse(count=len(items), next_since_seq=next_seq, items=items)

        @r.get(
            "/imu/orientation/history",
            response_model=HistoryPageResponse,
            tags=["Buffer de Resiliència", "IMU"],
            summary="Recupera l'històric d'orientació des del buffer d'1 hora",
            description="Consulta mostres d'orientació i velocitat angular emmagatzemades en RAM dins l'última hora.",
            response_description="Pàgina de mostres històriques d'orientació",
        )
        async def get_orientation_history(
            since_seq: Optional[int] = Query(default=None, ge=0, description="Retorna mostres amb seq > since_seq"),
            from_ms: Optional[int] = Query(default=None, description="Marca temporal inicial (epoch ms UTC)"),
            to_ms: Optional[int] = Query(default=None, description="Marca temporal final (epoch ms UTC)"),
            limit: int = Query(default=200, ge=1, le=5000, description="Nombre màxim de mostres a retornar (1–5000)"),
        ) -> HistoryPageResponse:
            samples = app.state.store.query_history(
                since_seq=since_seq, from_ms=from_ms, to_ms=to_ms, limit=limit
            )
            items = [s.orientation.model_dump() for s in samples]
            next_seq = samples[-1].seq if samples else since_seq
            return HistoryPageResponse(count=len(items), next_since_seq=next_seq, items=items)

        @r.get(
            "/load/force/history",
            response_model=HistoryPageResponse,
            tags=["Buffer de Resiliència", "Cèl·lula de Càrrega"],
            summary="Recupera l'històric de força des del buffer d'1 hora",
            description="Consulta mostres de força i massa estimada emmagatzemades en RAM dins l'última hora.",
            response_description="Pàgina de mostres històriques de força",
        )
        async def get_force_history(
            since_seq: Optional[int] = Query(default=None, ge=0, description="Retorna mostres amb seq > since_seq"),
            from_ms: Optional[int] = Query(default=None, description="Marca temporal inicial (epoch ms UTC)"),
            to_ms: Optional[int] = Query(default=None, description="Marca temporal final (epoch ms UTC)"),
            limit: int = Query(default=200, ge=1, le=5000, description="Nombre màxim de mostres a retornar (1–5000)"),
        ) -> HistoryPageResponse:
            samples = app.state.store.query_history(
                since_seq=since_seq, from_ms=from_ms, to_ms=to_ms, limit=limit
            )
            items = [s.force.model_dump() for s in samples]
            next_seq = samples[-1].seq if samples else since_seq
            return HistoryPageResponse(count=len(items), next_since_seq=next_seq, items=items)

        @r.get(
            "/telemetry/history",
            response_model=HistoryPageResponse,
            tags=["Buffer de Resiliència"],
            summary="Recupera l'històric combinat sincronitzat (IMU + Força) del buffer d'1 hora",
            description="Retorna paquets complets sincronitzats (acceleració + orientació + força) capturats durant l'última hora per recuperar talls d'un client.",
            response_description="Pàgina de mostres sincronitzades",
        )
        async def get_combined_history(
            since_seq: Optional[int] = Query(default=None, ge=0, description="Retorna mostres amb seq > since_seq"),
            from_ms: Optional[int] = Query(default=None, description="Marca temporal inicial (epoch ms UTC)"),
            to_ms: Optional[int] = Query(default=None, description="Marca temporal final (epoch ms UTC)"),
            limit: int = Query(default=200, ge=1, le=5000, description="Nombre màxim de mostres a retornar (1–5000)"),
        ) -> HistoryPageResponse:
            samples = app.state.store.query_history(
                since_seq=since_seq, from_ms=from_ms, to_ms=to_ms, limit=limit
            )
            items = [s.model_dump() for s in samples]
            next_seq = samples[-1].seq if samples else since_seq
            return HistoryPageResponse(count=len(items), next_since_seq=next_seq, items=items)

        return r

    # Registrem tant sota `/api/v1` (contracte recomanat) com a l'arrel `/` (compatibilitat directa amb PDF THEKER)
    app.include_router(build_router(), prefix="/api/v1")
    app.include_router(build_router(), prefix="", include_in_schema=False)

    async def _stream_websocket(
        websocket: WebSocket,
        extractor: Callable[[CombinedTelemetrySample], dict],
    ) -> None:
        await websocket.accept()
        loop = asyncio.get_running_loop()
        q: "asyncio.Queue[dict]" = asyncio.Queue(maxsize=64)

        # Enviem immediatament l'últim snapshot disponible en connectar-se
        initial = app.state.store.get_latest_combined()
        await websocket.send_json(extractor(initial))

        def on_new_sample(sample: CombinedTelemetrySample) -> None:
            payload = extractor(sample)

            def _put() -> None:
                if q.full():
                    try:
                        q.get_nowait()
                    except asyncio.QueueEmpty:
                        pass
                q.put_nowait(payload)

            loop.call_soon_threadsafe(_put)

        app.state.store.register_subscriber(on_new_sample)
        try:
            while True:
                item = await q.get()
                await websocket.send_json(item)
        except WebSocketDisconnect:
            pass
        finally:
            app.state.store.unregister_subscriber(on_new_sample)

    @app.websocket("/ws/imu/acceleration")
    async def ws_imu_acceleration(websocket: WebSocket) -> None:
        await _stream_websocket(websocket, lambda s: s.acceleration.model_dump())

    @app.websocket("/ws/imu/orientation")
    async def ws_imu_orientation(websocket: WebSocket) -> None:
        await _stream_websocket(websocket, lambda s: s.orientation.model_dump())

    @app.websocket("/ws/load/force")
    async def ws_load_force(websocket: WebSocket) -> None:
        await _stream_websocket(websocket, lambda s: s.force.model_dump())

    @app.websocket("/ws/telemetry")
    async def ws_combined_telemetry(websocket: WebSocket) -> None:
        await _stream_websocket(websocket, lambda s: s.model_dump())

    return app


app = create_app()
