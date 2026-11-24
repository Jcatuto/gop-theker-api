# Proposta d'Arquitectura de Comunicació i Especificació de l'API — Projecte THEKER Robotics

> **Document d'Enginyeria i Consultoria (Fites 3 i 4)**
> **Empresa Consultora:** ZYQORA Enginyeria
> **Client:** THEKER Robotics, S.L.
> **Àrea:** Comunicacions RS-485, Servei d'Adquisició Linux i Disseny d'API
> **Autors:** Àrea de Comunicacions i Software (John Andreu i Arnau)
> **Data:** 17 de novembre de 2026
> **Estat:** Proposta Tècnica Unificada + Maqueta de Validació Funcional (Etapes F, G, H i K)

---

## 1. Propòsit i Marc Contractual ("Proposta de Solució" vs. "Producte Tancat")

D'acord amb el plec de condicions de **THEKER Robotics, S.L.** (`Peticio_THEKER.pdf`) i l'oferta tècnica formalitzada per **ZYQORA** (`Oferta_entregada.pdf`), el present lliurable constitueix una **proposta d'enginyeria i especificació de referència** per al subsistema de recepció, processament i exposició de dades del dispositiu sensor muntat a l'extrem del braç robòtic.

### 1.1 Què lliura ZYQORA en aquesta proposta?
1. **Unificació de les decisions de comunicació de baix nivell (RS-485)** que condicionen directament la latència, la freqüència i l'estructura de dades de l'API.
2. **Contracte formal i agnòstic de la interfície (API Contract)**:
   - Especificació **OpenAPI 3.1 (`openapi.yaml`)** per als endpoints HTTP/REST de consulta instantània (*snapshot*), recuperació històrica del buffer d'1 hora (`/history`), estat del dispositiu i configuració protegida.
   - Especificació **AsyncAPI 2.6 (`asyncapi.yaml`)** per als canals de *streaming* en temps real sobre WebSockets.
3. **Justificació arquitectònica i guia d'integració per a THEKER**: comparativa rigorosa d'estils (REST, WebSockets, gRPC, ROS 2 IPC) perquè l'equip de programari de THEKER pugui integrar el contracte dins la seva pila de control en C++ / ROS 2 sense dependències captives.
4. **Prototip de Validació Funcional (`api_poc/`)**: implementació de referència no intrusiva en Python (FastAPI) juntament amb un **emulador de bus RS-485 sobre port sèrie virtual (`pty`)** i una bateria de proves automatitzades (`pytest`), dissenyada exclusivament per demostrar la viabilitat tècnica de l'Etapa G (*Desenvolupament del model funcional*) i l'Etapa K (*Validació del programari amb dades simulades*) de la Fita 4.

---

## 2. Resolució d'Incoherències Prèvies i Unificació de la Capa RS-485

Durant la revisió d'enginyeria de la Fita 3 es van detectar divergències entre l'esborrany inicial de comunicació i la selecció definitiva de components electrònics del BOM (`Fitxes_Components_THEKER_ZYQORA.pdf` i `Comunicacions i Connexions.pdf`). Aquesta proposta consolida una **única línia tècnica coherent de punta a punta**:

| Paràmetre | Esborrany Preliminar | **Decisió Unificada ZYQORA (Font de Veritat)** | Justificació d'Enginyeria |
| :--- | :--- | :--- | :--- |
| **Mode físic RS-485** | Full-Duplex (4 fils) | **Half-Duplex (2 fils: A, B + GND)** | Alineació amb els transceptors industrials del BOM (`MAX3485CSA` / `TI THVD1429` / `THVD2450`) i reducció de pes/conductors pel braç articulat (SWaP). |
| **Control d'accés al medi** | Streaming lliure sense control | **Master-Slave Polling Determinista (Trama Combinada)** | En Half-Duplex, el PC actua com a mestre únic: envia una petició per cicle i l'ESP32 respon. Elimina al 100% les col·lisions quan s'envien ordres `/device/config`. |
| **Contingut IMU (`ISM6HG256X`)** | Només acceleració i gir (`18 B`) | **Low-g + Pic High-g + Giroscopi + Quaternió SFLP** | L'IMU seleccionada (`STMicroelectronics ISM6HG256X`) calcula quaternions en maquinari (SFLP a 400 Hz) i té doble acceleròmetre ($\pm 16\text{ g}$ i $\pm 256\text{ g}$ per xocs). |
| **Velocitat del bus (Baudrate)** | 115.200 bps fix | **115.200 bps (base 100 Hz) / 460.800–921.600 bps (recomanat)** | A 115.200 bps un cicle de polling combinat ocupa ~4,2 ms (suporta 100 Hz amb >55% de marge). A 460.800/921.600 bps permet escalar fins a 250–500 Hz. |
| **Buffer de Resiliència (1 h)** | Dubte entre Flash a PCB o SQLite | **Cua Circular en RAM al Host Linux + Endpoints `/history`** | Descarta memòria SPI Flash a la PCB (penalització SWaP a la pinça) i evita bloquejos d'I/O a disc en el camí crític de temps real. |

### 2.1 Protocol Binari sobre RS-485 (Framing COBS + CRC-16-CCITT)

Es descarta Modbus RTU a causa dels silencis obligatoris entre trames ($3,5\text{ caràcters} \approx 1,75\text{ ms}$ per sentit), que limiten la taxa de refresc a $<280\text{ Hz}$ independentment del baudrate. Es proposa un protocol binari lleuger delimitat per **`0x00` amb codificació COBS** (*Consistent Overhead Byte Stuffing*) i integritat verificada amb **CRC-16-CCITT (`0x1021`, init `0xFFFF`)**.

#### Estructura General de Trama (abans de COBS)
```text
+----------+----------+----------+-----------------------+-----------+
|   ADDR   |  MSG_ID  |  LENGTH  |        PAYLOAD        |  CRC-16   |
|  1 Byte  |  1 Byte  |  1 Byte  |       N Bytes         |  2 Bytes  |
+----------+----------+----------+-----------------------+-----------+
```
*(Després d'aplicar COBS s'afegeix 1 byte d'overhead i el delimitador final `0x00`).*

#### Catàleg de Trames del Protocol Unificat

| `MSG_ID` | Direcció | Nom | Payload (`N` Bytes) | Contingut Binari (Little-Endian) |
| :---: | :---: | :--- | :---: | :--- |
| **`0x01`** | PC $\rightarrow$ PCB | `CMD_POLL_TELEMETRY` | `1 B` | `[flags_req: u8]` (Bit 0: incloure diagnòstic d'estat estès) |
| **`0x81`** | PCB $\rightarrow$ PC | `RSP_TELEMETRY_COMBINED` | `34 B` | `[seq: u16][mcu_t_us: u32][status_flags: u8][ax,ay,az: 3×i16][high_g_peak: i16][wx,wy,wz: 3×i16][qw,qx,qy,qz: 4×i16][raw_adc: i32][v_bus_mv: u16][temp_c_x100: i16]` |
| **`0x03`** | PC $\rightarrow$ PCB | `CMD_GET_STATUS` | `0 B` | Consulta explícita d'estat i diagnòstic de bus |
| **`0x83`** | PCB $\rightarrow$ PC | `RSP_DEVICE_STATUS` | `12 B` | `[seq: u16][v_bus_mv: u16][temp_c_x100: i16][crc_err_mcu: u16][spi_err: u16][fw_ver_major: u8][status_flags: u8]` |
| **`0x10`** | PC $\rightarrow$ PCB | `CMD_SET_CONFIG` | `8 B` | `[cmd_action: u8][imu_hz: u16][load_hz: u16][status_hz: u8][param_extra: u16]` |
| **`0x90`** | PCB $\rightarrow$ PC | `RSP_CONFIG_ACK` | `3 B` | `[cmd_action: u8][ack_code: u8][status_flags: u8]` |

> **Avantatge clau del Polling Combinat (`0x01` $\rightarrow$ `0x81`)**: Amb una sola transacció Half-Duplex per cicle (10 ms a 100 Hz), l'ordinador obté de cop l'acceleració Low-g, el pic d'impacte High-g, la velocitat angular, el quaternió d'orientació i la força de la galga extensomètrica **capturats al mateix instant físic (`mcu_t_us`)**. Tot seguit, el servei Linux separa aquestes dades per alimentar les interfícies independents requerides per THEKER.

---

## 3. Arquitectura de Programari Proposada a l'Ordinador de Control

```mermaid
graph LR
    subgraph "Canell Robòtic (PCB)"
        IMU["IMU ST ISM6HG256X<br/>(Low-g ±16g / High-g ±256g + SFLP)"] -->|SPI| MCU["ESP32-WROOM-32E"]
        ADC["ADC TI ADS1220 24-bit<br/>(Cèl·lula 200 N)"] -->|SPI| MCU
        MCU <-->|UART + DE/RE| XCVR["Transceptor RS-485<br/>(Half-Duplex 2 fils)"]
    end

    subgraph "Ordinador de Control (Linux Host)"
        XCVR <==>|"Parell Trenat 120 Ω<br/>COBS + CRC-16"| USB["Adaptador USB-RS485<br/>(/dev/ttyUSB0)"]
        USB <--> WORKER["Fil Mestre RS-485<br/>(Polling 100 Hz + Cua Comandes)"]
        WORKER --> STATE["Snapshot State Cache (O(1))<br/>+ Màquina d'Estats de Salut"]
        WORKER --> RING["Buffer Circular 1 Hora (RAM)<br/>(360.000 mostres)"]
        CFG["Persistència Local<br/>(config_calibration.json)"] <--> STATE

        STATE --> REST["API REST Modular (/api/v1/*)<br/>5 Endpoints Oficials"]
        RING --> HIST["API Recuperació (/api/v1/*/history)<br/>Finestra Temporal / Seqüència"]
        STATE --> WS["Canals WebSocket Temps Real<br/>(/ws/imu/*, /ws/load/*, /ws/telemetry)"]
    end

    subgraph "Consumidors THEKER"
        WS ==>|"Streaming < 2 ms"| ROS["Node Control ROS 2 (C++)"]
        REST --> SUP["Supervisió, Diagnòstic i Config"]
        HIST --> REC["Recuperació Post-Microtall"]
    end
```

### 3.1 Desacoblament en Temps Real i Màquina d'Estats de Salut
El servei s'estructura en tres components interns sense bloqueig mutu:
1. **Mestre de Polling RS-485 (`SerialMasterEngine`)**: executa el cicle determinista cada $\Delta t = 10\text{ ms}$ ($100\text{ Hz}$). Si l'API rep una petició `POST /device/config`, l'ordre s'encua amb prioritat i s'envia en l'inici del següent cicle de bus, garantint **zero col·lisions elèctriques**.
2. **Memòria Cau d'Estat Instantani (`SnapshotStateCache`)**: estructura en memòria d'accés $O(1)$ protegida per lectura atòmica. Tots els endpoints `GET` llegeixen aquest *snapshot* amb latència sub-mil·lisegon sense esperar el port sèrie.
3. **Màquina d'Estats de Salut de la Dada (`DataHealthStatus`)**:
   Per evitar que el braç robòtic prengui decisions dinàmiques amb lectures caducades o errònies (per exemple, interpretar `0.0 N` quan s'ha desconnectat el cable amb una caixa de 20 kg a la pinça), cada resposta incorpora un estat de salut explícit:
   - `ok`: Lectura fresca ($< 100\text{ ms}$), CRC vàlid i sensor calibrat.
   - `stale`: No s'ha rebut cap trama vàlida en els últims $100\text{ ms}$ (watchdog activat).
   - `degraded`: S'han detectat errors de CRC o pèrdues de seqüència (`sequence_gaps`) recents, tot i mantenir enllaç actiu.
   - `uncalibrated`: La cèl·lula de càrrega o la tara no han estat calibrades o tenen paràmetres fora de rang.
   - `fault`: Fallada física reportada per la PCB (error bus SPI amb IMU/ADC, tensió de 48 V fora de rang segur $[40\text{ V}, 56\text{ V}]$ o sobretemperatura $> 80^\circ\text{C}$).

### 3.2 Doble Marca Temporal (`timestamp_ms` + `mcu_timestamp_us`)
Cada mostra exposada per l'API inclou tres referències temporals complementàries:
- `timestamp_ms` (`int64`): Temps epoch UTC en mil·lisegons assignat pel rellotge de l'ordinador Linux en validar la trama (per correlacionar amb logs de ROS 2 i consultes `/history`).
- `mcu_timestamp_us` (`uint32`): Temps intern en microsegons del rellotge de l'ESP32 en l'instant exacte de lectura SPI (per calcular derivades i integrar trajectòries sense jitter del sistema operatiu Linux).
- `seq` (`uint16`): Comptador monotònic de trama per detectar immediatament qualsevol mostra perduda.

---

## 4. Disseny de l'API Híbrida: REST Modular + Streaming en Temps Real

### 4.1 Per què una Arquitectura Dual? (Justificació per a THEKER)
El plec de THEKER demana explícitament **una interfície independent per a cada mesura** (`/imu/acceleration`, `/imu/orientation`, `/load/force`, `/device/status`, `/device/config`). D'altra banda, en els aclariments amb el client es va establir que el consumidor principal serà un **procés local de control (com un node ROS 2 en C++)**.

| Paradigma | Latència / Overhead | Adequació per a THEKER | Rol a la Proposta ZYQORA |
| :--- | :--- | :--- | :--- |
| **HTTP REST (JSON)** | $1\text{–}5\text{ ms}$ per petició (capçaleres HTTP) | Excel·lent per a consultes puntuals, panells, diagnòstic, calibratge i test; ineficient per fer polling a $>100\text{ Hz}$. | **Capa Base Normativa (100% implementada)**: 5 endpoints oficials + endpoints `/history`. |
| **WebSockets (JSON)** | $< 1\text{ ms}$ sobre loopback local (connexió persistent TCP) | Excel·lent per rebre el flux continu a $100\text{–}500\text{ Hz}$ sense sobrecàrrega de polling HTTP. | **Capa Streaming en Temps Real (100% implementada)**: canals modulars per mesura + canal sincronitzat `/ws/telemetry`. |
| **gRPC / Protobuf o Memòria Compartida (POSIX SHM)** | $< 0,2\text{ ms}$ (binari tipat) | Ideal si el llaç de control en C++ escala a $1\text{ kHz}$ estricte. | **Ruta d'Evolució Recomanada**: documentada per a una fase d'integració industrial definitiva. |

---

### 4.2 Especificació dels 5 Endpoints REST Oficials (`/api/v1` i rutes arrel)

> **Nota de compatibilitat**: El servei publica totes les rutes sota el prefix versionat `/api/v1/...` (bona pràctica d'enginyeria d'APIs industrials) i manté **àlies directes a l'arrel** (`/imu/acceleration`, etc.) per respectar literalment la nomenclatura del PDF de THEKER.

#### 1. Acceleració de la IMU — `GET /api/v1/imu/acceleration` (Àlies: `GET /imu/acceleration`)
Exposa l'acceleració lineal triaxial del canal Low-g ($\pm 16\text{ g}$) en unitats del SI ($\text{m/s}^2$) i afegeix la telemetria del segon canal **High-g ($\pm 256\text{ g}$)** de l'IMU `ISM6HG256X` per detectar col·lisions o impactes bruscos en deixar anar caixes de 15–20 kg.

```json
{
  "timestamp_ms": 1763373000125,
  "mcu_timestamp_us": 48291040,
  "seq": 1420,
  "ax": 0.142,
  "ay": -0.053,
  "az": 9.808,
  "norm_ms2": 9.809,
  "unit": "m/s^2",
  "high_g": {
    "peak_g": 1.45,
    "peak_ms2": 14.22,
    "impact_detected": false,
    "threshold_g": 8.0
  },
  "status": "ok"
}
```

#### 2. Orientació de la IMU — `GET /api/v1/imu/orientation` (Àlies: `GET /imu/orientation`)
Exposa el quaternió unitari calculat en maquinari pel coprocessador SFLP de l'`ISM6HG256X` (evitant gimbal lock), els angles d'Euler equivalents en graus (`roll`, `pitch`, `yaw`) i el vector de velocitat angular en $\text{rad/s}$.

```json
{
  "timestamp_ms": 1763373000125,
  "mcu_timestamp_us": 48291040,
  "seq": 1420,
  "quaternion": {
    "qw": 0.999847,
    "qx": 0.001221,
    "qy": -0.015381,
    "qz": 0.008911
  },
  "euler_deg": {
    "roll": 0.16,
    "pitch": -1.76,
    "yaw": 1.02
  },
  "angular_velocity_rad_s": {
    "wx": 0.0021,
    "wy": -0.0014,
    "wz": 0.0053
  },
  "status": "ok"
}
```

#### 3. Cèl·lula de Càrrega (Força) — `GET /api/v1/load/force` (Àlies: `GET /load/force`)
Exposa la força neta aplicada a la pinça en Newtons ($\text{N}$), la massa estimada equivalent en $\text{kg}$ (sota gravetat estàndard, útil per classificar paquets de 0–20 kg), la lectura bruta de 24 bits de l'ADC `ADS1220`, l'offset de tara i el factor d'escala vigent.

```json
{
  "timestamp_ms": 1763373000125,
  "mcu_timestamp_us": 48291040,
  "seq": 1420,
  "force_n": 148.52,
  "estimated_mass_kg": 15.14,
  "raw_adc": 8537128,
  "tare_offset_adc": 8388608,
  "scale_n_per_code": 0.001,
  "calibrated": true,
  "overload_warning": false,
  "status": "ok"
}
```

#### 4. Estat i Diagnòstic del Dispositiu — `GET /api/v1/device/status` (Àlies: `GET /device/status`)
Supervisa la salut elèctrica de l'etapa de 48 V, la temperatura de la PCB, l'adreça al bus RS-485, les estadístiques d'integritat de trames (errors CRC-16, paquets descartats, salts de seqüència) i l'estat d'ocupació del **buffer de resiliència d'1 hora**.

```json
{
  "timestamp_ms": 1763373000125,
  "device_address": 1,
  "firmware_version": "v1.2.0-esp32-zyqora",
  "link_up": true,
  "bus_voltage_v": 48.12,
  "voltage_in_range": true,
  "pcb_temperature_c": 36.4,
  "bus_diagnostics": {
    "baudrate_bps": 115200,
    "mode": "half_duplex_master_slave",
    "crc_errors": 0,
    "cobs_framing_errors": 0,
    "packet_timeouts": 0,
    "sequence_gaps": 0,
    "total_packets_received": 154200,
    "last_rtt_ms": 3.85
  },
  "resilience_buffer": {
    "capacity_seconds": 3600,
    "max_samples": 360000,
    "stored_samples": 154200,
    "occupancy_pct": 42.83,
    "oldest_timestamp_ms": 1763371458125,
    "newest_timestamp_ms": 1763373000125
  },
  "status": "ok"
}
```

#### 5. Configuració, Calibratge i Control — `GET / POST / PATCH /api/v1/device/config` (Àlies: `/device/config`)
- **`GET /device/config`**: Retorna la configuració activa i els paràmetres de calibratge persistits a disc.
- **`POST /device/config`** (o `PATCH`): Modifica freqüències de mostreig/polling (`imu_hz`, `load_cell_hz`, `status_hz`), executa una **tara** (`tare_load_cell`), calibra el **factor d'escala amb una força/massa patró** (`calibrate_known_force_n`) o comanda un **reinici segur** (`reboot_device`).

##### Seguretat Operacional en Robòtica Industrial (Guards de Configuració)
Per evitar accidents mentre el braç manipula càrregues de fins a 20 kg (~200 N):
1. **Autenticació per API Key (`X-API-Key`)**: Totes les operacions d'escriptura a `/device/config` requereixen la capçalera `X-API-Key` (configurable per variable d'entorn `THEKER_API_KEY`).
2. **Protecció Anti-Tara amb Càrrega Activa (`409 Conflict`)**: Si es demana `tare_load_cell: true` quan la força actual supera el llindar de seguretat (per defecte $|F| > 5,0\text{ N}$), l'API **rebutja la tara amb HTTP `409 Conflict`** per impedir que el robot "oblidi" que sosté una caixa pesada, llevat que l'operador enviï explícitament `"force_override": true`.
3. **Confirmació Explícita de Reinici (`400 Bad Request`)**: `reboot_device: true` exigeix `"confirm_reboot": true`.

```json
// Exemple POST /api/v1/device/config ( amb capçalera X-API-Key )
{
  "sampling_rates": {
    "imu_hz": 100,
    "load_cell_hz": 100,
    "status_hz": 1
  },
  "high_g_threshold_g": 8.0,
  "actions": {
    "tare_load_cell": true,
    "calibrate_known_force_n": null,
    "reboot_device": false,
    "confirm_reboot": false,
    "force_override": false
  }
}
```

---

### 4.3 Recuperació del Buffer de Resiliència d'1 Hora (`/history`)

En lloc de sobrecarregar els endpoints en temps real, l'accés a la cua circular d'1 hora en RAM s'exposa mitjançant rutes d'històric amb filtratge per finestra temporal (`from_ms`, `to_ms`), per número de seqüència (`since_seq`, ideal per recuperar exactament les trames perdudes durant una desconnexió d'un client) i límit de paginació (`limit`, fins a 5.000 mostres per crida):

- `GET /api/v1/imu/acceleration/history?since_seq=1400&limit=500`
- `GET /api/v1/imu/orientation/history?from_ms=1763372900000&limit=500`
- `GET /api/v1/load/force/history?since_seq=1400&limit=500`
- `GET /api/v1/telemetry/history?since_seq=1400&limit=500` *(mostres combinades sincronitzades)*

---

### 4.4 Canals WebSocket en Temps Real (`AsyncAPI`)

Per alimentar el llaç de control sense polling HTTP, es proporcionen **4 canals WebSocket**:
1. `ws://<host>:<port>/ws/imu/acceleration` — Flux continu independent d'acceleració Low-g + High-g.
2. `ws://<host>:<port>/ws/imu/orientation` — Flux continu independent de quaternions, Euler i velocitat angular.
3. `ws://<host>:<port>/ws/load/force` — Flux continu independent de força i massa estimada.
4. `ws://<host>:<port>/ws/telemetry` — **Canal sincronitzat per a ROS 2 / Control Dinàmic**: emet un únic paquet JSON per cicle de bus amb `acceleration`, `orientation` i `force` garantits del mateix `seq` i `mcu_timestamp_us`.

---

## 5. Guia d'Integració amb ROS 2 per a l'Equip de THEKER

Com que l'abast de ZYQORA és lliurar la passarel·la i l'API sense envair el programari intern de control de THEKER, es proposa el patró següent per al seu node de ROS 2 (`theker_wrist_telemetry_node`):

1. **Subscripció de Temps Real (`100 Hz`)**: El node ROS 2 es connecta en arrencar a `ws://127.0.0.1:8000/ws/telemetry` i publica immediatament als tòpics estàndard de ROS 2:
   - `/theker/wrist/imu` (`sensor_msgs/msg/Imu`): omplint `orientation` (quaternió SFLP), `angular_velocity` i `linear_acceleration`.
   - `/theker/wrist/wrench` (`geometry_msgs/msg/WrenchStamped`): omplint `force.z = force_n`.
   - `/theker/wrist/impact_alert` (`std_msgs/msg/Bool`): activat quan `high_g.impact_detected == true`.
2. **Servei de Tara abans de Pick (`ROS 2 Service -> REST`)**: Quan el planificador de trajectòria està amb la pinça oberta i en repòs abans d'agafar un paquet, invoca `POST http://127.0.0.1:8000/api/v1/device/config` amb `{"actions": {"tare_load_cell": true}}` per eliminar qualsevol deriva tèrmica de la galga.
3. **Recuperació de Talls**: Si el node ROS 2 es reinicia i detecta un salt en `seq`, pot consultar `GET /api/v1/telemetry/history?since_seq=<last_seq>` per auditar què ha passat durant la interrupció.

*(S'inclou una plantilla d'exemple de client ROS 2 / Python a `api_poc/examples/ros2_bridge_template.py`).*

---

## 6. Estructura del Paquet Lliurat (`03_TÈCNIC/Comunicació i software/`)

```text
03_TÈCNIC/Comunicació i software/
├── Proposta_Arquitectura_i_Especificacio_API_THEKER.md   # Aquest document de proposta tècnica
├── openapi.yaml                                          # Contracte formal OpenAPI 3.1.0 (REST)
├── asyncapi.yaml                                         # Contracte formal AsyncAPI 2.6.0 (WebSockets)
└── api_poc/                                              # Maqueta de Validació Funcional (Fita 4: Etapes G i K)
    ├── README.md                                         # Instruccions d'execució i proves de validació
    ├── requirements.txt                                  # Dependències reproduïbles
    ├── app/
    │   ├── __init__.py
    │   ├── protocol.py                                   # COBS, CRC-16-CCITT i codificació/descodificació binària RS-485
    │   ├── models.py                                     # Esquemes Pydantic estrictes i màquina d'estats de salut
    │   ├── buffer.py                                     # Buffer circular d'1 hora en RAM + motor d'estat thread-safe
    │   ├── serial_engine.py                              # Mestre de Polling Half-Duplex sobre PySerial / PTY
    │   └── main.py                                       # Servei FastAPI (5 endpoints + /history + 4 WebSockets + Guards)
    ├── simulator/
    │   ├── __init__.py
    │   └── esp32_rs485_sim.py                            # Emulador de PCB ESP32 + ISM6HG256X + ADS1220 sobre PTY virtual
    ├── examples/
    │   ├── demo_validation_fita4.py                      # Script de demostració extrem a extrem (Etapa K)
    │   └── ros2_bridge_template.py                       # Plantilla de referència per a l'equip de ROS 2 de THEKER
    └── tests/
        └── test_validation_fita4.py                      # Suite completa de validació (COBS/CRC, REST, Guards, Buffer 1h, WS, PTY)
```
