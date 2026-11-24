# Maqueta de Validació Funcional de l'API — ZYQORA per a THEKER Robotics (`api_poc/`)

Aquest directori conté el **Prototip de Validació Funcional (Etapa G i Etapa K de la Fita 4)** associat a la proposta d'arquitectura d'API de **ZYQORA Enginyeria** per a **THEKER Robotics, S.L.**

> **Nota d'abast**: Aquest codi constitueix el banc de validació i implementació de referència de la proposta d'API sobre dades simulades en un port sèrie virtual (`pty`), d'acord amb el marc *"en paper i simulació"* de l'oferta tècnica.

## 0. Preparació de l'Entorn (si l'heu descarregat del Drive)
```bash
python3 -m venv .venv
./.venv/bin/pip install -r requirements.txt
```

## Execució Ràpida

### 1. Executar la Bateria de Tests Automatitzats (Etapa K)
```bash
PYTHONPATH=. ./.venv/bin/pytest -v
```

### 2. Executar la Demostració Extrem a Extrem (Simulador ESP32 PTY + Mestre RS-485 + API)
```bash
PYTHONPATH=. ./.venv/bin/python examples/demo_validation_fita4.py
```

### 3. Aixecar el Servidor FastAPI amb l'Emulador PTY Integrat (Swagger UI en català a `/docs`)
```bash
THEKER_AUTO_SIM=1 PYTHONPATH=. ./.venv/bin/uvicorn app.main:app --host 127.0.0.1 --port 8000
```
Un cop en marxa, podeu obrir `http://127.0.0.1:8000/docs` per provar interactivament els 5 endpoints oficials, els endpoints `/history` del buffer d'1 hora i els bloquejos de seguretat operacional.
