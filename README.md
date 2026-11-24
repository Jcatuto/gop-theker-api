# GOP — API de Telemetria Robòtica (ZYQORA per a THEKER Robotics)

Especificació, contractes formals i prototip de validació funcional (**Fita 4 — Etapes G i K**) de l'API local de telemetria RS-485 desenvolupada per **ZYQORA Enginyeria** per al projecte de **THEKER Robotics, S.L.** (EPSEM · GOP 5Q).

## Contingut del repositori

- [`Proposta_Arquitectura_i_Especificacio_API_THEKER.md`](./Proposta_Arquitectura_i_Especificacio_API_THEKER.md) — Document d'arquitectura i especificació completa de l'API.
- [`openapi.yaml`](./openapi.yaml) — Contracte formal OpenAPI (REST/JSON).
- [`asyncapi.yaml`](./asyncapi.yaml) — Contracte formal AsyncAPI (streaming / temps real).
- [`api_poc/`](./api_poc/) — Prototip funcional en FastAPI + emulador ESP32/RS-485 sobre `pty`, exemples d'integració (inclosa plantilla ROS 2) i bateria de tests automatitzats.

## Posada en marxa ràpida

```bash
cd api_poc
python3 -m venv .venv
./.venv/bin/pip install -r requirements.txt
```

### Tests automatitzats (Etapa K)
```bash
PYTHONPATH=. ./.venv/bin/pytest -v
```

### Demostració extrem a extrem
```bash
PYTHONPATH=. ./.venv/bin/python examples/demo_validation_fita4.py
```

### Servidor FastAPI amb emulador PTY integrat
```bash
THEKER_AUTO_SIM=1 PYTHONPATH=. ./.venv/bin/uvicorn app.main:app --host 127.0.0.1 --port 8000
```
Documentació interactiva Swagger UI disponible a `http://127.0.0.1:8000/docs`.
