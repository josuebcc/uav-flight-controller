# Simulación

El paquete `uav_sim` contiene la dinámica del cuadricóptero, los controladores y los integradores. Los experimentos numerados y las demostraciones HTML están en `simulation/experiments/`.

## Entorno

Requiere Python 3.12. Ejecuta estos comandos desde la raíz del repositorio en una terminal sin ROS cargado.

```bash
python3.12 -m venv .venv
source .venv/bin/activate
pip install -e "./simulation[dev]"
```

Para usar las versiones fijadas en el archivo de dependencias:

```bash
pip install -r simulation/requirements-lock.txt
pip install -e ./simulation --no-deps
```

## Ejecutar un experimento

Desde la raíz del repositorio, con el entorno activado:

```bash
python simulation/experiments/13_control_posicion_2d.py
```

Las herramientas de desarrollo leen su configuración de `simulation/pyproject.toml`. Ejecuta `ruff check .` desde `simulation/`. Cuando haya pruebas, la búsqueda de Pytest está configurada en `simulation/tests/`.
