# Simulación UAV

Gemelo digital de un cuadricóptero para desarrollar y validar su controlador de vuelo. El paquete
`uav_sim` contiene los modelos, controladores e integradores; los experimentos están en
`experimentos/`; las simulaciones interactivas en HTML, en `interactivas/`.

## Entorno

Requiere Python 3.12. Desde la raíz del repositorio y en una terminal sin ROS cargado, crea el
entorno e instala el proyecto con sus dependencias de desarrollo:

```bash
cd dron/simulacion
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -e ".[dev]"
```

Para instalar las versiones fijadas en `requirements-lock.txt`, usa en su lugar:

```bash
cd dron/simulacion
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements-lock.txt
python -m pip install -e . --no-deps
```

## Ejecutar un experimento

Con el entorno activado y desde `simulacion/`:

```bash
python experimentos/14_cascada_con_motor.py
```

La configuración de Ruff, Mypy y Pytest está en `pyproject.toml`. Ejecuta Ruff desde `simulacion/`:

```bash
ruff check .
```
