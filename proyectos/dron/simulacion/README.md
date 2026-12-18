# Simulación UAV

Gemelo digital de un cuadricóptero para desarrollar y validar su controlador de vuelo. El paquete
`uav_sim` contiene los modelos, controladores e integradores; los experimentos están en
`experimentos/`; las simulaciones interactivas en HTML, en `interactivas/`.

## Entorno

Se usa el `.venv` común de la raíz del repositorio (ver el [README principal](../../../README.md)),
que instala las versiones fijadas en `requirements-lock.txt` y `uav_sim` en modo editable. Actívalo en
una terminal sin ROS cargado:

```bash
source ../../../.venv/bin/activate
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
