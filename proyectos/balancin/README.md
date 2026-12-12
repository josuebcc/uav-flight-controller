# Balancín

Balancín de actitud de un eje: el lazo de actitud del dron probado en banco.

| Carpeta | Contenido |
| --- | --- |
| [`balancin/`](balancin/) | Firmware STM32 con mando DShot y estimación de estado. |
| [`simulacion/`](simulacion/) | Modelo de la barra y los motores e integradores en Python. |
| [`scripts/monitor_en_directo/`](scripts/monitor_en_directo/) | Monitor en directo por USB y sus CSV en `datos/`. |
| [`scripts/barrido_frecuencias/`](scripts/barrido_frecuencias/) | Datos y figuras de los barridos históricos. |
| [`scripts/optimizacion_pid/`](scripts/optimizacion_pid/) | Datos, resúmenes y figuras de las optimizaciones históricas. |
| [`cad/`](cad/) | Modelo 3D: `balancin.f3d` (Fusion 360), `balancin.step` y una malla STL por pieza en `piezas/`. |

## Monitor en directo

El monitor muestra θ, θ̇ y las rpm de M1 y M3 a partir de `EST` y `MOT`. Permite parar
los motores y grabar la sesión en un CSV. El armado y las referencias, incluida la señal
senoidal manual, requieren un firmware con PID. [Monitor](scripts/monitor_en_directo/monitor_balancin.py)

Se usa el `.venv` común de la raíz del repositorio (ver el [README principal](../../README.md)).
`requirements.txt` documenta las dependencias del monitor.

```bash
source ../../.venv/bin/activate
python scripts/monitor_en_directo/monitor_balancin.py
```

## Datos de los barridos en frecuencia

Los ensayos archivados usaron θref = A·sin(2π·f·t) en 0,1 · 0,2 · 0,3 · 0,5 · 0,7 · 1 · 1,5 · 2 · 3 Hz, con 8 periodos por frecuencia. La amplitud fue de 5°, con 3° y 2° en las frecuencias altas para evitar la saturación del par. La columna `f_seno_hz` de `_barrido.csv` indica la frecuencia de cada fila.
