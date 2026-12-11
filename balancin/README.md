# Balancín

Balancín de actitud de un eje: el lazo de actitud del dron probado en banco.

| Carpeta | Contenido |
| --- | --- |
| [`balancin/`](balancin/) | Firmware de la controladora. Parte de una copia de la de vuelo; el PID está en `controller/control.c`. |
| [`scripts/`](scripts/) | Monitor, análisis y optimización (tabla de abajo). |
| `datos/` | CSV de los ensayos, que se versionan. |
| `figuras/` | Figuras de trabajo. |
| [`cad/`](cad/) | Modelo 3D: `balancin.f3d` (Fusion 360), `balancin.step` y una malla STL por pieza en `piezas/`. |

| Script | Qué hace |
| --- | --- |
| [`monitor_balancin.py`](scripts/monitor_balancin.py) | Ventana en tiempo real: θ, θref, θ̇, τref y rpm. Arma, para, cambia la referencia, genera senoidales y el barrido en frecuencia, y graba CSV en `datos/`. |
| [`bode_balancin.py`](scripts/bode_balancin.py) | A partir de un `_barrido.csv`: Bode de T = θ/θref, G = θ/τref y L = C·G, ajuste de τm, I, b y m·g·d, y ωc y phase margin medidos. La figura va a `figuras/`. |
| [`optimizar_pid.py`](scripts/optimizar_pid.py) | Optimización bayesiana de Kp, Ki y Kd en el balancín real (proceso gaussiano y mejora esperada). Guarda `_optimizacion.csv`, el resumen y la figura. |

## Entorno

Como en `motor/`, el entorno usa los paquetes del sistema para PyQt5, pyqtgraph y pyserial:

```bash
cd balancin
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python scripts/monitor_balancin.py
python scripts/bode_balancin.py     # el _barrido.csv más reciente
```

## Barrido en frecuencia

Con el control armado, el botón **BARRIDO EN FRECUENCIA** manda θref = A·sin(2π·f·t) en 0,1 · 0,2 · 0,3 · 0,5 · 0,7 · 1 · 1,5 · 2 · 3 Hz, con 8 periodos en cada una (unos 3 min y cuarto). La amplitud es de 5°, y de 3° y 2° en las frecuencias altas para que el par no sature. Se graba solo en un `_barrido.csv`, y la columna `f_seno_hz` indica la frecuencia de cada fila.

Si las ganancias de `control.c` cambian, hay que actualizar `KP`, `KI`, `KD` y `BETA` al principio de `bode_balancin.py`.
