# Motor

Caracterización del motor en banco: curva de empuje T(u), T(ω) y constante de tiempo.

| Carpeta o archivo | Contenido |
| --- | --- |
| [`caracterizador_de_motor/`](caracterizador_de_motor/) | Firmware de la controladora: DShot300 bidireccional y consola USB CDC. |
| [`scripts/banco_motor.py`](scripts/banco_motor.py) | Adquisición por USB serie, control de ensayos y gráficas en directo. Guarda los CSV en `datos/`. |
| [`scripts/curva_dshot_w_T.py`](scripts/curva_dshot_w_T.py) | Ajustes T = c_T·ω² y T(u) del barrido DShot. |
| [`scripts/procesadopolo.py`](scripts/procesadopolo.py) | Constante de tiempo y polo del motor a partir de los escalones. |
| `datos/` | CSV de los ensayos, que se versionan. |
| `figuras/` | Figuras de trabajo (PNG y PDF). Las de la memoria se escriben también en `memoria_TFM/capitulos/anexos/figuras/`. |

Los scripts encuentran `datos/`, `figuras/` y `memoria_TFM/` por sí mismos, así que se pueden
lanzar desde cualquier carpeta.

## Entorno

El entorno usa los paquetes del sistema para PyQt5, pyqtgraph y pyserial:

```bash
cd motor
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python scripts/banco_motor.py
```
