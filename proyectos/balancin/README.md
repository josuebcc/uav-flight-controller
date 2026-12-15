# Balancín

Balancín de actitud de un eje: el lazo de actitud del dron probado en banco.

| Carpeta | Contenido |
| --- | --- |
| [`balancin/`](balancin/) | Firmware STM32 con mando DShot y estimación de estado. |
| [`simulacion/`](simulacion/) | Modelo de la barra y los motores e integradores en Python. |
| [`scripts/monitor_en_directo/`](scripts/monitor_en_directo/) | Monitor por USB o Bluetooth y sus CSV en `datos/`. |
| [`cad/`](cad/) | Modelo 3D: `balancin.f3d` (Fusion 360), `balancin.step` y una malla STL por pieza en `piezas/`. |

## Monitor en directo

El monitor muestra φ (roll), p y las rpm de M1 y M3 a partir de la línea `TEL`. Permite parar
los motores y grabar la sesión en un CSV. El armado y las referencias, incluida la señal
senoidal manual, requieren un firmware con PID. [Monitor](scripts/monitor_en_directo/monitor_balancin.py)

Para usar Bluetooth en Ubuntu, selecciona el HC-05 emparejado en la lista de puertos. El monitor recibe telemetría a 25 Hz y envía el latido necesario para el armado inalámbrico. [Configuración del firmware y flasheo](balancin/README.md#bluetooth)

Se usa el `.venv` común de la raíz del repositorio (ver el [README principal](../../README.md)).
`requirements.txt` documenta las dependencias del monitor.

```bash
source ../../.venv/bin/activate
python scripts/monitor_en_directo/monitor_balancin.py
```
