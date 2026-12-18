# Balancín

Balancín de actitud de un eje: el lazo de actitud del dron probado en banco.

| Carpeta | Contenido |
| --- | --- |
| [`balancin/`](balancin/) | Firmware STM32 con mando DShot y estimación de estado. |
| [`simulacion/`](simulacion/) | Modelo de la barra y los motores e integradores en Python. |
| [`scripts/monitor_en_directo/`](scripts/monitor_en_directo/) | Monitor por USB o Bluetooth y sus CSV en `datos/`. |
| [`cad/`](cad/) | Modelo 3D: `balancin.f3d` (Fusion 360), `balancin.step` y una malla STL por pieza en `piezas/`. |

## Monitor en directo

El monitor muestra φ (roll), su referencia y la velocidad angular p. Permite parar los
motores y grabar la telemetría en un CSV. [Monitor](scripts/monitor_en_directo/monitor_balancin.py)

Con el PID armado por Bluetooth, escribe una expresión en **Función de roll** y pulsa
**Generar referencia**. El tiempo `t` empieza en cero y se mide en segundos. La salida
está en grados, se envía a 50 Hz y se limita a ±20°. Por ejemplo, `5*sin(2*pi*0.5*t)`
genera una senoide, `8 if t < 2 else -8` un escalón y `5` mantiene 5°. **Parar función**
vuelve a 0°.

En Ubuntu, pulsa **Puerto serie BALANCIN-BT** en VS Code para crear `/dev/rfcomm0`. Si el monitor ya está abierto, actualiza la lista con **↻**, selecciona **BALANCIN-BT · /dev/rfcomm0** y pulsa **Conectar**. El monitor recibe telemetría cada 6 ms y envía el latido necesario para el armado. [Configuración del firmware y flasheo](balancin/README.md#bluetooth)

Se usa el `.venv` común de la raíz del repositorio (ver el [README principal](../../README.md)).
`requirements.txt` documenta las dependencias del monitor.

```bash
source ../../.venv/bin/activate
python scripts/monitor_en_directo/monitor_balancin.py
```

## Grabación a 1 kHz

1. Conecta el monitor por Bluetooth, deja el PID en OFF y pulsa **Preparar** en la fila de la Blackbox.
2. Cuando indique **lista para grabar**, pulsa **Grabar**. Usa **Parar** para terminar la
   captura. Desarmar el PID también cierra la grabación si el control llegó a estar armado.
3. Con los motores parados, conecta el cable y pulsa **Descargar USB**. El monitor
   guarda el archivo `_balancin_blackbox.csv`.

Cada captura dura hasta 80 segundos. **Preparar** una nueva sustituye la anterior en
la placa. El ensayo de IMU registra los seis ejes antes del filtrado software
(`gx_dps`, `gy_dps`, `gz_dps`, `ax_g`, `ay_g`, `az_g`), junto con `roll_deg`, estado
de armado, últimas RPM de M1 y M3, y diagnóstico de Fusion (`acc_err_deg`,
`acc_ignorado`, `acc_recuperacion`, `fusion_arranque` y `giro_recuperacion`).
Las señales comparten el mismo tiempo de muestra. [Almacenamiento y formato](balancin/README.md#blackbox-a-1-khz)

El paso bajo del giro para la D usa 25 Hz. El filtro del acelerómetro que entra
en Fusion usa 15 Hz y el monitor incluye el ajuste en el nombre del CSV.
