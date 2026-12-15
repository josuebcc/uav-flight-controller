# Balancín

Balancín de actitud de un eje: el lazo de actitud del dron probado en banco.

| Carpeta | Contenido |
| --- | --- |
| [`balancin/`](balancin/) | Firmware STM32 con mando DShot y estimación de estado. |
| [`simulacion/`](simulacion/) | Modelo de la barra y los motores e integradores en Python. |
| [`scripts/monitor_en_directo/`](scripts/monitor_en_directo/) | Monitor por USB o Bluetooth y sus CSV en `datos/`. |
| [`cad/`](cad/) | Modelo 3D: `balancin.f3d` (Fusion 360), `balancin.step` y una malla STL por pieza en `piezas/`. |

## Monitor en directo

El monitor muestra φ (roll), p y las rpm de M1 y M3 a partir de la línea `T`, y el pitch para nivelar el montaje. Permite parar
los motores y grabar la sesión en un CSV. El armado y las referencias, incluida la señal
senoidal manual, requieren un firmware con PID. [Monitor](scripts/monitor_en_directo/monitor_balancin.py)

Para usar Bluetooth en Ubuntu, selecciona el HC-05 emparejado en la lista de puertos. El monitor recibe telemetría a 100 Hz y envía el latido necesario para el armado inalámbrico. [Configuración del firmware y flasheo](balancin/README.md#bluetooth)

Se usa el `.venv` común de la raíz del repositorio (ver el [README principal](../../README.md)).
`requirements.txt` documenta las dependencias del monitor.

```bash
source ../../.venv/bin/activate
python scripts/monitor_en_directo/monitor_balancin.py
```

## Identificación a 920 DShot

Con el firmware actualizado, una grabación con el control apagado permite comprobar si
la barra vuelve por sí sola al equilibrio. Esa respuesta libre da los cocientes
`b/I` y `mgd/I`. Para estimar cada parámetro hace falta un par de excitación conocido.

El botón **Ensayo de identificación** del monitor graba el ensayo con el control encendido
y una referencia senoidal de amplitud moderada a 0,3, 0,5, 1 y 1,5 Hz. Desde esta carpeta,
con el entorno activado, analiza el CSV guardado por el monitor.

```bash
python scripts/identificacion/identificar_planta.py ruta_al_csv
```

El ajuste estima `I`, `b`, `mgd` y el retardo puro usando 48 ms para el polo del motor.
El signo esperado de `mgd` es positivo con el nuevo montaje. Los CSV antiguos tomados a
1200 DShot se analizan con `--u0 1200`. [Modelo y comparación con simulación](simulacion/README.md)

## Grabación a 1 kHz

1. Conecta el monitor por Bluetooth, deja el PID en OFF y pulsa **Preparar** en la fila de la Blackbox.
2. Cuando indique **lista para grabar**, arma el PID y pulsa **Ensayo de identificación**.
3. Al terminar el ensayo, el monitor desarma el PID y descarga el CSV de 1 kHz. Usa el puerto
   USB CDC si está conectado y puede identificarlo. Con Bluetooth, el volcado de 75 segundos
   tarda alrededor de tres minutos. El CSV termina en `_balancin_blackbox.csv`.

Para una captura libre, **Grabar** y **Parar** controlan el registro manual. Con el PID apagado,
**Descargar USB** o **Descargar BT** recuperan la última captura guardada. Puedes conectar el
USB después de grabar y cambiar a **Descargar USB** durante una descarga Bluetooth.
Cada captura dura hasta 80 segundos. **Preparar** una nueva sustituye la anterior en la placa.
El registro de 1 kHz guarda el giróscopo crudo. Las columnas de RPM llevan el último valor de
la telemetría de 100 Hz. [Almacenamiento y formato](balancin/README.md#blackbox-a-1-khz)
