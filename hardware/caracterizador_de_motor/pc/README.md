# Banco de motores: aplicación de PC

El firmware C de STM32 permanece en la carpeta superior: `Core/`, `Drivers/`,
`USB_DEVICE/`, `lib/`, el archivo `.ioc` y los archivos CMake.
CubeMX y los comandos de compilación/DFU conservan sus rutas.

Esta carpeta contiene el software de PC:

| Archivo | Función |
| --- | --- |
| `banco_motor.py` | Adquisición por USB/serial, control de ensayos y gráficas en directo. |
| `analizar_csv.py` | Visualización y ajuste de primer orden de los CSV de lecturas. |
| `archivos_ensayo.py` | Ubicación de datos, nombres y renombrado del par de CSV. |
| `datos/` | CSV de los ensayos. |

## Ejecutar

Desde la carpeta del proyecto STM32:

```bash
python3 pc/banco_motor.py
```

Para seleccionar y analizar un CSV guardado:

```bash
python3 pc/analizar_csv.py
```

También se puede indicar la ruta y obtener el análisis numérico sin abrir una gráfica:

```bash
python3 pc/analizar_csv.py pc/datos/ARCHIVO_lecturas.csv --sin-ventana
```

El análisis usa NumPy, Matplotlib y el módulo estándar `csv`; no requiere pandas.
Las dependencias de ambos programas están en `requirements.txt`.
Las rutas de guardado y el selector de datos apuntan a `pc/datos/`
independientemente del directorio desde el que se ejecute Python.

## Nombres de los ensayos

Un ensayo automático crea dos CSV con la misma fecha, hora y configuración:

```text
2026-12-03_16-00-00-123456_escalones_dshot780-1040_centro920_paso20_1000ms_3ciclos_lecturas.csv
2026-12-03_16-00-00-123456_escalones_dshot780-1040_centro920_paso20_1000ms_3ciclos_resumen.csv
```

- `lecturas`: muestras con tiempo, DShot, RPM, tensión, fuerza y metadatos de los escalones.
- `resumen`: promedios por nivel; no contiene el transitorio necesario para ajustar el polo.
- La fecha y hora corresponden al inicio del guardado, con microsegundos para distinguir ensayos.
- Una grabación manual usa el descriptor `manual`.
- El diálogo al terminar permite cambiar el nombre; el resumen conserva el nombre asociado
  con el sufijo `_resumen.csv`. No se sobrescriben otros ensayos durante el renombrado.

Los CSV anteriores se han trasladado sin cambiar su contenido. Sus fechas proceden
del nombre original; en los antiguos `paso10tau`, `paso20tau` y `paso40tau`, que no
tenían fecha en el nombre, se ha utilizado la última modificación del archivo
(fin del guardado), no una hora de inicio reconstruida.

Los CSV de `datos/` son resultados locales y están excluidos de Git.
