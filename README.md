# uav-flight-controller

Repositorio del Trabajo Fin de Máster sobre el diseño e implementación de un controlador de vuelo.

Tiene tres proyectos independientes en `proyectos/`. Cada uno lleva todo lo suyo (firmware, scripts de PC,
datos, figuras y modelos), aunque se repita código entre ellos. Lo único común es el entorno de Python:

| Proyecto | Contenido |
| --- | --- |
| [proyectos/motor/](proyectos/motor/) | Caracterización del motor en banco: firmware DShot300 bidireccional, adquisición, curva de empuje y constante de tiempo. |
| [proyectos/balancin/](proyectos/balancin/) | Balancín de actitud de un eje con firmware DShot y estimación de estado, datos de ensayos, modelo 3D y [simulación](proyectos/balancin/simulacion/). |
| [proyectos/dron/](proyectos/dron/) | Cuadricóptero: firmware de la controladora de vuelo y simulación (`uav_sim`). |

Y dos carpetas comunes:

| Carpeta | Contenido |
| --- | --- |
| [docs/](docs/) | Datasheets y referencias bibliográficas. |
| [memoria_TFM/](memoria_TFM/) | Memoria del TFM en LaTeX (plantilla del MUIT de la ETSIT-UPM). |

## Entorno de Python

Hay un solo `.venv` en la raíz para los tres proyectos, así que cualquier script se ejecuta desde
cualquier carpeta. Usa los paquetes del sistema para PyQt5, pyqtgraph y pyserial, y en VS Code se
selecciona solo. Para crearlo, desde la raíz:

```bash
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python -m pip install -r proyectos/dron/simulacion/requirements-lock.txt pandas scikit-learn
python -m pip install -e proyectos/dron/simulacion --no-deps
python -m pip install -e proyectos/balancin/simulacion --no-deps
echo "import mpl_toolkits" > .venv/lib/python3.12/site-packages/mpl_toolkits_venv.pth
```

La última línea hace que el `mpl_toolkits` de Ubuntu (matplotlib 3.6) no tape al del venv; sin ella,
cada `import matplotlib` avisa de que no puede cargar Axes3D.

## Firmware

Todos los firmwares son proyectos STM32CubeMX para la GEPRC GEP-F405-HD V3 (STM32F405RGT6). Cada
uno se abre como carpeta propia en VS Code y se compila con CMake, Ninja y Arm GNU Toolchain
(**Ctrl+Mayús+B**). Las figuras que acaban en la memoria se guardan en
`memoria_TFM/capitulos/<capítulo>/figuras/`.
