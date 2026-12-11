# uav-flight-controller

Repositorio del Trabajo Fin de Máster sobre el diseño e implementación de un controlador de vuelo.

Tiene tres proyectos independientes. Cada uno lleva todo lo suyo (firmware, scripts de PC, datos, figuras
y modelos), aunque se repita código entre ellos:

| Proyecto | Contenido |
| --- | --- |
| [motor/](motor/) | Caracterización del motor en banco: firmware DShot300 bidireccional, adquisición, curva de empuje y constante de tiempo. |
| [balancin/](balancin/) | Balancín de actitud de un eje: firmware con PID, monitor en tiempo real, Bode, optimización de ganancias y modelo 3D. |
| [dron/](dron/) | Cuadricóptero: firmware de la controladora de vuelo y simulación (`uav_sim`). |

Y dos carpetas comunes:

| Carpeta | Contenido |
| --- | --- |
| [docs/](docs/) | Datasheets y referencias bibliográficas. |
| [memoria_TFM/](memoria_TFM/) | Memoria del TFM en LaTeX (plantilla del MUIT de la ETSIT-UPM). |

Todos los firmwares son proyectos STM32CubeMX para la GEPRC GEP-F405-HD V3 (STM32F405RGT6). Cada
uno se abre como carpeta propia en VS Code y se compila con CMake, Ninja y Arm GNU Toolchain
(**Ctrl+Mayús+B**). Las figuras que acaban en la memoria se guardan en
`memoria_TFM/capitulos/<capítulo>/figuras/`.
