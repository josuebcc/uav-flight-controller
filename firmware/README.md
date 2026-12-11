# Firmware

Proyectos STM32CubeMX para la GEPRC GEP-F405-HD V3 (STM32F405RGT6). Cada proyecto se abre como
carpeta propia en VS Code y se compila con CMake, Ninja y Arm GNU Toolchain (**Ctrl+Mayús+B**).

| Proyecto | Función |
| --- | --- |
| [controladora_vuelo/](controladora_vuelo/) | Firmware de vuelo: IMU, barómetro, estimador de estado y telemetría por USB. |
| [balancin/](balancin/) | Firmware del balancín. Parte de una copia de la controladora de vuelo. |
| [caracterizador_de_motor/](caracterizador_de_motor/) | Firmware del banco de motor: DShot300 bidireccional y consola USB CDC. El software de PC está en [`ensayos/motor/`](../ensayos/motor/). |

Cada proyecto lleva sus propias librerías en `lib/`.
