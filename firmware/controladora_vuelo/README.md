# Controladora de vuelo STM32F405

Este firmware lee la IMU ICM-42688-P de la GEPRCF405 cada vez que avisa de un dato nuevo por su pin de interrupción. Calcula la orientación con x-io Fusion en modo de seis ejes y envía el estado en texto por USB CDC.

## Librerías del firmware

| Librería | Versión o revisión | Uso y código local | Licencia | Origen |
| --- | --- | --- | --- | --- |
| Driver ICM-42688-P de Yusuf Karaböcek | Copia adaptada, revisión original sin fijar | Lectura de la IMU por SPI3 y conversión a g y °/s en [`lib/icm42688`](lib/icm42688) | El [README local](lib/icm42688/README.md) indica uso educativo y de desarrollo. El repositorio original carece de un archivo de licencia. | [icm42688-driver](https://github.com/yusufkarabocekz/icm42688-driver) |
| x-io Fusion | `v1.3.4` (`1c688c3`) | Fusión de acelerómetro y giroscopio para obtener cuaterniones y ángulos de Euler en [`lib/fusion`](lib/fusion) | [MIT](lib/fusion/LICENSE.md) | [xioTechnologies/Fusion](https://github.com/xioTechnologies/Fusion/tree/v1.3.4) |
| Infineon XENSIV DPS3xx | `release-v2.0.0` (`86b3370`) | Inicialización, configuración y compensación de presión y temperatura del DPS310 en [`lib/dps310`](lib/dps310) | [Apache-2.0](lib/dps310/LICENSE) | [Infineon/sensor-xensiv-dps3xx](https://github.com/Infineon/sensor-xensiv-dps3xx/tree/release-v2.0.0) |
| Infineon core-lib | `release-v1.6.0` (`7c85992`) | Cabeceras `cy_result.h` y `cy_utils.h` que requiere XENSIV DPS3xx en [`lib/dps310/core-lib`](lib/dps310/core-lib) | [Apache-2.0](lib/dps310/LICENSE) | [Infineon/core-lib](https://github.com/Infineon/core-lib/tree/release-v1.6.0) |
| DShot de ESC Bench | `9372124` | Fuentes DShot bidireccional y base de tiempo TIM5 en [`lib/dshot`](lib/dshot). El firmware actual aún no las usa. | [GPL-2.0-or-later](lib/dshot/LICENSE) | [sergegrin/ESC_bench](https://github.com/sergegrin/ESC_bench/tree/9372124bf6e3cb8c27f7736c8ebf7c28d9589403/firmware/App) |
| STM32F4 HAL y LL | `1.8.5` | Acceso a los periféricos STM32 en [`Drivers/STM32F4xx_HAL_Driver`](Drivers/STM32F4xx_HAL_Driver), incluido I²C | [Aviso del paquete](Drivers/STM32F4xx_HAL_Driver/LICENSE.txt) y [BSD-3-Clause](Drivers/STM32F4xx_HAL_Driver/LICENSE.md) | [STMicroelectronics/stm32f4xx-hal-driver](https://github.com/STMicroelectronics/stm32f4xx-hal-driver/tree/v1.8.5) |
| Arm CMSIS-Core | Core(M) `5.6` según `cmsis_version.h` | Cabeceras del núcleo Cortex-M4 en [`Drivers/CMSIS/Include`](Drivers/CMSIS/Include) | [Apache-2.0](Drivers/CMSIS/LICENSE.txt) | [Arm CMSIS_5](https://github.com/ARM-software/CMSIS_5) y [copia de STM32CubeF4](https://github.com/STMicroelectronics/STM32CubeF4/tree/v1.28.3/Drivers/CMSIS/Include) |
| STM32F4 CMSIS Device | `2.6.11` según `stm32f4xx.h` | Definiciones de registros e interrupciones del STM32F405 en [`Drivers/CMSIS/Device/ST/STM32F4xx`](Drivers/CMSIS/Device/ST/STM32F4xx) | [Aviso del paquete y Apache-2.0](Drivers/CMSIS/Device/ST/STM32F4xx/LICENSE.txt) | [STMicroelectronics/cmsis-device-f4](https://github.com/STMicroelectronics/cmsis-device-f4/tree/3c77349ce04c8af401454cc51f85ea9a50e34fc1) |
| STM32 USB Device Library | `2.11.4` | Pila USB Device y clase CDC en [`Middlewares/ST/STM32_USB_Device_Library`](Middlewares/ST/STM32_USB_Device_Library) | [Aviso del paquete y SLA0044 Rev. 5](Middlewares/ST/STM32_USB_Device_Library/LICENSE.txt) | [Copia de STM32CubeF4](https://github.com/STMicroelectronics/STM32CubeF4/tree/v1.28.3/Middlewares/ST/STM32_USB_Device_Library) |
| newlib-nano y `libm` | Las que suministra el compilador instalado | Biblioteca estándar de C y funciones matemáticas enlazadas desde la [configuración GNU Arm](cmake/gcc-arm-none-eabi.cmake) | [Avisos de newlib](https://sourceware.org/git/?p=newlib-cygwin.git;a=blob_plain;f=newlib/COPYING.NEWLIB;hb=HEAD) | [Arm GNU Toolchain](https://learn.arm.com/install-guides/gcc/arm-gnu/) y [newlib](https://sourceware.org/newlib/) |

El proyecto [`controladora_vuelo.ioc`](controladora_vuelo.ioc) registra STM32CubeMX `6.19.0` y el paquete [STM32CubeF4 `v1.28.3`](https://github.com/STMicroelectronics/STM32CubeF4/tree/v1.28.3).

## Telemetría por USB serie

El firmware envía a 10 Hz la línea `EST` con el estado: ángulos roll, pitch y yaw en grados y velocidades de giro p, q y r en °/s. El estimador de estado está en [`controller/estado.c`](controller/estado.c) y se actualiza a 1 kHz en la interrupción de la IMU. La IMU está girada 180° respecto a la flecha de la placa (`CW180_DEG` en Betaflight); `estado.c` lo corrige con `FusionRemap`, así que el estado usa los ejes de la placa: X hacia la flecha, Y a la izquierda y Z hacia arriba. En Linux, se puede leer con `cat /dev/ttyACM0`, usando el puerto que le asigne el sistema a la placa.

## Flasheo

Pon la placa en modo DFU con el botón **BOOT**. Cuando aparezca en `dfu-util -l`, lanza la tarea **Compilar y flashear** de VS Code.

## Interrupción de la IMU en STM32CubeMX

La IMU avisa de cada muestra nueva por su pin INT1, conectado a `PC3` según la [configuración de Betaflight para la GEPRCF405](https://github.com/betaflight/config/blob/master/configs/GEPR/GEPRCF405/config.h). El driver configura INT1 como pulso push-pull activo en alto.

| Ajuste | Valor del firmware actual |
| --- | --- |
| `PC3` | `GPIO_EXTI3`, etiqueta `GYRO_INT`, flanco de subida, pull-down |
| NVIC | `EXTI line3 interrupt` activada, prioridad 1 |

## Barómetro DPS310 en STM32CubeMX

El firmware actual no lee el barómetro. La librería de Infineon y la configuración del bus `I2C2` se conservan para usarlo más adelante. El controlador de Infineon se encarga de los registros del DPS310, sus coeficientes de calibración y la compensación de presión y temperatura.

La configuración del bus está en **Connectivity → I2C2 → I2C** de `controladora_vuelo.ioc`. [Manual de STM32CubeMX](https://www.st.com/resource/en/user_manual/um1718-stm32cubemx-for-stm32-configuration-and-initialization-c-code-generation-stmicroelectronics.pdf)

| Ajuste | Valor del firmware actual |
| --- | --- |
| `I2C2_SCL` | `PB10`, AF4, drenador abierto con pull-up, velocidad Very High |
| `I2C2_SDA` | `PB11`, AF4, drenador abierto con pull-up, velocidad Very High |
| Velocidad | Fast Mode, `400 kHz`, ciclo de trabajo `2` |
| Direccionamiento | 7 bits. El DPS310 responde en `0x76` o `0x77`. |

[Mapa de pines de la GEPRCF405](https://support.betaflight.com/targets/GEPRCF405)
