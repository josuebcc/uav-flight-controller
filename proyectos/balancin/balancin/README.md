# Balancín STM32F405

Este firmware lee la IMU ICM-42688-P de la GEPRCF405 cada vez que avisa de un dato nuevo por su pin de interrupción. Calcula la orientación con x-io Fusion en modo de seis ejes, aplica consignas DShot300 a los motores y envía la telemetría por Bluetooth. El puerto USB sirve para flashear y descargar la Blackbox.

## Librerías del firmware

| Librería | Versión o revisión | Uso y código local | Licencia | Origen |
| --- | --- | --- | --- | --- |
| Driver ICM-42688-P de Yusuf Karaböcek | Copia adaptada, revisión original sin fijar | Lectura de la IMU por SPI3 y conversión a g y °/s en [`Drivers/icm42688`](Drivers/icm42688) | El README del repositorio original indica uso educativo y de desarrollo. El repositorio original carece de un archivo de licencia. | [icm42688-driver](https://github.com/yusufkarabocekz/icm42688-driver) |
| x-io Fusion | `v1.3.4` (`1c688c3`) | Fusión de acelerómetro y giroscopio para obtener cuaterniones y ángulos de Euler en [`Drivers/fusion`](Drivers/fusion) | MIT | [xioTechnologies/Fusion](https://github.com/xioTechnologies/Fusion/tree/v1.3.4) |
| Infineon XENSIV DPS3xx | `release-v2.0.0` (`86b3370`) | Inicialización, configuración y compensación de presión y temperatura del DPS310 en [`Drivers/dps310`](Drivers/dps310) | Apache-2.0 | [Infineon/sensor-xensiv-dps3xx](https://github.com/Infineon/sensor-xensiv-dps3xx/tree/release-v2.0.0) |
| Infineon core-lib | `release-v1.6.0` (`7c85992`) | Cabeceras `cy_result.h` y `cy_utils.h` que requiere XENSIV DPS3xx en [`Drivers/dps310/core-lib`](Drivers/dps310/core-lib) | Apache-2.0 | [Infineon/core-lib](https://github.com/Infineon/core-lib/tree/release-v1.6.0) |
| DShot de ESC Bench | `9372124` | DShot300 bidireccional a los cuatro motores y base de tiempo TIM5 en [`Drivers/dshot`](Drivers/dshot). Adaptada a cuatro motores; ver [Motores DShot](#motores-dshot). | [GPL-2.0-or-later](Drivers/dshot/LICENSE) | [sergegrin/ESC_bench](https://github.com/sergegrin/ESC_bench/tree/9372124bf6e3cb8c27f7736c8ebf7c28d9589403/firmware/App) |
| SFUD | `6b4bef8` | Protocolo SPI NOR adaptado a la W25Q128 y a STM32 HAL en [`Drivers/blackbox`](Drivers/blackbox). | [MIT](Drivers/blackbox/LICENSE.SFUD) | [armink/SFUD](https://github.com/armink/SFUD/tree/6b4bef82e6c603b783a17968f1b75da89cc5e2f8) |
| STM32F4 HAL y LL | `1.8.5` | Acceso a los periféricos STM32 en [`Drivers/STM32F4xx_HAL_Driver`](Drivers/STM32F4xx_HAL_Driver), incluido I²C | [Aviso del paquete](Drivers/STM32F4xx_HAL_Driver/LICENSE.txt) y [BSD-3-Clause](Drivers/STM32F4xx_HAL_Driver/LICENSE.md) | [STMicroelectronics/stm32f4xx-hal-driver](https://github.com/STMicroelectronics/stm32f4xx-hal-driver/tree/v1.8.5) |
| Arm CMSIS-Core | Core(M) `5.6` según `cmsis_version.h` | Cabeceras del núcleo Cortex-M4 en [`Drivers/CMSIS/Include`](Drivers/CMSIS/Include) | [Apache-2.0](Drivers/CMSIS/LICENSE.txt) | [Arm CMSIS_5](https://github.com/ARM-software/CMSIS_5) y [copia de STM32CubeF4](https://github.com/STMicroelectronics/STM32CubeF4/tree/v1.28.3/Drivers/CMSIS/Include) |
| STM32F4 CMSIS Device | `2.6.11` según `stm32f4xx.h` | Definiciones de registros e interrupciones del STM32F405 en [`Drivers/CMSIS/Device/ST/STM32F4xx`](Drivers/CMSIS/Device/ST/STM32F4xx) | [Aviso del paquete y Apache-2.0](Drivers/CMSIS/Device/ST/STM32F4xx/LICENSE.txt) | [STMicroelectronics/cmsis-device-f4](https://github.com/STMicroelectronics/cmsis-device-f4/tree/3c77349ce04c8af401454cc51f85ea9a50e34fc1) |
| STM32 USB Device Library | `2.11.4` | Pila USB Device y clase CDC en [`Middlewares/ST/STM32_USB_Device_Library`](Middlewares/ST/STM32_USB_Device_Library) | [Aviso del paquete y SLA0044 Rev. 5](Middlewares/ST/STM32_USB_Device_Library/LICENSE.txt) | [Copia de STM32CubeF4](https://github.com/STMicroelectronics/STM32CubeF4/tree/v1.28.3/Middlewares/ST/STM32_USB_Device_Library) |
| newlib-nano y `libm` | Las que suministra el compilador instalado | Biblioteca estándar de C y funciones matemáticas enlazadas desde la [configuración GNU Arm](cmake/gcc-arm-none-eabi.cmake) | [Avisos de newlib](https://sourceware.org/git/?p=newlib-cygwin.git;a=blob_plain;f=newlib/COPYING.NEWLIB;hb=HEAD) | [Arm GNU Toolchain](https://learn.arm.com/install-guides/gcc/arm-gnu/) y [newlib](https://sourceware.org/newlib/) |

El proyecto [`balancin.ioc`](balancin.ioc) registra STM32CubeMX `6.19.0` y el paquete [STM32CubeF4 `v1.28.3`](https://github.com/STMicroelectronics/STM32CubeF4/tree/v1.28.3).

## Telemetría por Bluetooth

El firmware envía por el HC-05, armado o no, una línea `T` cada 10 ms (100 Hz):

```text
T <t ms> <arm 0|1> <roll °> <pitch °> <yaw °> <p °/s> <ref °> <tau N·m> <rpm M1> <rpm M3>
```

La velocidad `p` de la línea `T` es la velocidad de giro ya filtrada (notch + paso bajo).
[API de estado](controller/inc/estado.h)

La IMU está girada 180° respecto a la flecha de la placa (`CW180_DEG` en Betaflight). El estimador lo corrige con `FusionRemap`, de modo que los ejes del cuerpo son FRD, como en Quan Quan: X apunta hacia la flecha, Y hacia la derecha y Z hacia abajo. Fusion usa la convención NED y los ángulos de Euler ZYX. En Linux se puede leer la telemetría con `cat /dev/rfcomm0` tras pulsar **Puerto serie BALANCIN-BT**. [Estimador](controller/src/estado.c)

## Motores DShot

El firmware manda DShot300 bidireccional a 1 kHz a los cuatro ESC y lee su eRPM. Los pads siguen la [configuración de Betaflight](https://github.com/betaflight/config/blob/master/configs/GEPR/GEPRCF405/config.h):

| Motor | Pin | Timer | DMA2 envío | DMA2 respuesta |
| --- | --- | --- | --- | --- |
| M1 | `PA8` | TIM1_CH1 | Stream5 ch6 (TIM1_UP, ráfaga) | Stream3 ch6 |
| M2 | `PA9` | TIM1_CH2 | Stream5 ch6 (TIM1_UP, ráfaga) | Stream2 ch6 |
| M3 | `PA10` | TIM1_CH3 | Stream5 ch6 (TIM1_UP, ráfaga) | Stream6 ch6 |
| M4 | `PC8` | TIM8_CH3 | Stream1 ch7 (TIM8_UP) | Stream4 ch7 |

TIM2 marca el inicio de cada trama y los cuatro motores transmiten a la vez. M1-M3 comparten TIM1: en cada bit, su DMA de update escribe `CCR1`, `CCR2` y `CCR3` en una ráfaga por `DMAR`. Tras la trama, cada canal pasa a captura para leer la respuesta de su ESC. Estos periféricos y pines no deben asignarse en STM32CubeMX.

En [`balancin.ioc`](balancin.ioc), PA8, PA9, PA10 y PC8 están bloqueados en `Reset_State`
para DShot, y PB12 a PB15 para la Blackbox. CubeMX conserva los candados al guardar.
Los avisos por pin también figuran como comentarios en el archivo de texto.

Los motores se numeran del 1 al 4 como los pads. `motors_rpm()` entrega la última
velocidad mecánica recibida. [API DShot](controller/inc/motors.h)

La línea `T` usa `-1` en la columna de cada motor si no llegó una lectura nueva
de RPM desde el envío anterior. El monitor deja un hueco en esa gráfica y el
notch conserva la última velocidad válida.

Por Bluetooth, `1` enciende el control de roll (solo con un `hb` de hace menos de 500 ms), `0` lo apaga y para los motores y `r <grados>` fija la referencia de roll (saturada a ±20°). Por USB, `HELP` lista las órdenes disponibles.

Para comprobar el giro, quita las hélices y usa un terminal serie por USB con el PID
en OFF. La orden `<motor> <u>` acciona solo el motor indicado (1 a 4) durante un
segundo, con una consigna DShot de 0 a 2047. Por ejemplo, `1 100` prueba M1.
La orden `0` para los cuatro motores.

```sh
stty -F /dev/rfcomm0 raw -echo      # que el PC no devuelva a la placa lo que lee
cat /dev/rfcomm0                     # en otra terminal
echo "r 5" > /dev/rfcomm0            # referencia de 5°
```

## Flasheo

Conecta la placa por USB con **BOOT** pulsado y lanza la tarea **Compilar y flashear** de VS Code.

## Bluetooth

El HC-05 se conecta a USART3 en PC10 (TX) y PC11 (RX) a 115200 baudios, 8E1, y se alimenta de la LiPo. La recepción es por interrupción, byte a byte, a una cola de 256 B. Las órdenes se procesan en el bucle principal. La USART3 tiene prioridad 0, por encima del control, para que no se pierdan bytes. El monitor acepta el HC-05 emparejado con Ubuntu como puerto, recibe las líneas `T` a 100 Hz (~58 % del enlace) y envía las órdenes de control y de grabación. El botón **Puerto serie BALANCIN-BT** de VS Code enlaza el HC-05 como `/dev/rfcomm0` (con `sudo` la primera vez tras reiniciar el PC), para abrirlo con cualquier terminal serie.

El monitor envía `hb` cada 100 ms mientras recibe telemetría reciente. El armado por Bluetooth requiere un latido reciente. Si pasan 500 ms sin latido, el firmware desarma y para los motores. El control queda desarmado hasta recibir otra orden `1` válida.

La UART del HC-05 solo se cambia con comandos AT, en modo AT completo (alimentarlo con el botón pulsado; LED cada ~2 s; 38400 8N1). Está configurado con `AT+UART=115200,0,2` (115200, 1 stop, paridad par); si se cambia, `MX_USART3_UART_Init()` debe usar los mismos parámetros.

El protocolo de órdenes y la telemetría están en [`Drivers/bluetooth`](Drivers/bluetooth).

## Blackbox a 1 kHz

La GEPRCF405 usa la flash W25Q128 por SPI2 (PB13/PB14/PB15, chip select PB12).
El controlador de [`Drivers/blackbox`](Drivers/blackbox) adapta la identificación JEDEC, las
lecturas, el borrado y la programación por páginas de SFUD. La adaptación usa STM32
HAL para transmitir y consulta el bit BUSY desde el bucle principal.
El firmware reserva los últimos 31 bloques de 64 KiB de la flash externa. Comprueba
que estén vacíos o que lleven la marca de este firmware antes de preparar una captura.
Las capturas del formato anterior siguen disponibles para descargar. Al preparar la
primera captura nueva comprueba también que los 10 bloques adicionales estén vacíos.
La ISR de la IMU encola las muestras en RAM y el bucle principal programa páginas sin
esperar en la ISR. El borrado se prepara antes del ensayo con los motores parados.
[Mapa GEPRCF405](https://support.betaflight.com/targets/GEPRCF405)

El formato de diagnóstico de IMU ocupa 24 bytes por muestra, en little endian.
Guarda el tiempo relativo en microsegundos con el bit 31 para el armado, el roll
de Fusion en centésimas de grado, los tres ejes del giróscopo en décimas de grado/s
y los tres del acelerómetro en milésimas de g. Las medidas están en los ejes FRD,
antes del filtrado software y de la corrección del sesgo del giro. También guarda
las últimas RPM válidas de M1 y M3 y una palabra de diagnóstico de Fusion. Sus
12 bits inferiores contienen el error en décimas de grado y los cuatro superiores
indican arranque, rechazo del acelerómetro, recuperación del acelerómetro y
recuperación por sobrerango del giróscopo.

El acelerómetro entra en Fusion tras un paso bajo Butterworth de segundo orden
a 15 Hz. La cabecera de la captura conserva este ajuste y el monitor lo añade
al nombre del CSV como `imu_acc_lp15hz`. Para la captura de referencia usa
`imu_bruta`.

El monitor reconoce también las capturas anteriores de 16 bytes y las de filtrado
de roll de 24 bytes. Valida el CRC de cada bloque USB y de la captura completa
antes de guardar el CSV.

Por Bluetooth, `bb prepare` prepara el espacio con el PID en OFF, `bb start` y
`bb stop` controlan el registro y `bb status` consulta su estado. Por USB, `bb status`
consulta el estado, incluido el tamaño de muestra y el identificador `imu` para
el diagnóstico de IMU, y `bb read <offset>`
descarga bloques de hasta 1440 bytes en Base64
con los motores parados. [Uso desde el monitor](../README.md#grabación-a-1-khz)

## Interrupción de la IMU en STM32CubeMX

La IMU avisa de cada muestra nueva por su pin INT1, conectado a `PC3` según la [configuración de Betaflight para la GEPRCF405](https://github.com/betaflight/config/blob/master/configs/GEPR/GEPRCF405/config.h). El driver configura INT1 como pulso push-pull activo en alto.

| Ajuste | Valor |
| --- | --- |
| `PC3` | `GPIO_EXTI3`, etiqueta `GYRO_INT`, flanco de subida, pull-down |
| NVIC | `EXTI line3 interrupt` activada, prioridad 1 |

## Barómetro DPS310 en STM32CubeMX

El firmware no lee el barómetro, pero incluye la librería de Infineon y deja configurado el bus `I2C2`. El controlador de Infineon se encarga de los registros del DPS310, sus coeficientes de calibración y la compensación de presión y temperatura.

La configuración del bus está en **Connectivity → I2C2 → I2C** de `balancin.ioc`. [Manual de STM32CubeMX](https://www.st.com/resource/en/user_manual/um1718-stm32cubemx-for-stm32-configuration-and-initialization-c-code-generation-stmicroelectronics.pdf)

| Ajuste | Valor |
| --- | --- |
| `I2C2_SCL` | `PB10`, AF4, drenador abierto con pull-up, velocidad Very High |
| `I2C2_SDA` | `PB11`, AF4, drenador abierto con pull-up, velocidad Very High |
| Velocidad | Fast Mode, `400 kHz`, ciclo de trabajo `2` |
| Direccionamiento | 7 bits. El DPS310 responde en `0x76` o `0x77`. |

[Mapa de pines de la GEPRCF405](https://support.betaflight.com/targets/GEPRCF405)
