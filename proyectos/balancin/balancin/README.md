# Balancín STM32F405

Este firmware lee la IMU ICM-42688-P de la GEPRCF405 cada vez que avisa de un dato nuevo por su pin de interrupción. Calcula la orientación con x-io Fusion en modo de seis ejes, aplica consignas DShot300 a los motores y envía la telemetría por Bluetooth. El puerto USB sirve para flashear y descargar la Blackbox.

## Librerías del firmware

| Librería | Versión o revisión | Uso y código local | Licencia | Origen |
| --- | --- | --- | --- | --- |
| Driver ICM-42688-P de Yusuf Karaböcek | Copia adaptada, revisión original sin fijar | Lectura de la IMU por SPI3 y conversión a g y °/s en [`lib/icm42688`](lib/icm42688) | El [README local](lib/icm42688/README.md) indica uso educativo y de desarrollo. El repositorio original carece de un archivo de licencia. | [icm42688-driver](https://github.com/yusufkarabocekz/icm42688-driver) |
| x-io Fusion | `v1.3.4` (`1c688c3`) | Fusión de acelerómetro y giroscopio para obtener cuaterniones y ángulos de Euler en [`lib/fusion`](lib/fusion) | [MIT](lib/fusion/LICENSE.md) | [xioTechnologies/Fusion](https://github.com/xioTechnologies/Fusion/tree/v1.3.4) |
| Infineon XENSIV DPS3xx | `release-v2.0.0` (`86b3370`) | Inicialización, configuración y compensación de presión y temperatura del DPS310 en [`lib/dps310`](lib/dps310) | [Apache-2.0](lib/dps310/LICENSE) | [Infineon/sensor-xensiv-dps3xx](https://github.com/Infineon/sensor-xensiv-dps3xx/tree/release-v2.0.0) |
| Infineon core-lib | `release-v1.6.0` (`7c85992`) | Cabeceras `cy_result.h` y `cy_utils.h` que requiere XENSIV DPS3xx en [`lib/dps310/core-lib`](lib/dps310/core-lib) | [Apache-2.0](lib/dps310/LICENSE) | [Infineon/core-lib](https://github.com/Infineon/core-lib/tree/release-v1.6.0) |
| DShot de ESC Bench | `9372124` | DShot300 bidireccional a los cuatro motores y base de tiempo TIM5 en [`lib/dshot`](lib/dshot). Adaptada a cuatro motores; ver [Motores DShot](#motores-dshot). | [GPL-2.0-or-later](lib/dshot/LICENSE) | [sergegrin/ESC_bench](https://github.com/sergegrin/ESC_bench/tree/9372124bf6e3cb8c27f7736c8ebf7c28d9589403/firmware/App) |
| SFUD | `6b4bef8` | Protocolo SPI NOR adaptado a la W25Q128 y a STM32 HAL en [`lib/blackbox`](lib/blackbox). | [MIT](lib/blackbox/LICENSE.SFUD) | [armink/SFUD](https://github.com/armink/SFUD/tree/6b4bef82e6c603b783a17968f1b75da89cc5e2f8) |
| STM32F4 HAL y LL | `1.8.5` | Acceso a los periféricos STM32 en [`Drivers/STM32F4xx_HAL_Driver`](Drivers/STM32F4xx_HAL_Driver), incluido I²C | [Aviso del paquete](Drivers/STM32F4xx_HAL_Driver/LICENSE.txt) y [BSD-3-Clause](Drivers/STM32F4xx_HAL_Driver/LICENSE.md) | [STMicroelectronics/stm32f4xx-hal-driver](https://github.com/STMicroelectronics/stm32f4xx-hal-driver/tree/v1.8.5) |
| Arm CMSIS-Core | Core(M) `5.6` según `cmsis_version.h` | Cabeceras del núcleo Cortex-M4 en [`Drivers/CMSIS/Include`](Drivers/CMSIS/Include) | [Apache-2.0](Drivers/CMSIS/LICENSE.txt) | [Arm CMSIS_5](https://github.com/ARM-software/CMSIS_5) y [copia de STM32CubeF4](https://github.com/STMicroelectronics/STM32CubeF4/tree/v1.28.3/Drivers/CMSIS/Include) |
| STM32F4 CMSIS Device | `2.6.11` según `stm32f4xx.h` | Definiciones de registros e interrupciones del STM32F405 en [`Drivers/CMSIS/Device/ST/STM32F4xx`](Drivers/CMSIS/Device/ST/STM32F4xx) | [Aviso del paquete y Apache-2.0](Drivers/CMSIS/Device/ST/STM32F4xx/LICENSE.txt) | [STMicroelectronics/cmsis-device-f4](https://github.com/STMicroelectronics/cmsis-device-f4/tree/3c77349ce04c8af401454cc51f85ea9a50e34fc1) |
| STM32 USB Device Library | `2.11.4` | Pila USB Device y clase CDC en [`Middlewares/ST/STM32_USB_Device_Library`](Middlewares/ST/STM32_USB_Device_Library) | [Aviso del paquete y SLA0044 Rev. 5](Middlewares/ST/STM32_USB_Device_Library/LICENSE.txt) | [Copia de STM32CubeF4](https://github.com/STMicroelectronics/STM32CubeF4/tree/v1.28.3/Middlewares/ST/STM32_USB_Device_Library) |
| newlib-nano y `libm` | Las que suministra el compilador instalado | Biblioteca estándar de C y funciones matemáticas enlazadas desde la [configuración GNU Arm](cmake/gcc-arm-none-eabi.cmake) | [Avisos de newlib](https://sourceware.org/git/?p=newlib-cygwin.git;a=blob_plain;f=newlib/COPYING.NEWLIB;hb=HEAD) | [Arm GNU Toolchain](https://learn.arm.com/install-guides/gcc/arm-gnu/) y [newlib](https://sourceware.org/newlib/) |

El proyecto [`balancin.ioc`](balancin.ioc) registra STM32CubeMX `6.19.0` y el paquete [STM32CubeF4 `v1.28.3`](https://github.com/STMicroelectronics/STM32CubeF4/tree/v1.28.3).

## Telemetría por Bluetooth

El firmware envía por el HC-05, armado o no, una línea `T` cada 10 ms (100 Hz) y una línea `K` con las ganancias en uso cada segundo y en cuanto cambian:

```text
T <t ms> <arm 0|1> <roll °> <pitch °> <yaw °> <p °/s> <ref °> <tau N·m> <rpm M1> <rpm M3>
K <Kp> <Ki> <Kd> <β>
```

La velocidad `p` de la línea `T` es la media de las diez últimas muestras de la IMU.
La media atenúa la vibración cercana a 100 Hz antes de transmitir a 100 Hz.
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

La API de motores ofrece `motors_init()`, `motors_set(motor, u)`, `motors_set_all(u1, u2, u3, u4)`, `motors_stop()` y `motors_rpm(motor)`. Los motores se numeran del 1 al 4 como los pads. [API DShot](controller/inc/motors.h)

Por Bluetooth, `1` enciende el control de roll (solo con un `hb` de hace menos de 500 ms), `0` lo apaga y para los motores y `r <grados>` fija la referencia de roll (saturada a ±20°). `k <Kp> <Ki> <Kd> <β>` cambia las ganancias del PID en marcha, sin borrar la integral. Por USB, `dfu` entra en el bootloader para flashear con el control apagado.

Para comprobar el giro, quita las hélices y conecta el monitor por Bluetooth con el PID en OFF.
La orden `<motor> <u>` acciona solo el motor indicado (1 a 4) durante un segundo, con una
consigna DShot de 0 a 2047 (`0` para). El firmware para si se pierde el latido durante
500 ms. También puedes parar con Esc en el monitor o enviando `0`. Desde esta carpeta,
con el monitor abierto y recibiendo telemetría, prueba M1 y M3 por separado:

```bash
python3 ../scripts/afinado/cliente_monitor.py 1 100
sleep 1
python3 ../scripts/afinado/cliente_monitor.py 3 100
```

```sh
stty -F /dev/rfcomm0 raw -echo      # que el PC no devuelva a la placa lo que lee
cat /dev/rfcomm0                     # en otra terminal
echo "r 5" > /dev/rfcomm0            # referencia de 5°
```

## Flasheo

Lanza la tarea **Compilar y flashear** de VS Code con el monitor cerrado y el control apagado. La tarea manda `dfu` por el puerto serie: el firmware deja una marca en un registro de backup del RTC, se reinicia y salta al bootloader DFU de la STM32, sin pulsar **BOOT**. Si la placa no responde (firmware antiguo o colgado), conéctala con **BOOT** pulsado y vuelve a lanzar la tarea.

## Bluetooth

El HC-05 se conecta a USART3 en PC10 (TX) y PC11 (RX) a 115200 baudios, 8E1, y se alimenta de la LiPo. La recepción es por interrupción, byte a byte, a una cola de 256 B; las órdenes se procesan en el bucle principal. La USART3 tiene prioridad 0, por encima del control, para que no se pierdan bytes. El monitor acepta el HC-05 emparejado con Ubuntu como puerto, recibe las líneas `T` a 100 Hz (~58 % del enlace) y `K` y envía las órdenes de control y de prueba manual. El botón **Puerto serie BALANCIN-BT** de VS Code enlaza el HC-05 como `/dev/rfcomm0` (con `sudo` la primera vez tras reiniciar el PC), para abrirlo con cualquier terminal serie.

El monitor envía `hb` cada 100 ms mientras recibe telemetría reciente. El armado por Bluetooth requiere un latido reciente. Si pasan 500 ms sin latido, el firmware desarma y para los motores. El control queda desarmado hasta recibir otra orden `1` válida.

La UART del HC-05 solo se cambia con comandos AT, en modo AT completo (alimentarlo con el botón pulsado; LED cada ~2 s; 38400 8N1). Está configurado con `AT+UART=115200,0,2` (115200, 1 stop, paridad par); si se cambia, `MX_USART3_UART_Init()` debe usar los mismos parámetros.

El protocolo de órdenes, la telemetría y la descarga de la Blackbox están en
[`lib/bluetooth`](lib/bluetooth).

## Blackbox a 1 kHz

La GEPRCF405 usa la flash W25Q128 por SPI2 (PB13/PB14/PB15, chip select PB12).
El controlador de [`lib/blackbox`](lib/blackbox) adapta la identificación JEDEC, las
lecturas, el borrado y la programación por páginas de SFUD. La adaptación usa STM32
HAL para transmitir y consulta el bit BUSY desde el bucle principal.
El firmware reserva los últimos 21 bloques de 64 KiB de la flash externa. Comprueba
que estén vacíos o que lleven la marca de este firmware antes de preparar una captura.
La ISR de la IMU encola las muestras en RAM y el bucle principal programa páginas sin
esperar en la ISR. El borrado se prepara antes del ensayo con los motores parados.
[Mapa GEPRCF405](https://support.betaflight.com/targets/GEPRCF405)

Cada muestra ocupa 16 bytes en little endian. Contiene tiempo relativo en microsegundos
con el bit 31 para el estado de armado, roll y referencia en centésimas de grado,
velocidad cruda en décimas de grado/s, par pedido en décimas de mN·m y RPM de M1 y M3.
Las RPM son las últimas disponibles del canal de 100 Hz. El registro queda disponible
después de terminarlo. El monitor descarga bloques con CRC por USB CDC o Bluetooth,
valida el CRC de la captura completa y los convierte en un CSV.

`bb status` consulta el estado de la captura, `bb prepare` prepara el espacio,
`bb start` y `bb stop` controlan el registro y `bb read <offset>` descarga el siguiente
bloque en Base64 con los motores parados. Por USB se admiten `bb status` y `bb read <offset>`,
con bloques de 1440 bytes frente a los 768 de Bluetooth. El monitor coordina estas órdenes durante el
[ensayo de identificación](../README.md#grabación-a-1-khz).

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
