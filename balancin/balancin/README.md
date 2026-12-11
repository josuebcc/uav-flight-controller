# Balancín STM32F405

Proyecto creado como copia de [`dron/controladora_vuelo`](../../dron/controladora_vuelo/), a la que añade los cuatro motores DShot y el control de actitud.

Este firmware lee la IMU ICM-42688-P de la GEPRCF405 cada vez que avisa de un dato nuevo por su pin de interrupción. Calcula la orientación con x-io Fusion en modo de seis ejes y envía el estado en texto por USB CDC.

## Librerías del firmware

| Librería | Versión o revisión | Uso y código local | Licencia | Origen |
| --- | --- | --- | --- | --- |
| Driver ICM-42688-P de Yusuf Karaböcek | Copia adaptada, revisión original sin fijar | Lectura de la IMU por SPI3 y conversión a g y °/s en [`lib/icm42688`](lib/icm42688) | El [README local](lib/icm42688/README.md) indica uso educativo y de desarrollo. El repositorio original carece de un archivo de licencia. | [icm42688-driver](https://github.com/yusufkarabocekz/icm42688-driver) |
| x-io Fusion | `v1.3.4` (`1c688c3`) | Fusión de acelerómetro y giroscopio para obtener cuaterniones y ángulos de Euler en [`lib/fusion`](lib/fusion) | [MIT](lib/fusion/LICENSE.md) | [xioTechnologies/Fusion](https://github.com/xioTechnologies/Fusion/tree/v1.3.4) |
| Infineon XENSIV DPS3xx | `release-v2.0.0` (`86b3370`) | Inicialización, configuración y compensación de presión y temperatura del DPS310 en [`lib/dps310`](lib/dps310) | [Apache-2.0](lib/dps310/LICENSE) | [Infineon/sensor-xensiv-dps3xx](https://github.com/Infineon/sensor-xensiv-dps3xx/tree/release-v2.0.0) |
| Infineon core-lib | `release-v1.6.0` (`7c85992`) | Cabeceras `cy_result.h` y `cy_utils.h` que requiere XENSIV DPS3xx en [`lib/dps310/core-lib`](lib/dps310/core-lib) | [Apache-2.0](lib/dps310/LICENSE) | [Infineon/core-lib](https://github.com/Infineon/core-lib/tree/release-v1.6.0) |
| DShot de ESC Bench | `9372124` | DShot300 bidireccional a los cuatro motores y base de tiempo TIM5 en [`lib/dshot`](lib/dshot). Ampliada de uno a cuatro motores; ver [Motores DShot](#motores-dshot). | [GPL-2.0-or-later](lib/dshot/LICENSE) | [sergegrin/ESC_bench](https://github.com/sergegrin/ESC_bench/tree/9372124bf6e3cb8c27f7736c8ebf7c28d9589403/firmware/App) |
| STM32F4 HAL y LL | `1.8.5` | Acceso a los periféricos STM32 en [`Drivers/STM32F4xx_HAL_Driver`](Drivers/STM32F4xx_HAL_Driver), incluido I²C | [Aviso del paquete](Drivers/STM32F4xx_HAL_Driver/LICENSE.txt) y [BSD-3-Clause](Drivers/STM32F4xx_HAL_Driver/LICENSE.md) | [STMicroelectronics/stm32f4xx-hal-driver](https://github.com/STMicroelectronics/stm32f4xx-hal-driver/tree/v1.8.5) |
| Arm CMSIS-Core | Core(M) `5.6` según `cmsis_version.h` | Cabeceras del núcleo Cortex-M4 en [`Drivers/CMSIS/Include`](Drivers/CMSIS/Include) | [Apache-2.0](Drivers/CMSIS/LICENSE.txt) | [Arm CMSIS_5](https://github.com/ARM-software/CMSIS_5) y [copia de STM32CubeF4](https://github.com/STMicroelectronics/STM32CubeF4/tree/v1.28.3/Drivers/CMSIS/Include) |
| STM32F4 CMSIS Device | `2.6.11` según `stm32f4xx.h` | Definiciones de registros e interrupciones del STM32F405 en [`Drivers/CMSIS/Device/ST/STM32F4xx`](Drivers/CMSIS/Device/ST/STM32F4xx) | [Aviso del paquete y Apache-2.0](Drivers/CMSIS/Device/ST/STM32F4xx/LICENSE.txt) | [STMicroelectronics/cmsis-device-f4](https://github.com/STMicroelectronics/cmsis-device-f4/tree/3c77349ce04c8af401454cc51f85ea9a50e34fc1) |
| STM32 USB Device Library | `2.11.4` | Pila USB Device y clase CDC en [`Middlewares/ST/STM32_USB_Device_Library`](Middlewares/ST/STM32_USB_Device_Library) | [Aviso del paquete y SLA0044 Rev. 5](Middlewares/ST/STM32_USB_Device_Library/LICENSE.txt) | [Copia de STM32CubeF4](https://github.com/STMicroelectronics/STM32CubeF4/tree/v1.28.3/Middlewares/ST/STM32_USB_Device_Library) |
| newlib-nano y `libm` | Las que suministra el compilador instalado | Biblioteca estándar de C y funciones matemáticas enlazadas desde la [configuración GNU Arm](cmake/gcc-arm-none-eabi.cmake) | [Avisos de newlib](https://sourceware.org/git/?p=newlib-cygwin.git;a=blob_plain;f=newlib/COPYING.NEWLIB;hb=HEAD) | [Arm GNU Toolchain](https://learn.arm.com/install-guides/gcc/arm-gnu/) y [newlib](https://sourceware.org/newlib/) |

El proyecto [`balancin.ioc`](balancin.ioc) registra STM32CubeMX `6.19.0` y el paquete [STM32CubeF4 `v1.28.3`](https://github.com/STMicroelectronics/STM32CubeF4/tree/v1.28.3).

## Telemetría por USB serie

El firmware envía a 10 Hz la línea `EST` con el estado: ángulos roll, pitch y yaw en grados y velocidades de giro p, q y r en °/s. El estimador de estado está en [`controller/estado.c`](controller/estado.c) y se actualiza a 1 kHz en la interrupción de la IMU. La IMU está girada 180° respecto a la flecha de la placa (`CW180_DEG` en Betaflight); `estado.c` lo corrige con `FusionRemap`, así que el estado usa los ejes de la placa: X hacia la flecha, Y a la izquierda y Z hacia arriba. En Linux, se puede leer con `cat /dev/ttyACM0`, usando el puerto que le asigne el sistema a la placa.

## Motores DShot

El firmware manda DShot300 bidireccional a 1 kHz a los cuatro ESC y lee su eRPM. Los pads siguen la [configuración de Betaflight](https://github.com/betaflight/config/blob/master/configs/GEPR/GEPRCF405/config.h):

| Motor | Pin | Timer | DMA2 envío | DMA2 respuesta |
| --- | --- | --- | --- | --- |
| M1 | `PA8` | TIM1_CH1 | Stream5 ch6 (TIM1_UP, ráfaga) | Stream3 ch6 |
| M2 | `PA9` | TIM1_CH2 | Stream5 ch6 (TIM1_UP, ráfaga) | Stream2 ch6 |
| M3 | `PA10` | TIM1_CH3 | Stream5 ch6 (TIM1_UP, ráfaga) | Stream6 ch6 |
| M4 | `PC8` | TIM8_CH3 | Stream1 ch7 (TIM8_UP) | Stream4 ch7 |

TIM2 marca el inicio de cada trama y los cuatro motores transmiten a la vez. M1-M3 comparten TIM1: en cada bit, su DMA de update escribe `CCR1`, `CCR2` y `CCR3` en una ráfaga por `DMAR`. Tras la trama, cada canal pasa a captura para leer la respuesta de su ESC. Estos periféricos y pines no deben asignarse en STM32CubeMX.

El control usa solo [`controller/motors.h`](controller/motors.h): `motors_init()`, `motors_set(motor, u)` con `u` la consigna DShot (0 parado, 48-2047), `motors_set_all(u1, u2, u3, u4)`, `motors_stop()` y `motors_rpm(motor)`. Los motores se numeran 1-4 como los pads.

Para probar, se manda por USB `<motor> <u>`: motor `1`-`4`, o `0` para los cuatro; `u` la consigna DShot, `0` (parado) o `48`-`2047`. La línea `MOT`, a 10 Hz, da las rpm de cada motor.

```sh
stty -F /dev/ttyACM0 raw -echo      # que el PC no devuelva a la placa lo que lee
cat /dev/ttyACM0                     # en otra terminal
echo "1 920" > /dev/ttyACM0          # M1 en el equilibrio u0 = 920
echo "0 0" > /dev/ttyACM0            # todos parados
```

## Control de actitud

[`controller/control.c`](controller/control.c) implementa el PID y el mezclador de `modelo_balancin.pdf` (apartado 6). Se ejecuta a 1 kHz en la interrupción de la IMU, después del estimador:

- θ = `−roll` y θ̇ = `−p`, el primer valor de `ang_deg` y de `vel_dps` en la línea `EST` cambiados de signo.
- El motor 1 del modelo es M1 y el motor 2 es M3. Con θ > 0 sube M1: al levantar M1, el roll se hace negativo.
- `τref = Ki·∫(θref − θ) + Kp·(β·θref − θ) − Kd·θ̇`, saturado a ±0,205 N·m, con anti-windup por clamping.
- β = 0,7 pondera la referencia en la P: entre la I-PD (β = 0, sin overshoot pero lenta) y el PID de la ec. 5 (β = 1). La D usa θ̇ filtrada a 15 Hz.
- Ganancias por asignación de polos (ec. 6) con ωn = 3,5 rad/s, ζ = 1, α = 0,5, I = 7,5e-3 kg·m² (estimada) y m·g·d = 0,036 N·m/rad (entre los 0,072 de los primeros ensayos y el ~0 de los últimos). Se cambian con `WN`, `ZETA`, `ALPHA`, `BETA`, `BAR_I` y `MGD` en `control.c`.
- Mezclador: `u1,3 = 920 ± τref / 1,71e-3`, que deja la consigna entre 800 y 1040.

`echo "a" > /dev/ttyACM0` arma el control: los dos motores suben a u0 = 920 en 1 s y después actúa el PID. Con el control armado, `r <grados>` cambia el ángulo de referencia: `r 10` sube M1 10° y `r 0` vuelve a horizontal. Se satura a ±20° y al armar vuelve a 0. Cualquier orden `<motor> <u>` lo desarma, y `0` a secas lo para todo. También se desarma solo si |θ| pasa de 40°.

Con el control armado, la telemetría pasa a ser la línea `CTL` a 200 Hz: `t` (ms), `th`, `thd` y `ref` (grados y °/s), `tau` (N·m) y las rpm de M1 y M3. Desarmado vuelven `EST` y `MOT`.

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

La configuración del bus está en **Connectivity → I2C2 → I2C** de `balancin.ioc`. [Manual de STM32CubeMX](https://www.st.com/resource/en/user_manual/um1718-stm32cubemx-for-stm32-configuration-and-initialization-c-code-generation-stmicroelectronics.pdf)

| Ajuste | Valor del firmware actual |
| --- | --- |
| `I2C2_SCL` | `PB10`, AF4, drenador abierto con pull-up, velocidad Very High |
| `I2C2_SDA` | `PB11`, AF4, drenador abierto con pull-up, velocidad Very High |
| Velocidad | Fast Mode, `400 kHz`, ciclo de trabajo `2` |
| Direccionamiento | 7 bits. El DPS310 responde en `0x76` o `0x77`. |

[Mapa de pines de la GEPRCF405](https://support.betaflight.com/targets/GEPRCF405)
