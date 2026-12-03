# Banco DShot300 para GEPRCF405

Firmware de banco para la GEP-F405-HD V3 con STM32F405RGT6. Envía DShot300 invertido por M1 (PA8, TIM1_CH1) y captura la respuesta del ESC por la misma línea. La consola sale por el USB-C de la controladora como puerto serie USB CDC.

## Compilación en VS Code

Abre esta carpeta en VS Code y pulsa **Compilar** o **Ctrl+Mayús+B**. Requiere CMake, Ninja y Arm GNU Toolchain en el PATH. Se generan `build/firmware.elf`, `build/firmware.hex` y `build/firmware.bin`. La compilación no requiere descargar dependencias.

## Prueba de banco

1. Comprueba el firmware del ESC en **ESC Configurator → Read Settings** mientras la controladora todavía ejecuta Betaflight. Este proyecto necesita que el ESC devuelva telemetría DShot bidireccional. Bluejay es compatible. El target de fábrica documentado para el H60_BLS es `B_X_30`.
2. Guarda el binario original de la controladora y su configuración. Apaga la fuente del ESC y mantén el motor desconectado. Entra en DFU manteniendo pulsado **BOOT** al conectar el USB-C y ejecuta la tarea **Flashear DShot por DFU** para escribir este firmware en la controladora. Vuelve a conectar el USB en modo normal.
3. En **Serial Monitor**, elige el nuevo puerto serie del STM32, normalmente `/dev/ttyACM0`. Usa `115200` y un final de línea LF o CRLF. Si el monitor no abre la consola, comprueba que haya activado DTR. Envía `status` para comprobar el enlace USB.
4. Alimenta el ESC según su manual. Envía `probe` con el motor todavía desconectado. `ok` debe aumentar si llegan respuestas válidas. A este valor de mando se espera `eRPM=0` con el motor parado. `timeout` cuenta las peticiones sin respuesta y `crc/timing` cuenta las respuestas descartadas.
5. Apaga la fuente antes de conectar el motor a las tres fases de **M1**. Fija el motor al banco sin hélice. Comprueba la polaridad del condensador de entrada y el rango de la fuente antes de alimentar el ESC. Vuelve a ejecutar `probe` después del encendido. Configura los polos del rotor y realiza un pulso corto a baja consigna. La fuente es la parada física de la prueba.

| Comando | Resultado |
| --- | --- |
| `status` | Muestra el mando y los contadores de telemetría. |
| `probe` | Envía valor DShot cero y comprueba las respuestas. |
| `poles N` | Introduce el número par de polos magnéticos del rotor. Las RPM mecánicas son eRPM divididas por los pares de polos. |
| `spin 80` | Solicita un pulso de un segundo. Se admite un valor DShot entre 48 y 230. Hace falta telemetría válida reciente para iniciar el pulso. |
| `stop` | Vuelve al valor DShot cero. |

La salida M1 queda en alta impedancia al arrancar. La comunicación empieza al enviar `probe`. El firmware vuelve al mando cero si pierde telemetría durante un pulso, al detectar que se cerró el puerto o al alcanzar el segundo de duración. El watchdog reinicia el microcontrolador si se bloquea el bucle principal.

## Referencias

- [GEPRC GEP-F405-HD V3](https://geprc.com/wp-content/uploads/2025/04/GEP-F405-HD-V3%E8%AF%B4%E6%98%8E%E4%B9%A6.pdf)
- [GEPRC TAKER H60_BLS 60A](https://geprc.com/wp-content/uploads/2025/08/TAKER-H60_BLS-60A-4IN1-ESC-Manual.pdf)
- [Mapa GEPRCF405](https://support.betaflight.com/targets/GEPRCF405)
- [Protocolo DShot](https://betaflight.com/docs/development/API/Dshot)
- [TinyUSB 0.18.0](https://github.com/hathach/tinyusb/tree/0.18.0), [CMSIS-Core 5.9.0](https://github.com/ARM-software/CMSIS_5/tree/5.9.0) y [CMSIS Device F4 2.6.12](https://github.com/STMicroelectronics/cmsis-device-f4/tree/v2.6.12). Las licencias acompañan al código de terceros.
