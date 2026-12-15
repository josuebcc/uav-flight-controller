#!/usr/bin/env bash
# Graba build/Debug/balancin.bin por Bluetooth con el bootloader ROM del STM32F405 (AN3155).
# El HC-05 (USART3, PC10/PC11) debe estar configurado con AT+UART=115200,0,2 (115200 8E1):
# es la UART que usan tanto la aplicación como el bootloader. Los -b y -m de stm32flash
# no llegan al HC-05; solo los mantienen coherentes en el lado del PC.
set -u
PUERTO=/dev/rfcomm0
BINARIO=${1:-build/Debug/balancin.bin}

if [ ! -c "$PUERTO" ]; then
    echo "No existe $PUERTO: pulsa «Puerto serie BALANCIN-BT»." >&2
    exit 1
fi
if fuser -s "$PUERTO" 2>/dev/null; then
    echo "$PUERTO está abierto por otro programa (monitor, Serial Monitor…): ciérralo." >&2
    exit 1
fi

# Abrir el tty conecta el enlace SPP; se mantiene abierto hasta el final para no reconectar.
if ! exec 3<>"$PUERTO"; then
    echo "No se pudo conectar con el HC-05: ¿placa sin alimentar o enlace ocupado por el monitor?" >&2
    exit 1
fi
stty raw -echo <&3   # sin eco: el tty no debe devolver la telemetría a la placa

# 1. La aplicación debe estar viva; se le pide el bootloader. El firmware rechaza "dfu"
#    con el control armado y, si lo acepta, para los motores antes de reiniciar.
echo "Esperando telemetría del balancín…"
pedido=0
fin=$((SECONDS + 15))
while :; do
    if [ $SECONDS -ge $fin ]; then
        echo "La aplicación no responde por Bluetooth. Recupera la placa por USB con BOOT." >&2
        exit 1
    fi
    IFS= read -r -t 2 -u 3 linea || continue
    linea=${linea%$'\r'}
    case $linea in
        "TEL "*) [ $pedido -eq 0 ] && printf 'dfu\r\n' >&3 && pedido=1 ;;
        "DFU ARMADO") echo "El control está armado: desármalo antes de flashear." >&2; exit 1 ;;
        "DFU OK") break ;;
    esac
done
echo "Bootloader solicitado con los motores parados."
sleep 0.5

# 2. Borrado de los sectores necesarios, escritura, verificación y arranque (Go a 0x08000000).
stm32flash -b 115200 -m 8e1 -w "$BINARIO" -v -g 0x08000000 "$PUERTO" || exit 1

# 3. La aplicación nueva debe volver a enviar telemetría.
fin=$((SECONDS + 10))
while [ $SECONDS -lt $fin ]; do
    IFS= read -r -t 2 -u 3 linea || continue
    if [[ $linea == "TEL "* ]]; then
        echo "Aplicación en marcha: ${linea%$'\r'}"
        exit 0
    fi
done
echo "Grabado y verificado, pero la aplicación no envía telemetría." >&2
exit 1
