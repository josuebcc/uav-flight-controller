#ifndef COMUNICACION_H
#define COMUNICACION_H

#include "stm32f4xx_hal.h"
#include <stdbool.h>

void comunicacion_iniciar(UART_HandleTypeDef *uart);
/* Bluetooth (HC-05 en USART3): la interrupción guarda los bytes recibidos y
 * comunicacion_atender(), desde el bucle principal, procesa las órdenes y envía las líneas T. */
void comunicacion_atender(void);

#endif /* COMUNICACION_H */
