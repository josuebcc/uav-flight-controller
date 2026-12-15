#ifndef COMUNICACION_H
#define COMUNICACION_H

#include <stdbool.h>
#include <stdint.h>
#include "stm32f4xx_hal.h"

void comunicacion_iniciar(UART_HandleTypeDef *uart);
/* Devuelve true cuando se puede reiniciar en el bootloader (orden "dfu" por BT). */
bool comunicacion_atender(void);

#endif /* COMUNICACION_H */
