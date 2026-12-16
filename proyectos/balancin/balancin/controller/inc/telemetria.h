#ifndef TELEMETRIA_H
#define TELEMETRIA_H

#include "estado.h"
#include <stdbool.h>
#include <stddef.h>

/* Recibe las medidas del mismo paso de control. Ángulos en rad, giro en rad/s
 * y par en N·m. */
void telemetria_muestrear(const estado_t *estado, bool armado, float giro_filtrado,
                         float referencia, float par, float rpm_m1, float rpm_m3);

/* Prepara la línea T para el monitor desde el bucle principal. */
int telemetria_formatear_bluetooth(char *texto, size_t capacidad);

#endif /* TELEMETRIA_H */
