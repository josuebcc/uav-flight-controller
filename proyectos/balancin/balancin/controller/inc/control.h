/**
 * @file control.h
 * @brief Lazo de actitud del balancín (un eje)
 *
 */

#ifndef CONTROL_H
#define CONTROL_H

#include <stdbool.h>

/* Deja el control desarmado, con roll_ref = 0 y el PID a cero. */
void control_init(void);

/* Un paso del lazo (h = 1 ms), desde la interrupción GYRO_INT. */
void control_paso(void);

/* Enciende (≠ 0, orden "a") o apaga (0, orden "0") el control. */
void control_onoff(int onoff);

/* Fija la referencia roll_ref en rad (orden "r"), saturada a ±20°. */
void control_set_referencia(float roll_ref);

/* Estado de armado actual, también entre pasos de la IMU. */
bool control_armado(void);

#endif /* CONTROL_H */
