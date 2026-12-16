/**
 * @file motors.h
 * @brief Mando de los cuatro motores por DShot
 *
 */

#ifndef MOTORS_H
#define MOTORS_H

#include <stdint.h>

/* Motores numerados como los pads de la placa: 1 = M1 ... 4 = M4. */

/* Arranca DShot con los cuatro motores parados. Llamar una sola vez, al
 * arrancar. El ESC se arma solo tras unos segundos recibiendo 0. */
void motors_init(void);

/* Consigna DShot del motor: 0 = parado, 48..2047 = acelerador (p. ej. el
 * equilibrio u0 = 920). Lo que caiga entre 0 y 48 se sube a 48 y lo que pase de
 * 2047 se recorta; nunca se mandan los comandos 1..47. */
void motors_set(uint8_t motor, float u);

/* Consigna DShot de los cuatro motores a la vez (u1 = M1 ... u4 = M4) */
void motors_set_all(float u1, float u2, float u3, float u4);

/* Para los cuatro motores. */
void motors_stop(void);

/* Velocidad del motor en rpm (mecánicas), según la telemetría del ESC. */
float motors_rpm(uint8_t motor);

/* Devuelve la última lectura nueva desde la anterior consulta, o -1 si falta. */
float motors_rpm_telemetria(uint8_t motor);

#endif /* MOTORS_H */
