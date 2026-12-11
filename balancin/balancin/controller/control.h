/**
 * @file  control.h
 * @brief Control de actitud del balancín: PID y mezclador (modelo_balancin.pdf, apartado 6).
 */

#ifndef CONTROL_H
#define CONTROL_H

#include <stdbool.h>

/* Último paso del lazo, para la telemetría. */
typedef struct {
    bool armed;
    float theta;     /* rad, positivo = sube M1 */
    float theta_dot; /* rad/s */
    float theta_ref; /* rad */
    float tau_ref;   /* N·m, par pedido (0 durante la rampa) */
} control_data_t;

/* Arranca el control: rampa de 1 s hasta u0 en M1 y M3 y después PID.
 * Si ya está armado, no hace nada. */
void control_arm(void);

/* Para el control y los motores. */
void control_disarm(void);

/* Ángulo de referencia en grados (positivo = sube M1), saturado a ±20°.
 * Al armar vuelve a 0. */
void control_set_ref(float degrees);

/* Ganancias del PID en N·m/rad, N·m/(rad·s) y N·m·s/rad (orden USB "k"). Se recortan a
 * 0..1, 0..1 y 0..0,3. Se mantienen al desarmar y vuelven a las de diseño al reiniciar. */
void control_set_gains(float kp, float ki, float kd);

/* Copia coherente del último paso del lazo. */
void control_read(control_data_t *c);

/* Un paso del lazo (Ts = 1 ms). Llamar desde GYRO_INT, después de estado_actualizar(). */
void control_step(void);

#endif /* CONTROL_H */
