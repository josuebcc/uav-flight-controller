/**
 * @file control.h
 * @brief Lazo de actitud del balancín (un eje)
 *
 */

#ifndef CONTROL_H
#define CONTROL_H

#include <stdbool.h>
#include <stdint.h>

/* Ángulo del balancín: roll y su velocidad, tal cual (cuerpo FRD, como Quan Quan).
 * roll > 0 = lado derecho abajo. M3 está a la izquierda y M1 a la derecha:
 * τ_ref > 0 sube M3 (u3 = u0 + Δu, u1 = u0 − Δu).*/
/* Ganancias del PID (para ajustarlas en marcha desde el USB). */
typedef struct {
    float kp, ki, kd; /* N·m/rad, N·m/(rad·s), N·m·s/rad */
    float beta;       /* setpoint weighting de la P */
} control_ganancias_t;

typedef struct {
    uint32_t t_ms;  /* instante del paso, HAL_GetTick() (ms) */
    float roll;     /* ángulo medido (rad) */
    float rolldot;  /* velocidad de giro del giróscopo, media de 10 ms (rad/s) */
    float roll_ref; /* referencia (rad) */
    float tau_ref;  /* par pedido a los motores, ya saturado (N·m) */
    float u1;       /* consigna DShot de M1 */
    float u3;       /* consigna DShot de M3 */
    bool armado;    /* true: el lazo manda los motores */
    control_ganancias_t ganancias; /* las que usa el PID en este paso */
} control_tel_t;

/* Deja el control desarmado, con roll_ref = 0 y el PID a cero. */
void control_init(void);

/* Un paso del lazo (h = 1 ms), desde la interrupción GYRO_INT. */
void control_paso(void);

/* Enciende (≠ 0, orden "a") o apaga (0, orden "0") el control. */
void control_onoff(int onoff);

/* Estado actual del lazo, sin esperar al siguiente paso de telemetría. */
bool control_esta_armado(void);

/* Fija la referencia roll_ref en rad (orden "r"), saturada a ±20°. */
void control_set_referencia(float roll_ref);

/* Cambia las ganancias del PID (orden "k"). Se aplican al empezar el siguiente
 * paso; la integral no se borra. Valores fuera de rango se recortan. */
void control_set_ganancias(control_ganancias_t g);

/* Devuelve una copia coherente de la telemetría. */
control_tel_t control_leer(void);

#endif /* CONTROL_H */
