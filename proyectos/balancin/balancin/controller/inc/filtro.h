/**
 * @file filtro.h
 * @brief Filtro paso bajo de 1.er orden discreto, igual que filtro.py de la simulación
 *
 *   Continuo:  T_f·ẏ_f = −y_f + x,   T_f = 1/(2π·f_c)
 *   Discreto:  y_f,k = y_f,k−1 + a·(x_k − y_f,k−1),   a = h/(T_f + h)
 */

#ifndef FILTRO_H
#define FILTRO_H

typedef struct {
    float a;   /* peso de la muestra nueva (0 < a ≤ 1) */
    float y_f; /* memoria: última salida filtrada */
} filtro_pb1_t;

/* Calcula a para el corte f_c (Hz) y el periodo h (s), y pone la salida a 0. */
void filtro_init(filtro_pb1_t *f, float f_c, float h);

/* Fija la salida filtrada (p. ej. la medida actual, para arrancar sin salto). */
void filtro_reiniciar(filtro_pb1_t *f, float valor);

/* Un paso: recibe la muestra x y devuelve la salida filtrada. */
float filtro_actualizar(filtro_pb1_t *f, float x);

#endif /* FILTRO_H */
