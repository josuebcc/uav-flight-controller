/**
 * @file pid.h
 * @brief PID discreto genérico (cuaderno I6), igual que pid.py de la simulación
 *
 *   P_k = Kp·(β·r − y_k)                      (setpoint weighting)
 *   D_k = −Kd·ẏ_k                             (D sobre la velocidad medida; filtrarla fuera)
 *   v_k = P_k + I_k + D_k,   u_k = sat(v_k)
 *   I_{k+1} = I_k + Ki·h·(r − y_k) + (h/Tt)·(u_k − v_k)   (anti-windup)
 */

#ifndef PID_H
#define PID_H

typedef struct {
    /* Parámetros */
    float kp, ki, kd;   /* ganancias */
    float beta;         /* peso de la referencia en la P, β ∈ [0, 1] */
    float tt;           /* tiempo de tracking del anti-windup (s); ≤ 0 = sin anti-windup */
    float h;            /* periodo del controlador (s) */
    float u_min, u_max; /* límites del actuador */
    /* Memoria */
    float integral;     /* I_k */
} pid_ctrl_t;

/* Guarda los parámetros y pone la integral a cero. */
void pid_init(pid_ctrl_t *pid, float kp, float ki, float kd, float beta, float tt,
              float h, float u_min, float u_max);

/* Cambia las ganancias sin tocar la integral (sin salto en la salida por la I). */
void pid_set_ganancias(pid_ctrl_t *pid, float kp, float ki, float kd, float beta, float tt);

/* Borra la integral. */
void pid_reiniciar(pid_ctrl_t *pid);

/* Un paso del pid: referencia r, medida y y su velocidad ydot. Devuelve u saturada. */
float pid_actualizar(pid_ctrl_t *pid, float r, float y, float ydot);

#endif /* PID_H */
