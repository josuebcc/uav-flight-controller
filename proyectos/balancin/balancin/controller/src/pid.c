/**
 * @file  pid.c
 * @brief PID discreto genérico (ver pid.h).
 */

/* Includes ------------------------------------------------------------------*/
#include "pid.h"

#include <math.h> /* fminf(), fmaxf() */

/* API -----------------------------------------------------------------------*/
void pid_init(pid_ctrl_t *pid, float kp, float ki, float kd, float beta, float tt,
              float h, float u_min, float u_max)
{
  pid->kp = kp;
  pid->ki = ki;
  pid->kd = kd;
  pid->beta = beta;
  pid->tt = tt;
  pid->h = h;
  pid->u_min = u_min;
  pid->u_max = u_max;
  pid_reiniciar(pid);
}

void pid_set_ganancias(pid_ctrl_t *pid, float kp, float ki, float kd, float beta, float tt)
{
  pid->kp = kp;
  pid->ki = ki;
  pid->kd = kd;
  pid->beta = beta;
  pid->tt = tt;
}

void pid_reiniciar(pid_ctrl_t *pid)
{
  pid->integral = 0.0f;
}

float pid_actualizar(pid_ctrl_t *pid, float r, float y, float ydot)
{
  /* Términos P, I, D: */
  const float e = r - y;
  const float p = pid->kp * (pid->beta * r - y);
  const float d = -pid->kd * ydot;
  const float v = p + pid->integral + d;                   /* sin saturar */
  const float u = fminf(fmaxf(v, pid->u_min), pid->u_max); /* saturada */

  /* Integral del paso siguiente (con anti-windup por back-calculation): */
  pid->integral += pid->ki * pid->h * e;
  if (pid->tt > 0.0f)
  {
    pid->integral += (pid->h / pid->tt) * (u - v);
  }
  return u;
}
