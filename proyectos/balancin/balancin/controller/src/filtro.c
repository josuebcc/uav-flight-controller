/**
 * @file  filtro.c
 * @brief Filtro paso bajo de 1.er orden discreto (ver filtro.h).
 */

/* Includes ------------------------------------------------------------------*/
#include "filtro.h"

#define DOS_PI 6.28318531f

/* API -----------------------------------------------------------------------*/
void filtro_init(filtro_pb1_t *f, float f_c, float h)
{
  const float t_f = 1.0f / (DOS_PI * f_c); /* constante de tiempo (s) */
  f->a = h / (t_f + h);
  filtro_reiniciar(f, 0.0f);
}

void filtro_reiniciar(filtro_pb1_t *f, float valor)
{
  f->y_f = valor;
}

float filtro_actualizar(filtro_pb1_t *f, float x)
{
  f->y_f += f->a * (x - f->y_f);
  return f->y_f;
}
