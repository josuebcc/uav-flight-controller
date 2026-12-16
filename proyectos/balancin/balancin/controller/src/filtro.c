/**
 * @file  filtro.c
 * @brief Filtros IIR discretos: paso bajo de 1.er/2.º orden y notch biquad (ver filtro.h).
 */

/* Includes ------------------------------------------------------------------*/
#include "filtro.h"
#include <math.h> /* cosf(), fabsf(), sinf() */

#define DOS_PI          6.28318531f
#define INV_RAIZ_2      0.70710678f /* Q = 1/√2 de Butterworth de 2.º orden */
#define NOTCH_F_MIN     60.0f       /* límite inferior de seguridad (Hz) */
#define NOTCH_F_MAX     350.0f      /* límite superior del notch dinámico (Hz) */
#define NOTCH_DF_UMBRAL 0.5f        /* variación mínima (Hz) para recalcular biquad */

/* Común ---------------------------------------------------------------------*/
void filtro_reiniciar(filtro_t *f, float valor)
{
  f->z1 = (1.0f - f->b0) * valor;
  f->z2 = (f->b2 - f->a2) * valor;
}

float filtro_actualizar(filtro_t *f, float x)
{
  const float y = f->b0 * x + f->z1;
  f->z1 = f->b1 * x - f->a1 * y + f->z2;
  f->z2 = f->b2 * x - f->a2 * y;
  return y;
}

/* Paso bajo -----------------------------------------------------------------*/
void filtro_paso_bajo_init(filtro_t *f, float f_c, float h, int orden)
{
  f->h = (h > 0.0f) ? h : 1e-3f;
  if (orden >= 2)
  {
    const float f_max = 0.45f / f->h;
    if (f_c > f_max)
    {
      f_c = f_max;
    }
    const float w0 = DOS_PI * f_c * f->h;
    const float c = cosf(w0);
    const float alpha = sinf(w0) / (2.0f * INV_RAIZ_2);
    const float inv_a0 = 1.0f / (1.0f + alpha);
    const float b0 = 0.5f * (1.0f - c) * inv_a0;

    f->b0 = b0;
    f->b1 = 2.0f * b0;
    f->b2 = b0;
    f->a1 = -2.0f * c * inv_a0;
    f->a2 = (1.0f - alpha) * inv_a0;
    f->q = INV_RAIZ_2;
  }
  else
  {
    const float t_f = 1.0f / (DOS_PI * f_c); /* constante de tiempo (s) */
    const float a = f->h / (t_f + f->h);

    f->b0 = a;
    f->b1 = 0.0f;
    f->b2 = 0.0f;
    f->a1 = a - 1.0f;
    f->a2 = 0.0f;
    f->q = 0.0f;
  }
  f->f_0 = f_c;
  filtro_reiniciar(f, 0.0f);
}

/* Notch ---------------------------------------------------------------------*/
void filtro_notch_set_freq(filtro_t *f, float f_0)
{
  /* Recortar f_0 lejos de la banda de control y por debajo de Nyquist. */
  if (f_0 < NOTCH_F_MIN)
  {
    f_0 = NOTCH_F_MIN;
  }
  const float f_max = 0.45f / f->h;
  if (f_0 > f_max)
  {
    f_0 = f_max;
  }

  const float w0 = DOS_PI * f_0 * f->h;
  const float c = cosf(w0);
  const float alpha = sinf(w0) / (2.0f * f->q);
  const float inv_a0 = 1.0f / (1.0f + alpha);

  f->b0 = inv_a0;
  f->b1 = -2.0f * c * inv_a0;
  f->b2 = inv_a0;
  f->a1 = f->b1;
  f->a2 = (1.0f - alpha) * inv_a0;
  f->f_0 = f_0;
}

void filtro_notch_init(filtro_t *f, float f_0, float q, float h)
{
  f->q = (q > 0.1f) ? q : 0.1f;
  f->h = (h > 0.0f) ? h : 1e-3f;
  filtro_notch_set_freq(f, f_0);
  filtro_reiniciar(f, 0.0f);
}

float filtro_notch_actualizar_rpm(filtro_t *n, filtro_t *suavizador, float rpm)
{
  float f_obj = rpm / 60.0f;
  if (f_obj < NOTCH_F_MIN)
  {
    f_obj = NOTCH_F0_INICIAL;
  }
  else if (f_obj > NOTCH_F_MAX)
  {
    f_obj = NOTCH_F_MAX;
  }
  const float f_suave = filtro_actualizar(suavizador, f_obj);
  if (fabsf(f_suave - n->f_0) >= NOTCH_DF_UMBRAL)
  {
    filtro_notch_set_freq(n, f_suave);
  }
  return f_suave;
}
