/**
 * @file  control.c
 * @brief Control de actitud del balancín: PID y mezclador (modelo_balancin.pdf, apartado 6).
 *
 * theta = -roll y theta_dot = -p (eje X de la placa). El motor 1 del modelo es M1
 * y el motor 2 es M3: con theta > 0 sube M1 (comprobado: al levantar M1, roll < 0).
 *
 *   tau_ref = Ki integral(theta_ref - theta) + Kp (beta theta_ref - theta) - Kd theta_dot
 *   u1,2    = u0 +- tau_ref / (2 r Ku)                                  (ec. 3)
 *
 * beta pondera la referencia en la P: beta = 1 es el PID de la ec. 5 (rápido, con
 * el overshoot del cero lento, apartado 6.4) y beta = 0 es I-PD (sin overshoot,
 * pero la referencia solo entra por la integral y es lenta). Los polos, y con ellos
 * la estabilidad y el rechazo de perturbaciones, no dependen de beta.
 */

/* Includes ------------------------------------------------------------------*/
#include "control.h"

#include "estado.h"
#include "motors.h"
#include "stm32f4xx.h" /* __disable_irq(), __enable_irq() */
#include <math.h>      /* fabsf(), fminf(), fmaxf() */
#include <stdint.h>

/* Configuración -------------------------------------------------------------*/
#define TS 0.001f       /* s, periodo del lazo (GYRO_INT a 1 kHz) */
#define U0 920.0f       /* DShot, punto de trabajo (Anexo C) */
#define K_MIX 1.71e-3f  /* N·m/DShot, 2 r Ku = 2 · 0,175 · 4,88e-3 */
#define TAU_MAX 0.205f  /* N·m, 2 r Ku · 120: u se queda en 800..1040 */

/* Diseño por asignación de polos (ec. 6), con b = 0, mgd = 0,072 y filtro de 15 Hz en la D.
 * Con I real entre 6e-3 y 12e-3: zeta >= 0,56 y PM = 34..37°. */
#define BAR_I 7.5e-3f /* kg·m², ESTIMADA (foto del montaje): motores con hélice, cono y soporte
                         a 0,175 m 5,2e-3; brazos 1,4e-3; cables 0,4e-3; batería 0,55e-3 */
#define MGD 0.036f    /* N·m/rad, m·g·d: 0,072 en los ensayos 1 y 3 y ~0 en la grabación de las 16:17.
                         Con 0,036, zeta >= 0,63 para cualquier valor real entre 0 y 0,072. */
#define WN 3.5f       /* rad/s, par dominante */
#define ZETA 1.0f
#define ALPHA 0.5f    /* polo del integrador en -alpha·wn */
#define BETA 0.7f     /* peso de la referencia en la P. Escalón de 20° simulado: t90 = 0,7 s,
                         overshoot 0 % si mgd real = 0 y 11 % si mgd real = 0,036 */
#define KP ((1.0f + 2.0f * ZETA * ALPHA) * BAR_I * WN * WN + MGD) /* N·m/rad */
#define KI (ALPHA * BAR_I * WN * WN * WN)                         /* N·m/(rad·s) */
#define KD ((2.0f * ZETA + ALPHA) * BAR_I * WN)                   /* N·m·s/rad */

/* Filtro paso bajo de primer orden en theta_dot para la D: la vibración de las hélices
 * llega al giróscopo (ensayo 3: el 79 % de la señal por encima de 30 Hz). */
#define D_CUT_HZ 15.0f
#define D_FILTER (TS / (TS + 1.0f / (2.0f * 3.14159265f * D_CUT_HZ))) /* 0,086 */

/* Límites de las ganancias que se aceptan por USB (orden "k"): seguro contra valores absurdos. */
#define KP_MAX 1.0f
#define KI_MAX 1.0f
#define KD_MAX 0.3f

#define THETA_REF_MAX 0.349f /* rad (20°): no llega a los topes (±30°) */
#define THETA_CUT 0.698f    /* rad (40°): más allá de los topes (±30°), se desarma */
#define RAMP_STEPS 1000U    /* pasos de 1 ms hasta llegar a u0 */
#define DEG_TO_RAD 0.01745329f /* pi / 180 */

/* Estado --------------------------------------------------------------------*/
static volatile float theta_ref; /* rad, se cambia desde el USB */
static uint32_t steps;  /* pasos desde que se armó */
static float integral;  /* N·m, término integral del PID */
static float theta_dot_f; /* rad/s, theta_dot filtrada para la D */
static float kp = KP, ki = KI, kd = KD; /* ganancias en uso: las de diseño hasta que llegue una orden "k" */
static control_data_t data; /* último paso, para la telemetría */

/* API -----------------------------------------------------------------------*/
void control_arm(void)
{
    if (!data.armed)
    {
        steps = 0U;
        integral = 0.0f;
        theta_dot_f = 0.0f;
        theta_ref = 0.0f;
        data.armed = true;
    }
}

void control_disarm(void)
{
    data.armed = false;
    motors_stop();
}

void control_set_ref(float degrees)
{
    theta_ref = fminf(fmaxf(degrees * DEG_TO_RAD, -THETA_REF_MAX), THETA_REF_MAX);
}

void control_set_gains(float new_kp, float new_ki, float new_kd)
{
    __disable_irq(); /* que el lazo no use una mezcla de ganancias viejas y nuevas */
    kp = fminf(fmaxf(new_kp, 0.0f), KP_MAX);
    ki = fminf(fmaxf(new_ki, 0.0f), KI_MAX);
    kd = fminf(fmaxf(new_kd, 0.0f), KD_MAX);
    __enable_irq();
}

void control_read(control_data_t *c)
{
    __disable_irq();
    *c = data;
    __enable_irq();
}

void control_step(void)
{
    if (!data.armed)
    {
        return;
    }

    estado_t s;
    estado_leer(&s);
    const float theta = -s.roll;   /* al levantar M1 el roll baja */
    const float theta_dot = -s.p;
    data.theta = theta;
    data.theta_dot = theta_dot;
    data.theta_ref = theta_ref;
    theta_dot_f += D_FILTER * (theta_dot - theta_dot_f);

    if (fabsf(theta) > THETA_CUT)
    {
        control_disarm();
        return;
    }

    /* Rampa hasta u0, sin PID: los motores salen de la zona no lineal antes de cerrar el lazo. */
    if (steps < RAMP_STEPS)
    {
        steps++;
        const float u = U0 * (float)steps / (float)RAMP_STEPS;
        motors_set_all(u, 0.0f, u, 0.0f);
        data.tau_ref = 0.0f;
        return;
    }

    /* PID con peso beta en la referencia de la P; D sobre el giróscopo filtrado. */
    const float error = theta_ref - theta;
    const float tau = integral + kp * (BETA * theta_ref - theta) - kd * theta_dot_f;
    const float tau_ref = fminf(fmaxf(tau, -TAU_MAX), TAU_MAX);
    data.tau_ref = tau_ref;

    /* Anti-windup (clamping): no se integra si está saturado y el error empuja hacia el mismo lado. */
    if (tau == tau_ref || error * tau < 0.0f)
    {
        integral += ki * TS * error;
    }

    /* Mezclador */
    const float du = tau_ref / K_MIX;
    motors_set_all(U0 + du, 0.0f, U0 - du, 0.0f);
}
