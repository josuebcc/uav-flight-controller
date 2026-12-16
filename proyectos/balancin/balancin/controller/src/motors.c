/**
 * @file  motors.c
 * @brief Mando de los cuatro motores por DShot.
 *
 * Manda la consigna DShot de cada motor (saturada) y traduce la telemetría del
 * ESC (eRPM) a rpm.
 * Todo lo del protocolo queda en Drivers/dshot.
 */

/* Includes ------------------------------------------------------------------*/
#include "motors.h"

#include "dshot.h"    /* DShot300 bidireccional a 1 kHz */
#include "timebase.h" /* micros() que usa DShot */
#include "stm32f4xx.h" /* __disable_irq(), __enable_irq() */
#include <math.h>      /* fminf(), fmaxf() */

/* Configuración -------------------------------------------------------------*/
#define POLE_PAIRS 6.0f   /* motor de 12 polos: rpm = eRPM / 6 */
#define DSHOT_MIN 48.0f    /* primer valor de acelerador; 1..47 son comandos */
#define DSHOT_MAX 2047.0f

/* Estado --------------------------------------------------------------------*/
static float rpm[DSHOT_MOTORES]; /* última velocidad válida de cada motor */
static volatile bool rpm_nueva[DSHOT_MOTORES];

/* API -----------------------------------------------------------------------*/
void motors_init(void)
{
    timebase_init();
    dshot_init();
}

void motors_set(uint8_t motor, float u)
{
    motor = (motor < 1U) ? 1U : (motor > DSHOT_MOTORES) ? DSHOT_MOTORES : motor; /* 1..4 */
    /* 0 o menos: parado */
    uint16_t value = 0U;
    if (u > 0.0f)
    {
        value = (uint16_t)fminf(fmaxf(u, DSHOT_MIN), DSHOT_MAX);
    }
    dshot_set_throttle(motor - 1U, value);
}

void motors_set_all(float u1, float u2, float u3, float u4)
{

    __disable_irq();
    motors_set(1U, u1);
    motors_set(2U, u2);
    motors_set(3U, u3);
    motors_set(4U, u4);
    __enable_irq();
}

void motors_stop(void)
{
    motors_set_all(0.0f, 0.0f, 0.0f, 0.0f);
}

float motors_rpm(uint8_t motor)
{
    motor = (motor < 1U) ? 1U : (motor > DSHOT_MOTORES) ? DSHOT_MOTORES : motor; /* 1..4 */
    /* Se lee la última velocidad válida del motor. */
    dshot_result_t r;
    if (dshot_poll(motor - 1U, &r) && r.valid && !r.tel.edt)
    {
        rpm[motor - 1U] = (float)r.tel.erpm / POLE_PAIRS;
        rpm_nueva[motor - 1U] = true;
    }
    return rpm[motor - 1U];
}

float motors_rpm_telemetria(uint8_t motor)
{
    motor = (motor < 1U) ? 1U : (motor > DSHOT_MOTORES) ? DSHOT_MOTORES : motor;
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const float velocidad = rpm_nueva[motor - 1U] ? rpm[motor - 1U] : -1.0f;
    rpm_nueva[motor - 1U] = false;
    __set_PRIMASK(primask);
    return velocidad;
}
