/**
 * @file  control.c
 * @brief Lazo de actitud del balancín (un eje): PID sobre el roll y mixer.
 *
 * Cada paso (1 ms, desde la interrupción de la IMU):
 *   1. Lee roll y su velocidad (giróscopo).
 *   2. Si pasa del ángulo de paro, desarma y para los motores.
 *   3. Armado: filtra la velocidad, el PID da el par τ_ref y el mixer lo
 *      reparte entre M1 y M3. Desarmado, las pruebas manuales por Bluetooth
 *      pueden accionar un motor.
 *   4. Guarda la telemetría.
 *
 * Las órdenes de control se procesan en el bucle principal.
 */

/* Includes ------------------------------------------------------------------*/
#include "control.h"

#include "blackbox.h"
#include "estado.h" /* estado_leer(): roll y p */
#include "filtro.h" /* notch por RPM y paso bajo de la velocidad */
#include "main.h"   /* HAL_GetTick() */
#include "motors.h" /* motors_set_all(), motors_stop() */
#include "pid.h"
#include <math.h>   /* fabsf(), fminf(), fmaxf(), sqrtf() */

/* Planta (parámetros medidos) -----------------------------------------------*/
#define BRAZO_R 0.175f   /* distancia del eje a cada motor (m) */
#define K_U     4.88e-3f /* pendiente del empuje alrededor de u0 (N/DShot) */
#define U0      920.0f   /* consigna DShot del punto de trabajo */
#define DU_MAX  120.0f   /* margen de DShot alrededor de u0 */
#define TAU_MAX (2.0f * BRAZO_R * K_U * DU_MAX) /* saturación del par: 0,205 N·m */


/* Límites -------------------------------------------------------------------*/
#define GRADOS_A_RAD 0.0174532925f
#define ROLL_REF_MAX (20.0f * GRADOS_A_RAD) /* referencia máxima (rad) */
#define ROLL_PARO    (25.0f * GRADOS_A_RAD) /* paro de seguridad, antes del tope de 30° (rad) */


/* Configuración de Filtros --------------------------------------------------*/
#define F_C           15.0f /* corte del filtro de la velocidad (Hz), como en la simulación */
#define ORDEN_FILTRO  2     /* orden del paso bajo de la velocidad (1 o 2: Butterworth) */
#define H             1e-3f /* periodo del lazo (s): la IMU va a 1 kHz */
#define NOTCH_Q       5.0f  /* factor de calidad del notch por motor */
#define NOTCH_RPM_F_C 10.0f /* suavizado de la frecuencia objetivo (Hz) */

static filtro_t notch_m1;       /* notch dinámico guiado por RPM de M1 */
static filtro_t notch_m3;       /* notch dinámico guiado por RPM de M3 */
static filtro_t filtro_f_m1;    /* suaviza f_0 = RPM/60 de M1 (Hz) */
static filtro_t filtro_f_m3;    /* suaviza f_0 = RPM/60 de M3 (Hz) */
static filtro_t filtro_rolldot; /* velocidad roll filtrada para la D */

/* Control -------------------------------------------------------------------*/
static pid_ctrl_t pid;

#define KP   0.1907f
#define KI   0.1418f
#define KD   0.0333f
#define TT   sqrtf(KD / KI) /* tiempo de tracking del anti-windup (s) */
#define BETA 0.354f

static volatile float roll_ref; /* referencia roll (rad) */
static control_tel_t tel;       /* último paso, para la telemetría (incluye tel.armado) */

/* Funciones internas --------------------------------------------------------*/

/* Mixer: reparte el par a partes iguales entre M1 y M3, sin cambiar el
 * empuje total. Escribe las consignas en u: u[0] = M1 (derecha), u[1] = M3
 * (izquierda). τ > 0 sube M3 y baja M1. */
static void mixer(float tau, float u[2])
{
  const float du = tau / (2.0f * BRAZO_R * K_U);
  u[0] = U0 - du; /* M1 */
  u[1] = U0 + du; /* M3 */
}

/* API -----------------------------------------------------------------------*/
void control_init(void)
{
  pid_init(&pid, KP, KI, KD, BETA, TT, H, -TAU_MAX, TAU_MAX);

  filtro_notch_init(&notch_m1, NOTCH_F0_INICIAL, NOTCH_Q, H);
  filtro_notch_init(&notch_m3, NOTCH_F0_INICIAL, NOTCH_Q, H);
  filtro_paso_bajo_init(&filtro_f_m1, NOTCH_RPM_F_C, H, 1);
  filtro_paso_bajo_init(&filtro_f_m3, NOTCH_RPM_F_C, H, 1);
  filtro_reiniciar(&filtro_f_m1, NOTCH_F0_INICIAL);
  filtro_reiniciar(&filtro_f_m3, NOTCH_F0_INICIAL);
  filtro_paso_bajo_init(&filtro_rolldot, F_C, H, ORDEN_FILTRO);

  tel = (control_tel_t){0};
  roll_ref = 0.0f;
}

void control_paso(void)
{
  /* 1. Medida y referencia: */
  const estado_t estado = estado_leer();
  const float roll = estado.roll; /* rad */
  const float rolldot = estado.p; /* rad/s */
  const float ref = roll_ref;     /* rad */

  /* 2. Paro de seguridad (queda apagado hasta otra orden "a"): */
  if (tel.armado && fabsf(roll) > ROLL_PARO)
  {
    tel.armado = false;
    motors_stop();
  }

  /* 3. Filtrado de velocidad, PID y mixer: */
  const float rpm_m1 = motors_rpm(1);
  const float rpm_m3 = motors_rpm(3);
  blackbox_actualizar_rpm(rpm_m1, rpm_m3);

  filtro_notch_actualizar_rpm(&notch_m1, &filtro_f_m1, rpm_m1);
  filtro_notch_actualizar_rpm(&notch_m3, &filtro_f_m3, rpm_m3);
  float rolldot_n = filtro_actualizar(&notch_m1, rolldot);
  rolldot_n = filtro_actualizar(&notch_m3, rolldot_n);
  const float rolldot_f = filtro_actualizar(&filtro_rolldot, rolldot_n);

  float tau = 0.0f;
  float u[2] = {0.0f, 0.0f}; /* consignas DShot: u[0] = M1, u[1] = M3 */

  if (tel.armado)
  {
    tau = pid_actualizar(&pid, ref, roll, rolldot_f); /* N·m, ya saturado */
    mixer(tau, u);
    motors_set_all(u[0], 0.0f, u[1], 0.0f);
  }

  blackbox_muestrear(tel.armado, roll, rolldot, ref, tau);

  /* 4. Telemetría: */
  tel = (control_tel_t){
    .t_ms = HAL_GetTick(),
    .roll = roll,
    .rolldot = rolldot_f,
    .roll_ref = ref,
    .tau_ref = tau,
    .u1 = u[0],
    .u3 = u[1],
    .rpm1 = rpm_m1,
    .rpm3 = rpm_m3,
    .armado = tel.armado,
  };
}

void control_onoff(int onoff)
{
  HAL_NVIC_DisableIRQ(GYRO_INT_EXTI_IRQn);
  if (onoff == 0)
  {
    tel.armado = false;
    motors_stop();
  }
  else if (!tel.armado)
  {
    const float p_actual = estado_leer().p;
    pid_reiniciar(&pid); /* integral a cero */
    filtro_notch_set_freq(&notch_m1, NOTCH_F0_INICIAL);
    filtro_notch_set_freq(&notch_m3, NOTCH_F0_INICIAL);
    filtro_reiniciar(&notch_m1, p_actual);
    filtro_reiniciar(&notch_m3, p_actual);
    filtro_reiniciar(&filtro_f_m1, NOTCH_F0_INICIAL);
    filtro_reiniciar(&filtro_f_m3, NOTCH_F0_INICIAL);
    filtro_reiniciar(&filtro_rolldot, p_actual); /* filtro sin salto */
    tel.armado = true;                           /* lo último: ya está todo listo */
  }
  HAL_NVIC_EnableIRQ(GYRO_INT_EXTI_IRQn);
}

void control_set_referencia(float ref)
{
  roll_ref = fminf(fmaxf(ref, -ROLL_REF_MAX), ROLL_REF_MAX);
}

control_tel_t control_leer(void)
{
  __disable_irq();
  const control_tel_t copia = tel;
  __enable_irq();
  return copia;
}
