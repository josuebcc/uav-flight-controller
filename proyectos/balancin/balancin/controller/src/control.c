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
#include "filtro.h" /* paso bajo de la velocidad, para la D */
#include "main.h"   /* HAL_GetTick() */
#include "motors.h" /* motors_set_all(), motors_stop() */
#include "pid.h"
#include <math.h>   /* fabsf(), fminf(), fmaxf(), sqrtf() */

/* Planta (parámetros medidos) -----------------------------------------------*/
#define BRAZO_R 0.175f   /* distancia del eje a cada motor (m) */
/* En u0 = 920, la curva del banco da T0 = 2,49 N por motor. */
#define K_U     4.88e-3f /* pendiente del empuje alrededor de u0 (N/DShot) */
#define U0      920.0f   /* consigna DShot del punto de trabajo */
#define DU_MAX  120.0f   /* margen de DShot alrededor de u0 */
#define TAU_MAX (2.0f * BRAZO_R * K_U * DU_MAX) /* saturación del par: 0,205 N·m */

/* PID -----------------------------------------------------------------------*/
/* Ganancias históricas a 920 DShot para obtener el primer ensayo del montaje nuevo. */
#define KP   0.1907f
#define KI   0.1418f
#define KD   0.0333f
#define BETA 0.354f /* peso de la referencia en la P */
/* Rango admitido al cambiarlas por Bluetooth (orden "k"): */
#define KP_MAX 1.0f
#define KI_MAX 2.0f
#define KD_MAX 0.2f
#define F_C  15.0f  /* corte del filtro de la velocidad (Hz), como en la simulación */
#define H    1e-3f  /* periodo del lazo (s): la IMU va a 1 kHz */
#define MUESTRAS_VELOCIDAD_TEL 10U /* 10 ms a 1 kHz antes de transmitir a 100 Hz */

/* Límites -------------------------------------------------------------------*/
#define GRADOS_A_RAD 0.0174532925f
#define ROLL_REF_MAX (20.0f * GRADOS_A_RAD) /* referencia máxima (rad) */
#define ROLL_PARO    (25.0f * GRADOS_A_RAD) /* paro de seguridad, antes del tope de 30° (rad) */

/* Estado --------------------------------------------------------------------*/
static pid_ctrl_t pid;
static filtro_pb1_t filtro_rolldot; /* velocidad filtrada para la D */
static float velocidades_tel[MUESTRAS_VELOCIDAD_TEL];
static unsigned int indice_velocidad_tel;
static volatile bool armado;        /* true: el lazo manda los motores */
static volatile float roll_ref;     /* referencia pedida (rad) */
static control_tel_t tel;           /* último paso, para la telemetría */
static control_ganancias_t ganancias;               /* las que usa el PID */
static control_ganancias_t ganancias_nuevas;        /* pedidas por USB */
static volatile bool hay_ganancias_nuevas;          /* las aplica control_paso() */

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

/* Tiempo de tracking del anti-windup: √(Kd/Ki); sin I o sin D, sin anti-windup. */
static float tiempo_tracking(control_ganancias_t g)
{
  return (g.ki > 0.0f && g.kd > 0.0f) ? sqrtf(g.kd / g.ki) : 0.0f;
}

/* API -----------------------------------------------------------------------*/
void control_init(void)
{
  ganancias = (control_ganancias_t){.kp = KP, .ki = KI, .kd = KD, .beta = BETA};
  hay_ganancias_nuevas = false;
  pid_init(&pid, KP, KI, KD, BETA, tiempo_tracking(ganancias), H, -TAU_MAX, TAU_MAX);
  filtro_init(&filtro_rolldot, F_C, H);
  for (unsigned int i = 0; i < MUESTRAS_VELOCIDAD_TEL; i++)
  {
    velocidades_tel[i] = 0.0f;
  }
  indice_velocidad_tel = 0;
  armado = false;
  roll_ref = 0.0f;
}

void control_paso(void)
{
  /* 0. Ganancias nuevas pedidas por USB: */
  if (hay_ganancias_nuevas)
  {
    ganancias = ganancias_nuevas;
    pid_set_ganancias(&pid, ganancias.kp, ganancias.ki, ganancias.kd, ganancias.beta,
                      tiempo_tracking(ganancias));
    hay_ganancias_nuevas = false;
  }

  /* 1. Medida y referencia: */
  const estado_t estado = estado_leer();
  const float roll = estado.roll; /* rad */
  const float rolldot = estado.p; /* rad/s */
  const float ref = roll_ref;     /* rad */

  /* 2. Paro de seguridad (queda apagado hasta otra orden "a"): */
  if (armado && fabsf(roll) > ROLL_PARO)
  {
    armado = false;
    motors_stop();
  }

  /* 3. PID y mixer: */
  float tau = 0.0f;
  float u[2] = {0.0f, 0.0f}; /* consignas DShot: u[0] = M1, u[1] = M3 */

  if (armado)
  {
    const float rolldot_f = filtro_actualizar(&filtro_rolldot, rolldot);
    tau = pid_actualizar(&pid, ref, roll, rolldot_f); /* N·m, ya saturado */
    mixer(tau, u);
    motors_set_all(u[0], 0.0f, u[1], 0.0f);
  }

  blackbox_muestrear(armado, roll, rolldot, ref, tau);

  /* 4. Telemetría: atenúa la vibración cercana a 100 Hz antes del submuestreo. */
  velocidades_tel[indice_velocidad_tel] = rolldot;
  indice_velocidad_tel = (indice_velocidad_tel + 1U) % MUESTRAS_VELOCIDAD_TEL;
  float suma_velocidades = 0.0f;
  for (unsigned int i = 0; i < MUESTRAS_VELOCIDAD_TEL; i++)
  {
    suma_velocidades += velocidades_tel[i];
  }
  tel = (control_tel_t){
    .t_ms = HAL_GetTick(),
    .roll = roll,
    .rolldot = suma_velocidades / MUESTRAS_VELOCIDAD_TEL,
    .roll_ref = ref,
    .tau_ref = tau,
    .u1 = u[0],
    .u3 = u[1],
    .armado = armado,
    .ganancias = ganancias,
  };
}

void control_onoff(int onoff)
{
  if (onoff == 0)
  {
    armado = false;
    motors_stop();
    return;
  }
  if (!armado)
  {
    pid_reiniciar(&pid);                                 /* integral a cero */
    filtro_reiniciar(&filtro_rolldot, estado_leer().p);  /* filtro sin salto */
    armado = true;                                       /* lo último: ya está todo listo */
  }
}

bool control_esta_armado(void)
{
  return armado;
}

void control_set_referencia(float ref)
{
  roll_ref = fminf(fmaxf(ref, -ROLL_REF_MAX), ROLL_REF_MAX);
}

void control_set_ganancias(control_ganancias_t g)
{
  /* Se recortan a un rango razonable y se dejan para el siguiente paso. */
  ganancias_nuevas = (control_ganancias_t){
    .kp = fminf(fmaxf(g.kp, 0.0f), KP_MAX),
    .ki = fminf(fmaxf(g.ki, 0.0f), KI_MAX),
    .kd = fminf(fmaxf(g.kd, 0.0f), KD_MAX),
    .beta = fminf(fmaxf(g.beta, 0.0f), 1.0f),
  };
  hay_ganancias_nuevas = true; /* lo último: control_paso() ya puede leerlas */
}

control_tel_t control_leer(void)
{
  __disable_irq();
  const control_tel_t copia = tel;
  __enable_irq();
  return copia;
}
