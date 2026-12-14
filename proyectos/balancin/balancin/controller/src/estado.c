/**
 * @file  estado.c
 * @brief Estimador de estado.
 *
 * Lee la IMU ICM-42688-P, calcula la orientación con x-io Fusion y guarda el
 * estado: ángulos respecto al mundo (roll, pitch, yaw) y velocidades de giro
 * alrededor de los ejes del cuerpo (p, q, r).
 */

/* Includes ------------------------------------------------------------------*/
#include "estado.h"

#include "Fusion.h"      /* orientación (AHRS) y corrección del bias del giroscopio */
#include "icm-42688.h"   /* driver de la IMU */
#include "spi_driver.h"  /* lectura y escritura por SPI3 que usa el driver */
#include "stm32f4xx.h"   /* __disable_irq() y __enable_irq() */

/* Configuración de la IMU ---------------------------------------------------*/
/* Ejes del cuerpo FRD (como Quan Quan): X hacia la flecha, Y a la derecha, Z abajo.
 * La IMU está girada 180° en Z (Betaflight: CW180_DEG): x = -x_sensor, y = +y_sensor,
 * z = -z_sensor. */
#define IMU_ALINEACION FusionRemapAlignmentNXPYNZ

/* IMU y Fusion --------------------------------------------------------------*/
static icm42688_t imu;               /* sensor: funciones de bus y WHO_AM_I */
static FusionAhrs imu_ahrs;          /* filtro de orientación de Fusion */
static FusionBias imu_gyro_bias;     /* desvío del giroscopio en reposo */
static icm42688_scaled_t imu_medida; /* última muestra leída, en g y °/s */

/* Estado --------------------------------------------------------------------*/
static estado_t estado; /* último estado; se copia con las interrupciones desactivadas */

/* Funciones internas --------------------------------------------------------*/

/* Configura Fusion partiendo de sus valores por defecto. */
static void iniciar_actitud(void)
{
  /* Filtro de orientación (AHRS): */
  FusionAhrsSettings settings = fusionAhrsDefaultSettings;
  settings.convention = FusionConventionNed;         /* tierra NED, cuerpo FRD */
  settings.sampleRate = ICM42688_ODR_HZ;             /* Hz */
  settings.gyroscopeRange = ICM42688_GYRO_RANGE_DPS; /* °/s */
  settings.accelerationRejection = 10.0f;            /* grados */
  settings.rejectionTimeout = 5.0f;                  /* segundos */
  FusionAhrsInitialise(&imu_ahrs);
  FusionAhrsSetSettings(&imu_ahrs, &settings);

  /* Desvío (bias) del giroscopio: */
  FusionBiasSettings bias_settings = fusionBiasDefaultSettings;
  bias_settings.sampleRate = settings.sampleRate;    /* Hz */
  FusionBiasInitialise(&imu_gyro_bias);
  FusionBiasSetSettings(&imu_gyro_bias, &bias_settings);
}

/* Actualiza Fusion con la última muestra. Devuelve el giroscopio sin bias. */
static FusionVector actualizar_actitud(void)
{
  /* Muestra en el formato de Fusion: */
  const FusionVector acelerometro_sensor = {.axis = {  /* g */
    imu_medida.accel_g[0], imu_medida.accel_g[1], imu_medida.accel_g[2],
  }};
  const FusionVector giroscopio_sensor = {.axis = {    /* °/s */
    imu_medida.gyro_dps[0], imu_medida.gyro_dps[1], imu_medida.gyro_dps[2],
  }};

  /* De ejes del sensor a ejes de la placa: */
  const FusionVector acelerometro = FusionRemap(acelerometro_sensor, IMU_ALINEACION);
  const FusionVector giroscopio = FusionRemap(giroscopio_sensor, IMU_ALINEACION);

  /* Bias y orientación (periodo fijo, 1 / ICM42688_ODR_HZ): */
  const FusionVector giroscopio_corregido = FusionBiasUpdate(&imu_gyro_bias, giroscopio);
  FusionAhrsUpdateNoMagnetometer(&imu_ahrs, giroscopio_corregido, acelerometro);
  return giroscopio_corregido;
}

/* Funciones públicas --------------------------------------------------------*/

/* Arranca la IMU y Fusion. Devuelve el código del driver (0 = bien). */
int estado_init(void)
{
  /* Bus SPI3 para el driver: */
  imu.bus.read = spi_read_wrapper;
  imu.bus.write = spi_write_wrapper;

  const int resultado = icm42688_init(&imu); /* bloquea ~0,1 s */
  iniciar_actitud();
  (void)icm42688_enable_data_ready_int(&imu); /* desde aquí, GYRO_INT a 1 kHz */
  return resultado;
}

/* Llamar desde la interrupción de dato listo de la IMU. */
void estado_actualizar(void)
{
  (void)icm42688_read_scaled(&imu, &imu_medida);

  const FusionVector giroscopio = actualizar_actitud();
  const FusionEuler euler = FusionQuaternionToEuler(FusionAhrsGetQuaternion(&imu_ahrs));
  const estado_t nuevo = {
    .roll = FusionDegreesToRadians(euler.angle.roll),
    .pitch = FusionDegreesToRadians(euler.angle.pitch),
    .yaw = FusionDegreesToRadians(euler.angle.yaw),
    .p = FusionDegreesToRadians(giroscopio.axis.x),
    .q = FusionDegreesToRadians(giroscopio.axis.y),
    .r = FusionDegreesToRadians(giroscopio.axis.z),
  };

  __disable_irq();
  estado = nuevo;
  __enable_irq();
}

estado_t estado_leer(void)
{
  __disable_irq();
  const estado_t copia = estado;
  __enable_irq();
  return copia;
}
