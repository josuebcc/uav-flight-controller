#include "telemetria.h"

#include "blackbox.h"
#include "control.h"
#include "stm32f4xx_hal.h"
#include <stdio.h>

#define RAD_A_GRADOS 57.29577951f

typedef struct {
  uint32_t t_ms;
  float roll, giro_filtrado, referencia;
} telemetria_paso_t;

static telemetria_paso_t ultimo_paso; /* la interrupción publica, el bucle principal lee */

void telemetria_muestrear(const estado_t *estado, bool armado, float giro_filtrado,
                         float referencia, float rpm_m1, float rpm_m3)
{
  ultimo_paso = (telemetria_paso_t){
    .t_ms = HAL_GetTick(),
    .roll = estado->roll,
    .giro_filtrado = giro_filtrado,
    .referencia = referencia,
  };

  const blackbox_medidas_t medidas = {
    .roll = estado->roll,
    .giro_dps = estado->giro_dps,
    .acel_g = estado->acel_g,
    .rpm_m1 = rpm_m1,
    .rpm_m3 = rpm_m3,
    .error_acc_deg = estado->error_acc_deg,
    .flags_fusion = estado->flags_fusion,
  };
  blackbox_muestrear(armado, &medidas);
}

/* La línea R usa ángulos en grados y giro en grados/s. */
int telemetria_formatear_bluetooth(char *texto, size_t capacidad)
{
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  const telemetria_paso_t paso = ultimo_paso;
  const bool armado = control_armado();
  __set_PRIMASK(primask);
  return snprintf(texto, capacidad, "R %lu %d %.3f %.3f %.2f\n",
    (unsigned long)paso.t_ms, armado ? 1 : 0,
    paso.roll * RAD_A_GRADOS, paso.giro_filtrado * RAD_A_GRADOS, paso.referencia * RAD_A_GRADOS);
}
