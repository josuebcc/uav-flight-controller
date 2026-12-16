#ifndef BLACKBOX_H
#define BLACKBOX_H

#include <stdbool.h>
#include <stdint.h>

#define BLACKBOX_TAM_MUESTRA_V1 16U
#define BLACKBOX_TAM_MUESTRA_V2 24U
#define BLACKBOX_TAM_MUESTRA_IMU 24U

typedef struct {
    const char *estado;
    uint32_t muestras;
    uint32_t perdidas;
    uint32_t crc;
    uint16_t tam_muestra;
    bool formato_imu;
    uint32_t corte_acel_hz;
} blackbox_estado_t;

typedef struct {
    float roll; /* rad */
    const float *giro_dps; /* tres ejes FRD */
    const float *acel_g;   /* tres ejes FRD */
    float rpm_m1, rpm_m3;
    float error_acc_deg;
    uint8_t flags_fusion;
} blackbox_medidas_t;

void blackbox_iniciar(void);
void blackbox_atender(void);
void blackbox_preparar(void);
void blackbox_empezar(uint32_t corte_acel_hz);
void blackbox_detener(void);
bool blackbox_ocupada(void);
blackbox_estado_t blackbox_estado(void);
uint16_t blackbox_leer(uint32_t offset, uint8_t *datos, uint16_t capacidad);
uint32_t blackbox_crc32(uint32_t anterior, const void *datos, uint16_t longitud);

/* La interrupción de la IMU solo deposita una muestra en RAM. */
void blackbox_muestrear(bool armado, const blackbox_medidas_t *medidas);

#endif
