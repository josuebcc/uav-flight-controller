#ifndef BLACKBOX_H
#define BLACKBOX_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    const char *estado;
    uint32_t muestras;
    uint32_t perdidas;
    uint32_t crc;
} blackbox_estado_t;

void blackbox_iniciar(void);
void blackbox_atender(void);
void blackbox_preparar(void);
void blackbox_empezar(void);
void blackbox_detener(void);
bool blackbox_ocupada(void);
blackbox_estado_t blackbox_estado(void);
uint16_t blackbox_leer(uint32_t offset, uint8_t *datos, uint16_t capacidad);
uint32_t blackbox_crc32(uint32_t anterior, const void *datos, uint16_t longitud);

/* La interrupción de la IMU solo deposita una muestra en RAM. */
void blackbox_muestrear(bool armado, float roll, float p, float referencia, float par);
/* Último valor válido a la frecuencia de la telemetría normal. */
void blackbox_actualizar_rpm(float m1, float m3);

#endif
