#ifndef BLACKBOX_PROTOCOLO_H
#define BLACKBOX_PROTOCOLO_H

#include <stdbool.h>
#include <stdint.h>

#define BLACKBOX_BLOQUE_BLUETOOTH 768U
#define BLACKBOX_BLOQUE_USB       1440U
#define BLACKBOX_TAM_RESPUESTA(bloque) (64U + 4U * (((bloque) + 2U) / 3U))

bool blackbox_parsear_offset(const char *orden, uint32_t *offset);
uint16_t blackbox_formatear_estado(char *texto, uint16_t capacidad);
/* Se llama desde el bucle principal, que también atiende la flash. */
uint16_t blackbox_formatear_bloque(uint32_t offset, uint16_t bloque, char *respuesta,
                                  uint16_t capacidad);

#endif
