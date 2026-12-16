#ifndef BLACKBOX_FLASH_H
#define BLACKBOX_FLASH_H

#include <stdbool.h>
#include <stdint.h>

#define BLACKBOX_FLASH_PAGINA 256U
#define BLACKBOX_FLASH_BLOQUE 65536U
#define BLACKBOX_FLASH_CAPACIDAD (16U * 1024U * 1024U)

bool blackbox_flash_iniciar(void);
bool blackbox_flash_ocupada(bool *ocupada);
bool blackbox_flash_leer(uint32_t direccion, void *datos, uint16_t longitud);
/* Inician la operación y mantienen /CS alto mientras el chip trabaja. */
bool blackbox_flash_borrar(uint32_t direccion);
bool blackbox_flash_escribir(uint32_t direccion, const void *datos, uint16_t longitud);

#endif
