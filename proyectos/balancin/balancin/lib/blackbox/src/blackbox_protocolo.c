#include "blackbox_protocolo.h"
#include "blackbox.h"
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

bool blackbox_parsear_offset(const char *orden, uint32_t *offset)
{
    if (strncmp(orden, "read ", 5) != 0 || orden[5] < '0' || orden[5] > '9')
    {
        return false;
    }
    char *fin;
    errno = 0;
    const unsigned long valor = strtoul(orden + 5, &fin, 10);
    if (*fin != '\0' || errno == ERANGE || valor > UINT32_MAX)
    {
        return false;
    }
    *offset = (uint32_t)valor;
    return true;
}

uint16_t blackbox_formatear_estado(char *texto, uint16_t capacidad)
{
    const blackbox_estado_t bb = blackbox_estado();
    const int n = snprintf(texto, capacidad, "B STATUS %s %lu %lu %08lx\n",
        bb.estado, (unsigned long)bb.muestras, (unsigned long)bb.perdidas, (unsigned long)bb.crc);
    return n > 0 && n < capacidad ? (uint16_t)n : 0;
}

uint16_t blackbox_formatear_bloque(uint32_t offset, uint16_t bloque, char *respuesta,
                                  uint16_t capacidad)
{
    static const char alfabeto[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    static uint8_t bytes[BLACKBOX_BLOQUE_USB];
    static const char error[] = "B ERROR lectura\n";
    if (bloque > sizeof(bytes) || capacidad < BLACKBOX_TAM_RESPUESTA(bloque))
    {
        return 0;
    }

    const uint16_t longitud = blackbox_leer(offset, bytes, bloque);
    if (longitud == 0)
    {
        memcpy(respuesta, error, sizeof(error) - 1);
        return sizeof(error) - 1;
    }

    const int cabecera = snprintf(respuesta, capacidad, "\nB DATA %lu %08lx ",
        (unsigned long)offset, (unsigned long)blackbox_crc32(0, bytes, longitud));
    if (cabecera <= 0 || cabecera >= capacidad)
    {
        return 0;
    }
    char *salida = respuesta + cabecera;
    for (uint16_t i = 0; i < longitud; i += 3)
    {
        const uint8_t a = bytes[i];
        const uint8_t b = i + 1U < longitud ? bytes[i + 1U] : 0U;
        const uint8_t c = i + 2U < longitud ? bytes[i + 2U] : 0U;
        *salida++ = alfabeto[a >> 2];
        *salida++ = alfabeto[((a & 3U) << 4) | (b >> 4)];
        *salida++ = i + 1U < longitud ? alfabeto[((b & 15U) << 2) | (c >> 6)] : '=';
        *salida++ = i + 2U < longitud ? alfabeto[c & 63U] : '=';
    }
    *salida++ = '\n';
    return (uint16_t)(salida - respuesta);
}
