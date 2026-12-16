#include "blackbox.h"
#include "blackbox_flash.h"
#include "stm32f4xx.h"
#include "timebase.h"
#include "stm32f4xx_hal.h"
#include <math.h>
#include <string.h>

#define MAX_MUESTRAS       80000U
#define TAM_COLA           1024U
#define BLOQUES_DATOS      20U
#define TAM_DATOS          (BLOQUES_DATOS * BLACKBOX_FLASH_BLOQUE)
/* La última unidad de borrado conserva la marca de propiedad durante la preparación. */
#define DIR_PROPIETARIO    (BLACKBOX_FLASH_CAPACIDAD - BLACKBOX_FLASH_BLOQUE)
#define DIR_CABECERA       (DIR_PROPIETARIO - TAM_DATOS)
#define DIR_MUESTRAS       (DIR_CABECERA + BLACKBOX_FLASH_PAGINA)
#define MARCA_PROPIETARIO  0x58424231U
#define MARCA_CAPTURA      0x31474F4CU
#define BIT_ARMADO         (UINT32_C(1) << 31)
#define CENTESIMAS_GRADO   5729.577951f

typedef struct {
    uint32_t tiempo_armado; /* microsegundos desde el inicio; bit 31 = armado */
    int16_t roll;          /* centésimas de grado */
    int16_t p;             /* décimas de grado/s */
    int16_t referencia;    /* centésimas de grado */
    int16_t par;           /* 0,1 mN·m */
    uint16_t rpm_m1;
    uint16_t rpm_m3;
} muestra_t;

typedef struct {
    uint32_t marca;
    uint32_t muestras;
    uint32_t perdidas;
    uint32_t crc;
} cabecera_t;

typedef enum {
    SIN_FLASH, VACIA, COMPROBANDO, BORRANDO, MARCANDO, LISTA, GRABANDO,
    CERRANDO, CONFIRMANDO, GUARDADA, OCUPADA, ERROR_FLASH,
} estado_t;

_Static_assert(sizeof(muestra_t) == 16U, "formato Blackbox v1");
_Static_assert(sizeof(cabecera_t) == 16U, "cabecera Blackbox v1");
_Static_assert(MAX_MUESTRAS * sizeof(muestra_t) <= TAM_DATOS - BLACKBOX_FLASH_PAGINA,
               "la captura debe caber en la reserva");
#define MUESTRAS_POR_PAGINA (BLACKBOX_FLASH_PAGINA / sizeof(muestra_t))

static estado_t estado;
static cabecera_t cabecera;
static muestra_t cola[TAM_COLA];
static volatile uint32_t entrada, salida, perdidas;
static volatile bool capturando;
static bool visto_armado; /* solo la ISR durante la captura */
static uint32_t inicio_us;
static volatile uint32_t rpm; /* M1 y M3 en una sola escritura de 32 bits */
static uint32_t direccion, fin_comprobacion;
static uint32_t inicio_operacion, espera_ms;
static uint8_t bloque[1024];
static const uint32_t propietario[] = {MARCA_PROPIETARIO, ~MARCA_PROPIETARIO};

uint32_t blackbox_crc32(uint32_t anterior, const void *datos, uint16_t longitud)
{
    const uint8_t *bytes = datos;
    uint32_t crc = ~anterior;
    for (uint16_t i = 0; i < longitud; i++)
    {
        crc ^= bytes[i];
        for (unsigned int bit = 0; bit < 8; bit++)
        {
            crc = (crc >> 1) ^ (0xEDB88320U & (0U - (crc & 1U)));
        }
    }
    return ~crc;
}

static bool leer_propietario(bool *es_nuestro)
{
    uint32_t marca[2] = {0};
    const bool recibido = blackbox_flash_leer(DIR_PROPIETARIO, marca, sizeof(marca));
    *es_nuestro = recibido && memcmp(marca, propietario, sizeof(marca)) == 0;
    return recibido;
}

void blackbox_iniciar(void)
{
    bool es_nuestro;
    if (!blackbox_flash_iniciar() || !leer_propietario(&es_nuestro))
    {
        estado = SIN_FLASH;
        return;
    }
    if (!es_nuestro)
    {
        estado = VACIA;
        return;
    }
    if (!blackbox_flash_leer(DIR_CABECERA, &cabecera, sizeof(cabecera)))
    {
        estado = ERROR_FLASH;
        return;
    }
    estado = (cabecera.marca == MARCA_CAPTURA && cabecera.muestras > 0 &&
              cabecera.muestras <= MAX_MUESTRAS) ? GUARDADA : VACIA;
}

static void esperar_operacion(bool orden_aceptada, uint32_t limite_ms)
{
    if (orden_aceptada)
    {
        inicio_operacion = HAL_GetTick();
        espera_ms = limite_ms;
    }
    else
    {
        estado = ERROR_FLASH;
        capturando = false;
    }
}

bool blackbox_ocupada(void)
{
    return estado == COMPROBANDO || estado == BORRANDO || estado == MARCANDO ||
           estado == GRABANDO || estado == CERRANDO || estado == CONFIRMANDO;
}

void blackbox_preparar(void)
{
    if (blackbox_ocupada() || estado == LISTA)
    {
        return;
    }
    if (estado == SIN_FLASH)
    {
        blackbox_iniciar();
        if (estado == SIN_FLASH)
        {
            return;
        }
    }
    bool es_nuestro;
    if (!leer_propietario(&es_nuestro))
    {
        estado = ERROR_FLASH;
        return;
    }
    direccion = DIR_CABECERA;
    fin_comprobacion = es_nuestro ? DIR_PROPIETARIO : BLACKBOX_FLASH_CAPACIDAD;
    estado = es_nuestro ? BORRANDO : COMPROBANDO;
}

void blackbox_empezar(void)
{
    if (estado != LISTA)
    {
        return;
    }
    entrada = salida = perdidas = 0;
    cabecera = (cabecera_t){.marca = MARCA_CAPTURA};
    visto_armado = false;
    inicio_us = micros();
    estado = GRABANDO;
    __DMB();
    capturando = true;
}

void blackbox_detener(void)
{
    capturando = false;
}

static int16_t cuantizar(float valor)
{
    return (int16_t)fminf(fmaxf(roundf(valor), INT16_MIN), INT16_MAX);
}

void blackbox_actualizar_rpm(float m1, float m3)
{
    const uint16_t rpm1 = (uint16_t)fminf(m1 + 0.5f, UINT16_MAX);
    const uint16_t rpm3 = (uint16_t)fminf(m3 + 0.5f, UINT16_MAX);
    rpm = ((uint32_t)rpm3 << 16) | rpm1;
}

void blackbox_muestrear(bool armado, float roll, float p, float referencia, float par)
{
    if (!capturando)
    {
        return;
    }
    const uint32_t tiempo = micros() - inicio_us;
    if (tiempo >= MAX_MUESTRAS * 1000U || entrada >= MAX_MUESTRAS)
    {
        capturando = false;
        return;
    }
    if (entrada - salida == TAM_COLA)
    {
        perdidas++;
    }
    else
    {
        const uint32_t velocidades = rpm;
        cola[entrada % TAM_COLA] = (muestra_t){
            .tiempo_armado = tiempo | (armado ? BIT_ARMADO : 0U),
            .roll = cuantizar(roll * CENTESIMAS_GRADO),
            .p = cuantizar(p * (CENTESIMAS_GRADO / 10.0f)),
            .referencia = cuantizar(referencia * CENTESIMAS_GRADO),
            .par = cuantizar(par * 10000.0f),
            .rpm_m1 = (uint16_t)velocidades,
            .rpm_m3 = (uint16_t)(velocidades >> 16),
        };
        __DMB();
        entrada++;
    }
    if (!armado && visto_armado)
    {
        capturando = false;
    }
    visto_armado |= armado;
}

static void comprobar_reserva(void)
{
    if (direccion < fin_comprobacion)
    {
        if (!blackbox_flash_leer(direccion, bloque, sizeof(bloque)))
        {
            estado = ERROR_FLASH;
            return;
        }
        for (unsigned int i = 0; i < sizeof(bloque); i++)
        {
            if (bloque[i] != 0xFFU)
            {
                estado = fin_comprobacion == DIR_PROPIETARIO ? ERROR_FLASH : OCUPADA;
                return;
            }
        }
        direccion += sizeof(bloque);
    }
    else if (fin_comprobacion == DIR_PROPIETARIO)
    {
        estado = LISTA;
    }
    else
    {
        estado = MARCANDO;
        esperar_operacion(blackbox_flash_escribir(DIR_PROPIETARIO, propietario,
                                                  sizeof(propietario)), 30U);
    }
}

static void borrar_reserva(void)
{
    if (direccion < DIR_PROPIETARIO)
    {
        esperar_operacion(blackbox_flash_borrar(direccion), 2500U);
        direccion += BLACKBOX_FLASH_BLOQUE;
    }
    else
    {
        direccion = DIR_CABECERA;
        estado = COMPROBANDO;
    }
}

static void guardar_muestras(void)
{
    if (micros() - inicio_us >= MAX_MUESTRAS * 1000U)
    {
        capturando = false;
    }
    estado = capturando ? GRABANDO : CERRANDO;
    const uint32_t pendientes = entrada - salida;
    if (pendientes >= MUESTRAS_POR_PAGINA || (pendientes > 0 && estado == CERRANDO))
    {
        const uint32_t n = pendientes < MUESTRAS_POR_PAGINA ? pendientes : MUESTRAS_POR_PAGINA;
        const uint16_t longitud = n * sizeof(muestra_t);
        __DMB();
        /* Las páginas completas dividen la cola. Solo se escribe una página parcial al final. */
        memcpy(bloque, &cola[salida % TAM_COLA], longitud);
        const uint32_t destino = DIR_MUESTRAS + salida * sizeof(muestra_t);
        __DMB();
        salida += n;
        esperar_operacion(blackbox_flash_escribir(destino, bloque, longitud), 30U);
        cabecera.crc = blackbox_crc32(cabecera.crc, bloque, longitud);
    }
    else if (estado == CERRANDO)
    {
        cabecera.muestras = salida;
        cabecera.perdidas = perdidas;
        estado = CONFIRMANDO;
        esperar_operacion(blackbox_flash_escribir(DIR_CABECERA, &cabecera, sizeof(cabecera)), 30U);
    }
}

void blackbox_atender(void)
{
    if (espera_ms != 0)
    {
        bool ocupada;
        if (!blackbox_flash_ocupada(&ocupada) ||
            (ocupada && HAL_GetTick() - inicio_operacion >= espera_ms))
        {
            capturando = false;
            estado = ERROR_FLASH;
            espera_ms = 0;
            return;
        }
        if (ocupada)
        {
            return;
        }
        espera_ms = 0;
    }

    switch (estado)
    {
    case COMPROBANDO:
        comprobar_reserva();
        break;
    case BORRANDO:
        borrar_reserva();
        break;
    case MARCANDO:
    {
        bool es_nuestro;
        estado = leer_propietario(&es_nuestro) && es_nuestro ? LISTA : ERROR_FLASH;
        break;
    }
    case GRABANDO:
    case CERRANDO:
        guardar_muestras();
        break;
    case CONFIRMANDO:
    {
        cabecera_t leida = {0};
        const bool confirmada = blackbox_flash_leer(DIR_CABECERA, &leida, sizeof(leida)) &&
                               memcmp(&cabecera, &leida, sizeof(leida)) == 0;
        if (confirmada)
        {
            estado = cabecera.muestras != 0 ? GUARDADA : VACIA;
        }
        else
        {
            estado = ERROR_FLASH;
        }
        break;
    }
    default:
        break;
    }
}

blackbox_estado_t blackbox_estado(void)
{
    static const char *const estados[] = {
        "sin_flash", "vacia", "comprobando", "borrando", "marcando", "lista", "grabando",
        "cerrando", "confirmando", "guardada", "ocupada", "error_flash",
    };
    const bool guardada = estado == GUARDADA;
    return (blackbox_estado_t){
        .estado = estados[estado],
        .muestras = guardada ? cabecera.muestras : 0,
        .perdidas = guardada ? cabecera.perdidas : 0,
        .crc = guardada ? cabecera.crc : 0,
    };
}

uint16_t blackbox_leer(uint32_t offset, uint8_t *datos, uint16_t capacidad)
{
    const uint32_t total = cabecera.muestras * sizeof(muestra_t);
    if (estado != GUARDADA || offset >= total || offset % sizeof(muestra_t) != 0 || capacidad == 0)
    {
        return 0;
    }
    const uint32_t restante = total - offset;
    const uint16_t longitud = restante < capacidad ? restante : capacidad;
    return blackbox_flash_leer(DIR_MUESTRAS + offset, datos, longitud) ? longitud : 0;
}
