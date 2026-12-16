#include "blackbox.h"
#include "blackbox_flash.h"
#include "stm32f4xx.h"
#include "timebase.h"
#include "stm32f4xx_hal.h"
#include <math.h>
#include <string.h>

#define MAX_MUESTRAS       80000U
#define TAM_COLA           1024U
#define BLOQUES_DATOS_V1   20U
#define BLOQUES_DATOS      30U
#define TAM_DATOS          (BLOQUES_DATOS * BLACKBOX_FLASH_BLOQUE)
/* La última unidad de borrado conserva la marca de propiedad durante la preparación. */
#define DIR_PROPIETARIO    (BLACKBOX_FLASH_CAPACIDAD - BLACKBOX_FLASH_BLOQUE)
#define DIR_PROPIETARIO_V2 (DIR_PROPIETARIO + BLACKBOX_FLASH_PAGINA)
#define DIR_CABECERA_V1    (DIR_PROPIETARIO - BLOQUES_DATOS_V1 * BLACKBOX_FLASH_BLOQUE)
#define DIR_CABECERA       (DIR_PROPIETARIO - TAM_DATOS)
#define MARCA_PROPIETARIO_V1 0x58424231U
#define MARCA_PROPIETARIO_V2 0x58424232U
#define MARCA_CAPTURA_V1   0x31474F4CU
#define MARCA_CAPTURA_V2   0x32474F4CU
#define MARCA_CAPTURA_IMU  0x31554D49U /* IMU1 */
#define BIT_ARMADO         (UINT32_C(1) << 31)
#define CENTESIMAS_GRADO   5729.577951f
#define BITS_ERROR_ACC     12U
#define MASCARA_ERROR_ACC  ((1U << BITS_ERROR_ACC) - 1U)

typedef struct {
    uint32_t tiempo_armado; /* microsegundos desde el inicio; bit 31 = armado */
    int16_t roll;          /* centésimas de grado */
    int16_t giro[3];       /* décimas de grado/s */
    int16_t acel[3];       /* milésimas de g */
    uint16_t rpm_m1;
    uint16_t rpm_m3;
    uint16_t fusion;       /* error en décimas de grado y 4 banderas */
} muestra_t;

typedef struct {
    uint32_t marca;
    uint32_t muestras;
    uint32_t perdidas;
    uint32_t crc;
    uint32_t corte_acel_hz; /* las cabeceras antiguas dejan esta palabra a 0xFFFFFFFF */
} cabecera_t;

typedef enum {
    SIN_FLASH, VACIA, COMPROBANDO, BORRANDO, MARCANDO, LISTA, GRABANDO,
    CERRANDO, CONFIRMANDO, GUARDADA, OCUPADA, ERROR_FLASH,
} estado_t;

typedef enum { SIN_RESERVA, RESERVA_V1, RESERVA_V2 } reserva_t;

_Static_assert(sizeof(muestra_t) == BLACKBOX_TAM_MUESTRA_IMU, "formato Blackbox IMU");
_Static_assert(sizeof(cabecera_t) == 20U, "cabecera Blackbox");
_Static_assert(MAX_MUESTRAS * sizeof(muestra_t) <= TAM_DATOS - BLACKBOX_FLASH_PAGINA,
               "la captura debe caber en la reserva");

static estado_t estado;
static reserva_t reserva;
static cabecera_t cabecera;
static muestra_t cola[TAM_COLA];
_Static_assert(sizeof(cola) % BLACKBOX_FLASH_PAGINA == 0, "la cola se drena por páginas");
static volatile uint32_t entrada; /* muestras encoladas */
static volatile uint32_t salida_bytes, perdidas;
static volatile bool capturando;
static bool visto_armado; /* solo la ISR durante la captura */
static uint32_t inicio_us;
static uint32_t direccion, fin_comprobacion;
static uint32_t inicio_operacion, espera_ms;
static uint8_t bloque[1024];
static const uint32_t propietario_v2[] = {MARCA_PROPIETARIO_V2, ~MARCA_PROPIETARIO_V2};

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

static bool leer_reserva(void)
{
    uint32_t marca[2];
    if (!blackbox_flash_leer(DIR_PROPIETARIO_V2, marca, sizeof(marca)))
    {
        return false;
    }
    if (memcmp(marca, propietario_v2, sizeof(marca)) == 0)
    {
        reserva = RESERVA_V2;
        return true;
    }
    if (!blackbox_flash_leer(DIR_PROPIETARIO, marca, sizeof(marca)))
    {
        return false;
    }
    reserva = marca[0] == MARCA_PROPIETARIO_V1 && marca[1] == ~MARCA_PROPIETARIO_V1
        ? RESERVA_V1 : SIN_RESERVA;
    return true;
}

void blackbox_iniciar(void)
{
    if (!blackbox_flash_iniciar() || !leer_reserva())
    {
        estado = SIN_FLASH;
        return;
    }
    if (reserva == SIN_RESERVA)
    {
        estado = VACIA;
        return;
    }
    const uint32_t dir_cabecera = reserva == RESERVA_V1 ? DIR_CABECERA_V1 : DIR_CABECERA;
    if (!blackbox_flash_leer(dir_cabecera, &cabecera, sizeof(cabecera)))
    {
        estado = ERROR_FLASH;
        return;
    }
    const bool marca_valida = reserva == RESERVA_V1 ? cabecera.marca == MARCA_CAPTURA_V1
        : cabecera.marca == MARCA_CAPTURA_V2 || cabecera.marca == MARCA_CAPTURA_IMU;
    estado = (marca_valida && cabecera.muestras > 0 &&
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
    if (!leer_reserva())
    {
        estado = ERROR_FLASH;
        return;
    }
    direccion = DIR_CABECERA;
    /* Al ampliar una reserva v1 se comprueban primero los bloques adicionales. */
    fin_comprobacion = reserva == RESERVA_V1 ? DIR_CABECERA_V1 : BLACKBOX_FLASH_CAPACIDAD;
    estado = reserva == RESERVA_V2 ? BORRANDO : COMPROBANDO;
}

void blackbox_empezar(uint32_t corte_acel_hz)
{
    if (estado != LISTA)
    {
        return;
    }
    entrada = salida_bytes = perdidas = 0;
    cabecera = (cabecera_t){.marca = MARCA_CAPTURA_IMU, .corte_acel_hz = corte_acel_hz};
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

static uint16_t cuantizar_rpm(float rpm)
{
    return (uint16_t)fminf(fmaxf(rpm + 0.5f, 0.0f), UINT16_MAX);
}

void blackbox_muestrear(bool armado, const blackbox_medidas_t *medidas)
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
    if (entrada * sizeof(muestra_t) - salida_bytes > sizeof(cola) - sizeof(muestra_t))
    {
        perdidas++;
    }
    else
    {
        const uint16_t error_acc = (uint16_t)fminf(fmaxf(roundf(medidas->error_acc_deg * 10.0f), 0.0f),
                                                  MASCARA_ERROR_ACC);
        cola[entrada % TAM_COLA] = (muestra_t){
            .tiempo_armado = tiempo | (armado ? BIT_ARMADO : 0U),
            .roll = cuantizar(medidas->roll * CENTESIMAS_GRADO),
            .giro = {cuantizar(medidas->giro_dps[0] * 10.0f),
                     cuantizar(medidas->giro_dps[1] * 10.0f),
                     cuantizar(medidas->giro_dps[2] * 10.0f)},
            .acel = {cuantizar(medidas->acel_g[0] * 1000.0f),
                     cuantizar(medidas->acel_g[1] * 1000.0f),
                     cuantizar(medidas->acel_g[2] * 1000.0f)},
            .rpm_m1 = cuantizar_rpm(medidas->rpm_m1),
            .rpm_m3 = cuantizar_rpm(medidas->rpm_m3),
            .fusion = (uint16_t)((medidas->flags_fusion << BITS_ERROR_ACC) | error_acc),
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
                estado = reserva == RESERVA_V2 ? ERROR_FLASH : OCUPADA;
                return;
            }
        }
        direccion += sizeof(bloque);
    }
    else if (reserva == RESERVA_V2)
    {
        estado = LISTA;
    }
    else
    {
        estado = MARCANDO;
        esperar_operacion(blackbox_flash_escribir(DIR_PROPIETARIO_V2, propietario_v2,
                                                  sizeof(propietario_v2)), 30U);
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
        fin_comprobacion = DIR_PROPIETARIO;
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
    const uint32_t pendientes = entrada * sizeof(muestra_t) - salida_bytes;
    if (pendientes >= BLACKBOX_FLASH_PAGINA || (pendientes > 0 && estado == CERRANDO))
    {
        const uint16_t longitud = pendientes < BLACKBOX_FLASH_PAGINA ? pendientes : BLACKBOX_FLASH_PAGINA;
        const uint8_t *bytes = (const uint8_t *)&cola;
        __DMB();
        /* Las páginas no cruzan el final de la cola. La última puede ser parcial. */
        memcpy(bloque, bytes + salida_bytes % sizeof(cola), longitud);
        const uint32_t destino = DIR_CABECERA + BLACKBOX_FLASH_PAGINA + salida_bytes;
        __DMB();
        salida_bytes += longitud;
        esperar_operacion(blackbox_flash_escribir(destino, bloque, longitud), 30U);
        cabecera.crc = blackbox_crc32(cabecera.crc, bloque, longitud);
    }
    else if (estado == CERRANDO)
    {
        cabecera.muestras = salida_bytes / sizeof(muestra_t);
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
        const bool borrar_reserva_v1 = reserva == RESERVA_V1;
        if (!leer_reserva() || reserva != RESERVA_V2)
        {
            estado = ERROR_FLASH;
            break;
        }
        direccion = borrar_reserva_v1 ? DIR_CABECERA_V1 : DIR_CABECERA;
        estado = borrar_reserva_v1 ? BORRANDO : LISTA;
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

static uint16_t tam_muestra_guardada(void)
{
    switch (cabecera.marca)
    {
    case MARCA_CAPTURA_V1: return BLACKBOX_TAM_MUESTRA_V1;
    case MARCA_CAPTURA_V2: return BLACKBOX_TAM_MUESTRA_V2;
    case MARCA_CAPTURA_IMU: return BLACKBOX_TAM_MUESTRA_IMU;
    default: return 0;
    }
}

blackbox_estado_t blackbox_estado(void)
{
    static const char *const estados[] = {
        "sin_flash", "vacia", "comprobando", "borrando", "marcando", "lista", "grabando",
        "cerrando", "confirmando", "guardada", "ocupada", "error_flash",
    };
    const bool guardada = estado == GUARDADA;
    const bool formato_imu = guardada && cabecera.marca == MARCA_CAPTURA_IMU;
    return (blackbox_estado_t){
        .estado = estados[estado],
        .muestras = guardada ? cabecera.muestras : 0,
        .perdidas = guardada ? cabecera.perdidas : 0,
        .crc = guardada ? cabecera.crc : 0,
        .tam_muestra = guardada ? tam_muestra_guardada() : 0,
        .formato_imu = formato_imu,
        .corte_acel_hz = formato_imu && cabecera.corte_acel_hz != UINT32_MAX ? cabecera.corte_acel_hz : 0,
    };
}

uint16_t blackbox_leer(uint32_t offset, uint8_t *datos, uint16_t capacidad)
{
    const bool legado = cabecera.marca == MARCA_CAPTURA_V1;
    const uint32_t tam_muestra = tam_muestra_guardada();
    const uint32_t dir_cabecera = legado ? DIR_CABECERA_V1 : DIR_CABECERA;
    const uint32_t total = cabecera.muestras * tam_muestra;
    if (estado != GUARDADA || offset >= total || offset % tam_muestra != 0 || capacidad == 0)
    {
        return 0;
    }
    const uint32_t restante = total - offset;
    const uint16_t longitud = restante < capacidad ? restante : capacidad;
    return blackbox_flash_leer(dir_cabecera + BLACKBOX_FLASH_PAGINA + offset, datos, longitud)
        ? longitud : 0;
}
