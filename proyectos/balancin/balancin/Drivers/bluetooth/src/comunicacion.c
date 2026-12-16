#include "comunicacion.h"
#include "blackbox.h"
#include "blackbox_protocolo.h"
#include "control.h"
#include "estado.h"
#include "main.h"
#include "motors.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PERIODO_TEL_MS 10U    /* línea T a 100 Hz: ~60 B, ~58 % de 115200 8E1 */
#define LIMITE_LATIDO_MS 500U /* sin "hb" durante este tiempo: se paran los motores */
#define RAD_A_GRADOS 57.29577951f
#define GRADOS_A_RAD 0.0174532925f
#define MAX_ORDEN 64U
#define COLA 256U             /* potencia de 2; ~22 ms de bytes seguidos a 115200 */
#define ERROR_RX 0xFFU        /* marca de error de UART en la cola: se descarta la línea */

static UART_HandleTypeDef *bluetooth;
static uint8_t byte_rx;                /* byte recibido por interrupción */
static volatile uint8_t cola[COLA];    /* la ISR escribe, el bucle principal lee */
static volatile unsigned int entrada;  /* bytes escritos por la ISR */
static volatile unsigned int salida;   /* bytes leídos por el bucle principal */
static char linea[MAX_ORDEN + 1U];     /* orden que se está juntando */
static unsigned int longitud;
static uint32_t ultimo_latido, ultimo_tel;
static const char *estado_blackbox_enviado;

static void enviar(const char *texto, int n);

static void enviar_estado_blackbox(void)
{
    const blackbox_estado_t bb = blackbox_estado();
    char texto[96];
    enviar(texto, blackbox_formatear_estado(texto, sizeof(texto)));
    estado_blackbox_enviado = bb.estado;
}

static void orden_blackbox(const char *orden)
{
    if (strcmp(orden, "prepare") == 0)
    {
        if (!control_leer().armado)
        {
            blackbox_preparar();
        }
    }
    else if (strcmp(orden, "start") == 0)
    {
        blackbox_empezar();
    }
    else if (strcmp(orden, "stop") == 0)
    {
        blackbox_detener();
    }
    else if (strcmp(orden, "status") != 0)
    {
        return;
    }
    enviar_estado_blackbox();
}

void comunicacion_iniciar(UART_HandleTypeDef *uart)
{
    bluetooth = uart;
    ultimo_tel = HAL_GetTick();
    ultimo_latido = ultimo_tel - LIMITE_LATIDO_MS; /* sin latido hasta recibir el primer "hb" */
    HAL_UART_Receive_IT(bluetooth, &byte_rx, 1);
}

/* Órdenes Bluetooth (una por línea):
 *   "hb"         latido del monitor.
 *   "1" / "0"    enciende / apaga el control.
 *   "r <grados>" referencia de roll.
 *   "bb ..."     preparar, iniciar, parar o consultar la Blackbox. */
static void procesar_orden(const char *orden)
{
    while (*orden == ' ' || *orden == '\t')
    {
        orden++;
    }
    if (strcmp(orden, "hb") == 0)
    {
        ultimo_latido = HAL_GetTick();
    }
    else if (strcmp(orden, "0") == 0)
    {
        control_onoff(0);
        blackbox_detener();
    }
    else if (strcmp(orden, "1") == 0)
    {
        if (HAL_GetTick() - ultimo_latido < LIMITE_LATIDO_MS)
        {
            control_onoff(1);
        }
    }
    else if (orden[0] == 'r')
    {
        char *fin;
        const float grados = strtof(orden + 1, &fin);
        while (*fin == ' ' || *fin == '\t')
        {
            fin++;
        }
        if (fin != orden + 1 && *fin == '\0')
        {
            control_set_referencia(grados * GRADOS_A_RAD);
        }
    }
    else if (strncmp(orden, "bb ", 3) == 0)
    {
        orden_blackbox(orden + 3);
    }
}

/* Interrupción de la USART3: solo guarda el byte. Las órdenes se procesan en el bucle
 * principal (strtof y snprintf no deben ejecutarse a la vez en ISR y bucle). */
static void guardar(uint8_t byte)
{
    if (entrada - salida < COLA)
    {
        cola[entrada % COLA] = byte;
        entrada++;
    }
    else
    {
        cola[(entrada - 1U) % COLA] = ERROR_RX; /* cola llena: se pierde la línea, no se corrompe */
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    /* Un byte con error de paridad o trama llega aquí antes que HAL_UART_ErrorCallback:
     * se guarda ya como error para que no cuente como fin de línea. */
    guardar(uart->ErrorCode == HAL_UART_ERROR_NONE ? byte_rx : ERROR_RX);
    HAL_UART_Receive_IT(uart, &byte_rx, 1);
}

/* Error de trama, paridad o desbordamiento: se marca la línea y se vuelve a escuchar.
 * Antes se borran los flags de error (lectura de SR y DR): un ORE que queda activo con
 * RXNE a 0 haría saltar esta interrupción sin fin y el bucle principal no volvería a correr. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    __HAL_UART_CLEAR_OREFLAG(uart);
    guardar(ERROR_RX);
    HAL_UART_Receive_IT(uart, &byte_rx, 1);
}

/* Junta los bytes de la cola en líneas y procesa cada una. Un error de UART, un NUL
 * de sincronización del monitor o una línea demasiado larga invalidan la orden. */
static void recibir(void)
{
    while (salida != entrada)
    {
        const uint8_t byte = cola[salida % COLA];
        salida++;
        if (byte == '\r' || byte == '\n')
        {
            if (longitud > 0U && longitud < MAX_ORDEN)
            {
                linea[longitud] = '\0';
                procesar_orden(linea);
            }
            longitud = 0U;
        }
        else if (byte == ERROR_RX || byte == '\0')
        {
            longitud = MAX_ORDEN;
        }
        else if (longitud < MAX_ORDEN)
        {
            linea[longitud++] = (char)byte;
        }
    }
}

static void enviar(const char *texto, int n)
{
    if (n > 0 && n < 96)
    {
        HAL_UART_Transmit(bluetooth, (const uint8_t *)texto, (uint16_t)n, 20U);
    }
}

/* Bucle principal: órdenes recibidas, failsafe del enlace y telemetría.
 *   "T <t ms> <arm> <roll> <pitch> <yaw> <p> <ref> <tau> <rpm M1> <rpm M3>"
 *     cada PERIODO_TEL_MS; ángulos en °, p en °/s, tau en N·m.
 * El envío de una línea T bloquea ~6 ms; el control no se entera porque corre en la
 * interrupción del giróscopo. */
void comunicacion_atender(void)
{
    recibir();
    const uint32_t ahora = HAL_GetTick();
    if (ahora - ultimo_latido >= LIMITE_LATIDO_MS && control_leer().armado)
    {
        control_onoff(0); /* enlace Bluetooth caído */
        blackbox_detener();
    }
    if (blackbox_estado().estado != estado_blackbox_enviado)
    {
        enviar_estado_blackbox();
    }
    if (ahora - ultimo_tel < PERIODO_TEL_MS)
    {
        return;
    }
    ultimo_tel = ahora;

    const control_tel_t c = control_leer();
    const estado_t e = estado_leer();
    const float rpm_m1 = motors_rpm_telemetria(1);
    const float rpm_m3 = motors_rpm_telemetria(3);
    char texto[96];
    enviar(texto, snprintf(texto, sizeof(texto), "T %lu %d %.2f %.2f %.2f %.2f %.2f %.4f %.0f %.0f\n",
        (unsigned long)c.t_ms, c.armado ? 1 : 0,
        c.roll * RAD_A_GRADOS, e.pitch * RAD_A_GRADOS, e.yaw * RAD_A_GRADOS, c.rolldot * RAD_A_GRADOS,
        c.roll_ref * RAD_A_GRADOS, c.tau_ref, rpm_m1, rpm_m3));
}
