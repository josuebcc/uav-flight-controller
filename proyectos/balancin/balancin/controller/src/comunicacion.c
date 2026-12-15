#include "comunicacion.h"
#include "control.h"
#include "estado.h"
#include "main.h"
#include "motors.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PERIODO_TEL_BT_MS 40U   /* TEL a 25 Hz: ~45 % de 115200 8E1 */
#define LIMITE_LATIDO_MS 500U
#define RAD_A_GRADOS 57.29577951f
#define GRADOS_A_RAD 0.0174532925f
#define MAX_ORDEN 64U
#define BT_CAPACIDAD 512U
/* A 115200 8E1 el DMA tarda unos 49 ms en llenar la cola de 512 B. */
#define LIMITE_COLA_BT_MS 20U
#define MAX_TEL 192U

static UART_HandleTypeDef *bluetooth;
static volatile uint8_t bt_cola[BT_CAPACIDAD];
static unsigned int bt_salida;
static uint32_t bt_ultima_lectura;
static volatile bool bt_error;
static char bt_orden[MAX_ORDEN + 1U];
static unsigned int bt_longitud;
static bool bt_descartar;
static char bt_tx[MAX_TEL];
static const char *bt_respuesta;
static uint32_t ultimo_tel, ultimo_latido;
static bool latido_recibido, armado_por_bt;
static uint32_t tel_tras_armar;
static bool armado_pendiente;
static bool dfu_pendiente;

static void iniciar_rx_bt(void)
{
    if (HAL_UART_Receive_DMA(bluetooth, (uint8_t *)bt_cola, BT_CAPACIDAD) == HAL_OK)
    {
        /* TC se mantiene: la HAL termina en esa interrupción el aborto tras un error de UART. */
        __HAL_DMA_DISABLE_IT(bluetooth->hdmarx, DMA_IT_HT);
        bt_salida = 0;
    }
}

void comunicacion_iniciar(UART_HandleTypeDef *uart)
{
    bluetooth = uart;
    ultimo_tel = bt_ultima_lectura = HAL_GetTick();
    iniciar_rx_bt();
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart == bluetooth)
    {
        bt_error = true;
    }
}

static bool enviar_bt(const char *datos, size_t longitud)
{
    if (bluetooth->gState != HAL_UART_STATE_READY)
    {
        return false;
    }
    memcpy(bt_tx, datos, longitud);
    /* La HAL modifica CR1 también en la ISR de recepción. */
    HAL_NVIC_DisableIRQ(USART3_IRQn);
    const HAL_StatusTypeDef resultado = HAL_UART_Transmit_IT(bluetooth, (uint8_t *)bt_tx,
                                                             (uint16_t)longitud);
    HAL_NVIC_EnableIRQ(USART3_IRQn);
    return resultado == HAL_OK;
}

static void parar(void)
{
    control_onoff(0);
    armado_por_bt = false;
    armado_pendiente = false;
    dfu_pendiente = false;
}

static bool bluetooth_vivo(uint32_t ahora)
{
    return latido_recibido && ahora - ultimo_latido < LIMITE_LATIDO_MS;
}

static bool armado_o_pendiente(void)
{
    const control_tel_t tel = control_leer();
    /* Una orden de armado puede adelantarse a la próxima muestra del control. */
    if (armado_pendiente && tel.t_ms != tel_tras_armar)
    {
        armado_pendiente = false;
    }
    return tel.armado || armado_pendiente;
}

static void procesar_orden(const char *orden)
{
    const char *espacios = " \t\r\n";
    orden += strspn(orden, espacios);
    char *fin;
    if (strncmp(orden, "dfu", 3) == 0 && orden[3 + strspn(orden + 3, espacios)] == '\0')
    {
        if (armado_o_pendiente())
        {
            bt_respuesta = "DFU ARMADO\r\n";
        }
        else
        {
            dfu_pendiente = true;
            bt_respuesta = "DFU OK\r\n";
        }
        return;
    }
    if (strcmp(orden, "hb") == 0)
    {
        ultimo_latido = HAL_GetTick();
        latido_recibido = true;
        return;
    }
    if (orden[0] == 'r')
    {
        const float grados = strtof(orden + 1, &fin);
        if (fin != orden + 1 && isfinite(grados) && fin[strspn(fin, espacios)] == '\0')
        {
            control_set_referencia(grados * GRADOS_A_RAD);
        }
        return;
    }
    if (orden[0] == 'k')
    {
        float valores[4];
        const char *p = orden + 1;
        for (unsigned int i = 0; i < 4U; ++i)
        {
            valores[i] = strtof(p, &fin);
            if (fin == p || !isfinite(valores[i]))
            {
                return;
            }
            p = fin;
        }
        if (p[strspn(p, espacios)] == '\0')
        {
            HAL_NVIC_DisableIRQ(GYRO_INT_EXTI_IRQn);
            control_set_ganancias((control_ganancias_t){valores[0], valores[1], valores[2], valores[3]});
            HAL_NVIC_EnableIRQ(GYRO_INT_EXTI_IRQn);
        }
        return;
    }
    const long valor = strtol(orden, &fin, 10);
    if (fin == orden || fin[strspn(fin, espacios)] != '\0')
    {
        return;
    }
    if (valor == 0)
    {
        parar();
    }
    else if (valor == 1 && !armado_o_pendiente())
    {
        if (!bluetooth_vivo(HAL_GetTick()))
        {
            bt_respuesta = "ARM SIN LATIDO\r\n";
            return;
        }
        armado_por_bt = true;
        control_onoff(1);
        tel_tras_armar = control_leer().t_ms;
        armado_pendiente = true;
    }
}

static unsigned int posicion_rx_bt(void)
{
    return (BT_CAPACIDAD - __HAL_DMA_GET_COUNTER(bluetooth->hdmarx)) % BT_CAPACIDAD;
}

static void recibir_bt(void)
{
    const uint32_t ahora = HAL_GetTick();
    if (bt_error || ahora - bt_ultima_lectura >= LIMITE_COLA_BT_MS)
    {
        HAL_NVIC_DisableIRQ(USART3_IRQn);
        HAL_NVIC_DisableIRQ(DMA1_Stream1_IRQn);
        bt_error = false;
        bt_salida = posicion_rx_bt();
        HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);
        HAL_NVIC_EnableIRQ(USART3_IRQn);
        bt_longitud = 0U;
        bt_descartar = true;
        latido_recibido = false;
        if (armado_por_bt)
        {
            parar();
        }
    }
    if (bluetooth->RxState == HAL_UART_STATE_READY && bluetooth->hdmarx->State == HAL_DMA_STATE_READY)
    {
        iniciar_rx_bt();
    }
    bt_ultima_lectura = ahora;
    const unsigned int entrada = posicion_rx_bt();
    while (bt_salida != entrada && !bt_error)
    {
        const uint8_t byte = bt_cola[bt_salida];
        __DMB();
        bt_salida = (bt_salida + 1U) % BT_CAPACIDAD;
        if (byte == '\r' || byte == '\n')
        {
            if (!bt_descartar && bt_longitud != 0U)
            {
                bt_orden[bt_longitud] = '\0';
                procesar_orden(bt_orden);
            }
            bt_longitud = 0;
            bt_descartar = false;
        }
        else if (!bt_descartar && bt_longitud < MAX_ORDEN &&
                 ((byte >= ' ' && byte <= '~') || byte == '\t'))
        {
            bt_orden[bt_longitud++] = (char)byte;
        }
        else
        {
            bt_descartar = true;
        }
    }
}

/* Telemetría TEL a 50 Hz únicamente por Bluetooth. */
static void telemetria(uint32_t ahora)
{
    if (ahora - ultimo_tel < PERIODO_TEL_BT_MS)
    {
        return;
    }
    ultimo_tel = ahora;
    if (bt_respuesta != NULL)
    {
        return;
    }
    const control_tel_t c = control_leer();
    const estado_t e = estado_leer();
    char linea[MAX_TEL];
    const int longitud = snprintf(linea, sizeof(linea),
        "TEL t=%lu arm=%d ang=(%.2f,%.2f,%.2f) vel=(%.2f,%.2f,%.2f) "
        "ref=%.2f tau=%.4f u=(%.0f,%.0f) rpm=(%.0f,%.0f,%.0f,%.0f) "
        "k=(%.4f,%.4f,%.4f,%.3f)\r\n",
        (unsigned long)c.t_ms, c.armado ? 1 : 0,
        e.roll * RAD_A_GRADOS, e.pitch * RAD_A_GRADOS, e.yaw * RAD_A_GRADOS,
        e.p * RAD_A_GRADOS, e.q * RAD_A_GRADOS, e.r * RAD_A_GRADOS,
        c.roll_ref * RAD_A_GRADOS, c.tau_ref, c.u1, c.u3,
        motors_rpm(1), motors_rpm(2), motors_rpm(3), motors_rpm(4),
        c.ganancias.kp, c.ganancias.ki, c.ganancias.kd, c.ganancias.beta);
    if (longitud <= 0 || (size_t)longitud >= MAX_TEL)
    {
        return;
    }
    (void)enviar_bt(linea, (size_t)longitud);
}

bool comunicacion_atender(void)
{
    const uint32_t ahora = HAL_GetTick();
    if (armado_por_bt && !bluetooth_vivo(ahora))
    {
        parar();
    }
    recibir_bt();
    if (bt_respuesta != NULL && enviar_bt(bt_respuesta, strlen(bt_respuesta)))
    {
        bt_respuesta = NULL;
    }
    if (dfu_pendiente)
    {
        /* Reinicia cuando "DFU OK" ha salido entera y el UART queda libre. */
        return bt_respuesta == NULL && bluetooth->gState == HAL_UART_STATE_READY;
    }
    telemetria(ahora);
    return false;
}
