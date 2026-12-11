/* SPDX-License-Identifier: GPL-2.0-or-later
 * ESC Bench - Copyright (C) 2026 sergegrin
 * This file is part of ESC Bench, licensed under the GNU GPL v2.0 or (at your option) any later version. See LICENSE.
 *
 * Modificado en 2026 para el balancín: descripción de los cuatro motores de la GEPRCF405.
 * Solo lo incluye dshot.c.
 */
#ifndef DSHOT_BOARD_H
#define DSHOT_BOARD_H

#include "dshot.h"
#include "stm32f4xx_hal.h"

/* Pads M1..M4 de la GEPRCF405, según la configuración de Betaflight:
 * https://github.com/betaflight/config/blob/master/configs/GEPR/GEPRCF405/config.h */
typedef struct
{
    GPIO_TypeDef *gpio;
    uint16_t pin;
    uint8_t af;
} dshot_pin_t;

static const dshot_pin_t dshot_pines[DSHOT_MOTORES] = {
    {GPIOA, GPIO_PIN_8, GPIO_AF1_TIM1},  /* M1: TIM1_CH1 */
    {GPIOA, GPIO_PIN_9, GPIO_AF1_TIM1},  /* M2: TIM1_CH2 */
    {GPIOA, GPIO_PIN_10, GPIO_AF1_TIM1}, /* M3: TIM1_CH3 */
    {GPIOC, GPIO_PIN_8, GPIO_AF3_TIM8},  /* M4: TIM8_CH3 */
};

/* Un grupo es un timer con varios motores en canales consecutivos. Todos los motores de un
 * grupo transmiten a la vez: la DMA de update del timer escribe en ráfaga (DMAR) los CCR de
 * todos sus canales en cada bit. En bidireccional, cada canal captura la respuesta con su
 * propio stream de DMA.
 *
 * Streams de DMA2 (RM0090, tabla 43). Ninguno se repite:
 *   TIM1_UP  S5 ch6 | TIM1_CH1 S3 ch6 | TIM1_CH2 S2 ch6 | TIM1_CH3 S6 ch6
 *   TIM8_UP  S1 ch7 | TIM8_CH3 S4 ch7
 * TIM1_CH1 también está en S1 ch6, pero S1 lo ocupa TIM8_UP. */
#define DSHOT_GRUPOS 2U
#define DSHOT_MAX_CANALES 3U

typedef struct
{
    TIM_TypeDef *tim;
    IRQn_Type up_irq;          /* fin de la ventana de recepción */
    uint32_t chsel;            /* canal de DMA de todas las peticiones de este timer */
    uint8_t n;                 /* motores del grupo */
    uint8_t canal0;            /* canal del timer del primer motor (1..4) */
    uint8_t motor0;            /* índice del primer motor (0 = M1) */
    uint8_t tx_stream;         /* stream de DMA2 de la petición de update */
    IRQn_Type tx_irq;          /* fin de la transmisión */
    uint8_t rx_stream[DSHOT_MAX_CANALES]; /* stream de DMA2 de la captura de cada canal */
} dshot_grupo_hw_t;

static const dshot_grupo_hw_t dshot_grupos_hw[DSHOT_GRUPOS] = {
    {TIM1, TIM1_UP_TIM10_IRQn, 6U << DMA_SxCR_CHSEL_Pos, 3U, 1U, 0U, 5U, DMA2_Stream5_IRQn, {3U, 2U, 6U}},
    {TIM8, TIM8_UP_TIM13_IRQn, 7U << DMA_SxCR_CHSEL_Pos, 1U, 3U, 3U, 1U, DMA2_Stream1_IRQn, {4U}},
};

#endif
