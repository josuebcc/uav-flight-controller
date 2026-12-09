/* SPDX-License-Identifier: GPL-2.0-or-later
 * ESC Bench - Copyright (C) 2026 sergegrin
 * This file is part of ESC Bench, licensed under the GNU GPL v2.0 or (at your option) any later version. See LICENSE.
 */
#include "dshot.h"
#include "dshot_board.h"
#include "timebase.h"
#include "stm32f4xx_hal.h"
#include <string.h>

#define TXDMA DMA2_Stream5
#define RXDMA DMA2_Stream1
#define DMA_CHSEL_6 (6U << DMA_SxCR_CHSEL_Pos)
#define TX_SLOTS 19U
#define RX_EDGES 32U
#define WINDOW_MAX_US 150U

static uint32_t tim_clk_hz;
static uint32_t ticks_per_us;

enum
{
    PH_IDLE,
    PH_TX,
    PH_RX,
    PH_DONE
};

static volatile uint8_t phase;
static uint32_t tx_buf[TX_SLOTS];
static volatile uint16_t rx_buf[RX_EDGES];
static volatile uint8_t rx_count;
static volatile bool result_pending;
static volatile uint32_t frame_t_us;
static volatile uint16_t frame_value;
static volatile bool frame_bidir;

static struct
{
    uint8_t rate_idx;
    uint16_t frame_hz;
    bool bidir;
    uint32_t bit_ticks, t0h, t1h, tel_bit_ticks, window_ticks;
} cfg;

static dshot_stats_t stats;
static volatile uint16_t throttle_value;
static volatile uint8_t cmd_code, cmd_left;
static volatile uint16_t cmd_gap_ms;
static volatile uint32_t cmd_lock_until;
static volatile bool cmd_locked;

void dshot_init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_TIM1_CLK_ENABLE();
    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_DMA2_CLK_ENABLE();

    tim_clk_hz = HAL_RCC_GetPCLK2Freq();
    if (RCC->CFGR & RCC_CFGR_PPRE2_2)
        tim_clk_hz *= 2U;
    ticks_per_us = tim_clk_hz / 1000000UL;

    GPIO_InitTypeDef g = {0};
    g.Pin = DSHOT_PIN;
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate = DSHOT_AF;
    HAL_GPIO_Init(DSHOT_GPIO, &g);

    TIM1->CR1 = 0;
    TIM1->PSC = 0;
    TIM1->CCER = 0;
    TIM1->BDTR = 0;
    TIM1->CCMR1 = TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1;
    TIM1->CCR1 = 0;
    TIM1->DIER = 0;

    HAL_NVIC_SetPriority(DMA2_Stream5_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(DMA2_Stream5_IRQn);
    HAL_NVIC_SetPriority(TIM1_UP_TIM10_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(TIM1_UP_TIM10_IRQn);
    HAL_NVIC_SetPriority(TIM2_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(TIM2_IRQn);

    TIM2->CR1 = 0;
    TIM2->PSC = (uint32_t)(HAL_RCC_GetPCLK1Freq() * 2U / 1000000U) - 1U;
    dshot_configure(1, 1000, true);
    TIM2->CNT = 0;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->SR = 0;
    TIM2->DIER = TIM_DIER_UIE;
    TIM2->CR1 = TIM_CR1_CEN;
}

uint16_t dshot_configure(uint8_t rate_idx, uint16_t frame_hz, bool bidir)
{
    static const uint16_t rates[4] = {1000, 2000, 4000, 8000};
    if (rate_idx > 2)
        rate_idx = 1;

    uint32_t bit = tim_clk_hz / (150000UL << rate_idx);
    uint32_t tel = bit * 4U / 5U;
    uint32_t tx_us = TX_SLOTS * bit / ticks_per_us;
    uint32_t reply_us = 21U * tel / ticks_per_us;
    uint32_t busy_us = bidir ? (tx_us + 30U + reply_us + 15U) : (tx_us + 15U);

    uint16_t hz = 1000;
    for (int i = 0; i < 4; i++)
    {
        if (rates[i] <= frame_hz && 1000000UL / rates[i] >= busy_us)
            hz = rates[i];
    }
    uint32_t period_us = 1000000UL / hz;
    uint32_t window_us = period_us - tx_us - 10U;
    if (window_us > WINDOW_MAX_US)
        window_us = WINDOW_MAX_US;

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    cfg.rate_idx = rate_idx;
    cfg.frame_hz = hz;
    cfg.bidir = bidir;
    cfg.bit_ticks = bit;
    cfg.t0h = bit * 7U / 20U;
    cfg.t1h = bit * 14U / 20U;
    cfg.tel_bit_ticks = tel;
    cfg.window_ticks = window_us * ticks_per_us;
    TIM2->ARR = period_us - 1U;
    if (TIM2->CNT >= TIM2->ARR)
        TIM2->CNT = 0;
    __set_PRIMASK(primask);
    return hz;
}

uint16_t dshot_frame_hz(void)
{
    return cfg.frame_hz;
}

void dshot_set_throttle(uint16_t value)
{
    throttle_value = value;
}

bool dshot_send_command(uint8_t cmd, uint8_t repeat, uint16_t gap_ms)
{
    if (dshot_command_busy())
        return false;
    cmd_code = cmd;
    cmd_gap_ms = gap_ms;
    cmd_left = repeat ? repeat : 1;
    return true;
}

bool dshot_command_busy(void)
{
    return cmd_left != 0 || cmd_locked;
}

const dshot_stats_t *dshot_stats(void)
{
    return &stats;
}

static void start_tx(void)
{
    TIM1->CR1 = TIM_CR1_URS;
    TIM1->DIER = 0;
    TIM1->CCER = 0;                                   /* CC1S needs CC1E=0 */
    TIM1->CCMR1 = TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1PE; /* idle until CEN, else bit 0 stretches */
    TIM1->CCER = TIM_CCER_CC1E | (cfg.bidir ? TIM_CCER_CC1P : 0U);
    TIM1->ARR = cfg.bit_ticks - 1U;
    TIM1->CCR1 = 0;
    TIM1->EGR = TIM_EGR_UG;
    TIM1->SR = 0;
    TIM1->BDTR = TIM_BDTR_MOE;

    TXDMA->CR &= ~DMA_SxCR_EN;
    while (TXDMA->CR & DMA_SxCR_EN)
    {
    }
    DMA2->HIFCR = DMA_HIFCR_CTCIF5 | DMA_HIFCR_CHTIF5 | DMA_HIFCR_CTEIF5 | DMA_HIFCR_CDMEIF5 | DMA_HIFCR_CFEIF5;
    TXDMA->PAR = (uint32_t)&TIM1->CCR1;
    TXDMA->M0AR = (uint32_t)&tx_buf[1];
    TXDMA->NDTR = TX_SLOTS - 1U;
    TXDMA->FCR = 0;
    TXDMA->CR = DMA_CHSEL_6 | DMA_SxCR_PL_1 | DMA_SxCR_MSIZE_1 | DMA_SxCR_PSIZE_1 | DMA_SxCR_MINC | DMA_SxCR_DIR_0 |
                DMA_SxCR_TCIE;
    TXDMA->CR |= DMA_SxCR_EN;

    TIM1->DIER = TIM_DIER_UDE;
    for (int i = 0; i < 16; i++)
        __NOP();
    if (TXDMA->NDTR != TX_SLOTS - 1U) /* stale DMA request: frame would shift */
    {
        TIM1->DIER = 0;
        TXDMA->CR &= ~DMA_SxCR_EN;
        return;
    }
    phase = PH_TX;
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    TIM1->CCMR1 = TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1PE;
    TIM1->CR1 = TIM_CR1_URS | TIM_CR1_CEN;
    TIM1->CCR1 = tx_buf[0]; /* after CEN: preload is compared while stopped */
    __set_PRIMASK(pm);
}

static void finish_rx(void)
{
    TIM1->DIER = 0;
    TIM1->CR1 &= ~TIM_CR1_CEN;
    RXDMA->CR &= ~DMA_SxCR_EN;
    rx_count = (uint8_t)(RX_EDGES - RXDMA->NDTR);
    phase = PH_DONE;
    result_pending = true;
}

void dshot_frame_isr(void)
{
    if (phase == PH_RX)
    {
        stats.overruns++;
        finish_rx();
    }
    if (phase == PH_TX)
    {
        stats.overruns++;
        return;
    }
    if (result_pending)
    {
        stats.dropped++;
        result_pending = false;
    }

    uint16_t value = throttle_value;
    bool telem = false;
    uint32_t now = micros();
    if (cmd_left)
    {
        value = cmd_code;
        telem = true;
        cmd_left--;
        if (cmd_left == 0 && cmd_gap_ms)
        {
            cmd_lock_until = now + (uint32_t)cmd_gap_ms * 1000U;
            cmd_locked = true;
        }
    }
    else if (cmd_locked)
    {
        if ((int32_t)(now - cmd_lock_until) >= 0)
            cmd_locked = false;
        value = 0;
    }

    frame_value = value;
    frame_bidir = cfg.bidir;
    frame_t_us = now;
    uint16_t f = dshot_build_frame(value, telem, cfg.bidir);
    for (int i = 0; i < 16; i++)
        tx_buf[i] = (f & (0x8000U >> i)) ? cfg.t1h : cfg.t0h;
    tx_buf[16] = 0;
    tx_buf[17] = 0;
    tx_buf[18] = 0;
    start_tx();
}

void dshot_tx_done_isr(void)
{
    TIM1->CCMR1 = TIM_CCMR1_OC1M_2;
    TXDMA->CR &= ~DMA_SxCR_EN;
    TIM1->DIER = 0;
    TIM1->CR1 &= ~TIM_CR1_CEN;
    stats.frames_sent++;

    if (!frame_bidir)
    {
        TIM1->CCR1 = 0;
        rx_count = 0;
        phase = PH_DONE;
        result_pending = true;
        return;
    }

    TIM1->CCER = 0;
    TIM1->BDTR = 0;
    TIM1->CCMR1 = TIM_CCMR1_CC1S_0 | TIM_CCMR1_IC1F_1;
    TIM1->CCER = TIM_CCER_CC1E | TIM_CCER_CC1P | TIM_CCER_CC1NP;
    TIM1->ARR = cfg.window_ticks;
    TIM1->CNT = 0;
    TIM1->SR = 0;

    RXDMA->CR &= ~DMA_SxCR_EN;
    while (RXDMA->CR & DMA_SxCR_EN)
    {
    }
    DMA2->LIFCR = DMA_LIFCR_CTCIF1 | DMA_LIFCR_CHTIF1 | DMA_LIFCR_CTEIF1 | DMA_LIFCR_CDMEIF1 | DMA_LIFCR_CFEIF1;
    RXDMA->PAR = (uint32_t)&TIM1->CCR1;
    RXDMA->M0AR = (uint32_t)rx_buf;
    RXDMA->NDTR = RX_EDGES;
    RXDMA->FCR = 0;
    RXDMA->CR = DMA_CHSEL_6 | DMA_SxCR_PL_1 | DMA_SxCR_MSIZE_0 | DMA_SxCR_PSIZE_0 | DMA_SxCR_MINC;
    RXDMA->CR |= DMA_SxCR_EN;

    phase = PH_RX;
    TIM1->DIER = TIM_DIER_CC1DE | TIM_DIER_UIE;
    TIM1->CR1 = TIM_CR1_CEN;
}

void dshot_rx_window_isr(void)
{
    if (phase == PH_RX)
        finish_rx();
}

bool dshot_poll(dshot_result_t *out)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (!result_pending)
    {
        __set_PRIMASK(primask);
        return false;
    }

    /* Copy the completed capture before TIM2 can start the next frame. */
    uint16_t edges[RX_EDGES];
    uint8_t n = rx_count;
    if (n > RX_EDGES)
        n = RX_EDGES;
    for (uint8_t i = 0; i < n; i++)
        edges[i] = rx_buf[i];
    uint32_t t = frame_t_us;
    uint16_t sent = frame_value;
    bool bidir = frame_bidir;
    result_pending = false;
    phase = PH_IDLE;
    __set_PRIMASK(primask);

    memset(out, 0, sizeof(*out));
    out->t_us = t;
    out->sent = sent;
    out->bidir = bidir;
    if (!bidir)
        return true;
    if (n == 0)
    {
        stats.telem_missing++;
        return true;
    }
    out->got_reply = true;
    out->latency_us = (uint16_t)(edges[0] / ticks_per_us);
    uint16_t v = dshot_gcr_decode(edges, n, cfg.tel_bit_ticks);
    if (v == DSHOT_DECODE_INVALID)
    {
        stats.telem_crc_err++;
        return true;
    }
    stats.telem_ok++;
    out->valid = true;
    dshot_interpret(v, &out->tel);
    return true;
}

void dshot_suspend(void)
{
    HAL_NVIC_DisableIRQ(TIM2_IRQn);
    HAL_NVIC_DisableIRQ(DMA2_Stream5_IRQn);
    HAL_NVIC_DisableIRQ(TIM1_UP_TIM10_IRQn);
    TIM2->CR1 &= ~TIM_CR1_CEN;
    TIM2->SR = 0;
    TIM1->DIER = 0;
    TIM1->CR1 &= ~TIM_CR1_CEN;
    TXDMA->CR &= ~DMA_SxCR_EN;
    RXDMA->CR &= ~DMA_SxCR_EN;
    TIM1->CCER = 0;
    TIM1->BDTR = 0;
    TIM1->SR = 0;
    DMA2->HIFCR = DMA_HIFCR_CTCIF5 | DMA_HIFCR_CHTIF5 | DMA_HIFCR_CTEIF5 | DMA_HIFCR_CDMEIF5 | DMA_HIFCR_CFEIF5;
    DMA2->LIFCR = DMA_LIFCR_CTCIF1 | DMA_LIFCR_CHTIF1 | DMA_LIFCR_CTEIF1 | DMA_LIFCR_CDMEIF1 | DMA_LIFCR_CFEIF1;
    phase = PH_IDLE;
    result_pending = false;
    cmd_left = 0;
    cmd_locked = false;

    GPIO_InitTypeDef g = {0};
    g.Pin = DSHOT_PIN;
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(DSHOT_GPIO, &g);
    NVIC_ClearPendingIRQ(TIM2_IRQn);
    NVIC_ClearPendingIRQ(DMA2_Stream5_IRQn);
    NVIC_ClearPendingIRQ(TIM1_UP_TIM10_IRQn);
}

void dshot_resume(void)
{
    GPIO_InitTypeDef g = {0};
    g.Pin = DSHOT_PIN;
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate = DSHOT_AF;
    HAL_GPIO_Init(DSHOT_GPIO, &g);
    phase = PH_IDLE;
    result_pending = false;
    TIM2->CNT = 0;
    TIM2->SR = 0;
    NVIC_ClearPendingIRQ(TIM2_IRQn);
    NVIC_ClearPendingIRQ(DMA2_Stream5_IRQn);
    NVIC_ClearPendingIRQ(TIM1_UP_TIM10_IRQn);
    HAL_NVIC_EnableIRQ(DMA2_Stream5_IRQn);
    HAL_NVIC_EnableIRQ(TIM1_UP_TIM10_IRQn);
    HAL_NVIC_EnableIRQ(TIM2_IRQn);
    TIM2->CR1 = TIM_CR1_CEN;
}
