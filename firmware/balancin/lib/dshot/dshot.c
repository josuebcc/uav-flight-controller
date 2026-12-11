/* SPDX-License-Identifier: GPL-2.0-or-later
 * ESC Bench - Copyright (C) 2026 sergegrin
 * This file is part of ESC Bench, licensed under the GNU GPL v2.0 or (at your option) any later version. See LICENSE.
 *
 * Modificado en 2026 para el balancín: de un motor (TIM1_CH1) a los cuatro de la GEPRCF405.
 * Cada timer de dshot_board.h es un grupo con su propia máquina de estados; TIM2 arranca
 * todos los grupos a la vez y los motores de un grupo comparten la base de tiempos.
 */
#include "dshot.h"
#include "dshot_board.h"
#include "timebase.h"
#include "stm32f4xx_hal.h"
#include <string.h>

#define TX_SLOTS 19U
#define RX_EDGES 32U
#define WINDOW_MAX_US 150U

/* Modo de un canal en CCMR1/CCMR2, en la posición del canal 1 (el canal 2 va 8 bits más arriba). */
#define MODO_REPOSO (TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1PE)                    /* forzado inactivo */
#define MODO_PWM (TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1PE)   /* PWM 1 con preload */
#define MODO_FIN TIM_CCMR1_OC1M_2                                          /* forzado inactivo */
#define MODO_CAPTURA (TIM_CCMR1_CC1S_0 | TIM_CCMR1_IC1F_1)                 /* entrada TI1, filtro */
#define MODO_INICIAL (TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1)

static uint32_t tim_clk_hz;
static uint32_t ticks_per_us;

enum
{
    PH_IDLE,
    PH_TX,
    PH_RX,
    PH_DONE
};

typedef struct
{
    volatile uint8_t phase;
    bool bidir; /* modo de la trama en curso */
    uint32_t tx_buf[TX_SLOTS * DSHOT_MAX_CANALES]; /* [slot][canal], en el orden de la ráfaga */
    volatile uint16_t rx_buf[DSHOT_MAX_CANALES][RX_EDGES];
} grupo_t;

typedef struct
{
    uint8_t grupo, idx; /* dónde está el motor en dshot_grupos_hw */
    volatile uint16_t throttle;
    volatile uint8_t cmd_code, cmd_left;
    volatile uint16_t cmd_gap_ms;
    volatile uint32_t cmd_lock_until;
    volatile bool cmd_locked;
    volatile bool result_pending;
    volatile uint8_t rx_count;
    volatile uint32_t frame_t_us;
    volatile uint16_t frame_value;
    volatile bool frame_bidir;
    dshot_stats_t stats;
} motor_t;

static struct
{
    uint8_t rate_idx;
    uint16_t frame_hz;
    bool bidir;
    uint32_t bit_ticks, t0h, t1h, tel_bit_ticks, window_ticks;
} cfg;

static grupo_t grupos[DSHOT_GRUPOS];
static motor_t motores[DSHOT_MOTORES];

static DMA_Stream_TypeDef *stream(uint8_t s)
{
    return (DMA_Stream_TypeDef *)(DMA2_Stream0_BASE + 0x18U * s);
}

/* Borra los cinco flags del stream s (LIFCR para 0-3, HIFCR para 4-7). */
static void dma_clear(uint8_t s)
{
    static const uint8_t shift[4] = {0U, 6U, 16U, 22U};
    uint32_t flags = 0x3DU << shift[s & 3U];
    if (s < 4U)
        DMA2->LIFCR = flags;
    else
        DMA2->HIFCR = flags;
}

static void dma_stop(uint8_t s)
{
    DMA_Stream_TypeDef *d = stream(s);
    d->CR &= ~DMA_SxCR_EN;
    while (d->CR & DMA_SxCR_EN)
    {
    }
    dma_clear(s);
}

static volatile uint32_t *ccr(TIM_TypeDef *t, uint8_t canal)
{
    return &t->CCR1 + (canal - 1U);
}

/* Pone el mismo modo en los canales del grupo; los demás canales del timer quedan a 0. */
static void set_modo(const dshot_grupo_hw_t *h, uint32_t modo)
{
    uint32_t ccmr[2] = {0U, 0U};
    for (uint8_t i = 0; i < h->n; i++)
    {
        uint8_t c = (uint8_t)(h->canal0 + i - 1U);
        ccmr[c >> 1] |= modo << ((c & 1U) * 8U);
    }
    h->tim->CCMR1 = ccmr[0];
    h->tim->CCMR2 = ccmr[1];
}

/* bits va en la posición del canal 1 de CCER (CC1E, CC1P, CC1NP). */
static uint32_t ccer(const dshot_grupo_hw_t *h, uint32_t bits)
{
    uint32_t v = 0U;
    for (uint8_t i = 0; i < h->n; i++)
        v |= bits << (4U * (h->canal0 + i - 1U));
    return v;
}

static void config_pines(bool timer)
{
    for (uint8_t m = 0; m < DSHOT_MOTORES; m++)
    {
        GPIO_InitTypeDef g = {0};
        g.Pin = dshot_pines[m].pin;
        g.Pull = GPIO_PULLUP;
        if (timer)
        {
            g.Mode = GPIO_MODE_AF_PP;
            g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
            g.Alternate = dshot_pines[m].af;
        }
        else
        {
            g.Mode = GPIO_MODE_INPUT;
        }
        HAL_GPIO_Init(dshot_pines[m].gpio, &g);
    }
}

static void irqs(bool activar)
{
    for (uint8_t gi = 0; gi < DSHOT_GRUPOS; gi++)
    {
        const dshot_grupo_hw_t *h = &dshot_grupos_hw[gi];
        NVIC_ClearPendingIRQ(h->tx_irq);
        NVIC_ClearPendingIRQ(h->up_irq);
        if (activar)
        {
            HAL_NVIC_EnableIRQ(h->tx_irq);
            HAL_NVIC_EnableIRQ(h->up_irq);
        }
    }
    NVIC_ClearPendingIRQ(TIM2_IRQn);
    if (activar)
        HAL_NVIC_EnableIRQ(TIM2_IRQn);
}

void dshot_init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_TIM1_CLK_ENABLE();
    __HAL_RCC_TIM8_CLK_ENABLE();
    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_DMA2_CLK_ENABLE();

    /* TIM1 y TIM8 están en APB2: misma frecuencia y mismos ticks por bit. */
    tim_clk_hz = HAL_RCC_GetPCLK2Freq();
    if (RCC->CFGR & RCC_CFGR_PPRE2_2)
        tim_clk_hz *= 2U;
    ticks_per_us = tim_clk_hz / 1000000UL;

    config_pines(true);

    for (uint8_t gi = 0; gi < DSHOT_GRUPOS; gi++)
    {
        const dshot_grupo_hw_t *h = &dshot_grupos_hw[gi];
        TIM_TypeDef *t = h->tim;
        t->CR1 = 0;
        t->PSC = 0;
        t->CCER = 0;
        t->BDTR = 0;
        set_modo(h, MODO_INICIAL);
        for (uint8_t i = 0; i < h->n; i++)
        {
            *ccr(t, (uint8_t)(h->canal0 + i)) = 0;
            motores[h->motor0 + i].grupo = gi;
            motores[h->motor0 + i].idx = i;
        }
        t->DIER = 0;

        HAL_NVIC_SetPriority(h->tx_irq, 0, 0);
        HAL_NVIC_SetPriority(h->up_irq, 0, 0);
    }
    HAL_NVIC_SetPriority(TIM2_IRQn, 1, 0);
    irqs(true);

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

    /* Los grupos transmiten y escuchan en paralelo: el tiempo ocupado es el de un motor. */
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

void dshot_set_throttle(uint8_t motor, uint16_t value)
{
    if (motor < DSHOT_MOTORES)
        motores[motor].throttle = value;
}

bool dshot_send_command(uint8_t motor, uint8_t cmd, uint8_t repeat, uint16_t gap_ms)
{
    if (motor >= DSHOT_MOTORES || dshot_command_busy(motor))
        return false;
    motor_t *m = &motores[motor];
    m->cmd_code = cmd;
    m->cmd_gap_ms = gap_ms;
    m->cmd_left = repeat ? repeat : 1;
    return true;
}

bool dshot_command_busy(uint8_t motor)
{
    if (motor >= DSHOT_MOTORES)
        return false;
    return motores[motor].cmd_left != 0 || motores[motor].cmd_locked;
}

const dshot_stats_t *dshot_stats(uint8_t motor)
{
    if (motor >= DSHOT_MOTORES)
        motor = 0;
    return &motores[motor].stats;
}

static void start_tx(uint8_t gi)
{
    const dshot_grupo_hw_t *h = &dshot_grupos_hw[gi];
    grupo_t *s = &grupos[gi];
    TIM_TypeDef *t = h->tim;
    const uint32_t n = h->n;
    const uint32_t ndtr = (TX_SLOTS - 1U) * n;

    t->CR1 = TIM_CR1_URS;
    t->DIER = 0;
    t->CCER = 0;               /* CCxS needs CCxE=0 */
    set_modo(h, MODO_REPOSO);  /* idle until CEN, else bit 0 stretches */
    t->CCER = ccer(h, TIM_CCER_CC1E | (s->bidir ? TIM_CCER_CC1P : 0U));
    t->ARR = cfg.bit_ticks - 1U;
    for (uint8_t i = 0; i < n; i++)
        *ccr(t, (uint8_t)(h->canal0 + i)) = 0;
    t->EGR = TIM_EGR_UG;
    t->SR = 0;
    t->BDTR = TIM_BDTR_MOE;
    /* Ráfaga: cada update escribe n palabras en DMAR, que van a CCR(canal0)..CCR(canal0+n-1). */
    uint32_t dba = (uint32_t)(ccr(t, h->canal0) - &t->CR1);
    t->DCR = ((n - 1U) << TIM_DCR_DBL_Pos) | (dba << TIM_DCR_DBA_Pos);

    DMA_Stream_TypeDef *d = stream(h->tx_stream);
    dma_stop(h->tx_stream);
    d->PAR = (uint32_t)&t->DMAR;
    d->M0AR = (uint32_t)&s->tx_buf[n];
    d->NDTR = ndtr;
    d->FCR = 0;
    d->CR = h->chsel | DMA_SxCR_PL_1 | DMA_SxCR_MSIZE_1 | DMA_SxCR_PSIZE_1 | DMA_SxCR_MINC | DMA_SxCR_DIR_0 |
            DMA_SxCR_TCIE;
    d->CR |= DMA_SxCR_EN;

    t->DIER = TIM_DIER_UDE;
    for (int i = 0; i < 16; i++)
        __NOP();
    if (d->NDTR != ndtr) /* stale DMA request: frame would shift */
    {
        t->DIER = 0;
        d->CR &= ~DMA_SxCR_EN;
        return;
    }
    s->phase = PH_TX;
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    set_modo(h, MODO_PWM);
    t->CR1 = TIM_CR1_URS | TIM_CR1_CEN;
    for (uint8_t i = 0; i < n; i++) /* after CEN: preload is compared while stopped */
        *ccr(t, (uint8_t)(h->canal0 + i)) = s->tx_buf[i];
    __set_PRIMASK(pm);
}

static void finish_rx(uint8_t gi)
{
    const dshot_grupo_hw_t *h = &dshot_grupos_hw[gi];
    h->tim->DIER = 0;
    h->tim->CR1 &= ~TIM_CR1_CEN;
    for (uint8_t i = 0; i < h->n; i++)
    {
        DMA_Stream_TypeDef *d = stream(h->rx_stream[i]);
        d->CR &= ~DMA_SxCR_EN;
        motor_t *m = &motores[h->motor0 + i];
        m->rx_count = (uint8_t)(RX_EDGES - d->NDTR);
        m->result_pending = true;
    }
    grupos[gi].phase = PH_DONE;
}

/* Elige el valor de la trama del motor (acelerador o comando) y lo guarda en el búfer del grupo. */
static void preparar_motor(motor_t *m, grupo_t *s, uint32_t n, uint32_t now)
{
    if (m->result_pending)
    {
        m->stats.dropped++;
        m->result_pending = false;
    }

    uint16_t value = m->throttle;
    bool telem = false;
    if (m->cmd_left)
    {
        value = m->cmd_code;
        telem = true;
        m->cmd_left--;
        if (m->cmd_left == 0 && m->cmd_gap_ms)
        {
            m->cmd_lock_until = now + (uint32_t)m->cmd_gap_ms * 1000U;
            m->cmd_locked = true;
        }
    }
    else if (m->cmd_locked)
    {
        if ((int32_t)(now - m->cmd_lock_until) >= 0)
            m->cmd_locked = false;
        value = 0;
    }

    m->frame_value = value;
    m->frame_bidir = cfg.bidir;
    m->frame_t_us = now;
    uint16_t f = dshot_build_frame(value, telem, cfg.bidir);
    for (uint32_t k = 0; k < 16U; k++)
        s->tx_buf[k * n + m->idx] = (f & (0x8000U >> k)) ? cfg.t1h : cfg.t0h;
    for (uint32_t k = 16U; k < TX_SLOTS; k++)
        s->tx_buf[k * n + m->idx] = 0;
}

void dshot_frame_isr(void)
{
    uint32_t now = micros();
    for (uint8_t gi = 0; gi < DSHOT_GRUPOS; gi++)
    {
        const dshot_grupo_hw_t *h = &dshot_grupos_hw[gi];
        grupo_t *s = &grupos[gi];
        if (s->phase == PH_RX)
        {
            for (uint8_t i = 0; i < h->n; i++)
                motores[h->motor0 + i].stats.overruns++;
            finish_rx(gi);
        }
        if (s->phase == PH_TX)
        {
            for (uint8_t i = 0; i < h->n; i++)
                motores[h->motor0 + i].stats.overruns++;
            continue;
        }

        for (uint8_t i = 0; i < h->n; i++)
            preparar_motor(&motores[h->motor0 + i], s, h->n, now);
        s->bidir = cfg.bidir;
        start_tx(gi);
    }
}

void dshot_tx_done_isr(uint8_t gi)
{
    if (gi >= DSHOT_GRUPOS)
        return;
    const dshot_grupo_hw_t *h = &dshot_grupos_hw[gi];
    grupo_t *s = &grupos[gi];
    TIM_TypeDef *t = h->tim;

    set_modo(h, MODO_FIN);
    stream(h->tx_stream)->CR &= ~DMA_SxCR_EN;
    t->DIER = 0;
    t->CR1 &= ~TIM_CR1_CEN;
    for (uint8_t i = 0; i < h->n; i++)
        motores[h->motor0 + i].stats.frames_sent++;

    if (!s->bidir)
    {
        for (uint8_t i = 0; i < h->n; i++)
        {
            *ccr(t, (uint8_t)(h->canal0 + i)) = 0;
            motores[h->motor0 + i].rx_count = 0;
            motores[h->motor0 + i].result_pending = true;
        }
        s->phase = PH_DONE;
        return;
    }

    t->CCER = 0;
    t->BDTR = 0;
    set_modo(h, MODO_CAPTURA);
    t->CCER = ccer(h, TIM_CCER_CC1E | TIM_CCER_CC1P | TIM_CCER_CC1NP); /* ambos flancos */
    t->ARR = cfg.window_ticks;
    t->CNT = 0;
    t->SR = 0;

    uint32_t dier = TIM_DIER_UIE;
    for (uint8_t i = 0; i < h->n; i++)
    {
        uint8_t canal = (uint8_t)(h->canal0 + i);
        DMA_Stream_TypeDef *d = stream(h->rx_stream[i]);
        dma_stop(h->rx_stream[i]);
        d->PAR = (uint32_t)ccr(t, canal);
        d->M0AR = (uint32_t)s->rx_buf[i];
        d->NDTR = RX_EDGES;
        d->FCR = 0;
        d->CR = h->chsel | DMA_SxCR_PL_1 | DMA_SxCR_MSIZE_0 | DMA_SxCR_PSIZE_0 | DMA_SxCR_MINC;
        d->CR |= DMA_SxCR_EN;
        dier |= TIM_DIER_CC1DE << (canal - 1U);
    }

    s->phase = PH_RX;
    t->DIER = dier;
    t->CR1 = TIM_CR1_CEN;
}

void dshot_rx_window_isr(uint8_t gi)
{
    if (gi < DSHOT_GRUPOS && grupos[gi].phase == PH_RX)
        finish_rx(gi);
}

bool dshot_poll(uint8_t motor, dshot_result_t *out)
{
    if (motor >= DSHOT_MOTORES)
        return false;
    motor_t *m = &motores[motor];
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (!m->result_pending)
    {
        __set_PRIMASK(primask);
        return false;
    }

    /* Copy the completed capture before TIM2 can start the next frame. */
    uint16_t edges[RX_EDGES];
    uint8_t n = m->rx_count;
    if (n > RX_EDGES)
        n = RX_EDGES;
    for (uint8_t i = 0; i < n; i++)
        edges[i] = grupos[m->grupo].rx_buf[m->idx][i];
    uint32_t t = m->frame_t_us;
    uint16_t sent = m->frame_value;
    bool bidir = m->frame_bidir;
    m->result_pending = false;
    __set_PRIMASK(primask);

    memset(out, 0, sizeof(*out));
    out->t_us = t;
    out->sent = sent;
    out->bidir = bidir;
    if (!bidir)
        return true;
    if (n == 0)
    {
        m->stats.telem_missing++;
        return true;
    }
    out->got_reply = true;
    out->latency_us = (uint16_t)(edges[0] / ticks_per_us);
    uint16_t v = dshot_gcr_decode(edges, n, cfg.tel_bit_ticks);
    if (v == DSHOT_DECODE_INVALID)
    {
        m->stats.telem_crc_err++;
        return true;
    }
    m->stats.telem_ok++;
    out->valid = true;
    dshot_interpret(v, &out->tel);
    return true;
}

void dshot_suspend(void)
{
    HAL_NVIC_DisableIRQ(TIM2_IRQn);
    for (uint8_t gi = 0; gi < DSHOT_GRUPOS; gi++)
    {
        HAL_NVIC_DisableIRQ(dshot_grupos_hw[gi].tx_irq);
        HAL_NVIC_DisableIRQ(dshot_grupos_hw[gi].up_irq);
    }
    TIM2->CR1 &= ~TIM_CR1_CEN;
    TIM2->SR = 0;
    for (uint8_t gi = 0; gi < DSHOT_GRUPOS; gi++)
    {
        const dshot_grupo_hw_t *h = &dshot_grupos_hw[gi];
        TIM_TypeDef *t = h->tim;
        t->DIER = 0;
        t->CR1 &= ~TIM_CR1_CEN;
        dma_stop(h->tx_stream);
        for (uint8_t i = 0; i < h->n; i++)
            dma_stop(h->rx_stream[i]);
        t->CCER = 0;
        t->BDTR = 0;
        t->SR = 0;
        grupos[gi].phase = PH_IDLE;
    }
    for (uint8_t m = 0; m < DSHOT_MOTORES; m++)
    {
        motores[m].result_pending = false;
        motores[m].cmd_left = 0;
        motores[m].cmd_locked = false;
    }
    config_pines(false);
    irqs(false);
}

void dshot_resume(void)
{
    config_pines(true);
    for (uint8_t gi = 0; gi < DSHOT_GRUPOS; gi++)
        grupos[gi].phase = PH_IDLE;
    for (uint8_t m = 0; m < DSHOT_MOTORES; m++)
        motores[m].result_pending = false;
    TIM2->CNT = 0;
    TIM2->SR = 0;
    irqs(true);
    TIM2->CR1 = TIM_CR1_CEN;
}
