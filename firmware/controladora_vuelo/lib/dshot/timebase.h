/* SPDX-License-Identifier: GPL-2.0-or-later
 * ESC Bench - Copyright (C) 2026 sergegrin
 * This file is part of ESC Bench, licensed under the GNU GPL v2.0 or (at your option) any later version. See LICENSE.
 */
#ifndef TIMEBASE_H
#define TIMEBASE_H

#include <stdint.h>

void timebase_init(void);

#if defined(MCU_FAMILY_F1)
uint32_t micros(void);
void timebase_isr(void);
#else
#include "stm32f4xx.h"
static inline uint32_t micros(void)
{
    return TIM5->CNT;
}
#endif

static inline uint32_t millis(void)
{
    return micros() / 1000U;
}

#endif
