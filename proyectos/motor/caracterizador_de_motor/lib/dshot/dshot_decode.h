/* SPDX-License-Identifier: GPL-2.0-or-later
 * ESC Bench - Copyright (C) 2026 sergegrin
 * This file is part of ESC Bench, licensed under the GNU GPL v2.0 or (at your option) any later version. See LICENSE.
 */
#ifndef DSHOT_DECODE_H
#define DSHOT_DECODE_H

#include <stdbool.h>
#include <stdint.h>

#define DSHOT_DECODE_INVALID 0xFFFFU

#define EDT_TEMPERATURE 0x02
#define EDT_VOLTAGE 0x04
#define EDT_CURRENT 0x06
#define EDT_DEBUG1 0x08
#define EDT_DEBUG2 0x0A
#define EDT_STRESS 0x0C
#define EDT_STATUS 0x0E

typedef struct
{
    bool edt;
    uint8_t edt_type;
    uint8_t edt_value;
    uint32_t erpm;
} dshot_tel_t;

uint16_t dshot_build_frame(uint16_t value, bool telemetry_bit, bool bidir);

uint16_t dshot_gcr_decode(const uint16_t *edges, uint8_t n, uint32_t bit_ticks);

void dshot_interpret(uint16_t payload12, dshot_tel_t *out);

#endif
