/* SPDX-License-Identifier: GPL-2.0-or-later
 * ESC Bench - Copyright (C) 2026 sergegrin
 * This file is part of ESC Bench, licensed under the GNU GPL v2.0 or (at your option) any later version. See LICENSE.
 */
#include "dshot_decode.h"
#include <string.h>

uint16_t dshot_build_frame(uint16_t value, bool telemetry_bit, bool bidir)
{
    uint16_t packet = (uint16_t)((value << 1) | (telemetry_bit ? 1U : 0U));
    uint16_t crc = (uint16_t)((packet ^ (packet >> 4) ^ (packet >> 8)) & 0x0FU);
    if (bidir)
        crc = (uint16_t)((~crc) & 0x0FU);
    return (uint16_t)((packet << 4) | crc);
}

#define GCR_BAD 0xFFU

static const uint8_t gcr_table[32] = {GCR_BAD, GCR_BAD, GCR_BAD, GCR_BAD, GCR_BAD, GCR_BAD, GCR_BAD, GCR_BAD,
                                      GCR_BAD, 9,       10,      11,      GCR_BAD, 13,      14,      15,
                                      GCR_BAD, GCR_BAD, 2,       3,       GCR_BAD, 5,       6,       7,
                                      GCR_BAD, 0,       8,       1,       GCR_BAD, 4,       12,      GCR_BAD};

uint16_t dshot_gcr_decode(const uint16_t *edges, uint8_t n, uint32_t bit_ticks)
{
    if (n < 2 || bit_ticks == 0)
        return DSHOT_DECODE_INVALID;
    uint32_t value = 0;
    int bits = 0;
    uint16_t prev = edges[0];
    for (uint8_t i = 1; i <= n; i++)
    {
        int len;
        if (i < n)
        {
            if (bits >= 21)
                break;
            uint16_t diff = (uint16_t)(edges[i] - prev);
            len = (int)((diff + bit_ticks / 2U) / bit_ticks);
            if (len < 1)
                len = 1;
            prev = edges[i];
        }
        else
        {
            len = 21 - bits;
        }
        if (len <= 0)
            continue;
        if (bits + len > 21)
            return DSHOT_DECODE_INVALID;
        value <<= len;
        value |= 1U << (len - 1);
        bits += len;
    }
    if (bits != 21)
        return DSHOT_DECODE_INVALID;

    uint32_t decoded = 0;
    for (int i = 3; i >= 0; i--)
    {
        uint8_t nibble = gcr_table[(value >> (5 * i)) & 0x1FU];
        if (nibble == GCR_BAD)
            return DSHOT_DECODE_INVALID;
        decoded = (decoded << 4) | nibble;
    }

    uint32_t csum = decoded;
    csum ^= csum >> 8;
    csum ^= csum >> 4;
    if ((csum & 0x0F) != 0x0F)
        return DSHOT_DECODE_INVALID;
    return (uint16_t)(decoded >> 4);
}

void dshot_interpret(uint16_t v, dshot_tel_t *out)
{
    memset(out, 0, sizeof(*out));
    uint8_t type = (uint8_t)(v >> 8);
    if ((v & 0x100U) == 0 && type != 0) /* EDT frame */
    {
        out->edt = true;
        out->edt_type = type;
        out->edt_value = (uint8_t)(v & 0xFFU);
        return;
    }
    if (v == 0x0FFFU) /* no rotation */
    {
        out->erpm = 0;
        return;
    }
    uint32_t period_us = (uint32_t)(v & 0x1FFU) << (v >> 9);
    out->erpm = period_us ? (60000000UL / period_us) : 0;
}
