/* SPDX-License-Identifier: GPL-2.0-or-later
 * ESC Bench - Copyright (C) 2026 sergegrin
 * This file is part of ESC Bench, licensed under the GNU GPL v2.0 or (at your option) any later version. See LICENSE.
 */
#ifndef DSHOT_H
#define DSHOT_H

#include <stdbool.h>
#include <stdint.h>
#include "dshot_decode.h"

typedef struct
{
    uint32_t t_us;
    uint16_t sent;
    bool bidir;
    bool got_reply;
    bool valid;
    dshot_tel_t tel;
    uint16_t latency_us;
} dshot_result_t;

typedef struct
{
    uint32_t frames_sent;
    uint32_t telem_ok;
    uint32_t telem_crc_err;
    uint32_t telem_missing;
    uint32_t overruns;
    uint32_t dropped;
} dshot_stats_t;

void dshot_init(void);
uint16_t dshot_configure(uint8_t rate_idx, uint16_t frame_hz, bool bidir);
uint16_t dshot_frame_hz(void);
void dshot_set_throttle(uint16_t value);
bool dshot_send_command(uint8_t cmd, uint8_t repeat, uint16_t gap_ms);
bool dshot_command_busy(void);
bool dshot_poll(dshot_result_t *out);
const dshot_stats_t *dshot_stats(void);
void dshot_suspend(void);
void dshot_resume(void);

void dshot_frame_isr(void);
void dshot_tx_done_isr(void);
void dshot_rx_window_isr(void);
void dshot_dma_isr(void);

#endif
