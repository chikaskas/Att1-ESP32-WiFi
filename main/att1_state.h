/* Shared runtime state, command output queue and drop statistics. */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define ATT1_CMD_OUT_SIZE 4096u
#define ATT1_CMD_OUT_MASK (ATT1_CMD_OUT_SIZE - 1u)

/* Radio configuration (written by the command task, read by storage paths). */
extern volatile uint8_t  att1_active_channel;
extern volatile uint16_t att1_max_length;

/* Cumulative counters exposed by GET_STATS. */
extern volatile uint32_t att1_drops_cb;
extern volatile uint32_t att1_drops_cb_len;
extern volatile uint32_t att1_drops_cb_full;
extern volatile uint32_t att1_drops_cb_small;
extern volatile uint32_t att1_drops_cb_big;
extern volatile uint32_t att1_max_sig_len;
extern volatile uint32_t att1_big_2401_2500;
extern volatile uint32_t att1_big_2501_3000;
extern volatile uint32_t att1_big_gt3000;
extern volatile uint32_t att1_drops_fmt;
extern volatile uint32_t att1_drops_fmt_type3;
extern volatile uint32_t att1_drops_fmt_type3_v0;
extern volatile uint32_t att1_drops_fmt_badctrl;
extern volatile uint32_t att1_drops_fmt_trunc;
extern volatile uint32_t att1_drops_fmt_short;
extern volatile uint32_t att1_drops_rx_out;
extern volatile uint32_t att1_drops_cmd_out;

extern TaskHandle_t att1_formatter_task_handle;
extern TaskHandle_t att1_drain_task_handle;
extern TaskHandle_t att1_command_task_handle;

static inline void att1_stat_inc(volatile uint32_t *p)
{
    __atomic_fetch_add(p, 1u, __ATOMIC_RELAXED);
}

static inline void att1_stat_store_max(volatile uint32_t *p, uint32_t v)
{
    if (v > __atomic_load_n(p, __ATOMIC_RELAXED)) {
        __atomic_store_n(p, v, __ATOMIC_RELAXED);
    }
}

/* Command responses share the host link with RX messages and are drained
 * between complete RX messages. */
bool att1_cmd_out_write(const uint8_t *data, uint32_t len);
uint32_t att1_cmd_out_pending(void);
uint32_t att1_cmd_out_peek(uint8_t *dst, uint32_t max_len);
void att1_cmd_out_consume(uint32_t len);

/* Pending bytes across the active RX storage, command queue and host link. */
uint32_t att1_bytes_pending_serial_output(void);

void att1_notify_formatter(void);
void att1_notify_drain(void);
