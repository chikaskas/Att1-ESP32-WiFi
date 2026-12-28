#include "att1_state.h"
#include "att1_protocol.h"
#include "att1_storage.h"
#include "att1_transport.h"

#include <string.h>

volatile uint8_t  att1_active_channel = 1;
volatile uint16_t att1_max_length     = 1500;

volatile uint32_t att1_drops_cb        = 0;
volatile uint32_t att1_drops_cb_len    = 0;
volatile uint32_t att1_drops_cb_full   = 0;
volatile uint32_t att1_drops_cb_small  = 0;
volatile uint32_t att1_drops_cb_big    = 0;
volatile uint32_t att1_max_sig_len     = 0;
volatile uint32_t att1_big_2401_2500   = 0;
volatile uint32_t att1_big_2501_3000   = 0;
volatile uint32_t att1_big_gt3000      = 0;
volatile uint32_t att1_drops_fmt       = 0;
volatile uint32_t att1_drops_fmt_type3     = 0;
volatile uint32_t att1_drops_fmt_type3_v0  = 0;
volatile uint32_t att1_drops_fmt_badctrl   = 0;
volatile uint32_t att1_drops_fmt_trunc     = 0;
volatile uint32_t att1_drops_fmt_short     = 0;
volatile uint32_t att1_drops_rx_out    = 0;
volatile uint32_t att1_drops_cmd_out   = 0;

TaskHandle_t att1_formatter_task_handle = NULL;
TaskHandle_t att1_drain_task_handle     = NULL;
TaskHandle_t att1_command_task_handle   = NULL;

_Static_assert((ATT1_CMD_OUT_SIZE & (ATT1_CMD_OUT_SIZE - 1u)) == 0,
               "command output ring must be a power of two");

static uint8_t cmd_out_buf[ATT1_CMD_OUT_SIZE];
static volatile uint32_t cmd_out_head = 0;
static volatile uint32_t cmd_out_tail = 0;

void att1_notify_formatter(void)
{
    TaskHandle_t h = att1_formatter_task_handle;
    if (h) xTaskNotifyGive(h);
}

void att1_notify_drain(void)
{
    TaskHandle_t h = att1_drain_task_handle;
    if (h) xTaskNotifyGive(h);
}

uint32_t att1_cmd_out_pending(void)
{
    uint32_t head = __atomic_load_n(&cmd_out_head, __ATOMIC_ACQUIRE);
    uint32_t tail = __atomic_load_n(&cmd_out_tail, __ATOMIC_ACQUIRE);
    return head - tail;
}

bool att1_cmd_out_write(const uint8_t *data, uint32_t len)
{
    uint32_t head = __atomic_load_n(&cmd_out_head, __ATOMIC_ACQUIRE);
    uint32_t tail = __atomic_load_n(&cmd_out_tail, __ATOMIC_RELAXED);
    if ((head - tail) + len > ATT1_CMD_OUT_SIZE) {
        att1_stat_inc(&att1_drops_cmd_out);
        return false;
    }
    uint32_t idx = head & ATT1_CMD_OUT_MASK;
    uint32_t first = ATT1_CMD_OUT_SIZE - idx;
    if (first > len) first = len;
    memcpy(cmd_out_buf + idx, data, first);
    if (len > first) memcpy(cmd_out_buf, data + first, len - first);
    __atomic_store_n(&cmd_out_head, head + len, __ATOMIC_RELEASE);
    att1_notify_drain();
    return true;
}

uint32_t att1_cmd_out_peek(uint8_t *dst, uint32_t max_len)
{
    uint32_t head = __atomic_load_n(&cmd_out_head, __ATOMIC_ACQUIRE);
    uint32_t tail = __atomic_load_n(&cmd_out_tail, __ATOMIC_ACQUIRE);
    uint32_t avail = head - tail;
    if (avail == 0) return 0;
    uint32_t n = avail > max_len ? max_len : avail;
    uint32_t idx = tail & ATT1_CMD_OUT_MASK;
    uint32_t first = ATT1_CMD_OUT_SIZE - idx;
    if (first > n) first = n;
    memcpy(dst, cmd_out_buf + idx, first);
    if (n > first) memcpy(dst + first, cmd_out_buf, n - first);
    return n;
}

void att1_cmd_out_consume(uint32_t len)
{
    uint32_t tail = __atomic_load_n(&cmd_out_tail, __ATOMIC_ACQUIRE);
    __atomic_store_n(&cmd_out_tail, tail + len, __ATOMIC_RELEASE);
}

uint32_t att1_bytes_pending_serial_output(void)
{
    return att1_storage_pending_bytes() + att1_cmd_out_pending() +
           att1_transport_pending_estimate();
}
