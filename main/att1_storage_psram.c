/* External-PSRAM storage path: internal rx_in pool + large PSRAM rx_out ring.
 *
 * The path is selected at boot only when PSRAM is present and a safe allocation
 * succeeds; otherwise att1_storage.c uses the internal-SRAM backend.
 */
#include "att1_storage.h"
#include "att1_protocol.h"
#include "att1_state.h"
#include "att1_transport.h"

#include "soc/soc_caps.h"
#include "sdkconfig.h"

#if defined(SOC_SPIRAM_SUPPORTED) && SOC_SPIRAM_SUPPORTED && \
    defined(CONFIG_SPIRAM) && CONFIG_SPIRAM

#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <stdlib.h>
#include <string.h>

#define RX_IN_SIZE        32768u
#define RX_IN_MASK        (RX_IN_SIZE - 1u)
#define RX_REC_HDR_SIZE   12u
#define RX_OUT_MIN_SIZE   (64u * 1024u)
#define RX_OUT_MSG_MAX    (21u + 1500u)

#ifndef CONFIG_ATT1_PSRAM_RING_MAX_KB
#define CONFIG_ATT1_PSRAM_RING_MAX_KB 2048
#endif

_Static_assert((RX_IN_SIZE & (RX_IN_SIZE - 1u)) == 0,
               "PSRAM rx_in size must be a power of two");

typedef struct {
    uint32_t frame_number;
    uint16_t true_len;      /* original frame length (FCS stripped) */
    uint16_t stored_len;    /* payload bytes actually stored after header */
    int8_t   rssi;
    uint8_t  rate;
    uint8_t  channel;
    uint8_t  flags;         /* body-complete flag */
} psram_meta_t;

_Static_assert(sizeof(psram_meta_t) == RX_REC_HDR_SIZE,
               "PSRAM RX metadata layout mismatch");

static uint8_t *rx_in_buf = NULL;
static volatile uint32_t rx_in_head = 0;
static volatile uint32_t rx_in_tail = 0;

static uint8_t *rx_out_buf = NULL;
static uint32_t rx_out_size = 0;
static uint32_t rx_out_mask = 0;
static volatile uint32_t rx_out_head = 0;
static volatile uint32_t rx_out_tail = 0;

static void rx_rec_hdr_encode(uint8_t out[RX_REC_HDR_SIZE],
                              const psram_meta_t *m)
{
    att1_put_le32(out + 0, m->frame_number);
    att1_put_le16(out + 4, m->true_len);
    att1_put_le16(out + 6, m->stored_len);
    out[8]  = (uint8_t)m->rssi;
    out[9]  = m->rate;
    out[10] = m->channel;
    out[11] = m->flags;
}

static void rx_rec_hdr_decode(const uint8_t in[RX_REC_HDR_SIZE],
                              psram_meta_t *m)
{
    m->frame_number = att1_get_le32(in + 0);
    m->true_len     = att1_get_le16(in + 4);
    m->stored_len   = att1_get_le16(in + 6);
    m->rssi         = (int8_t)in[8];
    m->rate         = in[9];
    m->channel      = in[10];
    m->flags        = in[11];
}

static void rx_in_write(uint32_t pos, const uint8_t *src, uint32_t len)
{
    uint32_t idx = pos & RX_IN_MASK;
    uint32_t first = RX_IN_SIZE - idx;
    if (first > len) first = len;
    memcpy(rx_in_buf + idx, src, first);
    if (len > first) memcpy(rx_in_buf, src + first, len - first);
}

static void rx_in_read(uint32_t pos, uint8_t *dst, uint32_t len)
{
    uint32_t idx = pos & RX_IN_MASK;
    uint32_t first = RX_IN_SIZE - idx;
    if (first > len) first = len;
    memcpy(dst, rx_in_buf + idx, first);
    if (len > first) memcpy(dst + first, rx_in_buf, len - first);
}

static uint32_t rx_in_crc32(uint32_t pos, uint32_t len)
{
    uint32_t idx = pos & RX_IN_MASK;
    uint32_t first = RX_IN_SIZE - idx;
    if (first > len) first = len;
    uint32_t crc = att1_crc32_update(0, rx_in_buf + idx, first);
    if (len > first) crc = att1_crc32_update(crc, rx_in_buf, len - first);
    return crc;
}

static void rx_out_store(uint32_t pos, const uint8_t *src, uint32_t len)
{
    uint32_t idx = pos & rx_out_mask;
    uint32_t first = rx_out_size - idx;
    if (first > len) first = len;
    memcpy(rx_out_buf + idx, src, first);
    if (len > first) memcpy(rx_out_buf, src + first, len - first);
}

static void rx_out_copy_from_rx_in(uint32_t dst_pos, uint32_t src_pos,
                                   uint32_t len)
{
    uint32_t idx = src_pos & RX_IN_MASK;
    uint32_t first = RX_IN_SIZE - idx;
    if (first > len) first = len;
    rx_out_store(dst_pos, rx_in_buf + idx, first);
    if (len > first) rx_out_store(dst_pos + first, rx_in_buf, len - first);
}

static bool rx_out_reserve(uint32_t total, uint32_t *head_out)
{
    uint32_t head = __atomic_load_n(&rx_out_head, __ATOMIC_ACQUIRE);
    uint32_t tail = __atomic_load_n(&rx_out_tail, __ATOMIC_ACQUIRE);
    if ((head - tail) + total > rx_out_size) return false;
    *head_out = head;
    return true;
}

static uint8_t rx_out_byte_at(uint32_t pos)
{
    return rx_out_buf[pos & rx_out_mask];
}

static uint32_t rx_out_message_len(uint32_t pos, uint32_t avail)
{
    if (avail < 13) return 0;
    if (rx_out_byte_at(pos) != ATT1_MSG_START) return 0;
    uint8_t b1 = rx_out_byte_at(pos + 1);
    uint8_t b2 = rx_out_byte_at(pos + 2);
    uint16_t field = (uint16_t)rx_out_byte_at(pos + 11) |
                     ((uint16_t)rx_out_byte_at(pos + 12) << 8);
    if (b1 == ATT1_OP_RX && b2 == 0x53) {          /* RX_SHORT */
        if (field > 1500) return 0;
        return 21u + field;
    }
    if (b1 == ATT1_OP_RX && b2 == 0x4C) {          /* RX_LONG */
        if (field > 64) return 0;
        return 23u + field;
    }
    return 0;
}

static bool psram_init(void)
{
#if defined(CONFIG_SPIRAM) && CONFIG_SPIRAM
    if (heap_caps_get_total_size(MALLOC_CAP_SPIRAM) == 0) return false;

    uint32_t max_size = (uint32_t)CONFIG_ATT1_PSRAM_RING_MAX_KB * 1024u;
    uint32_t size = 1u;
    while ((size << 1) <= max_size) size <<= 1;

    rx_in_buf = heap_caps_malloc(RX_IN_SIZE,
                                 MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (rx_in_buf == NULL) return false;

    while (size >= RX_OUT_MIN_SIZE) {
        rx_out_buf = heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (rx_out_buf != NULL) {
            rx_out_size = size;
            rx_out_mask = size - 1u;
            rx_in_head = 0;
            rx_in_tail = 0;
            rx_out_head = 0;
            rx_out_tail = 0;
            return true;
        }
        size >>= 1;
    }
    free(rx_in_buf);
    rx_in_buf = NULL;
#endif
    return false;
}

static void psram_enqueue(uint32_t frame_number, const uint8_t *payload,
                          uint16_t true_len, uint16_t stored_len,
                          bool body_complete, int8_t rssi, uint8_t rate,
                          uint8_t channel)
{
    uint32_t rec_size = (RX_REC_HDR_SIZE + (uint32_t)stored_len + 3u) & ~3u;

    uint32_t head = __atomic_load_n(&rx_in_head, __ATOMIC_ACQUIRE);
    uint32_t tail = __atomic_load_n(&rx_in_tail, __ATOMIC_ACQUIRE);
    if ((head - tail) + rec_size > RX_IN_SIZE) {
        att1_stat_inc(&att1_drops_cb_full);
        att1_stat_inc(&att1_drops_cb);
        return;
    }

    psram_meta_t rec = {
        .frame_number = frame_number,
        .true_len     = true_len,
        .stored_len   = stored_len,
        .rssi         = rssi,
        .rate         = rate,
        .channel      = channel,
        .flags        = body_complete ? ATT1_RX_REC_FLAG_BODY_COMPLETE : 0,
    };
    uint8_t rh[RX_REC_HDR_SIZE];
    rx_rec_hdr_encode(rh, &rec);

    rx_in_write(head, rh, RX_REC_HDR_SIZE);
    rx_in_write(head + RX_REC_HDR_SIZE, payload, stored_len);
    __atomic_store_n(&rx_in_head, head + rec_size, __ATOMIC_RELEASE);
    att1_notify_formatter();
}

static bool emit_rx_short(const psram_meta_t *rec, uint32_t payload_pos,
                          uint32_t crc, uint32_t bq)
{
    uint32_t total = 21u + rec->true_len;
    uint32_t head;
    if (!rx_out_reserve(total, &head)) return false;

    uint8_t hdr[16];
    att1_build_rx_header(hdr, 0x53, rec->frame_number, crc, rec->true_len,
                         rec->rssi, rec->rate, rec->channel);
    uint8_t trl[5];
    att1_build_rx_short_trailer(trl, bq);

    rx_out_store(head, hdr, sizeof(hdr));
    rx_out_copy_from_rx_in(head + sizeof(hdr), payload_pos, rec->true_len);
    rx_out_store(head + sizeof(hdr) + rec->true_len, trl, sizeof(trl));
    __atomic_store_n(&rx_out_head, head + total, __ATOMIC_RELEASE);
    return true;
}

static bool emit_rx_long(const psram_meta_t *rec, uint32_t hcrc,
                         uint16_t hlen, const uint8_t *header,
                         uint16_t blen, uint32_t bq)
{
    uint32_t total = 23u + hlen;
    uint32_t head;
    if (!rx_out_reserve(total, &head)) return false;

    uint8_t hdr[16];
    att1_build_rx_header(hdr, 0x4C, rec->frame_number, hcrc, hlen,
                         rec->rssi, rec->rate, rec->channel);
    uint8_t trl[7];
    att1_build_rx_long_trailer(trl, blen, bq);

    rx_out_store(head, hdr, sizeof(hdr));
    rx_out_store(head + sizeof(hdr), header, hlen);
    rx_out_store(head + sizeof(hdr) + hlen, trl, sizeof(trl));
    __atomic_store_n(&rx_out_head, head + total, __ATOMIC_RELEASE);
    return true;
}

static void psram_formatter_task(void *arg)
{
    (void)arg;

    while (1) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        bool wrote_any = false;

        while (1) {
            uint32_t tail = __atomic_load_n(&rx_in_tail, __ATOMIC_ACQUIRE);
            uint32_t head = __atomic_load_n(&rx_in_head, __ATOMIC_ACQUIRE);
            if (tail == head) break;

            uint8_t rh[RX_REC_HDR_SIZE];
            psram_meta_t rec;
            rx_in_read(tail, rh, sizeof(rh));
            rx_rec_hdr_decode(rh, &rec);

            uint32_t rec_size = (RX_REC_HDR_SIZE + (uint32_t)rec.stored_len + 3u)
                                & ~3u;
            uint32_t payload_pos = tail + RX_REC_HDR_SIZE;
            uint16_t max_now = __atomic_load_n(&att1_max_length,
                                               __ATOMIC_RELAXED);

            if ((rec.flags & ATT1_RX_REC_FLAG_BODY_COMPLETE) &&
                rec.stored_len == rec.true_len &&
                rec.true_len <= max_now) {
                uint32_t crc = rx_in_crc32(payload_pos, rec.true_len);
                uint32_t bq = att1_bytes_pending_serial_output();
                if (emit_rx_short(&rec, payload_pos, crc, bq)) {
                    wrote_any = true;
                } else {
                    att1_stat_inc(&att1_drops_rx_out);
                }
            } else {
                uint8_t prefix[ATT1_HEADER_PREFIX];
                uint16_t prefix_len = (rec.stored_len > ATT1_HEADER_PREFIX)
                                      ? (uint16_t)ATT1_HEADER_PREFIX
                                      : rec.stored_len;
                rx_in_read(payload_pos, prefix, prefix_len);

                uint16_t hlen = 0;
                att1_header_err_t herr =
                    att1_compute_header_len(prefix, rec.true_len,
                                            prefix_len, &hlen);
                if (herr != ATT1_HDR_OK) {
                    switch (herr) {
                        case ATT1_HDR_ERR_SHORT:
                            att1_stat_inc(&att1_drops_fmt_short); break;
                        case ATT1_HDR_ERR_TYPE3:
                            att1_stat_inc(&att1_drops_fmt_type3); break;
                        case ATT1_HDR_ERR_TYPE3_V0:
                            att1_stat_inc(&att1_drops_fmt_type3_v0); break;
                        case ATT1_HDR_ERR_BAD_CTRL:
                            att1_stat_inc(&att1_drops_fmt_badctrl); break;
                        default:
                            att1_stat_inc(&att1_drops_fmt_trunc); break;
                    }
                    att1_stat_inc(&att1_drops_fmt);
                } else {
                    uint32_t hcrc = att1_crc32_update(0, prefix, hlen);
                    uint16_t blen = rec.true_len - hlen;
                    uint32_t bq = att1_bytes_pending_serial_output();
                    if (emit_rx_long(&rec, hcrc, hlen, prefix, blen, bq)) {
                        wrote_any = true;
                    } else {
                        att1_stat_inc(&att1_drops_rx_out);
                    }
                }
            }

            __atomic_store_n(&rx_in_tail, tail + rec_size, __ATOMIC_RELEASE);
        }

        if (wrote_any) att1_notify_drain();
    }
}

static void psram_drain_task(void *arg)
{
    (void)arg;
    uint8_t chunk[512];
    uint8_t msg[RX_OUT_MSG_MAX];

    while (1) {
        uint32_t n = att1_cmd_out_peek(chunk, sizeof(chunk));
        if (n != 0) {
            att1_transport_write(chunk, n);
            att1_cmd_out_consume(n);
            continue;
        }
        uint32_t rh = __atomic_load_n(&rx_out_head, __ATOMIC_ACQUIRE);
        uint32_t rt = __atomic_load_n(&rx_out_tail, __ATOMIC_ACQUIRE);
        if (rh != rt) {
            uint32_t avail = rh - rt;
            uint32_t total = rx_out_message_len(rt, avail);
            if (total == 0 || total > avail) {
                __atomic_store_n(&rx_out_tail, rh, __ATOMIC_RELEASE);
                continue;
            }
            uint32_t idx = rt & rx_out_mask;
            uint32_t first = rx_out_size - idx;
            if (first > total) first = total;
            memcpy(msg, rx_out_buf + idx, first);
            if (total > first) memcpy(msg + first, rx_out_buf, total - first);
            att1_transport_write(msg, total);
            __atomic_store_n(&rx_out_tail, rt + total, __ATOMIC_RELEASE);
            continue;
        }
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    }
}

static uint32_t psram_pending_bytes(void)
{
    return __atomic_load_n(&rx_out_head, __ATOMIC_ACQUIRE) -
           __atomic_load_n(&rx_out_tail, __ATOMIC_ACQUIRE);
}

const att1_storage_ops_t att1_psram_storage_ops = {
    .name            = "psram",
    .uses_psram      = true,
    .formatter_stack = 8192,
    .drain_stack     = 6144,
    .init            = psram_init,
    .enqueue         = psram_enqueue,
    .formatter_task  = psram_formatter_task,
    .drain_task      = psram_drain_task,
    .pending_bytes   = psram_pending_bytes,
};

#endif /* SOC_SPIRAM_SUPPORTED */
