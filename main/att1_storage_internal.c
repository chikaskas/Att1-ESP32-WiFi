/* Internal-SRAM unified RX ring path (no external PSRAM required).
 *
 * The Wi-Fi callback appends variable-length records to one 64 KiB internal
 * ring. The formatter validates headers and computes CRCs in place; the drain
 * copies complete wire messages into a batch and sends them to the host.
 */
#include "att1_storage.h"
#include "att1_protocol.h"
#include "att1_state.h"
#include "att1_transport.h"

#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <stdlib.h>
#include <string.h>

#define RX_RING_SIZE      (64u * 1024u)
#define RX_RING_MASK      (RX_RING_SIZE - 1u)
#define RX_META_SIZE      20u
#define DRAIN_BATCH_SIZE  4096u

_Static_assert((RX_RING_SIZE & (RX_RING_SIZE - 1u)) == 0,
               "internal RX ring must be a power of two");

typedef struct {
    uint32_t frame_number;
    uint32_t checksum;      /* wire payload CRC or RX_LONG header CRC */
    uint16_t true_len;      /* original frame length (FCS stripped) */
    uint16_t stored_len;    /* payload bytes actually stored after metadata */
    uint16_t header_len;    /* 0 = RX_SHORT; otherwise validated RX_LONG hlen */
    uint16_t wire_len;      /* final wire message length */
    int8_t   rssi;
    uint8_t  rate;
    uint8_t  channel;
    uint8_t  flags;         /* body-complete (callback), drop (formatter) */
} internal_meta_t;

_Static_assert(sizeof(internal_meta_t) == RX_META_SIZE,
               "internal RX metadata layout mismatch");

static uint8_t *rx_ring_buf = NULL;
static volatile uint32_t rx_ring_head = 0;
static volatile uint32_t rx_fmt_head = 0;
static volatile uint32_t rx_drain_tail = 0;
static volatile uint32_t fmt_wire_bytes = 0;
static volatile uint32_t drain_wire_bytes = 0;
static uint8_t *drain_batch_buf = NULL;

static inline uint32_t rx_rec_size(uint16_t stored_len)
{
    return (RX_META_SIZE + (uint32_t)stored_len + 3u) & ~3u;
}

static void rx_meta_encode(uint8_t out[RX_META_SIZE],
                           const internal_meta_t *m)
{
    att1_put_le32(out + 0,  m->frame_number);
    att1_put_le32(out + 4,  m->checksum);
    att1_put_le16(out + 8,  m->true_len);
    att1_put_le16(out + 10, m->stored_len);
    att1_put_le16(out + 12, m->header_len);
    att1_put_le16(out + 14, m->wire_len);
    out[16] = (uint8_t)m->rssi;
    out[17] = m->rate;
    out[18] = m->channel;
    out[19] = m->flags;
}

static void rx_meta_decode(const uint8_t in[RX_META_SIZE],
                           internal_meta_t *m)
{
    m->frame_number = att1_get_le32(in + 0);
    m->checksum     = att1_get_le32(in + 4);
    m->true_len     = att1_get_le16(in + 8);
    m->stored_len   = att1_get_le16(in + 10);
    m->header_len   = att1_get_le16(in + 12);
    m->wire_len     = att1_get_le16(in + 14);
    m->rssi         = (int8_t)in[16];
    m->rate         = in[17];
    m->channel      = in[18];
    m->flags        = in[19];
}

static void rx_ring_write(uint32_t pos, const uint8_t *src, uint32_t len)
{
    uint32_t idx = pos & RX_RING_MASK;
    uint32_t first = RX_RING_SIZE - idx;
    if (first > len) first = len;
    memcpy(rx_ring_buf + idx, src, first);
    if (len > first) memcpy(rx_ring_buf, src + first, len - first);
}

static void rx_ring_read(uint32_t pos, uint8_t *dst, uint32_t len)
{
    uint32_t idx = pos & RX_RING_MASK;
    uint32_t first = RX_RING_SIZE - idx;
    if (first > len) first = len;
    memcpy(dst, rx_ring_buf + idx, first);
    if (len > first) memcpy(dst + first, rx_ring_buf, len - first);
}

static void rx_ring_copy_to_linear(uint8_t *dst, uint32_t src_pos,
                                   uint32_t len)
{
    uint32_t idx = src_pos & RX_RING_MASK;
    uint32_t first = RX_RING_SIZE - idx;
    if (first > len) first = len;
    memcpy(dst, rx_ring_buf + idx, first);
    if (len > first) memcpy(dst + first, rx_ring_buf, len - first);
}

static uint32_t rx_ring_crc32(uint32_t pos, uint32_t len)
{
    uint32_t idx = pos & RX_RING_MASK;
    uint32_t first = RX_RING_SIZE - idx;
    if (first > len) first = len;
    uint32_t crc = att1_crc32_update(0, rx_ring_buf + idx, first);
    if (len > first) crc = att1_crc32_update(crc, rx_ring_buf, len - first);
    return crc;
}

static bool internal_init(void)
{
    /* Allocate only when this backend is selected, from internal SRAM. This
     * keeps the no-PSRAM footprint independent of the PSRAM backend's pools. */
    rx_ring_buf = heap_caps_malloc(RX_RING_SIZE,
                                   MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    drain_batch_buf = heap_caps_malloc(DRAIN_BATCH_SIZE,
                                       MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (rx_ring_buf == NULL || drain_batch_buf == NULL) {
        free(rx_ring_buf);
        free(drain_batch_buf);
        rx_ring_buf = NULL;
        drain_batch_buf = NULL;
        return false;
    }
    rx_ring_head = 0;
    rx_fmt_head = 0;
    rx_drain_tail = 0;
    fmt_wire_bytes = 0;
    drain_wire_bytes = 0;
    return true;
}

static void internal_enqueue(uint32_t frame_number, const uint8_t *payload,
                             uint16_t true_len, uint16_t stored_len,
                             bool body_complete, int8_t rssi, uint8_t rate,
                             uint8_t channel)
{
    uint32_t rec_size = rx_rec_size(stored_len);
    uint32_t head = __atomic_load_n(&rx_ring_head, __ATOMIC_ACQUIRE);
    uint32_t tail = __atomic_load_n(&rx_drain_tail, __ATOMIC_ACQUIRE);
    if ((head - tail) + rec_size > RX_RING_SIZE) {
        att1_stat_inc(&att1_drops_cb_full);
        att1_stat_inc(&att1_drops_cb);
        return;
    }

    internal_meta_t rec = {
        .frame_number = frame_number,
        .checksum     = 0,
        .true_len     = true_len,
        .stored_len   = stored_len,
        .header_len   = 0,
        .wire_len     = 0,
        .rssi         = rssi,
        .rate         = rate,
        .channel      = channel,
        .flags        = body_complete ? ATT1_RX_REC_FLAG_BODY_COMPLETE : 0,
    };
    uint8_t meta[RX_META_SIZE];
    rx_meta_encode(meta, &rec);

    rx_ring_write(head, meta, RX_META_SIZE);
    rx_ring_write(head + RX_META_SIZE, payload, stored_len);
    /* Alignment padding need not be initialized; publish after all bytes. */
    __atomic_store_n(&rx_ring_head, head + rec_size, __ATOMIC_RELEASE);
    att1_notify_formatter();
}

static void internal_formatter_task(void *arg)
{
    (void)arg;

    while (1) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        bool finalized_any = false;

        while (1) {
            uint32_t pos = __atomic_load_n(&rx_fmt_head, __ATOMIC_ACQUIRE);
            uint32_t head = __atomic_load_n(&rx_ring_head, __ATOMIC_ACQUIRE);
            if (pos == head) break;

            uint8_t mb[RX_META_SIZE];
            internal_meta_t rec;
            rx_ring_read(pos, mb, RX_META_SIZE);
            rx_meta_decode(mb, &rec);

            uint32_t payload_pos = pos + RX_META_SIZE;
            uint32_t rec_size = rx_rec_size(rec.stored_len);
            uint16_t max_now = __atomic_load_n(&att1_max_length,
                                               __ATOMIC_RELAXED);

            if ((rec.flags & ATT1_RX_REC_FLAG_BODY_COMPLETE) &&
                rec.stored_len == rec.true_len &&
                rec.true_len <= max_now) {
                rec.checksum   = rx_ring_crc32(payload_pos, rec.true_len);
                rec.header_len = 0;
                rec.wire_len   = (uint16_t)(21u + rec.true_len);
                rec.flags     &= (uint8_t)~ATT1_RX_META_FLAG_DROP;
            } else {
                uint8_t prefix[ATT1_HEADER_PREFIX];
                uint16_t prefix_len = (rec.stored_len > ATT1_HEADER_PREFIX)
                                      ? (uint16_t)ATT1_HEADER_PREFIX
                                      : rec.stored_len;
                rx_ring_read(payload_pos, prefix, prefix_len);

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
                    rec.flags     |= ATT1_RX_META_FLAG_DROP;
                    rec.checksum   = 0;
                    rec.header_len = 0;
                    rec.wire_len   = 0;
                } else {
                    rec.checksum   = att1_crc32_update(0, prefix, hlen);
                    rec.header_len = hlen;
                    rec.wire_len   = (uint16_t)(23u + hlen);
                    rec.flags     &= (uint8_t)~ATT1_RX_META_FLAG_DROP;
                }
            }

            uint8_t out[RX_META_SIZE];
            rx_meta_encode(out, &rec);
            rx_ring_write(pos, out, RX_META_SIZE);
            if ((rec.flags & ATT1_RX_META_FLAG_DROP) == 0) {
                __atomic_fetch_add(&fmt_wire_bytes, rec.wire_len,
                                   __ATOMIC_RELAXED);
            }
            __atomic_store_n(&rx_fmt_head, pos + rec_size, __ATOMIC_RELEASE);
            finalized_any = true;
        }

        if (finalized_any) att1_notify_drain();
    }
}

static inline void drain_append(uint32_t *used, const uint8_t *src,
                                uint32_t len)
{
    memcpy(drain_batch_buf + *used, src, len);
    *used += len;
}

static inline void drain_append_ring(uint32_t *used, uint32_t src_pos,
                                     uint32_t len)
{
    rx_ring_copy_to_linear(drain_batch_buf + *used, src_pos, len);
    *used += len;
}

static void internal_drain_task(void *arg)
{
    (void)arg;
    uint8_t chunk[512];

    while (1) {
        /* Command responses always go first and only between complete RX
         * messages. */
        uint32_t n = att1_cmd_out_peek(chunk, sizeof(chunk));
        if (n != 0) {
            att1_transport_write(chunk, n);
            att1_cmd_out_consume(n);
            continue;
        }

        uint32_t fmt_head = __atomic_load_n(&rx_fmt_head, __ATOMIC_ACQUIRE);
        uint32_t scan = __atomic_load_n(&rx_drain_tail, __ATOMIC_ACQUIRE);
        if (fmt_head != scan) {
            uint32_t batch_used = 0;
            uint32_t batch_wire_total = 0;
            uint32_t rx_ahead = 0;

            while (scan != fmt_head) {
                uint8_t mb[RX_META_SIZE];
                internal_meta_t rec;
                rx_ring_read(scan, mb, RX_META_SIZE);
                rx_meta_decode(mb, &rec);
                uint32_t rec_size = rx_rec_size(rec.stored_len);

                if (rec.flags & ATT1_RX_META_FLAG_DROP) {
                    scan += rec_size;
                    continue;
                }

                uint32_t total = rec.wire_len;
                if (total == 0 || total > DRAIN_BATCH_SIZE) {
                    /* Defensive skip for a corrupt record; never expected
                     * with metadata written by this firmware. */
                    scan += rec_size;
                    continue;
                }
                if (batch_used != 0 && total > DRAIN_BATCH_SIZE - batch_used) {
                    break;
                }

                uint32_t cmd_used = att1_cmd_out_pending();
                uint32_t bq = rx_ahead + cmd_used +
                              att1_transport_pending_estimate();
                uint32_t payload_pos = scan + RX_META_SIZE;

                if (rec.header_len == 0) {
                    uint8_t hdr[16];
                    att1_build_rx_header(hdr, 0x53, rec.frame_number,
                                         rec.checksum, rec.true_len,
                                         rec.rssi, rec.rate, rec.channel);
                    drain_append(&batch_used, hdr, sizeof(hdr));
                    drain_append_ring(&batch_used, payload_pos, rec.true_len);

                    uint8_t trl[5];
                    att1_build_rx_short_trailer(trl, bq);
                    drain_append(&batch_used, trl, sizeof(trl));
                } else {
                    uint16_t hlen = rec.header_len;
                    uint8_t hdr[16];
                    att1_build_rx_header(hdr, 0x4C, rec.frame_number,
                                         rec.checksum, hlen,
                                         rec.rssi, rec.rate, rec.channel);
                    drain_append(&batch_used, hdr, sizeof(hdr));
                    drain_append_ring(&batch_used, payload_pos, hlen);

                    uint8_t trl[7];
                    att1_build_rx_long_trailer(trl,
                                               (uint16_t)(rec.true_len - hlen),
                                               bq);
                    drain_append(&batch_used, trl, sizeof(trl));
                }

                rx_ahead += total;
                batch_wire_total += total;
                scan += rec_size;
            }

            if (batch_used != 0) {
                att1_transport_write(drain_batch_buf, batch_used);
                __atomic_fetch_add(&drain_wire_bytes, batch_wire_total,
                                   __ATOMIC_RELAXED);
            }
            __atomic_store_n(&rx_drain_tail, scan, __ATOMIC_RELEASE);
            continue;
        }

        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    }
}

static uint32_t internal_pending_bytes(void)
{
    return __atomic_load_n(&fmt_wire_bytes, __ATOMIC_ACQUIRE) -
           __atomic_load_n(&drain_wire_bytes, __ATOMIC_ACQUIRE);
}

const att1_storage_ops_t att1_internal_storage_ops = {
    .name            = "internal-sram",
    .uses_psram      = false,
    .formatter_stack = 6144,
    .drain_stack     = 6144,
    .init            = internal_init,
    .enqueue         = internal_enqueue,
    .formatter_task  = internal_formatter_task,
    .drain_task      = internal_drain_task,
    .pending_bytes   = internal_pending_bytes,
};
