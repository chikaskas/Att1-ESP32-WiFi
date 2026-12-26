/* Milestone 2: full RX pipeline (RX_SHORT + RX_LONG), TX, all commands.
 * PSRAM required for rx_out (CONFIG_SPIRAM=y).
 * Host connects at 921600 baud. Log output disabled.
 *
 * v3 (2026-12-24): spec v1.2 compliance/hardening
 *   - HOST_BAUD raised to 921600 (spec §1: 921600 or higher).
 *   - BYTES_QUED now includes the UART TX FIFO bytes (spec §3.2/§4.5).
 *   - TX_FRAME invalid-length drain bounded so absurd lengths can't hang
 *     the command task; normal 1501-byte rejection still drains + NACKs.
 *   - Shared max_length/active_channel marked volatile for dual-core tasks.
 *   - Serial drain now writes one whole RX message per uart_write_bytes call
 *     so a command response can never be spliced into the middle of an
 *     RX_SHORT/RX_LONG frame (which desynced the host parser).
 *   - rx_out writes use wrapped memcpy instead of a byte loop.
 *
 * v4 (2026-12-24): oversized RX capture + drop diagnostics
 *   - rx_in slots now hold the full frame up to 1500 bytes; frames longer
 *     than 1500 copy only a fixed 64-byte header prefix in the callback
 *     (no parsing) and keep the original length so the formatter can emit
 *     RX_LONG headers for valid oversized frames instead of dropping them.
 *   - Header validation reports reason-coded drop counters via GET_STATS.
 *
 * v5 (2026-12-24): trustworthy captures (FCS handling)
 *   - Promiscuous filter no longer includes WIFI_PROMIS_FILTER_MASK_FCSFAIL:
 *     MASK_ALL has bit 6 set, which admitted corrupted frames (bogus Type 3,
 *     malformed, giant "Deauth" etc. in earlier captures).
 *   - Drop WIFI_PKT_MISC callbacks and frames with rx_state != 0, matching
 *     the IDF sniffer example.
 *   - rx_ctrl.sig_len INCLUDES a 4-byte trailing FCS field on ESP32, so the
 *     callback now strips it (flen = sig_len - 4) before length checks and
 *     copying. The trailing bytes are not a valid CRC value, just fixed
 *     extra bytes; all protocol lengths now refer to the true frame.
 *
 * v6 (2026-12-24): capture all frame types, including control frames
 *   - The main promiscuous filter explicitly selects MGMT | CTRL | DATA |
 *     DATA_MPDU | DATA_AMPDU (FCSFAIL and MISC remain excluded).
 *   - Enable all valid control subtypes via
 *     esp_wifi_set_promiscuous_ctrl_filter(WIFI_PROMIS_CTRL_FILTER_MASK_ALL).
 *     IDF defaults to filtering ALL control frames, which is why earlier
 *     captures contained zero CTRL frames despite the CTRL type bit.
 *   - Header validation now recognizes Control Wrapper (subtype 0x07,
 *     16-byte header), completing the control subtype table.
 *
 * v7 (2026-12-24): capture throughput / pool redesign
 *   - rx_in is now a 32 KiB internal-RAM byte ring of variable-length
 *     records: [12-byte header][stored payload][0-3 byte pad]. Records wrap
 *     around the ring; head/tail are monotonic uint32 byte counters.
 *     Callback stores the full frame iff frame_len <= MAX_LENGTH snapshot,
 *     otherwise only a 64-byte header prefix. No encrypted-data filtering.
 *   - Formatter emits RX_SHORT only for records with a complete body whose
 *     true length <= current MAX_LENGTH; otherwise RX_LONG (header-only).
 *     This keeps MAX_LENGTH changes between callback and formatter safe.
 *   - RX_SHORT now carries RSSI, RATE and CHANNEL (layout 21 + LENGTH bytes).
 *   - Formatter writes header + payload + trailer directly into rx_out
 *     (no intermediate 1600-byte scratch copy; fewer PSRAM copies).
 *   - cmd_out/rx_out drain copies use at most two wrapped memcpy segments.
 *   - Formatter and serial drain are pinned to core 1 (Wi-Fi stays core 0);
 *     formatter batches rx_out drain notifications once per pass.
 */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_wifi.h"
#include "esp_rom_crc.h"
#include "esp_heap_caps.h"
#include "nvs_flash.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_log.h"
#include "driver/uart.h"
#include "hal/uart_ll.h"
#include <string.h>
#include <stdint.h>
#include <stdbool.h>

#define MSG_START 0x3C
#define MSG_END   0x3E

#define OP_POLL        0x41
#define OP_SET_CHANNEL 0x43
#define OP_SET_MAX_LEN 0x4C
#define OP_TX_FRAME    0x53
#define OP_RX          0x52
#define OP_GET_STATS   0x47

#define NACK_BAD_LEN    0x01
#define NACK_DRV_REJECT 0x02
#define NACK_NO_MEM     0x03
#define NACK_BAD_IF     0x04
#define NACK_CRC        0x05
#define NACK_UNKNOWN    0xFF

#define HOST_UART UART_NUM_0
#define HOST_BAUD 921600

#define RX_IN_SIZE      32768u  /* variable-length record byte pool (internal RAM) */
#define RX_IN_MASK      (RX_IN_SIZE - 1)
#define RX_REC_HDR_SIZE 12u     /* per-record header, see rx_rec_meta_t */
#define HEADER_PREFIX   64u     /* prefix stored for header-only records */

#define RX_OUT_SIZE (1024 * 1024)
#define RX_OUT_MASK (RX_OUT_SIZE - 1)
#define RX_OUT_MSG_MAX (21 + 1500)   /* largest RX_SHORT wire message */

#define CMD_OUT_SIZE 4096
#define CMD_OUT_MASK (CMD_OUT_SIZE - 1)

#define RX_REC_FLAG_BODY_COMPLETE 0x01u

static volatile uint8_t  active_channel = 1;
static volatile uint16_t max_length     = 1500;
static uint32_t rx_frame_number = 0;
static uint32_t drops_cb        = 0;
static uint32_t drops_cb_len    = 0;   /* sig_len - 4 < 2 (short payload) */
static uint32_t drops_cb_full   = 0;   /* rx_in pool had no free space */
static uint32_t drops_cb_small  = 0;   /* sig_len < 6 (4 FCS + <2 FC) */
static uint32_t drops_cb_big    = 0;   /* legacy field, kept at 0 for stats layout */
static uint32_t max_sig_len     = 0;   /* max true frame len (FCS stripped) */
static uint32_t big_2401_2500   = 0;
static uint32_t big_2501_3000   = 0;
static uint32_t big_gt3000      = 0;
static uint32_t drops_fmt       = 0;
static uint32_t drops_fmt_type3     = 0;  /* Type 3, proto != 0 */
static uint32_t drops_fmt_type3_v0  = 0;  /* Type 3, proto == 0 */
static uint32_t drops_fmt_badctrl   = 0;  /* unknown control subtype */
static uint32_t drops_fmt_trunc     = 0;  /* header > frame/prefix */
static uint32_t drops_fmt_short     = 0;  /* frame len < 2 */
static uint32_t drops_rx_out    = 0;
static uint32_t drops_cmd_out   = 0;

/* Metadata carried in each rx_in record header (serialized little-endian,
 * 12 bytes: frame_number:4, true_len:2, stored_len:2, rssi:1, rate:1,
 * channel:1, flags:1). The payload begins immediately after this header. */
typedef struct {
    uint32_t frame_number;
    uint16_t true_len;      /* original frame length (FCS stripped) */
    uint16_t stored_len;    /* payload bytes actually stored after header */
    int8_t   rssi;
    uint8_t  rate;
    uint8_t  channel;
    uint8_t  flags;         /* RX_REC_FLAG_BODY_COMPLETE when stored_len == true_len */
} rx_rec_meta_t;

static uint8_t rx_in_buf[RX_IN_SIZE];
static volatile uint32_t rx_in_head = 0;   /* monotonic byte counter (writer) */
static volatile uint32_t rx_in_tail = 0;   /* monotonic byte counter (reader) */

static uint8_t *rx_out_buf = NULL;
static volatile uint32_t rx_out_head = 0;
static volatile uint32_t rx_out_tail = 0;

static uint8_t cmd_out_buf[CMD_OUT_SIZE];
static volatile uint32_t cmd_out_head = 0;
static volatile uint32_t cmd_out_tail = 0;

static TaskHandle_t rx_formatter_task_handle  = NULL;
static TaskHandle_t serial_drain_task_handle  = NULL;
static TaskHandle_t command_task_handle       = NULL;

/* ------- strong override (spec §5.1) ------- */
int ieee80211_raw_frame_sanity_check(int32_t a, int32_t b, int32_t c)
{
    (void)a; (void)b; (void)c;
    return 0;
}

/* ------- header length ------- */
typedef enum {
    HDR_OK = 0,
    HDR_ERR_SHORT,       /* len < 2 */
    HDR_ERR_TYPE3,       /* type 3 with non-zero protocol version */
    HDR_ERR_TYPE3_V0,    /* type 3 (Extension), protocol version 0 */
    HDR_ERR_BAD_CTRL,    /* unknown control subtype */
    HDR_ERR_TRUNC,       /* header longer than frame */
    HDR_ERR_PREFIX,      /* header longer than stored prefix */
} header_err_t;

static header_err_t compute_header_len(const uint8_t *data, uint16_t len,
                                       uint16_t stored, uint16_t *out_hlen)
{
    if (len < 2) return HDR_ERR_SHORT;
    uint16_t fc = data[0] | ((uint16_t)data[1] << 8);
    uint8_t ver     =  fc       & 0x03;
    uint8_t type    = (fc >> 2) & 0x03;
    uint8_t subtype = (fc >> 4) & 0x0F;
    uint8_t tods    = (fc >> 8) & 0x01;
    uint8_t fromds  = (fc >> 9) & 0x01;
    uint8_t order   = (fc >> 15) & 0x01;
    bool qos = (type == 2) && ((subtype & 0x08) != 0);

    uint16_t hlen;
    if (type == 0) {
        hlen = 24;
    } else if (type == 1) {
        switch (subtype) {
            case 0x07: case 0x08: case 0x09: case 0x0A:
            case 0x0B: case 0x0E: case 0x0F:
                hlen = 16; break;
            case 0x0C: case 0x0D:
                hlen = 10; break;
            default:
                return HDR_ERR_BAD_CTRL;
        }
    } else if (type == 2) {
        hlen = 24;
        if (tods && fromds) hlen += 6;
        if (qos) hlen += 2;
        if (order) hlen += 4;
    } else {
        return (ver == 0) ? HDR_ERR_TYPE3_V0 : HDR_ERR_TYPE3;
    }
    if (hlen > len) return HDR_ERR_TRUNC;
    if (hlen > stored) return HDR_ERR_PREFIX;
    *out_hlen = hlen;
    return HDR_OK;
}

/* ------- bytes pending on the host-facing serial path ------- */
/* Matches spec §3.2: rx_out + cmd_out + UART TX FIFO, snapshot only
 * (excludes the message that is about to be written, since the caller
 * evaluates this before enqueuing its own response). */
static uint32_t bytes_pending_serial_output(void)
{
    uint32_t rx_used = __atomic_load_n(&rx_out_head, __ATOMIC_ACQUIRE) -
                       __atomic_load_n(&rx_out_tail, __ATOMIC_ACQUIRE);
    uint32_t cmd_used = __atomic_load_n(&cmd_out_head, __ATOMIC_ACQUIRE) -
                        __atomic_load_n(&cmd_out_tail, __ATOMIC_ACQUIRE);
    uint32_t fifo_free = uart_ll_get_txfifo_len(UART_LL_GET_HW(HOST_UART));
    uint32_t fifo_used = (fifo_free >= UART_LL_FIFO_DEF_LEN) ? 0
                         : (UART_LL_FIFO_DEF_LEN - fifo_free);
    return rx_used + cmd_used + fifo_used;
}

/* ------- little-endian helpers / ring access ------- */
_Static_assert((RX_IN_SIZE & (RX_IN_SIZE - 1)) == 0, "rx_in size must be power of two");
_Static_assert((RX_OUT_SIZE & (RX_OUT_SIZE - 1)) == 0, "rx_out size must be power of two");
_Static_assert((CMD_OUT_SIZE & (CMD_OUT_SIZE - 1)) == 0, "cmd_out size must be power of two");

static inline uint16_t get_le16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static inline uint32_t get_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline void put_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
}

static inline void put_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
    p[2] = (uint8_t)((v >> 16) & 0xFF);
    p[3] = (uint8_t)((v >> 24) & 0xFF);
}

static void rx_rec_hdr_encode(uint8_t out[RX_REC_HDR_SIZE],
                              const rx_rec_meta_t *m)
{
    put_le32(out + 0, m->frame_number);
    put_le16(out + 4, m->true_len);
    put_le16(out + 6, m->stored_len);
    out[8]  = (uint8_t)m->rssi;
    out[9]  = m->rate;
    out[10] = m->channel;
    out[11] = m->flags;
}

static void rx_rec_hdr_decode(const uint8_t in[RX_REC_HDR_SIZE],
                              rx_rec_meta_t *m)
{
    m->frame_number = get_le32(in + 0);
    m->true_len     = get_le16(in + 4);
    m->stored_len   = get_le16(in + 6);
    m->rssi         = (int8_t)in[8];
    m->rate         = in[9];
    m->channel      = in[10];
    m->flags        = in[11];
}

/* rx_in ring: written only by the Wi-Fi callback (core 0), read only by the
 * formatter (core 1). Positions are monotonic byte counters; records may wrap
 * across the physical end of the 32 KiB pool. */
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
    uint32_t crc = esp_rom_crc32_le(0, rx_in_buf + idx, first);
    if (len > first) crc = esp_rom_crc32_le(crc, rx_in_buf, len - first);
    return crc;
}

/* rx_out ring: written only by the formatter, read only by serial drain.
 * rx_out_store() copies a linear source into the PSRAM ring at `pos`. */
static void rx_out_store(uint32_t pos, const uint8_t *src, uint32_t len)
{
    uint32_t idx = pos & RX_OUT_MASK;
    uint32_t first = RX_OUT_SIZE - idx;
    if (first > len) first = len;
    memcpy(rx_out_buf + idx, src, first);
    if (len > first) memcpy(rx_out_buf, src + first, len - first);
}

/* Direct rx_in -> rx_out payload copy for the formatter's RX_SHORT path. */
static void rx_out_copy_from_rx_in(uint32_t dst_pos, uint32_t src_pos,
                                   uint32_t len)
{
    uint32_t idx = src_pos & RX_IN_MASK;
    uint32_t first = RX_IN_SIZE - idx;
    if (first > len) first = len;
    rx_out_store(dst_pos, rx_in_buf + idx, first);
    if (len > first) rx_out_store(dst_pos + first, rx_in_buf, len - first);
}

/* Reserve `total` bytes in rx_out if the message fits. The caller fills the
 * reserved region starting at *head_out, then publishes rx_out_head. */
static bool rx_out_reserve(uint32_t total, uint32_t *head_out)
{
    uint32_t head = __atomic_load_n(&rx_out_head, __ATOMIC_ACQUIRE);
    uint32_t tail = __atomic_load_n(&rx_out_tail, __ATOMIC_ACQUIRE);
    if ((head - tail) + total > RX_OUT_SIZE) return false;
    *head_out = head;
    return true;
}

static bool cmd_out_write(const uint8_t *data, uint32_t len)
{
    uint32_t head = __atomic_load_n(&cmd_out_head, __ATOMIC_ACQUIRE);
    uint32_t tail = __atomic_load_n(&cmd_out_tail, __ATOMIC_ACQUIRE);
    if ((head - tail) + len > CMD_OUT_SIZE) {
        __atomic_fetch_add(&drops_cmd_out, 1, __ATOMIC_RELAXED);
        return false;
    }
    uint32_t idx = head & CMD_OUT_MASK;
    uint32_t first = CMD_OUT_SIZE - idx;
    if (first > len) first = len;
    memcpy(cmd_out_buf + idx, data, first);
    if (len > first) memcpy(cmd_out_buf, data + first, len - first);
    __atomic_store_n(&cmd_out_head, head + len, __ATOMIC_RELEASE);
    if (serial_drain_task_handle) xTaskNotifyGive(serial_drain_task_handle);
    return true;
}

/* ------- promiscuous callback ------- */
static void promisc_cb(void *buf, wifi_promiscuous_pkt_type_t type)
{
    wifi_promiscuous_pkt_t *p = (wifi_promiscuous_pkt_t *)buf;

    /* Frame number assigned UNCONDITIONALLY (spec §4.3). */
    uint32_t fnum = __atomic_fetch_add(&rx_frame_number, 1, __ATOMIC_RELAXED);

    /* MISC callbacks carry no 802.11 frame, and rx_state != 0 flags a
     * driver-reported RX error (IDF sniffer example filters both). */
    if (type == WIFI_PKT_MISC || p->rx_ctrl.rx_state != 0) {
        __atomic_fetch_add(&drops_cb, 1, __ATOMIC_RELAXED);
        return;
    }

    /* ESP32 rx_ctrl.sig_len INCLUDES the 4-byte FCS field at the end of
     * the payload (see IDF wifi_pkt_rx_ctrl_t + simple_sniffer example).
     * The trailing bytes are not a usable CRC (often stale/constant), so
     * just strip them and never copy them into rx_in or onto the wire. */
    uint16_t raw_len = p->rx_ctrl.sig_len;
    if (raw_len < 6) {   /* < 4 FCS bytes + 2-byte Frame Control */
        __atomic_fetch_add(&drops_cb_small, 1, __ATOMIC_RELAXED);
        __atomic_fetch_add(&drops_cb_len, 1, __ATOMIC_RELAXED);
        __atomic_fetch_add(&drops_cb, 1, __ATOMIC_RELAXED);
        return;
    }
    uint16_t flen = raw_len - 4;

    if (flen > __atomic_load_n(&max_sig_len, __ATOMIC_RELAXED)) {
        __atomic_store_n(&max_sig_len, flen, __ATOMIC_RELAXED);
    }

    /* Storage boundary follows the host-set MAX_LENGTH at arrival. A full
     * body is stored only when the whole frame fits; otherwise only the
     * fixed header prefix needed for RX_LONG. The formatter re-checks the
     * flag and the current MAX_LENGTH before choosing RX_SHORT. */
    uint16_t max_now = __atomic_load_n(&max_length, __ATOMIC_RELAXED);
    bool body_complete = (flen <= max_now);
    uint16_t stored_len;
    if (body_complete) {
        stored_len = flen;
    } else {
        stored_len = (flen < HEADER_PREFIX) ? flen : (uint16_t)HEADER_PREFIX;
    }
    uint32_t rec_size = (RX_REC_HDR_SIZE + (uint32_t)stored_len + 3u) & ~3u;

    uint32_t head = __atomic_load_n(&rx_in_head, __ATOMIC_ACQUIRE);
    uint32_t tail = __atomic_load_n(&rx_in_tail, __ATOMIC_ACQUIRE);
    if ((head - tail) + rec_size > RX_IN_SIZE) {
        __atomic_fetch_add(&drops_cb_full, 1, __ATOMIC_RELAXED);
        __atomic_fetch_add(&drops_cb, 1, __ATOMIC_RELAXED);
        return;
    }

    rx_rec_meta_t rec = {
        .frame_number = fnum,
        .true_len     = flen,
        .stored_len   = stored_len,
        .rssi         = p->rx_ctrl.rssi,
        .rate         = p->rx_ctrl.rate,
        .channel      = p->rx_ctrl.channel,
        .flags        = body_complete ? RX_REC_FLAG_BODY_COMPLETE : 0,
    };
    uint8_t rh[RX_REC_HDR_SIZE];
    rx_rec_hdr_encode(rh, &rec);

    rx_in_write(head, rh, RX_REC_HDR_SIZE);
    rx_in_write(head + RX_REC_HDR_SIZE, p->payload, stored_len);
    /* Any alignment padding after the payload is skipped by record_size;
     * it does not need initialization. Publish only after all bytes land. */
    __atomic_store_n(&rx_in_head, head + rec_size, __ATOMIC_RELEASE);
    if (rx_formatter_task_handle) xTaskNotifyGive(rx_formatter_task_handle);
}

/* ------- RX formatter task ------- */
/* Build an RX_SHORT message directly in rx_out: header, payload copied
 * straight from the rx_in record, then BYTES_QUED + end delimiter. The head
 * pointer is published only after the whole message is in place, so the
 * drain task can never observe a partial message. */
static bool emit_rx_short(const rx_rec_meta_t *rec, uint32_t payload_pos,
                          uint32_t crc, uint32_t bq)
{
    uint32_t total = 21u + rec->true_len;
    uint32_t head;
    if (!rx_out_reserve(total, &head)) return false;

    uint8_t hdr[16];
    hdr[0] = MSG_START;
    hdr[1] = OP_RX;
    hdr[2] = 0x53;
    put_le32(hdr + 3, rec->frame_number);
    put_le32(hdr + 7, crc);
    put_le16(hdr + 11, rec->true_len);
    hdr[13] = (uint8_t)rec->rssi;
    hdr[14] = rec->rate;
    hdr[15] = rec->channel;

    uint8_t trl[5];
    put_le32(trl, bq);
    trl[4] = MSG_END;

    rx_out_store(head, hdr, sizeof(hdr));
    rx_out_copy_from_rx_in(head + sizeof(hdr), payload_pos, rec->true_len);
    rx_out_store(head + sizeof(hdr) + rec->true_len, trl, sizeof(trl));
    __atomic_store_n(&rx_out_head, head + total, __ATOMIC_RELEASE);
    return true;
}

static bool emit_rx_long(const rx_rec_meta_t *rec, uint32_t hcrc,
                         uint16_t hlen, const uint8_t *header,
                         uint16_t blen, uint32_t bq)
{
    uint32_t total = 23u + hlen;
    uint32_t head;
    if (!rx_out_reserve(total, &head)) return false;

    uint8_t hdr[16 + HEADER_PREFIX];
    hdr[0] = MSG_START;
    hdr[1] = OP_RX;
    hdr[2] = 0x4C;
    put_le32(hdr + 3, rec->frame_number);
    put_le32(hdr + 7, hcrc);
    put_le16(hdr + 11, hlen);
    hdr[13] = (uint8_t)rec->rssi;
    hdr[14] = rec->rate;
    hdr[15] = rec->channel;
    memcpy(hdr + 16, header, hlen);

    uint8_t trl[7];
    put_le16(trl, blen);
    put_le32(trl + 2, bq);
    trl[6] = MSG_END;

    rx_out_store(head, hdr, 16u + hlen);
    rx_out_store(head + 16u + hlen, trl, sizeof(trl));
    __atomic_store_n(&rx_out_head, head + total, __ATOMIC_RELEASE);
    return true;
}

static void rx_formatter_task(void *arg)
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
            rx_rec_meta_t rec;
            rx_in_read(tail, rh, sizeof(rh));
            rx_rec_hdr_decode(rh, &rec);

            uint32_t rec_size = (RX_REC_HDR_SIZE + (uint32_t)rec.stored_len + 3u)
                                & ~3u;
            uint32_t payload_pos = tail + RX_REC_HDR_SIZE;
            uint16_t max_now = __atomic_load_n(&max_length, __ATOMIC_RELAXED);

            /* RX_SHORT only if the callback stored the whole frame AND the
             * frame still fits the current MAX_LENGTH. Otherwise the record
             * is emitted via RX_LONG using its stored header prefix. */
            if ((rec.flags & RX_REC_FLAG_BODY_COMPLETE) &&
                rec.stored_len == rec.true_len &&
                rec.true_len <= max_now) {
                uint32_t crc = rx_in_crc32(payload_pos, rec.true_len);
                uint32_t bq = bytes_pending_serial_output();
                if (emit_rx_short(&rec, payload_pos, crc, bq)) {
                    wrote_any = true;
                } else {
                    __atomic_fetch_add(&drops_rx_out, 1, __ATOMIC_RELAXED);
                }
            } else {
                uint8_t prefix[HEADER_PREFIX];
                uint16_t prefix_len = (rec.stored_len > HEADER_PREFIX)
                                      ? (uint16_t)HEADER_PREFIX : rec.stored_len;
                rx_in_read(payload_pos, prefix, prefix_len);

                uint16_t hlen = 0;
                header_err_t herr = compute_header_len(prefix, rec.true_len,
                                                       prefix_len, &hlen);
                if (herr != HDR_OK) {
                    switch (herr) {
                        case HDR_ERR_SHORT:    __atomic_fetch_add(&drops_fmt_short, 1, __ATOMIC_RELAXED); break;
                        case HDR_ERR_TYPE3:    __atomic_fetch_add(&drops_fmt_type3, 1, __ATOMIC_RELAXED); break;
                        case HDR_ERR_TYPE3_V0: __atomic_fetch_add(&drops_fmt_type3_v0, 1, __ATOMIC_RELAXED); break;
                        case HDR_ERR_BAD_CTRL: __atomic_fetch_add(&drops_fmt_badctrl, 1, __ATOMIC_RELAXED); break;
                        default:               __atomic_fetch_add(&drops_fmt_trunc, 1, __ATOMIC_RELAXED); break;
                    }
                    __atomic_fetch_add(&drops_fmt, 1, __ATOMIC_RELAXED);
                } else {
                    uint32_t hcrc = esp_rom_crc32_le(0, prefix, hlen);
                    uint16_t blen = rec.true_len - hlen;
                    uint32_t bq = bytes_pending_serial_output();
                    if (emit_rx_long(&rec, hcrc, hlen, prefix, blen, bq)) {
                        wrote_any = true;
                    } else {
                        __atomic_fetch_add(&drops_rx_out, 1, __ATOMIC_RELAXED);
                    }
                }
            }

            __atomic_store_n(&rx_in_tail, tail + rec_size, __ATOMIC_RELEASE);
        }

        /* One wakeup per drained batch; command responses still notify
         * immediately via cmd_out_write(). */
        if (wrote_any && serial_drain_task_handle) {
            xTaskNotifyGive(serial_drain_task_handle);
        }
    }
}

/* ------- serial drain task ------- */
static inline uint8_t rx_out_byte_at(uint32_t pos)
{
    return rx_out_buf[pos & RX_OUT_MASK];
}

/* Total wire length of the RX message beginning at ring position `pos`.
 * Returns 0 if the header is not recognizable. */
static uint32_t rx_out_message_len(uint32_t pos, uint32_t avail)
{
    if (avail < 13) return 0;
    if (rx_out_byte_at(pos) != MSG_START) return 0;
    uint8_t b1 = rx_out_byte_at(pos + 1);
    uint8_t b2 = rx_out_byte_at(pos + 2);
    uint16_t field = (uint16_t)rx_out_byte_at(pos + 11) |
                     ((uint16_t)rx_out_byte_at(pos + 12) << 8);
    if (b1 == OP_RX && b2 == 0x53) {          /* RX_SHORT */
        if (field > 1500) return 0;
        return 21u + field;
    }
    if (b1 == OP_RX && b2 == 0x4C) {          /* RX_LONG */
        if (field > 64) return 0;
        return 23u + field;
    }
    return 0;
}

static void serial_drain_task(void *arg)
{
    (void)arg;
    uint8_t chunk[512];
    uint8_t msg[RX_OUT_MSG_MAX];

    while (1) {
        uint32_t ch = __atomic_load_n(&cmd_out_head, __ATOMIC_ACQUIRE);
        uint32_t ct = __atomic_load_n(&cmd_out_tail, __ATOMIC_ACQUIRE);
        if (ch != ct) {
            uint32_t avail = ch - ct;
            uint32_t n = avail > sizeof(chunk) ? sizeof(chunk) : avail;
            uint32_t idx = ct & CMD_OUT_MASK;
            uint32_t first = CMD_OUT_SIZE - idx;
            if (first > n) first = n;
            memcpy(chunk, cmd_out_buf + idx, first);
            if (n > first) memcpy(chunk + first, cmd_out_buf, n - first);
            uart_write_bytes(HOST_UART, (const char *)chunk, n);
            __atomic_store_n(&cmd_out_tail, ct + n, __ATOMIC_RELEASE);
            continue;
        }
        uint32_t rh = __atomic_load_n(&rx_out_head, __ATOMIC_ACQUIRE);
        uint32_t rt = __atomic_load_n(&rx_out_tail, __ATOMIC_ACQUIRE);
        if (rh != rt) {
            uint32_t avail = rh - rt;
            uint32_t total = rx_out_message_len(rt, avail);
            if (total == 0 || total > avail) {
                /* Impossible with a well-formed ring; drop queued bytes to
                 * avoid spinning forever. */
                __atomic_store_n(&rx_out_tail, rh, __ATOMIC_RELEASE);
                continue;
            }
            /* Write one complete wire message per uart_write_bytes call.
             * Command responses may be queued while this call blocks, but
             * they are emitted after this whole message, never mid-frame. */
            uint32_t idx = rt & RX_OUT_MASK;
            uint32_t first = RX_OUT_SIZE - idx;
            if (first > total) first = total;
            memcpy(msg, rx_out_buf + idx, first);
            if (total > first) memcpy(msg + first, rx_out_buf, total - first);
            uart_write_bytes(HOST_UART, (const char *)msg, total);
            __atomic_store_n(&rx_out_tail, rt + total, __ATOMIC_RELEASE);
            continue;
        }
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    }
}

/* ------- UART read helpers ------- */
static int uart_read_exact(uint8_t *buf, int n, int timeout_ms)
{
    int got = 0;
    while (got < n) {
        int r = uart_read_bytes(HOST_UART, buf + got, n - got,
                                pdMS_TO_TICKS(timeout_ms));
        if (r <= 0) return -1;
        got += r;
    }
    return 0;
}

static void wait_for_start(void)
{
    uint8_t b;
    while (1) {
        int r = uart_read_bytes(HOST_UART, &b, 1, portMAX_DELAY);
        if (r == 1 && b == MSG_START) return;
    }
}

/* ------- command handlers ------- */
static void handle_poll(void)
{
    uint32_t queued = bytes_pending_serial_output();

    uint8_t rsp[6] = { MSG_START,
                       (uint8_t)(queued & 0xFF),
                       (uint8_t)((queued >> 8) & 0xFF),
                       (uint8_t)((queued >> 16) & 0xFF),
                       (uint8_t)((queued >> 24) & 0xFF),
                       MSG_END };
    cmd_out_write(rsp, sizeof(rsp));
}

static void handle_set_channel(uint8_t ch)
{
    uint8_t actual = active_channel;

    if (ch == 0) {
        esp_wifi_set_promiscuous(false);
        actual = 0;
    } else if (ch < 1 || ch > 14) {
        actual = active_channel;
    } else {
        esp_err_t err = esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);
        if (err == ESP_OK) {
            active_channel = ch;
            esp_wifi_set_promiscuous(true);
            actual = ch;
        } else {
            actual = active_channel;
        }
    }

    uint8_t rsp[6] = { MSG_START, OP_SET_CHANNEL, 'O', 'K', actual, MSG_END };
    cmd_out_write(rsp, sizeof(rsp));
}

static void handle_set_max_length(uint16_t len)
{
    uint16_t applied = (len > 1500) ? 1500 : len;
    __atomic_store_n(&max_length, applied, __ATOMIC_RELEASE);

    uint8_t rsp[7] = { MSG_START, OP_SET_MAX_LEN, 'O', 'K',
                       (uint8_t)(applied & 0xFF),
                       (uint8_t)((applied >> 8) & 0xFF),
                       MSG_END };
    cmd_out_write(rsp, sizeof(rsp));
}

static void handle_tx_frame(uint32_t fnum, uint32_t crc, uint16_t len,
                            const uint8_t *frame)
{
    uint8_t nack = 0;
    if (len < 24 || len > 1500) {
        nack = NACK_BAD_LEN;
    } else if (esp_rom_crc32_le(0, frame, len) != crc) {
        nack = NACK_CRC;
    } else {
        esp_err_t err = esp_wifi_80211_tx(WIFI_IF_STA, frame, len, false);
        if (err != ESP_OK) {
            if      (err == ESP_ERR_INVALID_ARG) nack = NACK_DRV_REJECT;
            else if (err == ESP_ERR_NO_MEM)      nack = NACK_NO_MEM;
            else if (err == ESP_ERR_WIFI_IF)     nack = NACK_BAD_IF;
            else                                 nack = NACK_UNKNOWN;
        }
    }

    if (nack == 0) {
        uint8_t rsp[9] = { MSG_START, OP_TX_FRAME, 'O', 'K',
                           (uint8_t)(fnum & 0xFF),
                           (uint8_t)((fnum >> 8) & 0xFF),
                           (uint8_t)((fnum >> 16) & 0xFF),
                           (uint8_t)((fnum >> 24) & 0xFF),
                           MSG_END };
        cmd_out_write(rsp, sizeof(rsp));
    } else {
        uint8_t rsp[11] = { MSG_START, OP_TX_FRAME, 'N', 'A', 'K',
                            (uint8_t)(fnum & 0xFF),
                            (uint8_t)((fnum >> 8) & 0xFF),
                            (uint8_t)((fnum >> 16) & 0xFF),
                            (uint8_t)((fnum >> 24) & 0xFF),
                            nack, MSG_END };
        cmd_out_write(rsp, sizeof(rsp));
    }
}

/* GET_STATS: exposes the drop counters that were previously only visible
 * by attaching a debugger or adding a temporary log line. Response format:
 * 3C 47 4F 4B <17 x uint32 LE> 3E (73 bytes), matching the existing
 * OP 'O' 'K' <data> pattern used by SET_CHANNEL_RSP / SET_MAX_LENGTH_RSP /
 * TX_FRAME_RSP. Order:
 *   drops_cb, drops_fmt, drops_rx_out, drops_cmd_out,
 *   drops_cb_len, drops_cb_full, drops_cb_small, drops_cb_big,
 *   max_sig_len, big_2401_2500, big_2501_3000, big_gt3000,
 *   drops_fmt_type3, drops_fmt_type3_v0, drops_fmt_badctrl,
 *   drops_fmt_trunc, drops_fmt_short
 * Counters are cumulative since boot (never reset). */
static void handle_get_stats(void)
{
    uint32_t v[17];
    v[0]  = __atomic_load_n(&drops_cb,     __ATOMIC_RELAXED);
    v[1]  = __atomic_load_n(&drops_fmt,    __ATOMIC_RELAXED);
    v[2]  = __atomic_load_n(&drops_rx_out, __ATOMIC_RELAXED);
    v[3]  = __atomic_load_n(&drops_cmd_out,__ATOMIC_RELAXED);
    v[4]  = __atomic_load_n(&drops_cb_len, __ATOMIC_RELAXED);
    v[5]  = __atomic_load_n(&drops_cb_full,__ATOMIC_RELAXED);
    v[6]  = __atomic_load_n(&drops_cb_small,__ATOMIC_RELAXED);
    v[7]  = __atomic_load_n(&drops_cb_big, __ATOMIC_RELAXED);
    v[8]  = __atomic_load_n(&max_sig_len,  __ATOMIC_RELAXED);
    v[9]  = __atomic_load_n(&big_2401_2500,__ATOMIC_RELAXED);
    v[10] = __atomic_load_n(&big_2501_3000,__ATOMIC_RELAXED);
    v[11] = __atomic_load_n(&big_gt3000,   __ATOMIC_RELAXED);
    v[12] = __atomic_load_n(&drops_fmt_type3,   __ATOMIC_RELAXED);
    v[13] = __atomic_load_n(&drops_fmt_type3_v0,__ATOMIC_RELAXED);
    v[14] = __atomic_load_n(&drops_fmt_badctrl, __ATOMIC_RELAXED);
    v[15] = __atomic_load_n(&drops_fmt_trunc,   __ATOMIC_RELAXED);
    v[16] = __atomic_load_n(&drops_fmt_short,   __ATOMIC_RELAXED);

    uint8_t rsp[73];
    uint32_t p = 0;
    rsp[p++] = MSG_START;
    rsp[p++] = OP_GET_STATS;
    rsp[p++] = 'O';
    rsp[p++] = 'K';
    memcpy(rsp + p, v, sizeof(v));
    p += sizeof(v);
    rsp[p++] = MSG_END;
    cmd_out_write(rsp, p);
}

/* ------- command task ------- */
static void command_task(void *arg)
{
    (void)arg;
    uint8_t buf[1500];

    while (1) {
        wait_for_start();

        uint8_t opcode;
        if (uart_read_exact(&opcode, 1, 5000) != 0) continue;

        switch (opcode) {
        case OP_POLL: {
            uint8_t rest[3];
            if (uart_read_exact(rest, 3, 5000) != 0) break;
            if (rest[0] != 'C' || rest[1] != 'K' || rest[2] != MSG_END) break;
            handle_poll();
            break;
        }
        case OP_SET_CHANNEL: {
            uint8_t rest[2];
            if (uart_read_exact(rest, 2, 5000) != 0) break;
            if (rest[1] != MSG_END) break;
            handle_set_channel(rest[0]);
            break;
        }
        case OP_SET_MAX_LEN: {
            uint8_t rest[3];
            if (uart_read_exact(rest, 3, 5000) != 0) break;
            if (rest[2] != MSG_END) break;
            uint16_t len = (uint16_t)rest[0] | ((uint16_t)rest[1] << 8);
            handle_set_max_length(len);
            break;
        }
        case OP_GET_STATS: {
            uint8_t endb;
            if (uart_read_exact(&endb, 1, 5000) != 0) break;
            if (endb != MSG_END) break;
            handle_get_stats();
            break;
        }
        case OP_TX_FRAME: {
            uint8_t hdr[10];
            if (uart_read_exact(hdr, 10, 5000) != 0) break;
            uint32_t fnum = (uint32_t)hdr[0] | ((uint32_t)hdr[1] << 8) |
                            ((uint32_t)hdr[2] << 16) | ((uint32_t)hdr[3] << 24);
            uint32_t crc  = (uint32_t)hdr[4] | ((uint32_t)hdr[5] << 8) |
                            ((uint32_t)hdr[6] << 16) | ((uint32_t)hdr[7] << 24);
            uint16_t len  = (uint16_t)hdr[8] | ((uint16_t)hdr[9] << 8);

            if (len < 24 || len > 1500) {
                /* Consume the body to keep the stream aligned for plausible
                 * invalid lengths (e.g. 1501). Absurd lengths are not drained
                 * (host is off-protocol; no resync command is defined). */
                if (len <= 4096) {
                    uint8_t drain[64];
                    uint16_t remain = len;
                    while (remain > 0) {
                        uint16_t chunk = remain > sizeof(drain) ? sizeof(drain) : remain;
                        if (uart_read_exact(drain, chunk, 5000) != 0) break;
                        remain -= chunk;
                    }
                    uint8_t endb;
                    uart_read_exact(&endb, 1, 5000);
                }
                handle_tx_frame(fnum, crc, len, NULL);
                break;
            }
            if (uart_read_exact(buf, len, 5000) != 0) break;
            uint8_t endb;
            if (uart_read_exact(&endb, 1, 5000) != 0) break;
            if (endb != MSG_END) break;
            handle_tx_frame(fnum, crc, len, buf);
            break;
        }
        default:
            break;
        }
    }
}

/* ------- app_main ------- */
void app_main(void)
{
    esp_log_level_set("*", ESP_LOG_NONE);

    uart_config_t uart_cfg = {
        .baud_rate  = HOST_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(HOST_UART, 4096, 4096, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(HOST_UART, &uart_cfg));

    rx_out_buf = heap_caps_malloc(RX_OUT_SIZE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!rx_out_buf) {
        const char *msg = "ERROR: rx_out PSRAM alloc failed. Enable CONFIG_SPIRAM=y in sdkconfig.\n";
        uart_write_bytes(HOST_UART, msg, strlen(msg));
        while (1) vTaskDelay(pdMS_TO_TICKS(1000));
    }

    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    wifi_init_config_t wcfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&wcfg));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_channel(active_channel, WIFI_SECOND_CHAN_NONE));

    /* Pass management, control, and data (including MPDU/AMPDU), but
     * explicitly exclude FCS-failed frames and MISC callbacks.
     * WIFI_PROMIS_FILTER_MASK_ALL is 0xFFFFFFFF and therefore sets the
     * FCSFAIL bit too, which admits corrupted frames whose header bits
     * (type/subtype/version) and lengths are unreliable. MISC callbacks
     * carry no 802.11 payload. */
    wifi_promiscuous_filter_t filter = {
        .filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT |
                       WIFI_PROMIS_FILTER_MASK_CTRL |
                       WIFI_PROMIS_FILTER_MASK_DATA |
                       WIFI_PROMIS_FILTER_MASK_DATA_MPDU |
                       WIFI_PROMIS_FILTER_MASK_DATA_AMPDU
    };
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous_filter(&filter));

    /* IDF's control-subtype filter defaults to dropping every control
     * frame even when the CTRL type bit above is selected. Enable all
     * valid subtypes (7..15): Control Wrapper, BAR, BA, PS-Poll, RTS,
     * CTS, ACK, CF-End, CF-End+CF-Ack. */
    wifi_promiscuous_filter_t ctrl_filter = {
        .filter_mask = WIFI_PROMIS_CTRL_FILTER_MASK_ALL
    };
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous_ctrl_filter(&ctrl_filter));

    ESP_ERROR_CHECK(esp_wifi_set_promiscuous_rx_cb(promisc_cb));

    /* Wi-Fi driver and its promiscuous callback run on core 0. Put the
     * formatter and serial drain on core 1 so callbacks and formatting do not
     * contend on the same core. Command task remains unpinned (priority 22,
     * below Wi-Fi 23, mostly blocked on UART input). */
    xTaskCreatePinnedToCore(serial_drain_task, "drain", 6144, NULL, 15,
                            &serial_drain_task_handle, 1);
    xTaskCreatePinnedToCore(rx_formatter_task, "fmt", 8192, NULL, 21,
                            &rx_formatter_task_handle, 1);
    xTaskCreate(command_task, "cmd", 8192, NULL, 22, &command_task_handle);
}