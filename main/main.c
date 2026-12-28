/* Raw 802.11 RX/TX firmware using a portable protocol core and
 * capability-selected storage/transport backends.
 *
 * Wire protocol remains v1.5 (see docs/PROTOCOL.md). Log output disabled.
 */
#include "att1_protocol.h"
#include "att1_state.h"
#include "att1_storage.h"
#include "att1_transport.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_wifi.h"
#include "nvs_flash.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_log.h"
#include "soc/soc_caps.h"

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#define ATT1_PRIO_DRAIN     15
#define ATT1_PRIO_FORMATTER 21
#define ATT1_PRIO_COMMAND   22

static volatile uint32_t rx_frame_number = 0;

/* ------- strong override (spec §5.1) -------
 * ESP-IDF prebuilt libnet80211 exports this symbol as weak on some targets
 * and strong on others. The component link option allows the duplicate and
 * puts main's definition first, so this always-zero version wins without
 * patching the installed ESP-IDF archives. */
int ieee80211_raw_frame_sanity_check(int32_t a, int32_t b, int32_t c)
{
    (void)a; (void)b; (void)c;
    return 0;
}

/* ------- promiscuous callback ------- */
static void promisc_cb(void *buf, wifi_promiscuous_pkt_type_t type)
{
    wifi_promiscuous_pkt_t *p = (wifi_promiscuous_pkt_t *)buf;

    /* Frame number assigned UNCONDITIONALLY (spec §4.3). */
    uint32_t fnum = __atomic_fetch_add(&rx_frame_number, 1u,
                                       __ATOMIC_RELAXED);

    /* MISC callbacks carry no 802.11 frame, and rx_state != 0 flags a
     * driver-reported RX error (matching the IDF sniffer example). */
    if (type == WIFI_PKT_MISC || p->rx_ctrl.rx_state != 0) {
        att1_stat_inc(&att1_drops_cb);
        return;
    }

    /* rx_ctrl.sig_len includes the trailing 4-byte FCS field. Strip it so
     * all stored lengths, metadata and wire lengths are true frame lengths. */
    uint16_t raw_len = p->rx_ctrl.sig_len;
    if (raw_len < 6) {   /* < 4 FCS bytes + 2-byte Frame Control */
        att1_stat_inc(&att1_drops_cb_small);
        att1_stat_inc(&att1_drops_cb_len);
        att1_stat_inc(&att1_drops_cb);
        return;
    }
    uint16_t flen = raw_len - 4;

    att1_stat_store_max(&att1_max_sig_len, flen);

    /* Storage boundary follows the host-set MAX_LENGTH at arrival. The
     * formatter re-checks the current MAX_LENGTH before choosing RX_SHORT
     * vs RX_LONG, preserving the original v7 semantics. */
    uint16_t max_now = __atomic_load_n(&att1_max_length, __ATOMIC_RELAXED);
    bool body_complete = (flen <= max_now);
    uint16_t stored_len;
    if (body_complete) {
        stored_len = flen;
    } else {
        stored_len = (flen < ATT1_HEADER_PREFIX) ? flen
                                                 : (uint16_t)ATT1_HEADER_PREFIX;
    }

    att1_storage_enqueue(fnum, p->payload, flen, stored_len, body_complete,
                         p->rx_ctrl.rssi, p->rx_ctrl.rate, p->rx_ctrl.channel);
}

/* ------- command handlers ------- */
static void handle_poll(void)
{
    uint32_t queued = att1_bytes_pending_serial_output();

    uint8_t rsp[6] = { ATT1_MSG_START,
                       (uint8_t)(queued & 0xFF),
                       (uint8_t)((queued >> 8) & 0xFF),
                       (uint8_t)((queued >> 16) & 0xFF),
                       (uint8_t)((queued >> 24) & 0xFF),
                       ATT1_MSG_END };
    att1_cmd_out_write(rsp, sizeof(rsp));
}

static void handle_set_channel(uint8_t ch)
{
    uint8_t actual = att1_active_channel;

    if (ch == 0) {
        esp_wifi_set_promiscuous(false);
        actual = 0;
    } else if (ch < 1 || ch > 14) {
        actual = att1_active_channel;
    } else {
        esp_err_t err = esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);
        if (err == ESP_OK) {
            att1_active_channel = ch;
            esp_wifi_set_promiscuous(true);
            actual = ch;
        } else {
            actual = att1_active_channel;
        }
    }

    uint8_t rsp[6] = { ATT1_MSG_START, ATT1_OP_SET_CHANNEL, 'O', 'K',
                       actual, ATT1_MSG_END };
    att1_cmd_out_write(rsp, sizeof(rsp));
}

static void handle_set_max_length(uint16_t len)
{
    uint16_t applied = (len > 1500) ? 1500 : len;
    __atomic_store_n(&att1_max_length, applied, __ATOMIC_RELEASE);

    uint8_t rsp[7] = { ATT1_MSG_START, ATT1_OP_SET_MAX_LEN, 'O', 'K',
                       (uint8_t)(applied & 0xFF),
                       (uint8_t)((applied >> 8) & 0xFF),
                       ATT1_MSG_END };
    att1_cmd_out_write(rsp, sizeof(rsp));
}

static void handle_tx_frame(uint32_t fnum, uint32_t crc, uint16_t len,
                            const uint8_t *frame)
{
    uint8_t nack = 0;
    if (len < 24 || len > 1500) {
        nack = ATT1_NACK_BAD_LEN;
    } else if (att1_crc32(frame, len) != crc) {
        nack = ATT1_NACK_CRC;
    } else {
        esp_err_t err = esp_wifi_80211_tx(WIFI_IF_STA, frame, len, false);
        if (err != ESP_OK) {
            if      (err == ESP_ERR_INVALID_ARG) nack = ATT1_NACK_DRV_REJECT;
            else if (err == ESP_ERR_NO_MEM)      nack = ATT1_NACK_NO_MEM;
            else if (err == ESP_ERR_WIFI_IF)     nack = ATT1_NACK_BAD_IF;
            else                                 nack = ATT1_NACK_UNKNOWN;
        }
    }

    if (nack == 0) {
        uint8_t rsp[9] = { ATT1_MSG_START, ATT1_OP_TX_FRAME, 'O', 'K',
                           (uint8_t)(fnum & 0xFF),
                           (uint8_t)((fnum >> 8) & 0xFF),
                           (uint8_t)((fnum >> 16) & 0xFF),
                           (uint8_t)((fnum >> 24) & 0xFF),
                           ATT1_MSG_END };
        att1_cmd_out_write(rsp, sizeof(rsp));
    } else {
        uint8_t rsp[11] = { ATT1_MSG_START, ATT1_OP_TX_FRAME, 'N', 'A', 'K',
                            (uint8_t)(fnum & 0xFF),
                            (uint8_t)((fnum >> 8) & 0xFF),
                            (uint8_t)((fnum >> 16) & 0xFF),
                            (uint8_t)((fnum >> 24) & 0xFF),
                            nack, ATT1_MSG_END };
        att1_cmd_out_write(rsp, sizeof(rsp));
    }
}

/* GET_STATS: 3C 47 4F 4B <17 x uint32 LE> 3E (73 bytes). Order:
 *   drops_cb, drops_fmt, drops_rx_out, drops_cmd_out,
 *   drops_cb_len, drops_cb_full, drops_cb_small, drops_cb_big,
 *   max_sig_len, big_2401_2500, big_2501_3000, big_gt3000,
 *   drops_fmt_type3, drops_fmt_type3_v0, drops_fmt_badctrl,
 *   drops_fmt_trunc, drops_fmt_short */
static void handle_get_stats(void)
{
    uint32_t v[17];
    v[0]  = __atomic_load_n(&att1_drops_cb,       __ATOMIC_RELAXED);
    v[1]  = __atomic_load_n(&att1_drops_fmt,      __ATOMIC_RELAXED);
    v[2]  = __atomic_load_n(&att1_drops_rx_out,   __ATOMIC_RELAXED);
    v[3]  = __atomic_load_n(&att1_drops_cmd_out,  __ATOMIC_RELAXED);
    v[4]  = __atomic_load_n(&att1_drops_cb_len,   __ATOMIC_RELAXED);
    v[5]  = __atomic_load_n(&att1_drops_cb_full,  __ATOMIC_RELAXED);
    v[6]  = __atomic_load_n(&att1_drops_cb_small, __ATOMIC_RELAXED);
    v[7]  = __atomic_load_n(&att1_drops_cb_big,   __ATOMIC_RELAXED);
    v[8]  = __atomic_load_n(&att1_max_sig_len,    __ATOMIC_RELAXED);
    v[9]  = __atomic_load_n(&att1_big_2401_2500,  __ATOMIC_RELAXED);
    v[10] = __atomic_load_n(&att1_big_2501_3000,  __ATOMIC_RELAXED);
    v[11] = __atomic_load_n(&att1_big_gt3000,     __ATOMIC_RELAXED);
    v[12] = __atomic_load_n(&att1_drops_fmt_type3,    __ATOMIC_RELAXED);
    v[13] = __atomic_load_n(&att1_drops_fmt_type3_v0, __ATOMIC_RELAXED);
    v[14] = __atomic_load_n(&att1_drops_fmt_badctrl,  __ATOMIC_RELAXED);
    v[15] = __atomic_load_n(&att1_drops_fmt_trunc,    __ATOMIC_RELAXED);
    v[16] = __atomic_load_n(&att1_drops_fmt_short,    __ATOMIC_RELAXED);

    uint8_t rsp[73];
    uint32_t p = 0;
    rsp[p++] = ATT1_MSG_START;
    rsp[p++] = ATT1_OP_GET_STATS;
    rsp[p++] = 'O';
    rsp[p++] = 'K';
    memcpy(rsp + p, v, sizeof(v));
    p += sizeof(v);
    rsp[p++] = ATT1_MSG_END;
    att1_cmd_out_write(rsp, p);
}

/* ------- command task ------- */
static void command_task(void *arg)
{
    (void)arg;
    uint8_t buf[1500];

    while (1) {
        att1_transport_wait_for_start();

        uint8_t opcode;
        if (att1_transport_read_exact(&opcode, 1, 5000) != 0) continue;

        switch (opcode) {
        case ATT1_OP_POLL: {
            uint8_t rest[3];
            if (att1_transport_read_exact(rest, 3, 5000) != 0) break;
            if (rest[0] != 'C' || rest[1] != 'K' ||
                rest[2] != ATT1_MSG_END) break;
            handle_poll();
            break;
        }
        case ATT1_OP_SET_CHANNEL: {
            uint8_t rest[2];
            if (att1_transport_read_exact(rest, 2, 5000) != 0) break;
            if (rest[1] != ATT1_MSG_END) break;
            handle_set_channel(rest[0]);
            break;
        }
        case ATT1_OP_SET_MAX_LEN: {
            uint8_t rest[3];
            if (att1_transport_read_exact(rest, 3, 5000) != 0) break;
            if (rest[2] != ATT1_MSG_END) break;
            uint16_t len = (uint16_t)rest[0] | ((uint16_t)rest[1] << 8);
            handle_set_max_length(len);
            break;
        }
        case ATT1_OP_GET_STATS: {
            uint8_t endb;
            if (att1_transport_read_exact(&endb, 1, 5000) != 0) break;
            if (endb != ATT1_MSG_END) break;
            handle_get_stats();
            break;
        }
        case ATT1_OP_TX_FRAME: {
            uint8_t hdr[10];
            if (att1_transport_read_exact(hdr, 10, 5000) != 0) break;
            uint32_t fnum = (uint32_t)hdr[0] | ((uint32_t)hdr[1] << 8) |
                            ((uint32_t)hdr[2] << 16) | ((uint32_t)hdr[3] << 24);
            uint32_t crc  = (uint32_t)hdr[4] | ((uint32_t)hdr[5] << 8) |
                            ((uint32_t)hdr[6] << 16) | ((uint32_t)hdr[7] << 24);
            uint16_t len  = (uint16_t)hdr[8] | ((uint16_t)hdr[9] << 8);

            if (len < 24 || len > 1500) {
                if (len <= 4096) {
                    uint8_t drain[64];
                    uint16_t remain = len;
                    while (remain > 0) {
                        uint16_t chunk = remain > sizeof(drain)
                                         ? sizeof(drain) : remain;
                        if (att1_transport_read_exact(drain, chunk, 5000) != 0)
                            break;
                        remain -= chunk;
                    }
                    uint8_t endb;
                    att1_transport_read_exact(&endb, 1, 5000);
                }
                handle_tx_frame(fnum, crc, len, NULL);
                break;
            }
            if (att1_transport_read_exact(buf, len, 5000) != 0) break;
            uint8_t endb;
            if (att1_transport_read_exact(&endb, 1, 5000) != 0) break;
            if (endb != ATT1_MSG_END) break;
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

    att1_crc32_init();
    ESP_ERROR_CHECK(att1_transport_init());

    if (!att1_storage_init()) {
        const char *msg = "ERROR: RX storage initialization failed.\n";
        att1_transport_write((const uint8_t *)msg, strlen(msg));
        while (1) vTaskDelay(pdMS_TO_TICKS(1000));
    }

    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    wifi_init_config_t wcfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&wcfg));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_channel(att1_active_channel,
                                         WIFI_SECOND_CHAN_NONE));

    /* Pass management, control, and data (including MPDU/AMPDU), but
     * explicitly exclude FCS-failed frames and MISC callbacks. */
    wifi_promiscuous_filter_t filter = {
        .filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT |
                       WIFI_PROMIS_FILTER_MASK_CTRL |
                       WIFI_PROMIS_FILTER_MASK_DATA |
                       WIFI_PROMIS_FILTER_MASK_DATA_MPDU |
                       WIFI_PROMIS_FILTER_MASK_DATA_AMPDU
    };
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous_filter(&filter));

    wifi_promiscuous_filter_t ctrl_filter = {
        .filter_mask = WIFI_PROMIS_CTRL_FILTER_MASK_ALL
    };
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous_ctrl_filter(&ctrl_filter));

    ESP_ERROR_CHECK(esp_wifi_set_promiscuous_rx_cb(promisc_cb));

    const att1_storage_ops_t *ops = att1_storage_active();
    (void)ops;

#if defined(SOC_CPU_CORES_NUM) && (SOC_CPU_CORES_NUM > 1)
    /* Wi-Fi callback runs on core 0; keep formatting/drain off that core. */
    xTaskCreatePinnedToCore(att1_storage_drain_task, "drain",
                            (uint32_t)att1_storage_active()->drain_stack,
                            NULL, ATT1_PRIO_DRAIN, &att1_drain_task_handle, 1);
    xTaskCreatePinnedToCore(att1_storage_formatter_task, "fmt",
                            (uint32_t)att1_storage_active()->formatter_stack,
                            NULL, ATT1_PRIO_FORMATTER,
                            &att1_formatter_task_handle, 1);
#else
    /* Single core: all tasks are unpinned; Wi-Fi callbacks still have the
     * highest priority and the workers run in the gaps between callbacks. */
    xTaskCreate(att1_storage_drain_task, "drain",
                (uint32_t)att1_storage_active()->drain_stack,
                NULL, ATT1_PRIO_DRAIN, &att1_drain_task_handle);
    xTaskCreate(att1_storage_formatter_task, "fmt",
                (uint32_t)att1_storage_active()->formatter_stack,
                NULL, ATT1_PRIO_FORMATTER, &att1_formatter_task_handle);
#endif
    xTaskCreate(command_task, "cmd", 8192, NULL,
                ATT1_PRIO_COMMAND, &att1_command_task_handle);
}
