/* Shared wire protocol, header parsing and portable CRC32 helpers. */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define ATT1_MSG_START 0x3Cu
#define ATT1_MSG_END   0x3Eu

#define ATT1_OP_POLL        0x41u
#define ATT1_OP_SET_CHANNEL 0x43u
#define ATT1_OP_SET_MAX_LEN 0x4Cu
#define ATT1_OP_TX_FRAME    0x53u
#define ATT1_OP_RX          0x52u
#define ATT1_OP_GET_STATS   0x47u

#define ATT1_NACK_BAD_LEN    0x01u
#define ATT1_NACK_DRV_REJECT 0x02u
#define ATT1_NACK_NO_MEM     0x03u
#define ATT1_NACK_BAD_IF     0x04u
#define ATT1_NACK_CRC        0x05u
#define ATT1_NACK_UNKNOWN    0xFFu

#define ATT1_HEADER_PREFIX 64u

typedef enum {
    ATT1_HDR_OK = 0,
    ATT1_HDR_ERR_SHORT,       /* len < 2 */
    ATT1_HDR_ERR_TYPE3,       /* type 3 with non-zero protocol version */
    ATT1_HDR_ERR_TYPE3_V0,    /* type 3 (Extension), protocol version 0 */
    ATT1_HDR_ERR_BAD_CTRL,    /* unknown control subtype */
    ATT1_HDR_ERR_TRUNC,       /* header longer than frame */
    ATT1_HDR_ERR_PREFIX,      /* header longer than stored prefix */
} att1_header_err_t;

static inline uint16_t att1_get_le16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static inline uint32_t att1_get_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline void att1_put_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static inline void att1_put_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

void att1_crc32_init(void);
uint32_t att1_crc32_update(uint32_t crc, const uint8_t *buf, uint32_t len);

static inline uint32_t att1_crc32(const uint8_t *buf, uint32_t len)
{
    return att1_crc32_update(0, buf, len);
}

att1_header_err_t att1_compute_header_len(const uint8_t *data, uint16_t len,
                                          uint16_t stored, uint16_t *out_hlen);

void att1_build_rx_header(uint8_t out[16], uint8_t subtype,
                          uint32_t frame_number, uint32_t checksum,
                          uint16_t field_len, int8_t rssi, uint8_t rate,
                          uint8_t channel);
void att1_build_rx_short_trailer(uint8_t out[5], uint32_t bytes_queued);
void att1_build_rx_long_trailer(uint8_t out[7], uint16_t body_len,
                                uint32_t bytes_queued);
