#include "att1_protocol.h"

#include <string.h>

static uint32_t crc32_table[4][256];

void att1_crc32_init(void)
{
    for (uint32_t i = 0; i < 256u; i++) {
        uint32_t c = i;
        for (int k = 0; k < 8; k++) {
            c = (c & 1u) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
        }
        crc32_table[0][i] = c;
    }
    for (int t = 1; t < 4; t++) {
        for (uint32_t i = 0; i < 256u; i++) {
            uint32_t c = crc32_table[t - 1][i];
            crc32_table[t][i] = (c >> 8) ^ crc32_table[0][c & 0xFFu];
        }
    }
}

uint32_t att1_crc32_update(uint32_t crc, const uint8_t *buf, uint32_t len)
{
    crc = ~crc;
    while (len >= 4u) {
        uint32_t w = (uint32_t)buf[0] | ((uint32_t)buf[1] << 8) |
                     ((uint32_t)buf[2] << 16) | ((uint32_t)buf[3] << 24);
        w ^= crc;
        crc = crc32_table[3][ w        & 0xFFu] ^
              crc32_table[2][(w >>  8) & 0xFFu] ^
              crc32_table[1][(w >> 16) & 0xFFu] ^
              crc32_table[0][(w >> 24) & 0xFFu];
        buf += 4;
        len -= 4;
    }
    while (len-- != 0u) {
        crc = crc32_table[0][(crc ^ *buf++) & 0xFFu] ^ (crc >> 8);
    }
    return ~crc;
}

att1_header_err_t att1_compute_header_len(const uint8_t *data, uint16_t len,
                                          uint16_t stored, uint16_t *out_hlen)
{
    if (len < 2) return ATT1_HDR_ERR_SHORT;
    uint16_t fc = att1_get_le16(data);
    uint8_t ver     =  fc       & 0x03u;
    uint8_t type    = (fc >> 2) & 0x03u;
    uint8_t subtype = (fc >> 4) & 0x0Fu;
    uint8_t tods    = (fc >> 8) & 0x01u;
    uint8_t fromds  = (fc >> 9) & 0x01u;
    uint8_t order   = (fc >> 15) & 0x01u;
    bool qos = (type == 2) && ((subtype & 0x08u) != 0);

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
                return ATT1_HDR_ERR_BAD_CTRL;
        }
    } else if (type == 2) {
        hlen = 24;
        if (tods && fromds) hlen += 6;
        if (qos) hlen += 2;
        if (order) hlen += 4;
    } else {
        return (ver == 0) ? ATT1_HDR_ERR_TYPE3_V0 : ATT1_HDR_ERR_TYPE3;
    }
    if (hlen > len) return ATT1_HDR_ERR_TRUNC;
    if (hlen > stored) return ATT1_HDR_ERR_PREFIX;
    *out_hlen = hlen;
    return ATT1_HDR_OK;
}

void att1_build_rx_header(uint8_t out[16], uint8_t subtype,
                          uint32_t frame_number, uint32_t checksum,
                          uint16_t field_len, int8_t rssi, uint8_t rate,
                          uint8_t channel)
{
    out[0] = ATT1_MSG_START;
    out[1] = ATT1_OP_RX;
    out[2] = subtype;
    att1_put_le32(out + 3, frame_number);
    att1_put_le32(out + 7, checksum);
    att1_put_le16(out + 11, field_len);
    out[13] = (uint8_t)rssi;
    out[14] = rate;
    out[15] = channel;
}

void att1_build_rx_short_trailer(uint8_t out[5], uint32_t bytes_queued)
{
    att1_put_le32(out, bytes_queued);
    out[4] = ATT1_MSG_END;
}

void att1_build_rx_long_trailer(uint8_t out[7], uint16_t body_len,
                                uint32_t bytes_queued)
{
    att1_put_le16(out, body_len);
    att1_put_le32(out + 2, bytes_queued);
    out[6] = ATT1_MSG_END;
}
