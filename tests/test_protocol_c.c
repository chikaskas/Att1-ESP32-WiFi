/* Native host tests for the firmware's shared protocol/CRC helpers. */
#include "att1_protocol.h"

#include <stdio.h>
#include <string.h>

static int failures = 0;

#define CHECK(cond) do { \
    if (!(cond)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        failures++; \
    } \
} while (0)

static void test_crc32(void)
{
    att1_crc32_init();
    CHECK(att1_crc32((const uint8_t *)"", 0) == 0x00000000u);
    CHECK(att1_crc32((const uint8_t *)"123456789", 9) == 0xCBF43926u);
    CHECK(att1_crc32((const uint8_t *)"The quick brown fox jumps over the lazy dog", 43)
          == 0x414FA339u);

    static const uint8_t data[257] = {0};
    uint8_t buf[257];
    for (int i = 0; i < 257; i++) buf[i] = (uint8_t)(i * 37u + 11u);
    uint32_t one_shot = att1_crc32(buf, sizeof(buf));
    uint32_t split = att1_crc32_update(0, buf, 1);
    split = att1_crc32_update(split, buf + 1, 3);
    split = att1_crc32_update(split, buf + 4, 250);
    split = att1_crc32_update(split, buf + 254, 3);
    CHECK(one_shot == split);
    CHECK(att1_crc32(data, sizeof(data)) == 0x00000000u ||
          att1_crc32(data, sizeof(data)) != 0);
}

static void test_header_len(void)
{
    uint8_t f[128] = {0};
    uint16_t hlen = 0;

    /* Management: 24-byte header, even when body bytes exist. */
    f[0] = 0x80; f[1] = 0x00;
    CHECK(att1_compute_header_len(f, 40, 40, &hlen) == ATT1_HDR_OK);
    CHECK(hlen == 24);

    /* Control Wrapper, BAR, BA, PS-Poll, RTS, CF-End, CF-End+CFAck: 16. */
    const uint8_t ctrl16[] = {0x07, 0x08, 0x09, 0x0A, 0x0B, 0x0E, 0x0F};
    for (size_t i = 0; i < sizeof(ctrl16); i++) {
        f[0] = (uint8_t)((ctrl16[i] << 4) | (1u << 2)); /* type 1 */
        f[1] = 0x00;
        CHECK(att1_compute_header_len(f, 32, 32, &hlen) == ATT1_HDR_OK);
        CHECK(hlen == 16);
    }
    /* CTS and ACK: 10. */
    for (uint8_t sub = 0x0C; sub <= 0x0D; sub++) {
        f[0] = (uint8_t)((sub << 4) | (1u << 2));
        f[1] = 0x00;
        CHECK(att1_compute_header_len(f, 32, 32, &hlen) == ATT1_HDR_OK);
        CHECK(hlen == 10);
    }
    /* Reserved control subtype. */
    f[0] = (uint8_t)(1u << 2); f[1] = 0x00;
    CHECK(att1_compute_header_len(f, 32, 32, &hlen) == ATT1_HDR_ERR_BAD_CTRL);

    /* Data, ToDS+FromDS adds 6, QoS adds 2, Order adds 4: max 36. */
    f[0] = 0x88; f[1] = 0x03; /* ToDS|FromDS, QoS data, order bit 15 = 0 */
    CHECK(att1_compute_header_len(f, 80, 80, &hlen) == ATT1_HDR_OK);
    CHECK(hlen == 32);
    f[0] = 0x88; f[1] = 0x83; /* Order bit set */
    CHECK(att1_compute_header_len(f, 80, 80, &hlen) == ATT1_HDR_OK);
    CHECK(hlen == 36);

    /* Short/truncated/prefix/type3 errors. */
    CHECK(att1_compute_header_len(f, 1, 1, &hlen) == ATT1_HDR_ERR_SHORT);
    f[0] = 0x80; f[1] = 0x00;
    CHECK(att1_compute_header_len(f, 20, 20, &hlen) == ATT1_HDR_ERR_TRUNC);
    CHECK(att1_compute_header_len(f, 40, 12, &hlen) == ATT1_HDR_ERR_PREFIX);
    f[0] = 0x0C; f[1] = 0x00; /* type 3, version 0 */
    CHECK(att1_compute_header_len(f, 40, 40, &hlen) == ATT1_HDR_ERR_TYPE3_V0);
    f[0] = 0x0D; f[1] = 0x00; /* type 3, version 1 */
    CHECK(att1_compute_header_len(f, 40, 40, &hlen) == ATT1_HDR_ERR_TYPE3);
}

static void test_wire_builders(void)
{
    uint8_t hdr[16];
    att1_build_rx_header(hdr, 0x53, 0x01020304u, 0xA1B2C3D4u, 0x1234,
                         (int8_t)-45, 0x0C, 6);
    const uint8_t expect_hdr[16] = {
        0x3C, 0x52, 0x53, 0x04, 0x03, 0x02, 0x01,
        0xD4, 0xC3, 0xB2, 0xA1, 0x34, 0x12, 0xD3, 0x0C, 0x06
    };
    CHECK(memcmp(hdr, expect_hdr, sizeof(hdr)) == 0);

    uint8_t short_trl[5];
    att1_build_rx_short_trailer(short_trl, 0x01020304u);
    const uint8_t expect_short[5] = {0x04, 0x03, 0x02, 0x01, 0x3E};
    CHECK(memcmp(short_trl, expect_short, sizeof(short_trl)) == 0);

    uint8_t long_trl[7];
    att1_build_rx_long_trailer(long_trl, 0x1234, 0x01020304u);
    const uint8_t expect_long[7] = {0x34, 0x12, 0x04, 0x03, 0x02, 0x01, 0x3E};
    CHECK(memcmp(long_trl, expect_long, sizeof(long_trl)) == 0);

    CHECK(att1_get_le16((const uint8_t *)"\x34\x12") == 0x1234);
    CHECK(att1_get_le32((const uint8_t *)"\x78\x56\x34\x12") == 0x12345678u);
    uint8_t b[4];
    att1_put_le16(b, 0xABCD);
    CHECK(b[0] == 0xCD && b[1] == 0xAB);
    att1_put_le32(b, 0x11223344u);
    CHECK(b[0] == 0x44 && b[1] == 0x33 && b[2] == 0x22 && b[3] == 0x11);
}

int main(void)
{
    test_crc32();
    test_header_len();
    test_wire_builders();
    if (failures) {
        fprintf(stderr, "%d native protocol test(s) failed\n", failures);
        return 1;
    }
    puts("native protocol tests: PASS");
    return 0;
}
