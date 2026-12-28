/* RX storage backend interface: internal-SRAM ring or PSRAM output ring. */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define ATT1_RX_REC_FLAG_BODY_COMPLETE 0x01u
#define ATT1_RX_META_FLAG_DROP         0x02u

typedef struct {
    const char *name;
    bool uses_psram;
    size_t formatter_stack;
    size_t drain_stack;

    bool (*init)(void);
    void (*enqueue)(uint32_t frame_number, const uint8_t *payload,
                    uint16_t true_len, uint16_t stored_len,
                    bool body_complete, int8_t rssi, uint8_t rate,
                    uint8_t channel);
    void (*formatter_task)(void *arg);
    void (*drain_task)(void *arg);
    uint32_t (*pending_bytes)(void);
} att1_storage_ops_t;

bool att1_storage_init(void);
void att1_storage_enqueue(uint32_t frame_number, const uint8_t *payload,
                          uint16_t true_len, uint16_t stored_len,
                          bool body_complete, int8_t rssi, uint8_t rate,
                          uint8_t channel);
void att1_storage_formatter_task(void *arg);
void att1_storage_drain_task(void *arg);
uint32_t att1_storage_pending_bytes(void);
const char *att1_storage_name(void);
bool att1_storage_uses_psram(void);
const att1_storage_ops_t *att1_storage_active(void);
