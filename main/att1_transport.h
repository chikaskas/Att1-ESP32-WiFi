/* Host serial transport abstraction (UART or native USB-Serial/JTAG). */
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"

esp_err_t att1_transport_init(void);
const char *att1_transport_name(void);

void att1_transport_write(const uint8_t *data, size_t len);
int att1_transport_read(uint8_t *buf, uint32_t n, TickType_t ticks);
int att1_transport_read_exact(uint8_t *buf, int n, int timeout_ms);
void att1_transport_wait_for_start(void);
uint32_t att1_transport_pending_estimate(void);
