#include "att1_transport.h"
#include "att1_protocol.h"

#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#if defined(CONFIG_ATT1_HOST_TRANSPORT_USB_SERIAL_JTAG) && \
    CONFIG_ATT1_HOST_TRANSPORT_USB_SERIAL_JTAG
#include "driver/usb_serial_jtag.h"
#include "hal/usb_serial_jtag_ll.h"
#define ATT1_USE_USB_JTAG 1
#else
#include "driver/uart.h"
#include "hal/uart_ll.h"
#define ATT1_USE_USB_JTAG 0
#endif

#if !ATT1_USE_USB_JTAG
#ifndef CONFIG_ATT1_UART_BAUD
#define CONFIG_ATT1_UART_BAUD 921600
#endif
#ifndef CONFIG_ATT1_UART_TX_BUF_SIZE
#define CONFIG_ATT1_UART_TX_BUF_SIZE 8192
#endif
#ifndef CONFIG_ATT1_UART_RX_BUF_SIZE
#define CONFIG_ATT1_UART_RX_BUF_SIZE 4096
#endif
#define ATT1_HOST_UART UART_NUM_0
#else
#ifndef CONFIG_ATT1_USB_TX_BUF_SIZE
#define CONFIG_ATT1_USB_TX_BUF_SIZE 8192
#endif
#ifndef CONFIG_ATT1_USB_RX_BUF_SIZE
#define CONFIG_ATT1_USB_RX_BUF_SIZE 4096
#endif
#endif

esp_err_t att1_transport_init(void)
{
#if ATT1_USE_USB_JTAG
    usb_serial_jtag_driver_config_t usb_cfg = {
        .tx_buffer_size = CONFIG_ATT1_USB_TX_BUF_SIZE,
        .rx_buffer_size = CONFIG_ATT1_USB_RX_BUF_SIZE,
    };
    return usb_serial_jtag_driver_install(&usb_cfg);
#else
    uart_config_t uart_cfg = {
        .baud_rate  = CONFIG_ATT1_UART_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    esp_err_t err = uart_driver_install(ATT1_HOST_UART,
                                        CONFIG_ATT1_UART_RX_BUF_SIZE,
                                        CONFIG_ATT1_UART_TX_BUF_SIZE,
                                        0, NULL, 0);
    if (err != ESP_OK) return err;
    return uart_param_config(ATT1_HOST_UART, &uart_cfg);
#endif
}

const char *att1_transport_name(void)
{
#if ATT1_USE_USB_JTAG
    return "usb-serial-jtag";
#else
    return "uart";
#endif
}

void att1_transport_write(const uint8_t *data, size_t len)
{
#if ATT1_USE_USB_JTAG
    while (len > 0) {
        int n = usb_serial_jtag_write_bytes(data, len, portMAX_DELAY);
        if (n > 0) {
            data += n;
            len -= (size_t)n;
        } else {
            vTaskDelay(1);
        }
    }
#else
    uart_write_bytes(ATT1_HOST_UART, (const char *)data, len);
#endif
}

int att1_transport_read(uint8_t *buf, uint32_t n, TickType_t ticks)
{
#if ATT1_USE_USB_JTAG
    return usb_serial_jtag_read_bytes(buf, n, ticks);
#else
    return uart_read_bytes(ATT1_HOST_UART, buf, n, ticks);
#endif
}

int att1_transport_read_exact(uint8_t *buf, int n, int timeout_ms)
{
    int got = 0;
    while (got < n) {
        int r = att1_transport_read(buf + got, (uint32_t)(n - got),
                                    pdMS_TO_TICKS(timeout_ms));
        if (r <= 0) return -1;
        got += r;
    }
    return 0;
}

void att1_transport_wait_for_start(void)
{
    uint8_t b;
    while (1) {
        int r = att1_transport_read(&b, 1, portMAX_DELAY);
        if (r == 1 && b == ATT1_MSG_START) return;
    }
}

uint32_t att1_transport_pending_estimate(void)
{
#if ATT1_USE_USB_JTAG
    /* The USB-Serial/JTAG driver does not expose its TX ring occupancy.
     * Keep the same 0-or-64-byte approximation used by the C3 profile build. */
    return usb_serial_jtag_ll_txfifo_writable() ? 0u : 64u;
#else
    uint32_t fifo_free = uart_ll_get_txfifo_len(UART_LL_GET_HW(ATT1_HOST_UART));
    return (fifo_free >= UART_LL_FIFO_DEF_LEN) ? 0u
                                               : (UART_LL_FIFO_DEF_LEN - fifo_free);
#endif
}
