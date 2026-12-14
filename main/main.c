/*
 * ESP32-S3 UHF RFID Reader USB Bridge (USB-Serial/JTAG COM Port)
 *
 * Hardware (ESP32-S3-DevKitC-1):
 *   - UART1 TX: GPIO 17 -> Connect to UHF RFID Module RXD
 *   - UART1 RX: GPIO 18 -> Connect to UHF RFID Module TXD
 *   - GND: Ground reference
 *   - Baud Rate: 115200
 *   - Native USB Port (USB-Serial/JTAG, VID 303A:1001): Virtual COM port for
 *     high-speed binary RFID frame streaming to the desktop Python GUI app.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "driver/usb_serial_jtag.h"

#define TAG "UHF_RFID_USB"

/* USB-Serial/JTAG (Native ESP32-S3 USB Port, VID 303A:1001) Configuration */
#define USB_JTAG_RX_BUF_SIZE        2048
#define USB_JTAG_TX_BUF_SIZE        4096

/* UART1 Hardware Configuration */
#define UART1_PORT_NUM              UART_NUM_1
#define UART1_TX_PIN                17
#define UART1_RX_PIN                18
#define UART1_BAUD_RATE             115200
#define UART1_RX_BUF_SIZE           16384
#define UART1_TX_BUF_SIZE           16384

/* RFID Protocol Settings */
#define PRESET_VALUE                0xFFFF
#define POLYNOMIAL                  0x8408

#define RFID_DEFAULT_ADDR           0x00
#define CMD_INVENTORY               0x01
#define RFID_DEFAULT_INTERVAL_MS    100
#define RFID_MIN_INTERVAL_MS        10
#define RFID_MAX_INTERVAL_MS        5000

/* Global State */
static bool s_auto_inventory_enabled = true;
static uint32_t s_inventory_interval_ms = RFID_DEFAULT_INTERVAL_MS;
static uint32_t s_cmd_send_count = 0;
static uint32_t s_resp_recv_count = 0;
static uint32_t s_crc_err_count = 0;

static const uint8_t s_inventory_params[] = { 0x05, 0x00 };

static unsigned int uiCrc16Cal(unsigned char const *pucY, unsigned char ucX)
{
    unsigned char ucI, ucJ;
    unsigned short int uiCrcValue = PRESET_VALUE;
    for (ucI = 0; ucI < ucX; ucI++) {
        uiCrcValue = uiCrcValue ^ *(pucY + ucI);
        for (ucJ = 0; ucJ < 8; ucJ++) {
            if (uiCrcValue & 0x0001) {
                uiCrcValue = (uiCrcValue >> 1) ^ POLYNOMIAL;
            } else {
                uiCrcValue = (uiCrcValue >> 1);
            }
        }
    }
    return uiCrcValue;
}

static size_t rfid_build_command(uint8_t *frame_out, uint8_t adr, uint8_t cmd, const uint8_t *data, uint8_t data_len)
{
    uint8_t len = data_len + 4;
    frame_out[0] = len;
    frame_out[1] = adr;
    frame_out[2] = cmd;
    if (data && data_len > 0) {
        memcpy(&frame_out[3], data, data_len);
    }
    uint16_t crc = (uint16_t)uiCrc16Cal(frame_out, 3 + data_len);
    frame_out[3 + data_len] = (uint8_t)(crc & 0xFF);
    frame_out[4 + data_len] = (uint8_t)((crc >> 8) & 0xFF);
    return len + 1;
}

static void rfid_send_inventory_cmd(uint8_t adr)
{
    uint8_t cmd_frame[16];
    size_t frame_len = rfid_build_command(cmd_frame, adr, CMD_INVENTORY, s_inventory_params, sizeof(s_inventory_params));
    uart_write_bytes(UART1_PORT_NUM, (const char *)cmd_frame, frame_len);
    s_cmd_send_count++;
}

static void handle_host_rx(const uint8_t *data, size_t len)
{
    if (data == NULL || len == 0) {
        return;
    }

    if ((len >= 3 && (memcmp(data, "INV", 3) == 0 || memcmp(data, "inv", 3) == 0)) ||
        (len >= 4 && (memcmp(data, "SCAN", 4) == 0 || memcmp(data, "scan", 4) == 0))) {
        rfid_send_inventory_cmd(RFID_DEFAULT_ADDR);
        return;
    } else if (len >= 5 && (memcmp(data, "START", 5) == 0 || memcmp(data, "start", 5) == 0)) {
        s_auto_inventory_enabled = true;
        return;
    } else if (len >= 4 && (memcmp(data, "STOP", 4) == 0 || memcmp(data, "stop", 4) == 0)) {
        s_auto_inventory_enabled = false;
        return;
    } else if (len >= 5 && (memcmp(data, "RATE ", 5) == 0 || memcmp(data, "rate ", 5) == 0)) {
        char num_buf[16];
        size_t copy_len = len - 5;
        if (copy_len >= sizeof(num_buf)) {
            copy_len = sizeof(num_buf) - 1;
        }
        memcpy(num_buf, &data[5], copy_len);
        num_buf[copy_len] = '\0';
        long val = strtol(num_buf, NULL, 10);
        if (val >= RFID_MIN_INTERVAL_MS && val <= RFID_MAX_INTERVAL_MS) {
            s_inventory_interval_ms = (uint32_t)val;
        }
        return;
    }

    uart_write_bytes(UART1_PORT_NUM, (const char *)data, len);
}

static void rfid_uart_task(void *pvParameters)
{
    uint8_t rx_raw[512];
    uint8_t rx_frame_buf[1024];
    size_t rx_buf_len = 0;
    int64_t last_cmd_time_us = 0;

    while (1) {
        int64_t now_us = esp_timer_get_time();

        if (s_auto_inventory_enabled) {
            if ((now_us - last_cmd_time_us) >= ((int64_t)s_inventory_interval_ms * 1000LL)) {
                rfid_send_inventory_cmd(RFID_DEFAULT_ADDR);
                last_cmd_time_us = esp_timer_get_time();
            }
        }

        size_t buffered_len = 0;
        uart_get_buffered_data_len(UART1_PORT_NUM, &buffered_len);

        int bytes_read = 0;
        if (buffered_len > 0) {
            size_t to_read = buffered_len < sizeof(rx_raw) ? buffered_len : sizeof(rx_raw);
            bytes_read = uart_read_bytes(UART1_PORT_NUM, rx_raw, to_read, 0);
        } else {
            /* Sleep briefly until at least 1 byte arrives so we don't spin or stall 20 ms */
            bytes_read = uart_read_bytes(UART1_PORT_NUM, rx_raw, 1, pdMS_TO_TICKS(2));
            if (bytes_read > 0) {
                uart_get_buffered_data_len(UART1_PORT_NUM, &buffered_len);
                if (buffered_len > 0) {
                    size_t extra_max = sizeof(rx_raw) - (size_t)bytes_read;
                    size_t extra_to_read = buffered_len < extra_max ? buffered_len : extra_max;
                    if (extra_to_read > 0) {
                        int extra = uart_read_bytes(UART1_PORT_NUM, &rx_raw[bytes_read], extra_to_read, 0);
                        if (extra > 0) {
                            bytes_read += extra;
                        }
                    }
                }
            }
        }

        if (bytes_read > 0) {
            if (rx_buf_len + (size_t)bytes_read <= sizeof(rx_frame_buf)) {
                memcpy(&rx_frame_buf[rx_buf_len], rx_raw, (size_t)bytes_read);
                rx_buf_len += (size_t)bytes_read;
            } else {
                rx_buf_len = 0;
                if ((size_t)bytes_read <= sizeof(rx_frame_buf)) {
                    memcpy(rx_frame_buf, rx_raw, (size_t)bytes_read);
                    rx_buf_len = (size_t)bytes_read;
                }
            }

            while (rx_buf_len >= 5) {
                uint8_t len_field = rx_frame_buf[0];
                size_t expected_frame_len = (size_t)len_field + 1;

                if (len_field < 4 || len_field > 250) {
                    memmove(&rx_frame_buf[0], &rx_frame_buf[1], --rx_buf_len);
                    continue;
                }

                if (rx_buf_len < expected_frame_len) {
                    break;
                }

                uint16_t crc_check = (uint16_t)uiCrc16Cal(rx_frame_buf, expected_frame_len);
                if (crc_check == 0x0000) {
                    s_resp_recv_count++;
                    usb_serial_jtag_write_bytes(rx_frame_buf, expected_frame_len, pdMS_TO_TICKS(10));

                    rx_buf_len -= expected_frame_len;
                    if (rx_buf_len > 0) {
                        memmove(&rx_frame_buf[0], &rx_frame_buf[expected_frame_len], rx_buf_len);
                    }
                } else {
                    s_crc_err_count++;
                    memmove(&rx_frame_buf[0], &rx_frame_buf[1], --rx_buf_len);
                }
            }
        }

        uint8_t usb_rx[128];
        int usb_bytes = usb_serial_jtag_read_bytes(usb_rx, sizeof(usb_rx), 0);
        if (usb_bytes > 0) {
            handle_host_rx(usb_rx, (size_t)usb_bytes);
        }
    }
}

static esp_err_t init_usb_serial_jtag(void)
{
    usb_serial_jtag_driver_config_t usb_cfg = {
        .rx_buffer_size = USB_JTAG_RX_BUF_SIZE,
        .tx_buffer_size = USB_JTAG_TX_BUF_SIZE,
    };
    return usb_serial_jtag_driver_install(&usb_cfg);
}

static esp_err_t init_uart1(void)
{
    const uart_config_t uart_config = {
        .baud_rate = UART1_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_driver_install(UART1_PORT_NUM, UART1_RX_BUF_SIZE, UART1_TX_BUF_SIZE, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART1_PORT_NUM, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(UART1_PORT_NUM, UART1_TX_PIN, UART1_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    return ESP_OK;
}

void app_main(void)
{
    ESP_LOGI(TAG, "Starting ESP32-S3 UHF RFID Reader USB Bridge (UART1 TX=%d RX=%d @ %d)",
             UART1_TX_PIN, UART1_RX_PIN, UART1_BAUD_RATE);

    ESP_ERROR_CHECK(init_uart1());
    ESP_ERROR_CHECK(init_usb_serial_jtag());

    /* Silence routine console logs so USB-Serial/JTAG binary frames stay clean */
    esp_log_level_set("*", ESP_LOG_NONE);

    xTaskCreate(rfid_uart_task, "rfid_uart_task", 4096, NULL, 10, NULL);
}
