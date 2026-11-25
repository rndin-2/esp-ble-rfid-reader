/*
 * ESP32-S3 UHF RFID Reader Master Bridge with Bluetooth LE
 *
 * Hardware (ESP32-S3-DevKitC-1):
 *   - UART1 TX: GPIO 17 -> Connect to UHF RFID Module RXD
 *   - UART1 RX: GPIO 18 -> Connect to UHF RFID Module TXD
 *   - GND: Ground reference
 *   - Baud Rate: 115200 (Default, configurable)
 *
 * Protocol Specifications:
 *   - 3.1 Host Command:    Len, Adr, Cmd, Data[], LSB-CRC16, MSB-CRC16
 *   - 3.2 Reader Response: Len, Adr, reCmd, Status, Data[], LSB-CRC16, MSB-CRC16
 *   - CRC16: POLYNOMIAL 0x8408, PRESET_VALUE 0xFFFF
 *
 * Operation:
 *   1. Sends Tag Inventory Command (Cmd = 0x01) to RFID module.
 *   2. Receives and verifies reader response frame via CRC-16.
 *   3. Transmits the response frame as-is over Bluetooth LE (NUS).
 *   4. Logs outgoing commands, incoming responses, and CRC verification status.
 */

#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "ble_uart.h"

#define TAG "UHF_RFID_APP"

/* UART1 Hardware Configuration */
#define UART1_PORT_NUM          UART_NUM_1
#define UART1_TX_PIN            17
#define UART1_RX_PIN            18
#define UART1_BAUD_RATE         115200      /* Set to your RFID module baud rate (e.g. 57600 or 115200) */
#define UART1_RX_BUF_SIZE       16384
#define UART1_TX_BUF_SIZE       16384

/* RFID Protocol Settings */
#define PRESET_VALUE            0xFFFF
#define POLYNOMIAL              0x8408

#define RFID_DEFAULT_ADDR       0x00        /* Reader address (0x00 default, 0xFF broadcast) */
#define CMD_INVENTORY           0x01        /* Tag Inventory command code */

/* Inventory Polling Interval */
#define RFID_INVENTORY_INTERVAL_MS  600     /* Automatic inventory scan cycle (ms) - allows 500ms scan time */

/* Global State */
static bool s_auto_inventory_enabled = true;
static uint32_t s_cmd_send_count = 0;
static uint32_t s_resp_recv_count = 0;
static uint32_t s_crc_err_count = 0;

/* Sample inventory command parameters: { 0x05, 0x00 } -> 06 00 01 05 00 74 2F */
static const uint8_t s_inventory_params[] = { 0x05, 0x00 };

/*
 * C language algorithm of CRC16:
 * Polynomial: 0x8408, Preset: 0xFFFF
 * A 0x0000 return value indicates the input data passed CRC16 verification.
 */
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

/*
 * Build Host Command Frame (Section 3.1):
 * [Len] [Adr] [Cmd] [Data[]] [LSB-CRC16] [MSB-CRC16]
 * Len = length of Data[] + 4
 * Returns total frame size (Len + 1).
 */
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
    frame_out[3 + data_len] = (uint8_t)(crc & 0xFF);        /* LSB-CRC16 */
    frame_out[4 + data_len] = (uint8_t)((crc >> 8) & 0xFF); /* MSB-CRC16 */
    return len + 1;
}

/* Helper: Send Tag Inventory Command (Cmd = 0x01) to RFID Reader */
static void rfid_send_inventory_cmd(uint8_t adr)
{
    uint8_t cmd_frame[16];
    size_t frame_len = rfid_build_command(cmd_frame, adr, CMD_INVENTORY, s_inventory_params, sizeof(s_inventory_params));

    // Transmit out UART1 TX (pin 17) to RFID reader
    uart_write_bytes(UART1_PORT_NUM, (const char *)cmd_frame, frame_len);
    s_cmd_send_count++;

    uint16_t crc = cmd_frame[frame_len - 2] | (cmd_frame[frame_len - 1] << 8);
    ESP_LOGI(TAG, "TX -> RFID [Cmd #%" PRIu32 "]: Inventory (Cmd: 0x%02X, Adr: 0x%02X, Len: %u, CRC: 0x%04X)",
             s_cmd_send_count, CMD_INVENTORY, adr, (unsigned)cmd_frame[0], crc);
    ESP_LOG_BUFFER_HEX_LEVEL(TAG, cmd_frame, frame_len, ESP_LOG_INFO);
}

/* Status Code Description Helper */
static const char *get_rfid_status_desc(uint8_t status)
{
    switch (status) {
        case 0x00: return "Success / OK";
        case 0x01: return "Inventory Complete (Tags Returned)";
        case 0x02: return "Inventory ScanTime Overflow";
        case 0x03: return "More Data / Split Packet";
        case 0x04: return "Reader Memory Full";
        case 0xFB: return "No Tag Found in Field";
        case 0xFC: return "Command Parameter Error";
        case 0xFF: return "Command Execution Failure";
        default:   return "Unknown Status";
    }
}

/* Callback: Data received from Phone/Web via BLE RX Characteristic */
static void ble_uart_on_rx_handler(const uint8_t *data, size_t len)
{
    if (data == NULL || len == 0) {
        return;
    }

    ESP_LOGI(TAG, "BLE -> ESP32: Received %u bytes from central", (unsigned)len);
    ESP_LOG_BUFFER_HEX_LEVEL(TAG, data, len, ESP_LOG_INFO);

    // Handle text control commands
    if (len >= 3 && (memcmp(data, "INV", 3) == 0 || memcmp(data, "inv", 3) == 0 ||
                     memcmp(data, "SCAN", 4) == 0 || memcmp(data, "scan", 4) == 0)) {
        ESP_LOGI(TAG, "BLE triggered manual Inventory scan");
        rfid_send_inventory_cmd(RFID_DEFAULT_ADDR);
        return;
    } else if (len >= 5 && (memcmp(data, "START", 5) == 0 || memcmp(data, "start", 5) == 0)) {
        s_auto_inventory_enabled = true;
        ESP_LOGI(TAG, "Continuous Auto-Inventory Started");
        return;
    } else if (len >= 4 && (memcmp(data, "STOP", 4) == 0 || memcmp(data, "stop", 4) == 0)) {
        s_auto_inventory_enabled = false;
        ESP_LOGI(TAG, "Continuous Auto-Inventory Stopped");
        return;
    }

    // Otherwise, forward raw bytes directly to RFID module on UART1 TX (pin 17)
    uart_write_bytes(UART1_PORT_NUM, (const char *)data, len);
}

/* FreeRTOS Task: Manages Inventory Command Transmission & Response Reception */
static void rfid_uart_task(void *pvParameters)
{
    uint8_t rx_raw[512];
    uint8_t rx_frame_buf[1024];
    size_t rx_buf_len = 0;
    int64_t last_cmd_time_us = 0;

    ESP_LOGI(TAG, "UHF RFID Master Task started. Listening on GPIO %d (RX), transmitting on GPIO %d (TX).",
             UART1_RX_PIN, UART1_TX_PIN);

    while (1) {
        int64_t now_us = esp_timer_get_time();

        // 1. Periodically send Tag Inventory Command (Cmd = 0x01)
        if (s_auto_inventory_enabled) {
            if ((now_us - last_cmd_time_us) >= (RFID_INVENTORY_INTERVAL_MS * 1000LL)) {
                rfid_send_inventory_cmd(RFID_DEFAULT_ADDR);
                last_cmd_time_us = esp_timer_get_time();
            }
        }

        // 2. Read incoming serial bytes from RFID module
        int bytes_read = uart_read_bytes(UART1_PORT_NUM, rx_raw, sizeof(rx_raw), pdMS_TO_TICKS(20));
        if (bytes_read > 0) {
            // Append to frame buffer
            if (rx_buf_len + bytes_read <= sizeof(rx_frame_buf)) {
                memcpy(&rx_frame_buf[rx_buf_len], rx_raw, bytes_read);
                rx_buf_len += bytes_read;
            } else {
                // Buffer overflow protection: reset and start fresh
                ESP_LOGW(TAG, "Rx frame accumulation buffer overflow! Resetting buffer.");
                rx_buf_len = 0;
            }

            // 3. Process accumulated response frames (Section 3.2)
            // Minimum response frame is Len=5 (Adr, reCmd, Status, LSB-CRC, MSB-CRC -> total 6 bytes)
            while (rx_buf_len >= 5) {
                uint8_t len_field = rx_frame_buf[0];
                size_t expected_frame_len = (size_t)len_field + 1;

                // Validate reasonable frame length (between 5 and 255)
                if (len_field < 4 || len_field > 250) {
                    // Invalid length byte: slide buffer by 1 byte to find valid frame header
                    memmove(&rx_frame_buf[0], &rx_frame_buf[1], --rx_buf_len);
                    continue;
                }

                // If full frame hasn't arrived yet, wait for more bytes
                if (rx_buf_len < expected_frame_len) {
                    break;
                }

                // 4. Verify Frame using CRC16 algorithm
                // A 0x0000 return value indicates the input data passed CRC16 verification
                uint16_t crc_check = (uint16_t)uiCrc16Cal(rx_frame_buf, expected_frame_len);

                if (crc_check == 0x0000) {
                    // Frame is verified and intact!
                    s_resp_recv_count++;
                    uint8_t adr    = rx_frame_buf[1];
                    uint8_t reCmd  = rx_frame_buf[2];
                    uint8_t status = rx_frame_buf[3];
                    uint16_t crc   = rx_frame_buf[expected_frame_len - 2] | (rx_frame_buf[expected_frame_len - 1] << 8);

                    ESP_LOGI(TAG, "RX <- RFID [Resp #%" PRIu32 "]: %zu bytes [Len: %u, Adr: 0x%02X, reCmd: 0x%02X, Status: 0x%02X (%s), CRC: 0x%04X - VALID]",
                             s_resp_recv_count, expected_frame_len, len_field, adr, reCmd, status, get_rfid_status_desc(status), crc);
                    ESP_LOG_BUFFER_HEX_LEVEL(TAG, rx_frame_buf, expected_frame_len, ESP_LOG_INFO);

                    // 5. Send the entire response frame as-is over Bluetooth LE
                    if (ble_uart_is_connected()) {
                        int err = ble_uart_tx(rx_frame_buf, expected_frame_len);
                        if (err == BLE_UART_OK) {
                            ESP_LOGD(TAG, "BLE -> Central: Sent %zu bytes response frame", expected_frame_len);
                        } else {
                            ESP_LOGW(TAG, "ble_uart_tx returned error %d", err);
                        }
                    }

                    // Slide buffer forward past this valid frame
                    rx_buf_len -= expected_frame_len;
                    if (rx_buf_len > 0) {
                        memmove(&rx_frame_buf[0], &rx_frame_buf[expected_frame_len], rx_buf_len);
                    }
                } else {
                    // CRC verification failed on this frame
                    s_crc_err_count++;
                    ESP_LOGW(TAG, "CRC Mismatch (calc: 0x%04X != 0x0000) on %zu bytes frame (Len field: %u). Sliding buffer...",
                             crc_check, expected_frame_len, len_field);
                    memmove(&rx_frame_buf[0], &rx_frame_buf[1], --rx_buf_len);
                }
            }
        }
    }
}

/* Initialize UART1 with Pin 17 (TX), Pin 18 (RX), and 16 KB Ring Buffers */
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

    ESP_LOGI(TAG, "UART1 initialized: TX=GPIO%d, RX=GPIO%d, Baud=%d (RX_Buf=%d, TX_Buf=%d)",
             UART1_TX_PIN, UART1_RX_PIN, UART1_BAUD_RATE, UART1_RX_BUF_SIZE, UART1_TX_BUF_SIZE);
    return ESP_OK;
}

void app_main(void)
{
    ESP_LOGI(TAG, "Starting ESP32-S3 UHF RFID Reader Master & BLE Bridge");

    /* 1. Initialize NVS (required for Bluetooth calibration) */
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    /* 2. Configure UART1 (TX: pin 17, RX: pin 18) */
    ESP_ERROR_CHECK(init_uart1());

    /* 3. Determine Bluetooth Device Name using MAC address suffix */
    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_BT);
    char device_name[32];
    snprintf(device_name, sizeof(device_name), "S3-RFID-%02X%02X", mac[4], mac[5]);
    ESP_LOGI(TAG, "BLE Device Name: %s", device_name);

    /* 4. Install and configure BLE UART (unencrypted for plug-and-play phone/web connection) */
    ble_uart_config_t ble_cfg = {
        .encrypted      = false,
        .device_name    = device_name,
        .ble_uart_on_rx = ble_uart_on_rx_handler,
    };
    ESP_ERROR_CHECK(ble_uart_install(&ble_cfg));

    /* 5. Start BLE advertising */
    ESP_ERROR_CHECK(ble_uart_open());
    ESP_LOGI(TAG, "BLE UART active and advertising as '%s'", device_name);

    /* 6. Start UHF RFID master communication task */
    xTaskCreate(rfid_uart_task, "rfid_uart_task", 4096, NULL, 10, NULL);
}
