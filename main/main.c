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
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "ble_uart.h"
#include "ble_hid.h"
#include "tinyusb.h"
#include "tinyusb_default_config.h"
#include "class/hid/hid_device.h"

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

/* BOOT Button & NVS Profile Persistence */
#define BOOT_BUTTON_GPIO            GPIO_NUM_0
#define BOOT_POLL_INTERVAL_MS       20
#define BOOT_DEBOUNCE_TICKS         3       /* 3 * 20ms = 60ms (> 50ms) */
#define NVS_NAMESPACE               "rfid_cfg"
#define NVS_KEY_BLE_MODE            "ble_mode"

typedef enum {
    BLE_MODE_UART = 0,
    BLE_MODE_HID  = 1,
} ble_profile_mode_t;

/* Global State */
static ble_profile_mode_t s_ble_mode = BLE_MODE_UART;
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
}

/* Callback: Data received from Phone/Web via BLE RX Characteristic */
static void ble_uart_on_rx_handler(const uint8_t *data, size_t len)
{
    if (data == NULL || len == 0) {
        return;
    }

    // Handle text control commands
    if (len >= 3 && (memcmp(data, "INV", 3) == 0 || memcmp(data, "inv", 3) == 0 ||
                     memcmp(data, "SCAN", 4) == 0 || memcmp(data, "scan", 4) == 0)) {
        rfid_send_inventory_cmd(RFID_DEFAULT_ADDR);
        return;
    } else if (len >= 5 && (memcmp(data, "START", 5) == 0 || memcmp(data, "start", 5) == 0)) {
        s_auto_inventory_enabled = true;
        return;
    } else if (len >= 4 && (memcmp(data, "STOP", 4) == 0 || memcmp(data, "stop", 4) == 0)) {
        s_auto_inventory_enabled = false;
        return;
    }

    // Otherwise, forward raw bytes directly to RFID module on UART1 TX (pin 17)
    uart_write_bytes(UART1_PORT_NUM, (const char *)data, len);
}

/************* TinyUSB HID Descriptors & Callbacks ****************/

#define TUSB_DESC_TOTAL_LEN      (TUD_CONFIG_DESC_LEN + CFG_TUD_HID * TUD_HID_DESC_LEN)

const uint8_t hid_report_descriptor[] = {
    TUD_HID_REPORT_DESC_KEYBOARD(HID_REPORT_ID(HID_ITF_PROTOCOL_KEYBOARD)),
};

const char *hid_string_descriptor[5] = {
    (char[]){0x09, 0x04},       // 0: Supported language English (0x0409)
    "Espressif Systems",        // 1: Manufacturer
    "ESP32-S3 RFID Keyboard",   // 2: Product
    "123456",                   // 3: Serial number
    "RFID HID Interface",       // 4: Interface
};

static const uint8_t hid_configuration_descriptor[] = {
    // Configuration number, interface count, string index, total length, attribute, power in mA
    TUD_CONFIG_DESCRIPTOR(1, 1, 0, TUSB_DESC_TOTAL_LEN, TUSB_DESC_CONFIG_ATT_REMOTE_WAKEUP, 100),

    // Interface number, string index, boot protocol, report descriptor len, EP In address, size & polling interval
    TUD_HID_DESCRIPTOR(0, 4, false, sizeof(hid_report_descriptor), 0x81, 16, 5),
};

uint8_t const *tud_hid_descriptor_report_cb(uint8_t instance)
{
    (void)instance;
    return hid_report_descriptor;
}

uint16_t tud_hid_get_report_cb(uint8_t instance, uint8_t report_id, hid_report_type_t report_type, uint8_t *buffer, uint16_t reqlen)
{
    (void)instance;
    (void)report_id;
    (void)report_type;
    (void)buffer;
    (void)reqlen;
    return 0;
}

void tud_hid_set_report_cb(uint8_t instance, uint8_t report_id, hid_report_type_t report_type, uint8_t const *buffer, uint16_t bufsize)
{
    (void)instance;
    (void)report_id;
    (void)report_type;
    (void)buffer;
    (void)bufsize;
}

/* HID EPC typing queue item */
typedef struct {
    char epc_str[64];
    size_t len;
} hid_epc_msg_t;

static QueueHandle_t s_hid_epc_queue = NULL;

/* Map ASCII character to standard USB/BLE HID Keyboard Usage ID */
static uint8_t ascii_to_hid_keycode(char c)
{
    if (c >= 'a' && c <= 'z') {
        return HID_KEY_A + (c - 'a');
    } else if (c >= 'A' && c <= 'Z') {
        return HID_KEY_A + (c - 'A');
    } else if (c >= '1' && c <= '9') {
        return HID_KEY_1 + (c - '1');
    } else if (c == '0') {
        return HID_KEY_0;
    } else if (c == '\n' || c == '\r') {
        return HID_KEY_ENTER;
    } else if (c == ' ') {
        return HID_KEY_SPACE;
    }
    return HID_KEY_NONE;
}

static bool ble_hid_is_ready(void)
{
    /* Do not gate on ble_hid_is_subscribed(): bonded reconnects often skip
     * rewriting the CCCD because NimBLE persists subscriptions in NVS. */
    return (s_ble_mode == BLE_MODE_HID) &&
           ble_hid_is_connected() &&
           ble_hid_is_encrypted();
}

/* Dedicated FreeRTOS task to type EPC keystrokes over BLE HID or USB HID Keyboard */
static void hid_typing_task(void *pvParameters)
{
    hid_epc_msg_t msg;
    while (1) {
        if (xQueueReceive(s_hid_epc_queue, &msg, portMAX_DELAY)) {
            /* In UART mode, BLE UART takes priority over USB HID */
            if (s_ble_mode == BLE_MODE_UART && ble_uart_is_connected()) {
                continue;
            }

            bool use_ble_hid = ble_hid_is_ready();

            for (size_t i = 0; i < msg.len; i++) {
                uint8_t keycode = ascii_to_hid_keycode(msg.epc_str[i]);
                if (keycode == HID_KEY_NONE) {
                    continue;
                }

                if (use_ble_hid) {
                    if (!ble_hid_is_ready()) {
                        break;
                    }
                    ble_hid_send_key(0, keycode);
                } else {
                    if (!tud_mounted()) {
                        break;
                    }
                    int wait_count = 50;
                    while (!tud_hid_n_ready(0) && wait_count-- > 0) {
                        vTaskDelay(pdMS_TO_TICKS(2));
                    }
                    if (!tud_hid_n_ready(0)) {
                        continue;
                    }

                    uint8_t report_key[6] = { keycode, 0, 0, 0, 0, 0 };
                    tud_hid_keyboard_report(HID_ITF_PROTOCOL_KEYBOARD, 0, report_key);
                    vTaskDelay(pdMS_TO_TICKS(6));

                    wait_count = 50;
                    while (!tud_hid_n_ready(0) && wait_count-- > 0) {
                        vTaskDelay(pdMS_TO_TICKS(2));
                    }

                    tud_hid_keyboard_report(HID_ITF_PROTOCOL_KEYBOARD, 0, NULL);
                    vTaskDelay(pdMS_TO_TICKS(6));
                }
            }
        }
    }
}

/* Initialize TinyUSB HID Keyboard */
static esp_err_t init_usb_hid(void)
{
    ESP_LOGI(TAG, "Initializing USB HID Keyboard...");
    tinyusb_config_t tusb_cfg = TINYUSB_DEFAULT_CONFIG();

    tusb_cfg.descriptor.device = NULL;
    tusb_cfg.descriptor.full_speed_config = hid_configuration_descriptor;
    tusb_cfg.descriptor.string = hid_string_descriptor;
    tusb_cfg.descriptor.string_count = sizeof(hid_string_descriptor) / sizeof(hid_string_descriptor[0]);
#if (TUD_OPT_HIGH_SPEED)
    tusb_cfg.descriptor.high_speed_config = hid_configuration_descriptor;
#endif

    esp_err_t ret = tinyusb_driver_install(&tusb_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "TinyUSB driver install failed: %s", esp_err_to_name(ret));
        return ret;
    }

    s_hid_epc_queue = xQueueCreate(32, sizeof(hid_epc_msg_t));
    if (s_hid_epc_queue == NULL) {
        ESP_LOGE(TAG, "Failed to create HID EPC queue");
        return ESP_ERR_NO_MEM;
    }

    xTaskCreate(hid_typing_task, "hid_typing_task", 4096, NULL, 5, NULL);
    ESP_LOGI(TAG, "USB HID Keyboard initialized successfully");
    return ESP_OK;
}

static void queue_epc_for_hid(const uint8_t *frame, size_t expected_frame_len)
{
    if (expected_frame_len >= 8 && frame[2] == CMD_INVENTORY) {
        uint8_t status = frame[3];
        if (status == 0x03 || status == 0x04) {
            uint8_t epc_byte_len = frame[6];
            if (epc_byte_len > 0 && epc_byte_len <= 30 &&
                (size_t)(7 + epc_byte_len) <= expected_frame_len - 2) {
                hid_epc_msg_t msg;
                size_t pos = 0;
                for (size_t i = 0; i < epc_byte_len; i++) {
                    pos += snprintf(&msg.epc_str[pos], sizeof(msg.epc_str) - pos,
                                    "%02X", frame[7 + i]);
                }
                if (pos < sizeof(msg.epc_str) - 1) {
                    msg.epc_str[pos++] = '\n';
                }
                msg.epc_str[pos] = '\0';
                msg.len = pos;

                xQueueSend(s_hid_epc_queue, &msg, 0);
            }
        }
    }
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

                    // 5. Dispatch: BLE UART -> BLE HID -> USB HID Keyboard
                    if (s_ble_mode == BLE_MODE_UART && ble_uart_is_connected()) {
                        ble_uart_tx(rx_frame_buf, expected_frame_len);
                    } else if (ble_hid_is_ready() || tud_mounted()) {
                        queue_epc_for_hid(rx_frame_buf, expected_frame_len);
                    }

                    // Slide buffer forward past this valid frame
                    rx_buf_len -= expected_frame_len;
                    if (rx_buf_len > 0) {
                        memmove(&rx_frame_buf[0], &rx_frame_buf[expected_frame_len], rx_buf_len);
                    }
                } else {
                    // CRC verification failed on this frame
                    s_crc_err_count++;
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

static ble_profile_mode_t load_ble_mode_from_nvs(void)
{
    nvs_handle_t handle;
    uint8_t mode = BLE_MODE_UART;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle) == ESP_OK) {
        if (nvs_get_u8(handle, NVS_KEY_BLE_MODE, &mode) != ESP_OK) {
            mode = BLE_MODE_UART;
        }
        nvs_close(handle);
    }
    return (mode == BLE_MODE_HID) ? BLE_MODE_HID : BLE_MODE_UART;
}

static esp_err_t save_ble_mode_to_nvs(ble_profile_mode_t mode)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_u8(handle, NVS_KEY_BLE_MODE, (uint8_t)mode);
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err;
}

/* FreeRTOS Task: Monitors onboard BOOT button (GPIO 0) to toggle BLE profile */
static void boot_button_task(void *pvParameters)
{
    const gpio_config_t btn_cfg = {
        .pin_bit_mask = (1ULL << BOOT_BUTTON_GPIO),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&btn_cfg);

    int low_ticks = 0;
    while (1) {
        if (gpio_get_level(BOOT_BUTTON_GPIO) == 0) {
            low_ticks++;
            if (low_ticks >= BOOT_DEBOUNCE_TICKS) {
                ble_profile_mode_t next_mode = (s_ble_mode == BLE_MODE_UART)
                                               ? BLE_MODE_HID
                                               : BLE_MODE_UART;
                ESP_LOGI(TAG, "BOOT button pressed: switching BLE profile to %s",
                         next_mode == BLE_MODE_HID ? "HID (S3-RFID-KB)" : "UART (S3-RFID-UART)");

                /* Wait for release (up to 1s) before rebooting */
                for (int i = 0; i < 50 && gpio_get_level(BOOT_BUTTON_GPIO) == 0; i++) {
                    vTaskDelay(pdMS_TO_TICKS(BOOT_POLL_INTERVAL_MS));
                }

                save_ble_mode_to_nvs(next_mode);

                /* Gracefully disconnect any active BLE peer before restarting */
                if (s_ble_mode == BLE_MODE_UART) {
                    ble_uart_close();
                } else {
                    ble_hid_close();
                }

                esp_restart();
            }
        } else {
            low_ticks = 0;
        }
        vTaskDelay(pdMS_TO_TICKS(BOOT_POLL_INTERVAL_MS));
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "Starting ESP32-S3 UHF RFID Reader Master & BLE Bridge");

    /* 1. Initialize NVS (required for Bluetooth calibration & profile persistence) */
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    s_ble_mode = load_ble_mode_from_nvs();
    ESP_LOGI(TAG, "Active BLE Profile: %s",
             s_ble_mode == BLE_MODE_HID ? "BLE HID (Keyboard)" : "BLE UART (App)");

    /* 2. Configure UART1 (TX: pin 17, RX: pin 18) */
    ESP_ERROR_CHECK(init_uart1());

    /* 3. Configure USB HID Keyboard (TinyUSB on native USB port) */
    ESP_ERROR_CHECK(init_usb_hid());

    /* 4. Start selected BLE profile */
    if (s_ble_mode == BLE_MODE_UART) {
        ble_uart_config_t ble_cfg = {
            .encrypted      = false,
            .device_name    = "S3-RFID-UART",
            .ble_uart_on_rx = ble_uart_on_rx_handler,
        };
        ESP_ERROR_CHECK(ble_uart_install(&ble_cfg));
        ESP_ERROR_CHECK(ble_uart_open());
        ESP_LOGI(TAG, "BLE UART active and advertising as 'S3-RFID-UART'");
    } else {
        ble_hid_config_t hid_cfg = {
            .device_name = "S3-RFID-KB",
        };
        ESP_ERROR_CHECK(ble_hid_install(&hid_cfg));
        ESP_ERROR_CHECK(ble_hid_open());
        ESP_LOGI(TAG, "BLE HID active and advertising as 'S3-RFID-KB'");
    }

    /* 5. Start BOOT button profile-toggle task & UHF RFID master task */
    xTaskCreate(boot_button_task, "boot_button_task", 3072, NULL, 4, NULL);
    xTaskCreate(rfid_uart_task, "rfid_uart_task", 4096, NULL, 10, NULL);
}
