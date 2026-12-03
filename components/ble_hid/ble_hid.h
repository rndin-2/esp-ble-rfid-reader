/*
 * BLE HID (HOGP Keyboard) — NimBLE peripheral.
 *
 * Implements HID Over GATT Profile (Service 0x1812, Appearance 0x03C1)
 * with Just Works LE Secure Connections + Bonding, Battery Service (0x180F),
 * and Device Information Service (0x180A).
 *
 * Lifecycle mirrors ble_uart.h:
 *     ble_hid_install(&cfg);
 *     ble_hid_open();
 *     ...
 *     ble_hid_close();
 *     ble_hid_uninstall();
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ----- Return codes --------------------------------------------------- */

#define BLE_HID_OK         0
#define BLE_HID_EINVAL    -1
#define BLE_HID_ENOTCONN  -2
#define BLE_HID_ENOMEM    -3
#define BLE_HID_EALREADY  -4
#define BLE_HID_EFAIL     -5

/* ----- Configuration -------------------------------------------------- */

typedef struct {
    /** GAP device name (e.g. "S3-RFID-KB"). */
    const char *device_name;
} ble_hid_config_t;

/* ----- Lifecycle ------------------------------------------------------ */

int  ble_hid_install(const ble_hid_config_t *cfg);
int  ble_hid_open(void);
int  ble_hid_close(void);
int  ble_hid_uninstall(void);

/* ----- Keyboard Reports ----------------------------------------------- */

/** Send an 8-byte standard HID keyboard input report:
 *  [modifier, 0x00, key1, key2, key3, key4, key5, key6]. */
int  ble_hid_send_keyboard_report(const uint8_t report[8]);

/** Press and release a single HID keycode with optional modifier. */
int  ble_hid_send_key(uint8_t modifier, uint8_t keycode);

/* ----- Status --------------------------------------------------------- */

bool ble_hid_is_connected(void);
bool ble_hid_is_encrypted(void);
bool ble_hid_is_subscribed(void);

#ifdef __cplusplus
}
#endif
