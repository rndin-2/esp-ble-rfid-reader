/*
 * BLE HID (HOGP Keyboard) — NimBLE peripheral.
 */

#include "sdkconfig.h"

#if CONFIG_BT_NIMBLE_ENABLED

#include "ble_hid.h"

#include <assert.h>
#include <inttypes.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_mac.h"

#include "nimble/ble.h"
#include "host/ble_att.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "host/ble_hs.h"
#include "host/ble_hs_mbuf.h"
#include "host/ble_sm.h"
#include "host/ble_uuid.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

#if !MYNEWT_VAL(BLE_GATT_NOTIFY)
#error "ble_hid NimBLE backend requires MYNEWT_VAL(BLE_GATT_NOTIFY)=1"
#endif

static const char *TAG = "ble_hid";

extern void ble_store_config_init(void);

/* ===== UUIDs (Bluetooth SIG 16-bit) =================================== */

#define UUID16_SVC_DIS              0x180A
#define UUID16_CHR_MFR_NAME         0x2A29
#define UUID16_CHR_PNP_ID           0x2A50

#define UUID16_SVC_BAS              0x180F
#define UUID16_CHR_BAT_LEVEL        0x2A19

#define UUID16_SVC_HID              0x1812
#define UUID16_CHR_BOOT_KB_IN       0x2A22
#define UUID16_CHR_HID_INFO         0x2A4A
#define UUID16_CHR_REPORT_MAP       0x2A4B
#define UUID16_CHR_HID_CTRL_PT      0x2A4C
#define UUID16_CHR_HID_REPORT       0x2A4D
#define UUID16_CHR_PROTOCOL_MODE    0x2A4E
#define UUID16_DSC_REPORT_REF       0x2908

#define BLE_APPEARANCE_KEYBOARD     0x03C1

#define CHR_FLAG_READ_ENC_ONLY      (BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC)
/* Match Espressif ble_svc_hid: require encryption for READ, allow CCCD write
 * so Android's bta_hh_le never gets INSUFFICIENT_ENCRYPTION if it subscribes
 * before ENC_CHANGE completes. */
#define CHR_FLAG_NOTIFY_ENC         (BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY | \
                                     BLE_GATT_CHR_F_READ_ENC)
#define CHR_FLAG_RW_ENC             (BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE | \
                                     BLE_GATT_CHR_F_WRITE_NO_RSP | \
                                     BLE_GATT_CHR_F_READ_ENC | BLE_GATT_CHR_F_WRITE_ENC)

/* ===== Standard 8-byte Keyboard HID Report Descriptor (Report ID 1) === */

static const uint8_t s_hid_report_map[] = {
    0x05, 0x01, /* Usage Page (Generic Desktop) */
    0x09, 0x06, /* Usage (Keyboard) */
    0xA1, 0x01, /* Collection (Application) */
    0x85, 0x01, /*   Report ID (1) */
    /* Modifier byte */
    0x05, 0x07, /*   Usage Page (Keyboard/Keypad) */
    0x19, 0xE0, /*   Usage Minimum (Left Control) */
    0x29, 0xE7, /*   Usage Maximum (Right GUI) */
    0x15, 0x00, /*   Logical Minimum (0) */
    0x25, 0x01, /*   Logical Maximum (1) */
    0x75, 0x01, /*   Report Size (1) */
    0x95, 0x08, /*   Report Count (8) */
    0x81, 0x02, /*   Input (Data, Variable, Absolute) */
    /* Reserved byte */
    0x95, 0x01, /*   Report Count (1) */
    0x75, 0x08, /*   Report Size (8) */
    0x81, 0x01, /*   Input (Constant) */
    /* LED output report (5 bits + 3 bits padding) */
    0x95, 0x05, /*   Report Count (5) */
    0x75, 0x01, /*   Report Size (1) */
    0x05, 0x08, /*   Usage Page (LEDs) */
    0x19, 0x01, /*   Usage Minimum (Num Lock) */
    0x29, 0x05, /*   Usage Maximum (Kana) */
    0x91, 0x02, /*   Output (Data, Variable, Absolute) */
    0x95, 0x01, /*   Report Count (1) */
    0x75, 0x03, /*   Report Size (3) */
    0x91, 0x01, /*   Output (Constant) */
    /* 6-byte keycode array */
    0x95, 0x06, /*   Report Count (6) */
    0x75, 0x08, /*   Report Size (8) */
    0x15, 0x00, /*   Logical Minimum (0) */
    0x25, 0x65, /*   Logical Maximum (101) */
    0x05, 0x07, /*   Usage Page (Keyboard/Keypad) */
    0x19, 0x00, /*   Usage Minimum (0) */
    0x29, 0x65, /*   Usage Maximum (101) */
    0x81, 0x00, /*   Input (Data, Array) */
    0xC0        /* End Collection */
};

/* ===== Static Characteristic Values & State =========================== */

static const char    s_mfr_name[]      = "Espressif";
static const uint8_t s_pnp_id[7]       = { 0x02, 0xE5, 0x02, 0x11, 0x00, 0x01, 0x00 };
static uint8_t       s_bat_level       = 100;
static const uint8_t s_hid_info[4]     = { 0x11, 0x01, 0x00, 0x03 }; /* bcdHID 1.11, RemoteWake | NormallyConnectable */
static uint8_t       s_protocol_mode   = 1; /* 0 = Boot, 1 = Report */
static uint8_t       s_ctrl_point      = 0;
static uint8_t       s_input_report[8] = { 0 };
static uint8_t       s_output_report   = 0;

static const uint8_t s_report_ref_in[2]  = { 0x01, 0x01 }; /* Report ID 1, Type 1 (Input) */
static const uint8_t s_report_ref_out[2] = { 0x01, 0x02 }; /* Report ID 1, Type 2 (Output) */

#define DEV_NAME_MAX 32
static ble_hid_config_t  s_cfg;
static char              s_dev_name[DEV_NAME_MAX];
static uint16_t          s_bat_val_handle;
static uint16_t          s_boot_in_val_handle;
static uint16_t          s_report_in_val_handle;
static volatile uint16_t s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
static volatile bool     s_encrypted;
static volatile bool     s_report_subscribed;
static volatile bool     s_boot_subscribed;
static bool              s_installed;
static bool              s_opened;
static bool              s_shutting_down;
static uint8_t           s_own_addr_type;

static int gap_event(struct ble_gap_event *event, void *arg);
static int start_advertising(void);

static int xlate_rc(int nimble_rc)
{
    switch (nimble_rc) {
    case 0:                return BLE_HID_OK;
    case BLE_HS_EINVAL:    return BLE_HID_EINVAL;
    case BLE_HS_ENOTCONN:  return BLE_HID_ENOTCONN;
    case BLE_HS_ENOMEM:    return BLE_HID_ENOMEM;
    case BLE_HS_EALREADY:  return BLE_HID_EALREADY;
    default:               return BLE_HID_EFAIL;
    }
}

/* ===== GATT Access Callbacks ========================================== */

static int gatt_read_buf(struct os_mbuf *om, const void *buf, uint16_t len)
{
    int rc = os_mbuf_append(om, buf, len);
    return (rc == 0) ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

static int dis_access_cb(uint16_t conn_handle, uint16_t attr_handle,
                         struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    uint16_t uuid16 = ble_uuid_u16(ctxt->chr->uuid);
    if (ctxt->op != BLE_GATT_ACCESS_OP_READ_CHR) {
        return BLE_ATT_ERR_UNLIKELY;
    }
    if (uuid16 == UUID16_CHR_MFR_NAME) {
        return gatt_read_buf(ctxt->om, s_mfr_name, sizeof(s_mfr_name) - 1);
    }
    if (uuid16 == UUID16_CHR_PNP_ID) {
        return gatt_read_buf(ctxt->om, s_pnp_id, sizeof(s_pnp_id));
    }
    return BLE_ATT_ERR_UNLIKELY;
}

static int bas_access_cb(uint16_t conn_handle, uint16_t attr_handle,
                         struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
        return gatt_read_buf(ctxt->om, &s_bat_level, sizeof(s_bat_level));
    }
    return BLE_ATT_ERR_UNLIKELY;
}

static int hid_access_cb(uint16_t conn_handle, uint16_t attr_handle,
                         struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    uint16_t uuid16 = ble_uuid_u16(ctxt->chr->uuid);

    if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
        switch (uuid16) {
        case UUID16_CHR_HID_INFO:
            return gatt_read_buf(ctxt->om, s_hid_info, sizeof(s_hid_info));
        case UUID16_CHR_REPORT_MAP:
            return gatt_read_buf(ctxt->om, s_hid_report_map, sizeof(s_hid_report_map));
        case UUID16_CHR_PROTOCOL_MODE:
            return gatt_read_buf(ctxt->om, &s_protocol_mode, sizeof(s_protocol_mode));
        case UUID16_CHR_BOOT_KB_IN:
            return gatt_read_buf(ctxt->om, s_input_report, sizeof(s_input_report));
        case UUID16_CHR_HID_REPORT:
            if (attr_handle == s_report_in_val_handle) {
                return gatt_read_buf(ctxt->om, s_input_report, sizeof(s_input_report));
            }
            return gatt_read_buf(ctxt->om, &s_output_report, sizeof(s_output_report));
        default:
            return BLE_ATT_ERR_READ_NOT_PERMITTED;
        }
    }

    if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
        uint16_t copied = 0;
        switch (uuid16) {
        case UUID16_CHR_PROTOCOL_MODE:
            if (OS_MBUF_PKTLEN(ctxt->om) != 1) {
                return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
            }
            ble_hs_mbuf_to_flat(ctxt->om, &s_protocol_mode, 1, &copied);
            return 0;
        case UUID16_CHR_HID_CTRL_PT:
            if (OS_MBUF_PKTLEN(ctxt->om) != 1) {
                return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
            }
            ble_hs_mbuf_to_flat(ctxt->om, &s_ctrl_point, 1, &copied);
            return 0;
        case UUID16_CHR_HID_REPORT:
            if (attr_handle == s_report_in_val_handle) {
                return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
            }
            if (OS_MBUF_PKTLEN(ctxt->om) != 1) {
                return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
            }
            ble_hs_mbuf_to_flat(ctxt->om, &s_output_report, 1, &copied);
            return 0;
        default:
            return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
        }
    }

    return BLE_ATT_ERR_UNLIKELY;
}

static int hid_dsc_access_cb(uint16_t conn_handle, uint16_t attr_handle,
                             struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    if (ctxt->op != BLE_GATT_ACCESS_OP_READ_DSC) {
        return BLE_ATT_ERR_UNLIKELY;
    }
    const uint8_t *ref = (const uint8_t *)arg;
    return gatt_read_buf(ctxt->om, ref, 2);
}

/* ===== GATT Service Table ============================================= */

static const struct ble_gatt_svc_def s_gatt_svcs[] = {
    {
        /* Device Information Service (0x180A) */
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = BLE_UUID16_DECLARE(UUID16_SVC_DIS),
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = BLE_UUID16_DECLARE(UUID16_CHR_MFR_NAME),
                .access_cb = dis_access_cb,
                .flags = BLE_GATT_CHR_F_READ,
            },
            {
                .uuid = BLE_UUID16_DECLARE(UUID16_CHR_PNP_ID),
                .access_cb = dis_access_cb,
                .flags = BLE_GATT_CHR_F_READ,
            },
            { 0 }
        },
    },
    {
        /* Battery Service (0x180F) */
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = BLE_UUID16_DECLARE(UUID16_SVC_BAS),
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = BLE_UUID16_DECLARE(UUID16_CHR_BAT_LEVEL),
                .access_cb = bas_access_cb,
                .val_handle = &s_bat_val_handle,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
            },
            { 0 }
        },
    },
    {
        /* HID Service (0x1812) */
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = BLE_UUID16_DECLARE(UUID16_SVC_HID),
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = BLE_UUID16_DECLARE(UUID16_CHR_HID_INFO),
                .access_cb = hid_access_cb,
                .flags = BLE_GATT_CHR_F_READ,
            },
            {
                .uuid = BLE_UUID16_DECLARE(UUID16_CHR_REPORT_MAP),
                .access_cb = hid_access_cb,
                .flags = CHR_FLAG_READ_ENC_ONLY,
            },
            {
                .uuid = BLE_UUID16_DECLARE(UUID16_CHR_PROTOCOL_MODE),
                .access_cb = hid_access_cb,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE_NO_RSP,
            },
            {
                .uuid = BLE_UUID16_DECLARE(UUID16_CHR_HID_CTRL_PT),
                .access_cb = hid_access_cb,
                .flags = BLE_GATT_CHR_F_WRITE_NO_RSP,
            },
            {
                .uuid = BLE_UUID16_DECLARE(UUID16_CHR_BOOT_KB_IN),
                .access_cb = hid_access_cb,
                .val_handle = &s_boot_in_val_handle,
                .flags = CHR_FLAG_NOTIFY_ENC,
            },
            {
                /* Input Report (Keyboard) */
                .uuid = BLE_UUID16_DECLARE(UUID16_CHR_HID_REPORT),
                .access_cb = hid_access_cb,
                .val_handle = &s_report_in_val_handle,
                .flags = CHR_FLAG_NOTIFY_ENC,
                .descriptors = (struct ble_gatt_dsc_def[]) {
                    {
                        .uuid = BLE_UUID16_DECLARE(UUID16_DSC_REPORT_REF),
                        .att_flags = BLE_ATT_F_READ | BLE_ATT_F_READ_ENC,
                        .access_cb = hid_dsc_access_cb,
                        .arg = (void *)s_report_ref_in,
                    },
                    { 0 }
                },
            },
            {
                /* Output Report (Keyboard LEDs) */
                .uuid = BLE_UUID16_DECLARE(UUID16_CHR_HID_REPORT),
                .access_cb = hid_access_cb,
                .flags = CHR_FLAG_RW_ENC,
                .descriptors = (struct ble_gatt_dsc_def[]) {
                    {
                        .uuid = BLE_UUID16_DECLARE(UUID16_DSC_REPORT_REF),
                        .att_flags = BLE_ATT_F_READ | BLE_ATT_F_READ_ENC,
                        .access_cb = hid_dsc_access_cb,
                        .arg = (void *)s_report_ref_out,
                    },
                    { 0 }
                },
            },
            { 0 }
        },
    },
    { 0 }
};

/* ===== Advertising ==================================================== */

static int start_advertising(void)
{
    static const ble_uuid16_t hid_uuid16 = BLE_UUID16_INIT(UUID16_SVC_HID);
    const char *name = s_dev_name;
    size_t name_len = strlen(name);

    struct ble_hs_adv_fields adv = {
        .flags                  = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP,
        .appearance             = BLE_APPEARANCE_KEYBOARD,
        .appearance_is_present  = 1,
        .uuids16                = &hid_uuid16,
        .num_uuids16            = 1,
        .uuids16_is_complete    = 1,
        .name                   = name_len > 0 ? (uint8_t *)name : NULL,
        .name_len               = name_len,
        .name_is_complete       = name_len > 0 ? 1 : 0,
    };

    int rc = ble_gap_adv_set_fields(&adv);
    if (rc != 0) {
        ESP_LOGE(TAG, "adv_set_fields rc=%d", rc);
        return rc;
    }

    struct ble_gap_adv_params params = {
        .conn_mode = BLE_GAP_CONN_MODE_UND,
        .disc_mode = BLE_GAP_DISC_MODE_GEN,
    };
    rc = ble_gap_adv_start(s_own_addr_type, NULL, BLE_HS_FOREVER,
                           &params, gap_event, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "adv_start rc=%d", rc);
        return rc;
    }

    ESP_LOGI(TAG, "HID advertising as '%s' (svc=0x1812, app=0x03C1)",
             name_len > 0 ? name : "<no name>");
    return 0;
}

/* ===== GAP Event Handler ============================================== */

static int gap_event(struct ble_gap_event *event, void *arg)
{
    struct ble_gap_conn_desc desc;

    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        ESP_LOGI(TAG, "HID connect %s status=%d handle=%d",
                 event->connect.status == 0 ? "ok" : "failed",
                 event->connect.status,
                 event->connect.conn_handle);
        if (event->connect.status == 0) {
            s_conn_handle       = event->connect.conn_handle;
            s_encrypted         = false;
            s_report_subscribed = false;
            s_boot_subscribed   = false;
            /* OS mandates encrypted link for HID over GATT */
            ble_gap_security_initiate(event->connect.conn_handle);
        } else if (!s_shutting_down) {
            start_advertising();
        }
        return 0;

    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(TAG, "HID disconnect reason=%d", event->disconnect.reason);
        s_conn_handle       = BLE_HS_CONN_HANDLE_NONE;
        s_encrypted         = false;
        s_report_subscribed = false;
        s_boot_subscribed   = false;
        s_protocol_mode     = 1;
        if (!s_shutting_down) {
            start_advertising();
        }
        return 0;

    case BLE_GAP_EVENT_ADV_COMPLETE:
        if (!s_shutting_down) {
            start_advertising();
        }
        return 0;

    case BLE_GAP_EVENT_ENC_CHANGE:
        if (ble_gap_conn_find(event->enc_change.conn_handle, &desc) == 0) {
            s_encrypted = (desc.sec_state.encrypted != 0);
            ESP_LOGI(TAG, "HID enc_change status=%d encrypted=%d bonded=%d",
                     event->enc_change.status,
                     desc.sec_state.encrypted,
                     desc.sec_state.bonded);
        }
        return 0;

    case BLE_GAP_EVENT_REPEAT_PAIRING:
        if (ble_gap_conn_find(event->repeat_pairing.conn_handle, &desc) == 0) {
            ble_store_util_delete_peer(&desc.peer_id_addr);
        }
        return BLE_GAP_REPEAT_PAIRING_RETRY;

    case BLE_GAP_EVENT_SUBSCRIBE:
        ESP_LOGI(TAG, "HID subscribe attr=%d cur_notify=%d (report=%d boot=%d)",
                 event->subscribe.attr_handle, event->subscribe.cur_notify,
                 s_report_in_val_handle, s_boot_in_val_handle);
        if (event->subscribe.attr_handle == s_report_in_val_handle) {
            s_report_subscribed = (event->subscribe.cur_notify != 0);
        } else if (event->subscribe.attr_handle == s_boot_in_val_handle) {
            s_boot_subscribed = (event->subscribe.cur_notify != 0);
        }
        return 0;

    default:
        return 0;
    }
}

/* ===== Host Plumbing ================================================== */

static void on_reset(int reason)
{
    ESP_LOGE(TAG, "Resetting NimBLE state; reason=%d", reason);
}

static void on_sync(void)
{
    /* Use a distinct static random address for BLE HID so OS bond/GATT caches
     * never collide with BLE UART (which uses the public BT MAC). */
    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_BT);
    uint8_t rnd_addr[6] = {
        (uint8_t)(mac[5] ^ 0x01),
        mac[4],
        mac[3],
        mac[2],
        mac[1],
        (uint8_t)(mac[0] | 0xC0),
    };
    int rc = ble_hs_id_set_rnd(rnd_addr);
    if (rc == 0) {
        s_own_addr_type = BLE_OWN_ADDR_RANDOM;
    } else {
        ESP_LOGW(TAG, "ble_hs_id_set_rnd rc=%d, falling back to public addr", rc);
        rc = ble_hs_util_ensure_addr(0);
        assert(rc == 0);
        rc = ble_hs_id_infer_auto(0, &s_own_addr_type);
        if (rc != 0) {
            ESP_LOGE(TAG, "infer addr type rc=%d", rc);
            return;
        }
    }

    start_advertising();
}

static void nimble_host_task(void *param)
{
    nimble_port_run();
    nimble_port_freertos_deinit();
}

/* ===== Public API ===================================================== */

int ble_hid_install(const ble_hid_config_t *cfg)
{
    if (s_installed) {
        return BLE_HID_EALREADY;
    }

    if (cfg != NULL) {
        s_cfg = *cfg;
    } else {
        memset(&s_cfg, 0, sizeof(s_cfg));
    }

    esp_err_t err = nimble_port_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nimble_port_init rc=%d", err);
        return BLE_HID_EFAIL;
    }

    ble_hs_cfg.reset_cb        = on_reset;
    ble_hs_cfg.sync_cb         = on_sync;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;

    /* Just Works LE Secure Connections + Bonding (OS mandated for HOGP) */
    ble_hs_cfg.sm_io_cap         = BLE_HS_IO_NO_INPUT_OUTPUT;
    ble_hs_cfg.sm_sc             = 1;
    ble_hs_cfg.sm_bonding        = 1;
    ble_hs_cfg.sm_mitm           = 0;
    ble_hs_cfg.sm_our_key_dist   = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;

    ble_svc_gap_init();
    ble_svc_gatt_init();

    int rc = 0;
    if (s_cfg.device_name != NULL) {
        strncpy(s_dev_name, s_cfg.device_name, sizeof(s_dev_name) - 1);
        s_dev_name[sizeof(s_dev_name) - 1] = '\0';
        s_cfg.device_name = NULL;
        ble_svc_gap_device_name_set(s_dev_name);
    } else {
        s_dev_name[0] = '\0';
    }
    ble_svc_gap_device_appearance_set(BLE_APPEARANCE_KEYBOARD);

    rc = ble_gatts_count_cfg(s_gatt_svcs);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_gatts_count_cfg rc=%d", rc);
        goto fail;
    }
    rc = ble_gatts_add_svcs(s_gatt_svcs);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_gatts_add_svcs rc=%d", rc);
        goto fail;
    }

    s_installed = true;
    return BLE_HID_OK;

fail:
    nimble_port_deinit();
    memset(&s_cfg, 0, sizeof(s_cfg));
    return xlate_rc(rc);
}

int ble_hid_open(void)
{
    if (!s_installed) {
        return BLE_HID_EINVAL;
    }
    if (s_opened) {
        return BLE_HID_EALREADY;
    }

    ble_store_config_init();
    nimble_port_freertos_init(nimble_host_task);
    s_opened = true;
    return BLE_HID_OK;
}

int ble_hid_close(void)
{
    if (!s_opened) {
        return BLE_HID_EALREADY;
    }

    s_shutting_down = true;
    ble_gap_adv_stop();

    if (s_conn_handle != BLE_HS_CONN_HANDLE_NONE) {
        ble_gap_terminate(s_conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        for (int i = 0; i < 50 && s_conn_handle != BLE_HS_CONN_HANDLE_NONE; i++) {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }

    int rc = nimble_port_stop();
    if (rc != 0) {
        s_shutting_down = false;
        return BLE_HID_EFAIL;
    }

    s_conn_handle       = BLE_HS_CONN_HANDLE_NONE;
    s_encrypted         = false;
    s_report_subscribed = false;
    s_boot_subscribed   = false;
    s_opened            = false;
    s_shutting_down     = false;
    return BLE_HID_OK;
}

int ble_hid_uninstall(void)
{
    if (!s_installed) {
        return BLE_HID_EALREADY;
    }

    int first_rc = BLE_HID_OK;
    if (s_opened) {
        int rc = ble_hid_close();
        if (rc != BLE_HID_OK && rc != BLE_HID_EALREADY) {
            first_rc = rc;
        }
    }

    if (nimble_port_deinit() != ESP_OK && first_rc == BLE_HID_OK) {
        first_rc = BLE_HID_EFAIL;
    }

    memset(&s_cfg, 0, sizeof(s_cfg));
    s_dev_name[0]   = '\0';
    s_conn_handle   = BLE_HS_CONN_HANDLE_NONE;
    s_encrypted     = false;
    s_report_subscribed = false;
    s_boot_subscribed   = false;
    s_installed     = false;
    s_opened        = false;
    return first_rc;
}

int ble_hid_send_keyboard_report(const uint8_t report[8])
{
    uint16_t conn_handle = s_conn_handle;
    if (conn_handle == BLE_HS_CONN_HANDLE_NONE || !s_encrypted) {
        return BLE_HID_ENOTCONN;
    }
    if (report == NULL) {
        return BLE_HID_EINVAL;
    }

    memcpy(s_input_report, report, sizeof(s_input_report));

    uint16_t val_handle = (s_protocol_mode == 0 || (s_boot_subscribed && !s_report_subscribed))
                          ? s_boot_in_val_handle
                          : s_report_in_val_handle;

    for (int attempt = 0; attempt < 2; attempt++) {
        struct os_mbuf *om = ble_hs_mbuf_from_flat(s_input_report, sizeof(s_input_report));
        if (om == NULL) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        int rc = ble_gatts_notify_custom(conn_handle, val_handle, om);
        if (rc == 0) {
            return BLE_HID_OK;
        }
        if (rc == BLE_HS_ENOTSUP) {
            os_mbuf_free_chain(om);
        }
        if (rc == BLE_HS_ENOMEM && attempt == 0) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        ESP_LOGW(TAG, "HID notify failed: rc=%d", rc);
        return xlate_rc(rc);
    }
    return BLE_HID_ENOMEM;
}

int ble_hid_send_key(uint8_t modifier, uint8_t keycode)
{
    uint8_t press[8]   = { modifier, 0x00, keycode, 0, 0, 0, 0, 0 };
    uint8_t release[8] = { 0 };

    int rc = ble_hid_send_keyboard_report(press);
    if (rc != BLE_HID_OK) {
        return rc;
    }
    vTaskDelay(pdMS_TO_TICKS(30));

    rc = ble_hid_send_keyboard_report(release);
    vTaskDelay(pdMS_TO_TICKS(30));
    return rc;
}

bool ble_hid_is_connected(void)  { return s_conn_handle != BLE_HS_CONN_HANDLE_NONE; }
bool ble_hid_is_encrypted(void)  { return s_encrypted; }
bool ble_hid_is_subscribed(void) { return s_report_subscribed || s_boot_subscribed; }

#endif /* CONFIG_BT_NIMBLE_ENABLED */
