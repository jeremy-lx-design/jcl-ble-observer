#include "jcl_ble.h"

#include <string.h>

#include "esp_bt.h"
#include "esp_log.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "jcl_no_heap.h"

static const char          *TAG = "ble";

static const jcl_ble_cfg_t *s_cfg;
static uint8_t              s_own_addr_type;
static volatile bool        s_synced;

static int                  gap_event(struct ble_gap_event *event, void *arg);

/* Map dBm to the controller's power level (same encoding on S3 and C6). */
static void                 apply_tx_power(void) {
    int dbm = s_cfg->tx_dbm();
    int lvl = dbm >= 20 ? 15 : (dbm + 24) / 3;
#if CONFIG_IDF_TARGET_ESP32C6
    if (lvl < 3) lvl = 3; /* C6 minimum is -15 dBm */
#endif
    if (lvl < 0) lvl = 0;
    if (lvl > 15) lvl = 15;
    /* Beacon, scan requests and connections (config link) all use this power. */
    static const esp_ble_power_type_t types[] = {
        ESP_BLE_PWR_TYPE_ADV,
        ESP_BLE_PWR_TYPE_SCAN,
        ESP_BLE_PWR_TYPE_DEFAULT,
    };
    for (size_t i = 0; i < sizeof(types) / sizeof(types[0]); i++) {
        esp_err_t err = esp_ble_tx_power_set(types[i], (esp_power_level_t)lvl);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "tx power (type %d): %s", types[i], esp_err_to_name(err));
        }
    }
}

static void start_advertising(void) {
    uint8_t adv[BLE_HS_ADV_MAX_SZ];
    int     len = s_cfg->build_adv(adv, sizeof(adv));
    uint8_t rsp[BLE_HS_ADV_MAX_SZ];
    int     rsp_len = s_cfg->build_scan_rsp ? s_cfg->build_scan_rsp(rsp, sizeof(rsp)) : 0;

    if (ble_gap_adv_active()) {
        ble_gap_adv_stop();
    }
    int rc = ble_gap_adv_set_data(adv, len);
    if (rc != 0) {
        ESP_LOGE(TAG, "adv_set_data rc=%d", rc);
        return;
    }
    rc = rsp_len ? ble_gap_adv_rsp_set_data(rsp, rsp_len) : 0;
    if (rc != 0) {
        ESP_LOGE(TAG, "adv_rsp_set_data rc=%d", rc);
        return;
    }

    uint16_t                  itvl = BLE_GAP_ADV_ITVL_MS(s_cfg->adv_interval_ms());
    struct ble_gap_adv_params p    = {
           .conn_mode = BLE_GAP_CONN_MODE_UND,
           .disc_mode = BLE_GAP_DISC_MODE_GEN,
           .itvl_min  = itvl,
           .itvl_max  = itvl,
    };
    rc = ble_gap_adv_start(s_own_addr_type, NULL, BLE_HS_FOREVER, &p, gap_event, NULL);
    if (rc != 0 && rc != BLE_HS_EALREADY) {
        /* Fails with all connection slots used; retried on disconnect. */
        ESP_LOGW(TAG, "adv_start rc=%d", rc);
    }
}

static void start_scanning(void) {
    jcl_ble_scan_t sp = {0};
    s_cfg->scan(&sp);
    if (!sp.enabled || ble_gap_disc_active()) {
        return;
    }
    struct ble_gap_disc_params p = {
        .itvl              = BLE_GAP_SCAN_ITVL_MS(sp.interval_ms),
        .window            = BLE_GAP_SCAN_WIN_MS(sp.window_ms),
        .filter_policy     = BLE_HCI_SCAN_FILT_NO_WL,
        .limited           = 0,
        .passive           = sp.active ? 0 : 1,
        .filter_duplicates = 0,
    };
    int rc = ble_gap_disc(s_own_addr_type, BLE_HS_FOREVER, &p, gap_event, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "disc rc=%d", rc);
    }
}

static int gap_event(struct ble_gap_event *event, void *arg) {
    switch (event->type) {
    case BLE_GAP_EVENT_DISC: {
        const struct ble_gap_disc_desc *d      = &event->disc;
        bool                            is_rsp = d->event_type == BLE_HCI_ADV_RPT_EVTYPE_SCAN_RSP;
        if (s_cfg->on_adv) s_cfg->on_adv(d->addr.val, d->addr.type & 1, d->rssi, d->data, d->length_data, is_rsp);
        return 0;
    }
    case BLE_GAP_EVENT_DISC_COMPLETE: start_scanning(); return 0;

    case BLE_GAP_EVENT_CONNECT:
        ESP_LOGI(TAG, "connect status=%d handle=%d", event->connect.status, event->connect.conn_handle);
        if (event->connect.status == 0) {
            if (s_cfg->on_connect) s_cfg->on_connect(event->connect.conn_handle);
        }
        /* Advertising stops on connect; keep the beacon going. */
        start_advertising();
        return 0;

    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(TAG, "disconnect reason=0x%x", event->disconnect.reason);
        if (s_cfg->on_disconnect) s_cfg->on_disconnect(event->disconnect.conn.conn_handle);
        start_advertising();
        return 0;

    case BLE_GAP_EVENT_ADV_COMPLETE: start_advertising(); return 0;

    case BLE_GAP_EVENT_MTU:          ESP_LOGI(TAG, "mtu=%d", event->mtu.value); return 0;

    default:                         return 0;
    }
}

static void on_sync(void) {
    int rc = ble_hs_util_ensure_addr(0);
    assert(rc == 0);
    rc = ble_hs_id_infer_auto(0, &s_own_addr_type);
    assert(rc == 0);

    uint8_t addr[6];
    ble_hs_id_copy_addr(s_own_addr_type, addr, NULL);
    ESP_LOGI(TAG, "addr %02x:%02x:%02x:%02x:%02x:%02x type=%d", addr[5], addr[4], addr[3], addr[2], addr[1], addr[0],
             s_own_addr_type);

    s_synced = true;
    apply_tx_power();
    start_advertising();
    start_scanning();
}

static void on_reset(int reason) {
    s_synced = false;
    ESP_LOGW(TAG, "host reset reason=%d", reason);
}

static void host_task(void *param) {
    nimble_port_run();
    nimble_port_freertos_deinit();
}

void jcl_ble_start(const jcl_ble_cfg_t *cfg) {
    s_cfg = cfg;
    ESP_ERROR_CHECK(nimble_port_init());

    ble_hs_cfg.sync_cb  = on_sync;
    ble_hs_cfg.reset_cb = on_reset;

    ble_svc_gap_init();
    ble_svc_gatt_init();
    ble_svc_gap_device_name_set(s_cfg->name());
    if (s_cfg->register_gatt) s_cfg->register_gatt();

    nimble_port_freertos_init(host_task);
}

void jcl_ble_refresh_adv(void) {
    if (s_synced) {
        /* Advertising data can be updated while advertising. */
        uint8_t adv[BLE_HS_ADV_MAX_SZ];
        int     len = s_cfg->build_adv(adv, sizeof(adv));
        ble_gap_adv_set_data(adv, len);
    }
}

void jcl_ble_apply(void) {
    ble_svc_gap_device_name_set(s_cfg->name());
    if (!s_synced) {
        return;
    }
    apply_tx_power();
    start_advertising(); /* stops and restarts with the new data/interval */
    if (ble_gap_disc_active()) {
        ble_gap_disc_cancel();
    }
    start_scanning(); /* no-op when scanning is disabled */
}
