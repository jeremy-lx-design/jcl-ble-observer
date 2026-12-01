/*
 * NimBLE host for observer / beacon devices: connectable advertising with
 * app-built payloads, continuous scanning, TX power, and connection events
 * for a GATT service (e.g. jcl-devrpc). The application builds the
 * advertising data and decides the scan parameters.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool enabled;
    int interval_ms, window_ms;
    bool active;            /* request scan responses */
} jcl_ble_scan_t;

typedef struct {
    const char *(*name)(void);                           /* GAP device name */
    int (*build_adv)(uint8_t *buf, size_t cap);          /* advertising data, length */
    int (*build_scan_rsp)(uint8_t *buf, size_t cap);     /* scan response, length (NULL: none) */
    int (*adv_interval_ms)(void);
    int (*tx_dbm)(void);                                 /* advertising / scan / connection power */
    void (*scan)(jcl_ble_scan_t *p);
    void (*on_adv)(const uint8_t addr[6], uint8_t addr_type, int8_t rssi,
                   const uint8_t *data, uint8_t len, bool is_rsp);
    void (*register_gatt)(void);                         /* add GATT services before the host starts */
    void (*on_connect)(uint16_t conn);
    void (*on_disconnect)(uint16_t conn);
} jcl_ble_cfg_t;

/* Start the host. cfg must stay valid. */
void jcl_ble_start(const jcl_ble_cfg_t *cfg);

/* Re-read name / power / advertising / scan settings and restart GAP activity. */
void jcl_ble_apply(void);

/* Rebuild the advertising data in place (e.g. status flags changed). */
void jcl_ble_refresh_adv(void);

#ifdef __cplusplus
}
#endif
