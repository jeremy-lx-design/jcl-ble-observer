/*
 * Static-memory table of advertising devices, aggregated per report window
 * (count, mean / max RSSI, payload and scan response with change tracking).
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#if defined(__has_include)
#if __has_include("jcl_config.h") /* the project's overrides */
#include "jcl_config.h"
#endif
#endif

#ifndef JCL_SCANNER_MAX_DEVICES
#define JCL_SCANNER_MAX_DEVICES 256 /* devices tracked; jcl_config.h may override */
#endif
#define JCL_SCANNER_ADV_MAX    31

/* jcl_scan_entry_t.flags */
#define JCL_SCAN_F_ADV_CHANGED (1u << 0) /* payload differs from the last one reported */
#define JCL_SCAN_F_RSP_CHANGED (1u << 1) /* same for the scan response                  */
#define JCL_SCAN_F_USED        (1u << 7) /* table internal                             */

/* One device's aggregated advertisements over a report window (80 bytes, no padding). */
typedef struct {
    int32_t  rssi_sum;
    uint16_t count;
    uint8_t  addr[6];   /* as received (little endian, NimBLE order) */
    uint8_t  addr_type; /* 0 public, 1 random (BLE_ADDR_*)            */
    uint8_t  flags;     /* JCL_SCAN_F_*                               */
    int8_t   rssi_max;
    uint8_t  adv_len;
    uint8_t  rsp_len; /* scan response (active scanning), 0 if none */
    uint8_t  adv[JCL_SCANNER_ADV_MAX];
    uint8_t  rsp[JCL_SCANNER_ADV_MAX];
} jcl_scan_entry_t;

/* clang-format off */
static inline bool jcl_scan_adv_changed(const jcl_scan_entry_t *e) { return e->flags & JCL_SCAN_F_ADV_CHANGED; }
static inline bool jcl_scan_rsp_changed(const jcl_scan_entry_t *e) { return e->flags & JCL_SCAN_F_RSP_CHANGED; }
/* clang-format on */

typedef struct {
    uint32_t adv_total;   /* advertisements received (before filtering) */
    uint32_t adv_dropped; /* dropped: below rssi_min or table full */
    uint16_t tracked;     /* entries currently in the table */
} jcl_scan_stats_t;

/* rssi_min: advertisements weaker than this are dropped (read on every report). */
void jcl_scanner_init(int8_t (*rssi_min)(void));

/* Called from the BLE host for every advertising report or scan response
 * (is_rsp: the payload is stored separately; names often live there). */
void jcl_scanner_on_adv(const uint8_t addr[6], uint8_t addr_type, int8_t rssi, const uint8_t *data, uint8_t len,
                        bool is_rsp);

typedef void (*jcl_scan_cb_t)(const jcl_scan_entry_t *e, void *ctx);

/*
 * Call cb for every device seen since the last flush, reset their window
 * counters, and evict stale entries. cb runs outside the table lock with a
 * private copy of the entry. Returns the number of devices reported.
 */
int jcl_scanner_flush(jcl_scan_cb_t cb, void *ctx, jcl_scan_stats_t *stats);
