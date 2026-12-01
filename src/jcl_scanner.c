#include "jcl_scanner.h"

#include <string.h>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "jcl_no_heap.h"

#define EVICT_AFTER_US      (30LL * 1000 * 1000)
/* Resend an unchanged payload this often, so late subscribers learn it. */
#define ADV_REFRESH_US      (30LL * 1000 * 1000)

typedef struct {
    bool used;
    int64_t last_seen_us;
    int64_t sent_at_us;     /* when the payload was last included in a report */
    uint32_t sent_hash;     /* hash of the last adv payload included in a report */
    uint32_t cur_hash;
    uint32_t rsp_sent_hash; /* same for the scan response */
    uint32_t rsp_hash;
    jcl_scan_entry_t e;
} slot_t;

static slot_t s_slots[JCL_SCANNER_MAX_DEVICES];
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static uint32_t s_adv_total;
static uint32_t s_adv_dropped;
static int8_t (*s_rssi_min)(void);

/* FNV-1a */
static uint32_t hash_bytes(const uint8_t *p, size_t n, uint32_t h)
{
    for (size_t i = 0; i < n; i++) {
        h ^= p[i];
        h *= 16777619u;
    }
    return h;
}

static uint32_t addr_hash(const uint8_t addr[6], uint8_t type)
{
    return hash_bytes(addr, 6, hash_bytes(&type, 1, 2166136261u));
}

void jcl_scanner_init(int8_t (*rssi_min)(void))
{
    s_rssi_min = rssi_min;
    memset(s_slots, 0, sizeof(s_slots));
}

void jcl_scanner_on_adv(const uint8_t addr[6], uint8_t addr_type, int8_t rssi,
                    const uint8_t *data, uint8_t len, bool is_rsp)
{
    int64_t now = esp_timer_get_time();
    int8_t rssi_min = s_rssi_min ? s_rssi_min() : -127;
    if (len > JCL_SCANNER_ADV_MAX) {
        len = JCL_SCANNER_ADV_MAX;
    }
    uint32_t payload_hash = len ? hash_bytes(data, len, 2166136261u) : 0;

    taskENTER_CRITICAL(&s_lock);
    s_adv_total++;
    if (rssi == 127 || rssi < rssi_min) {
        s_adv_dropped++;
        taskEXIT_CRITICAL(&s_lock);
        return;
    }

    /* Open addressing, linear probe. */
    uint32_t start = addr_hash(addr, addr_type) % JCL_SCANNER_MAX_DEVICES;
    slot_t *slot = NULL;
    for (int i = 0; i < JCL_SCANNER_MAX_DEVICES; i++) {
        slot_t *s = &s_slots[(start + i) % JCL_SCANNER_MAX_DEVICES];
        if (!s->used) {
            s->used = true;
            s->sent_hash = 0;
            s->rsp_sent_hash = 0;
            s->rsp_hash = 0;
            s->sent_at_us = 0;
            memset(&s->e, 0, sizeof(s->e));
            memcpy(s->e.addr, addr, 6);
            s->e.addr_type = addr_type;
            slot = s;
            break;
        }
        if (s->e.addr_type == addr_type && memcmp(s->e.addr, addr, 6) == 0) {
            slot = s;
            break;
        }
    }
    if (!slot) {
        s_adv_dropped++;
        taskEXIT_CRITICAL(&s_lock);
        return;
    }

    jcl_scan_entry_t *e = &slot->e;
    if (e->count == 0 || rssi > e->rssi_max) {
        e->rssi_max = rssi;
    }
    if (e->count < UINT16_MAX) {
        e->count++;
        e->rssi_sum += rssi;
    }
    slot->last_seen_us = now;
    if (is_rsp) {
        if (len) {
            slot->rsp_hash = payload_hash;
            memcpy(e->rsp, data, len);
            e->rsp_len = len;
        }
    } else {
        slot->cur_hash = payload_hash;
        memcpy(e->adv, data, len);
        e->adv_len = len;
    }
    taskEXIT_CRITICAL(&s_lock);
}

int jcl_scanner_flush(jcl_scan_cb_t cb, void *ctx, jcl_scan_stats_t *stats)
{
    int64_t now = esp_timer_get_time();
    int n = 0;
    uint16_t tracked = 0;

    /*
     * Entries are copied one at a time so the critical section stays short;
     * the BLE host keeps running between slots.
     */
    for (int i = 0; i < JCL_SCANNER_MAX_DEVICES; i++) {
        slot_t *s = &s_slots[i];
        taskENTER_CRITICAL(&s_lock);
        if (!s->used) {
            taskEXIT_CRITICAL(&s_lock);
            continue;
        }
        if (s->e.count == 0 && now - s->last_seen_us > EVICT_AFTER_US) {
            /*
             * Eviction leaves a hole in a probe chain. Rare and harmless:
             * a later lookup may create a duplicate slot for the same
             * device, which merges again once the old one is evicted.
             */
            s->used = false;
            taskEXIT_CRITICAL(&s_lock);
            continue;
        }
        tracked++;
        if (s->e.count == 0) {
            taskEXIT_CRITICAL(&s_lock);
            continue;
        }
        jcl_scan_entry_t copy = s->e;
        bool refresh = now - s->sent_at_us > ADV_REFRESH_US;
        copy.adv_changed = s->cur_hash != s->sent_hash || refresh;
        copy.rsp_changed = s->e.rsp_len && (s->rsp_hash != s->rsp_sent_hash || refresh);
        s->rsp_sent_hash = s->rsp_hash;
        if (copy.adv_changed) {
            s->sent_hash = s->cur_hash;
            s->sent_at_us = now;
        }
        s->e.count = 0;
        s->e.rssi_sum = 0;
        taskEXIT_CRITICAL(&s_lock);

        n++;
        cb(&copy, ctx);
    }

    if (stats) {
        taskENTER_CRITICAL(&s_lock);
        stats->adv_total = s_adv_total;
        stats->adv_dropped = s_adv_dropped;
        s_adv_total = 0;
        s_adv_dropped = 0;
        taskEXIT_CRITICAL(&s_lock);
        stats->tracked = tracked;
    }
    return n;
}
