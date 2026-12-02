#include "jcl_scanner.h"

#include <string.h>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "jcl_no_heap.h"

#define EVICT_AFTER_MS 30000u
/* Resend an unchanged payload this often, so late subscribers learn it. */
#define ADV_REFRESH_MS 30000u

/*
 * 92 bytes. Times are 32-bit milliseconds (only ever compared over 30 s, and
 * unsigned subtraction survives the wrap). 16-bit payload hashes: a collision
 * only delays a change until the next 30 s refresh. The current payloads'
 * hashes are computed on flush, not stored (nor hashed on every advertisement).
 */
typedef struct {
    uint32_t         last_seen_ms;
    uint32_t         sent_at_ms;    /* when the payload was last included in a report */
    uint16_t         sent_hash;     /* hash of the last adv payload included in a report */
    uint16_t         rsp_sent_hash; /* same for the scan response */
    jcl_scan_entry_t e;             /* e.flags & JCL_SCAN_F_USED: slot in use */
} slot_t;

_Static_assert(sizeof(slot_t) == 92, "scanner slot layout");

/* clang-format off */
static inline uint32_t now_ms(void)                  { return (uint32_t)(esp_timer_get_time() / 1000); }
static inline bool     slot_used(const slot_t *s)    { return s->e.flags & JCL_SCAN_F_USED; }
static inline uint16_t hash16(uint32_t h)            { return (uint16_t)(h ^ (h >> 16)); }
/* clang-format on */

static slot_t       s_slots[JCL_SCANNER_MAX_DEVICES];
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static uint32_t     s_adv_total;
static uint32_t     s_adv_dropped;
static int8_t (*s_rssi_min)(void);

/* FNV-1a */
static uint32_t hash_bytes(const uint8_t *p, size_t n, uint32_t h) {
    for (size_t i = 0; i < n; i++) {
        h ^= p[i];
        h *= 16777619u;
    }
    return h;
}

static uint16_t payload_hash(const uint8_t *p, uint8_t len) {
    return len ? hash16(hash_bytes(p, len, 2166136261u)) : 0;
}

static uint32_t addr_hash(const uint8_t addr[6], uint8_t type) {
    return hash_bytes(addr, 6, (2166136261u ^ type) * 16777619u); /* type first */
}

void jcl_scanner_init(int8_t (*rssi_min)(void)) {
    s_rssi_min = rssi_min;
    memset(s_slots, 0, sizeof(s_slots));
}

void jcl_scanner_on_adv(const uint8_t addr[6], uint8_t addr_type, int8_t rssi, const uint8_t *data, uint8_t len,
                        bool is_rsp) {
    uint32_t now      = now_ms();
    int8_t   rssi_min = s_rssi_min ? s_rssi_min() : -127;
    if (len > JCL_SCANNER_ADV_MAX) {
        len = JCL_SCANNER_ADV_MAX;
    }

    taskENTER_CRITICAL(&s_lock);
    s_adv_total++;
    if (rssi == 127 || rssi < rssi_min) {
        s_adv_dropped++;
        taskEXIT_CRITICAL(&s_lock);
        return;
    }

    /* Open addressing, linear probe. */
    uint32_t start = addr_hash(addr, addr_type) % JCL_SCANNER_MAX_DEVICES;
    slot_t  *slot  = NULL;
    for (int i = 0; i < JCL_SCANNER_MAX_DEVICES; i++) {
        slot_t *s = &s_slots[(start + i) % JCL_SCANNER_MAX_DEVICES];
        if (!slot_used(s)) {
            memset(s, 0, sizeof(*s));
            s->e.flags     = JCL_SCAN_F_USED;
            s->e.addr_type = addr_type;
            memcpy(s->e.addr, addr, 6);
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
    slot->last_seen_ms = now;
    if (is_rsp) {
        if (len) {
            memcpy(e->rsp, data, len);
            e->rsp_len = len;
        }
    } else {
        memcpy(e->adv, data, len);
        e->adv_len = len;
    }
    taskEXIT_CRITICAL(&s_lock);
}

int jcl_scanner_flush(jcl_scan_cb_t cb, void *ctx, jcl_scan_stats_t *stats) {
    uint32_t now     = now_ms();
    int      n       = 0;
    uint16_t tracked = 0;

    /*
     * Entries are copied one at a time so the critical section stays short;
     * the BLE host keeps running between slots.
     */
    for (int i = 0; i < JCL_SCANNER_MAX_DEVICES; i++) {
        slot_t          *s = &s_slots[i];
        jcl_scan_entry_t copy;
        bool             report = false;
        taskENTER_CRITICAL(&s_lock);
        if (!slot_used(s)) {
            /* free */
        } else if (s->e.count) {
            copy              = s->e;
            uint16_t cur_hash = payload_hash(copy.adv, copy.adv_len);
            uint16_t rsp_hash = payload_hash(copy.rsp, copy.rsp_len);
            bool     refresh  = now - s->sent_at_ms > ADV_REFRESH_MS;
            bool     adv      = cur_hash != s->sent_hash || refresh;
            bool     rsp      = copy.rsp_len && (rsp_hash != s->rsp_sent_hash || refresh);
            copy.flags        = (adv ? JCL_SCAN_F_ADV_CHANGED : 0) | (rsp ? JCL_SCAN_F_RSP_CHANGED : 0);
            s->rsp_sent_hash  = rsp_hash;
            if (adv) {
                s->sent_hash  = cur_hash;
                s->sent_at_ms = now;
            }
            s->e.count    = 0;
            s->e.rssi_sum = 0;
            report        = true;
            tracked++;
        } else if (now - s->last_seen_ms > EVICT_AFTER_MS) {
            /*
             * Eviction leaves a hole in a probe chain. Rare and harmless:
             * a later lookup may create a duplicate slot for the same
             * device, which merges again once the old one is evicted.
             */
            s->e.flags = 0;
        } else {
            tracked++;
        }
        taskEXIT_CRITICAL(&s_lock);
        if (report) {
            n++;
            cb(&copy, ctx);
        }
    }

    if (stats) {
        taskENTER_CRITICAL(&s_lock);
        stats->adv_total   = s_adv_total;
        stats->adv_dropped = s_adv_dropped;
        s_adv_total        = 0;
        s_adv_dropped      = 0;
        taskEXIT_CRITICAL(&s_lock);
        stats->tracked = tracked;
    }
    return n;
}
