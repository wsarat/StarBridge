/* mirror_printer.c — copy every receipt to a second network printer
 * (see mirror_printer.h)
 */
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <errno.h>
#include <sys/socket.h>
#include <unistd.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_log.h"

#include "mirror_printer.h"
#include "star_translate.h"
#include "wifi_client.h"
#include "nvs_settings.h"

static const char *TAG = "mirror";

#define QUEUE_ITEMS        24
#define QUEUE_MAX_BYTES    8192    // data waiting for the second printer
#define CHUNK_MAX          1024
#define FEED_WAIT_MS       300     // how long mirror_feed may wait for queue space
#define JOB_IDLE_MS        2000    // a job ends after this long without data
#define WARM_MS            15000   // keep the connection this long after tablet traffic
#define RETRY_MS           5000    // between connect attempts while it fails
#define PROBE_MS           30000   // reachability check while idle
#define REDISCOVER_MS      60000   // look the printer up by MAC at most this often
#define JOB_MIN_BYTES      64      // smaller "jobs" are handshakes, not receipts

typedef enum { ITEM_DATA, ITEM_RAW, ITEM_DROP, ITEM_RESET } item_kind_t;

typedef struct {
    uint8_t  kind;
    uint16_t len;
    uint8_t *data;
} item_t;

// Configuration (web UI / boot), protected by s_lock.
typedef struct {
    bool     enabled;
    uint8_t  type;
    char     ip[40];
    uint16_t port;
    uint8_t  mac[6];
    uint32_t gen;                // bumped on every change
} mirror_cfg_t;

static SemaphoreHandle_t s_lock;
static QueueHandle_t     s_queue;
static mirror_cfg_t      s_cfg;
static mirror_status_t   s_st;            // status for the web UI (under s_lock)
static volatile uint32_t s_queued_bytes;  // under s_lock
static volatile TickType_t s_last_activity;
static TickType_t        s_last_job_end;

// Task-only state.
static int            s_sock = -1;
static escpos_conv_t *s_conv;
static mirror_cfg_t   s_cur;              // config the task is using
static bool           s_send_failed;      // a send failed during the current item

#define LOCK()   xSemaphoreTake(s_lock, portMAX_DELAY)
#define UNLOCK() xSemaphoreGive(s_lock)

static void set_error(const char *msg) {
    LOCK();
    strncpy(s_st.last_error, msg ? msg : "", sizeof(s_st.last_error) - 1);
    s_st.last_error[sizeof(s_st.last_error) - 1] = 0;
    if (msg && msg[0]) s_st.available = false;
    UNLOCK();
}

static void set_connected(bool c) {
    LOCK();
    s_st.connected = c;
    if (c) {
        s_st.available = true;
        s_st.last_error[0] = 0;
    }
    UNLOCK();
}

static bool is_available(void) {
    LOCK();
    bool a = s_st.available;
    UNLOCK();
    return a;
}

/* ── Connection ─────────────────────────────────────────────────────── */

static void sock_close(void) {
    if (s_sock >= 0) {
        close(s_sock);
        s_sock = -1;
        ESP_LOGI(TAG, "Connection to %s closed", s_cur.ip);
    }
    set_connected(false);
}

static bool mac_set(const uint8_t *mac) {
    return mac[0] || mac[1] || mac[2] || mac[3] || mac[4] || mac[5];
}

// Look the printer up by MAC (it may have a new DHCP address).
static bool rediscover(void) {
    static TickType_t last = 0;
    TickType_t now = xTaskGetTickCount();
    if (!mac_set(s_cur.mac) || (last && now - last < pdMS_TO_TICKS(REDISCOVER_MS))) return false;
    last = now;
    char ip[40];
    if (network_printer_find_by_mac(s_cur.mac, ip, sizeof(ip)) != 0 || strcmp(ip, s_cur.ip) == 0) {
        return false;
    }
    ESP_LOGW(TAG, "Second printer moved: %s -> %s", s_cur.ip, ip);
    strncpy(s_cur.ip, ip, sizeof(s_cur.ip) - 1);
    LOCK();
    if (s_cfg.gen == s_cur.gen) strncpy(s_cfg.ip, ip, sizeof(s_cfg.ip) - 1);
    strncpy(s_st.ip, ip, sizeof(s_st.ip) - 1);
    UNLOCK();
    settings_save_mirror_location(ip);
    return true;
}

static bool sock_open(void) {
    if (s_sock >= 0) return true;
    if (!s_cur.ip[0]) {
        set_error("no IP address set");
        return false;
    }
    s_sock = net_tcp_connect(s_cur.ip, s_cur.port);
    if (s_sock < 0 && rediscover()) s_sock = net_tcp_connect(s_cur.ip, s_cur.port);
    if (s_sock < 0) {
        char msg[64];
        snprintf(msg, sizeof(msg), "cannot connect to %s:%u", s_cur.ip, (unsigned)s_cur.port);
        set_error(msg);
        return false;
    }
    ESP_LOGI(TAG, "Connected to second printer %s:%u", s_cur.ip, (unsigned)s_cur.port);
    set_connected(true);
    return true;
}

// Read and discard whatever the printer sent (status replies).
static void sock_drain(void) {
    if (s_sock < 0) return;
    uint8_t buf[64];
    for (;;) {
        int r = recv(s_sock, buf, sizeof(buf), MSG_DONTWAIT);
        if (r > 0) continue;
        if (r == 0) {                 // printer closed the connection
            sock_close();
        }
        return;
    }
}

static bool send_all(const uint8_t *d, uint16_t n) {
    while (n > 0) {
        int r = send(s_sock, d, n, 0);
        if (r <= 0) return false;
        d += r;
        n -= (uint16_t)r;
    }
    return true;
}

// Send to the second printer; reconnect and retry once if the connection
// was dropped (printers may close idle connections).
static bool mirror_send(const uint8_t *d, uint16_t n) {
    if (s_send_failed) return false;     // rest of this item is lost anyway
    for (int attempt = 0; attempt < 2; attempt++) {
        if (!sock_open()) break;
        sock_drain();
        if (s_sock >= 0 && send_all(d, n)) return true;
        sock_close();
    }
    if (is_available()) set_error("sending failed");
    s_send_failed = true;
    return false;
}

static bool conv_out(const uint8_t *d, uint16_t n) {
    return mirror_send(d, n);
}

/* ── Task ───────────────────────────────────────────────────────────── */

static void apply_config(void) {
    LOCK();
    mirror_cfg_t c = s_cfg;
    UNLOCK();
    if (c.gen == s_cur.gen) return;
    bool target_changed = strcmp(c.ip, s_cur.ip) != 0 || c.port != s_cur.port ||
                          c.enabled != s_cur.enabled;
    if (target_changed) sock_close();
    s_cur = c;
    if (c.enabled && c.type == MIRROR_TYPE_ESCPOS) {
        if (!s_conv) s_conv = escpos_conv_new(conv_out);
        else escpos_conv_reset(s_conv);
    } else if (s_conv) {
        escpos_conv_free(s_conv);
        s_conv = NULL;
    }
    LOCK();
    s_st.enabled = c.enabled;
    s_st.type = c.type;
    strncpy(s_st.ip, c.ip, sizeof(s_st.ip) - 1);
    s_st.port = c.port;
    if (target_changed) {
        s_st.available = false;
        s_st.last_error[0] = 0;
    }
    UNLOCK();
    ESP_LOGI(TAG, "Second printer %s: %s %s:%u", c.enabled ? "on" : "off",
             c.type == MIRROR_TYPE_ESCPOS ? "ESC/POS" : "Star", c.ip, (unsigned)c.port);
}

static void handle_item(const item_t *it, bool *job_lost) {
    s_send_failed = false;
    switch (it->kind) {
    case ITEM_RESET:
        if (s_conv) escpos_conv_reset(s_conv);
        return;
    case ITEM_DROP:
        *job_lost = true;
        return;
    case ITEM_RAW:
        mirror_send(it->data, it->len);
        break;
    case ITEM_DATA:
        if (s_conv) escpos_conv_feed(s_conv, it->data, it->len);
        else        mirror_send(it->data, it->len);
        break;
    }
    if (s_send_failed) *job_lost = true;
}

static void mirror_task(void *arg) {
    (void)arg;
    bool in_job = false, job_lost = false;
    uint32_t job_bytes = 0;
    TickType_t last_data = 0, next_try = 0, last_probe = 0;

    for (;;) {
        item_t it;
        bool got = xQueueReceive(s_queue, &it, pdMS_TO_TICKS(200)) == pdTRUE;
        apply_config();
        TickType_t now = xTaskGetTickCount();

        if (got) {
            if (it.kind != ITEM_RESET) {
                if (!in_job) { in_job = true; job_lost = false; job_bytes = 0; }
                job_bytes += it.len;
                last_data = now;
            }
            if (s_cur.enabled) {
                // Fail fast while the printer is known to be down, so the
                // queue doesn't back up behind 3 s connect attempts.
                bool down = s_sock < 0 && !is_available() && (int32_t)(next_try - now) > 0;
                if (down && (it.kind == ITEM_DATA || it.kind == ITEM_RAW)) job_lost = true;
                else handle_item(&it, &job_lost);
                if (s_sock < 0 && !is_available() && !down) next_try = now + pdMS_TO_TICKS(RETRY_MS);
            }
            if (it.data) {
                LOCK();
                s_queued_bytes -= it.len;
                UNLOCK();
                free(it.data);
            }
            if (s_conv && uxQueueMessagesWaiting(s_queue) == 0) {
                s_send_failed = false;
                escpos_conv_flush(s_conv);      // print collected raster lines
                if (s_send_failed) job_lost = true;
            }
            continue;   // keep draining the queue before housekeeping
        }

        // A job ends after JOB_IDLE_MS without data.
        if (in_job && now - last_data >= pdMS_TO_TICKS(JOB_IDLE_MS)) {
            in_job = false;
            if (s_conv) escpos_conv_reset(s_conv);
            if (job_bytes < JOB_MIN_BYTES && !job_lost) continue;   // handshake only
            LOCK();
            if (job_lost) s_st.jobs_failed++; else s_st.jobs_ok++;
            s_st.last_job_ok = !job_lost;
            s_last_job_end = now;
            UNLOCK();
            ESP_LOGI(TAG, "Job copied to second printer: %s", job_lost ? "FAILED" : "ok");
        }

        if (!s_cur.enabled) {
            sock_close();
            continue;
        }

        sock_drain();
        bool warm = now - s_last_activity < pdMS_TO_TICKS(WARM_MS);
        if (s_sock >= 0) {
            // Free the printer for other devices once the tablet goes quiet.
            if (!warm && !in_job) sock_close();
        } else if (warm && (int32_t)(now - next_try) >= 0) {
            if (!sock_open()) next_try = now + pdMS_TO_TICKS(RETRY_MS);
        } else if (!warm && now - last_probe >= pdMS_TO_TICKS(PROBE_MS)) {
            last_probe = now;               // idle: just check it is reachable
            if (sock_open()) sock_close();
        }
    }
}

/* ── API ────────────────────────────────────────────────────────────── */

void mirror_init(void) {
    s_lock = xSemaphoreCreateMutex();
    s_queue = xQueueCreate(QUEUE_ITEMS, sizeof(item_t));
    s_cur.gen = 0;
    s_cfg.gen = 0;
    if (!s_lock || !s_queue ||
        xTaskCreate(mirror_task, "mirror", 4096, NULL, 4, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Could not start second-printer task");
    }
}

void mirror_configure(bool enabled, uint8_t type, const char *ip, uint16_t port,
                      const uint8_t *mac) {
    if (!s_lock) return;
    LOCK();
    s_cfg.enabled = enabled;
    s_cfg.type = type == MIRROR_TYPE_ESCPOS ? MIRROR_TYPE_ESCPOS : MIRROR_TYPE_STAR;
    strncpy(s_cfg.ip, ip ? ip : "", sizeof(s_cfg.ip) - 1);
    s_cfg.ip[sizeof(s_cfg.ip) - 1] = 0;
    s_cfg.port = port ? port : 9100;
    if (mac) memcpy(s_cfg.mac, mac, 6); else memset(s_cfg.mac, 0, 6);
    s_cfg.gen++;
    s_st.enabled = enabled;   // visible at once, before the task applies it
    UNLOCK();
}

static bool enabled_now(void) {
    if (!s_lock) return false;
    LOCK();
    bool e = s_cfg.enabled;
    UNLOCK();
    return e;
}

static bool is_status_poll(const uint8_t *d, uint16_t len) {
    static const uint8_t poll_ack[] = { 0x1B, 0x1D, 0x03, 0x04, 0x00, 0x00, 0x1B, 0x06, 0x01 };
    if (len == sizeof(poll_ack) || len == 6) return memcmp(d, poll_ack, len) == 0;
    return len == 3 && d[0] == 0x10 && d[1] == 0x04;
}

static bool enqueue(uint8_t kind, const uint8_t *data, uint16_t len) {
    item_t it = { .kind = kind, .len = len, .data = NULL };
    if (len) {
        // Wait briefly for queue space; give up rather than stall the tablet.
        TickType_t start = xTaskGetTickCount();
        for (;;) {
            LOCK();
            bool room = s_queued_bytes + len <= QUEUE_MAX_BYTES;
            if (room) s_queued_bytes += len;
            UNLOCK();
            if (room) break;
            if (xTaskGetTickCount() - start >= pdMS_TO_TICKS(FEED_WAIT_MS)) return false;
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        it.data = malloc(len);
        if (!it.data) {
            LOCK();
            s_queued_bytes -= len;
            UNLOCK();
            return false;
        }
        memcpy(it.data, data, len);
    }
    if (xQueueSend(s_queue, &it, 0) != pdTRUE) {
        if (it.data) {
            LOCK();
            s_queued_bytes -= len;
            UNLOCK();
            free(it.data);
        }
        return false;
    }
    return true;
}

void mirror_feed(const uint8_t *data, uint16_t len) {
    if (!data || len == 0 || !enabled_now() || is_status_poll(data, len)) return;
    while (len > 0) {
        uint16_t n = len > CHUNK_MAX ? CHUNK_MAX : len;
        if (!enqueue(ITEM_DATA, data, n)) {
            ESP_LOGW(TAG, "Second printer can't keep up - dropping %u bytes", (unsigned)len);
            enqueue(ITEM_DROP, NULL, 0);
            set_error("too slow - part of a receipt was dropped");
            return;
        }
        data += n;
        len -= n;
    }
}

void mirror_note_activity(void) {
    s_last_activity = xTaskGetTickCount();
}

void mirror_new_connection(void) {
    if (enabled_now()) enqueue(ITEM_RESET, NULL, 0);
}

bool mirror_test_print(void) {
    if (!enabled_now()) return false;
    LOCK();
    uint8_t type = s_cfg.type;
    char ip[40];
    strncpy(ip, s_cfg.ip, sizeof(ip));
    uint16_t port = s_cfg.port;
    UNLOCK();
    char text[320];
    int n = snprintf(text, sizeof(text),
        "\x1b@StarBridge test print\n"
        "Second printer\n"
        "------------------------------\n"
        "Printer: %s:%u\n"
        "Type:    %s\n"
        "\n"
        "Every receipt from the tablet is\n"
        "also printed here.\n\n\n",
        ip, (unsigned)port, type == MIRROR_TYPE_ESCPOS ? "Epson / ESC/POS" : "Star");
    if (n < 0 || n >= (int)sizeof(text) - 4) n = (int)sizeof(text) - 5;
    if (type == MIRROR_TYPE_ESCPOS) {
        memcpy(text + n, "\x1d\x56\x42\x03", 4);   // GS V 66 3: feed + partial cut
        n += 4;
    } else {
        memcpy(text + n, "\x1b\x64\x03", 3);       // ESC d 3: feed + partial cut
        n += 3;
    }
    return enqueue(ITEM_RAW, (const uint8_t *)text, (uint16_t)n);
}

void mirror_get_status(mirror_status_t *st) {
    if (!s_lock) {
        memset(st, 0, sizeof(*st));
        return;
    }
    LOCK();
    *st = s_st;
    st->last_job_age_s = s_last_job_end
        ? (uint32_t)((xTaskGetTickCount() - s_last_job_end) / configTICK_RATE_HZ) + 1 : 0;
    UNLOCK();
}
