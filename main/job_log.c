/* job_log.c — see job_log.h */

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "job_log.h"

static const char *TAG = "job_log";

typedef enum {
    JOB_PRINTED = 0,      // forwarded, final status OK
    JOB_UNCONFIRMED,      // forwarded, no status reply after the data
    JOB_PRINTER_ERROR,    // forwarded, but status reported a problem
    JOB_OFFLINE,          // printer unreachable / send failed
} job_result_t;

static const char *const RESULT_NAMES[] = {
    "printed", "sent (not confirmed)", "printer error", "printer offline",
};

typedef struct {
    uint32_t start_s;          // uptime (s) when the job started
    uint32_t dur_ms;
    uint32_t rx_bytes;         // from the client
    uint32_t fwd_bytes;        // to the printer
    uint16_t status_replies;
    uint8_t  result;
    bool     have_asb;
    uint8_t  asb[9];           // last status sent after print data
    char     source[4];
    char     client[18];
} job_t;

typedef struct {
    bool     active;
    job_t    job;
    int64_t  start_us;
    int64_t  last_us;
    uint32_t fwd_failures;
    bool     status_after_data; // an ASB was sent after the last forward
    size_t   cap_len;
} cur_job_t;

static SemaphoreHandle_t s_mutex;

static job_t    s_jobs[JOB_LOG_SIZE];   // ring buffer
static int      s_job_head = 0;         // next slot to write
static int      s_job_count = 0;
static uint32_t s_total_jobs = 0;
static uint32_t s_polls = 0;

static cur_job_t s_cur;

static uint8_t  s_last_asb[9];
static bool     s_have_last_asb = false;
static int64_t  s_last_asb_us = 0;

// Two capture buffers: the job in progress, and the last logged job.
static uint8_t *s_cap_cur = NULL;
static uint8_t *s_cap_last = NULL;
static size_t   s_cap_last_len = 0;

#define LOCK()   xSemaphoreTake(s_mutex, portMAX_DELAY)
#define UNLOCK() xSemaphoreGive(s_mutex)

void job_log_init(void) {
    s_mutex = xSemaphoreCreateMutex();
    s_cap_cur = malloc(JOB_CAPTURE_MAX);
    s_cap_last = malloc(JOB_CAPTURE_MAX);
    if (!s_cap_cur || !s_cap_last) {
        // Capture is a diagnostic extra; run without it if RAM is short.
        free(s_cap_cur);
        free(s_cap_last);
        s_cap_cur = s_cap_last = NULL;
        ESP_LOGW(TAG, "No RAM for job capture - disabled");
    }
}

static bool ready(void) {
    return s_mutex != NULL;
}

/* ── ASB decoding (layout: see the ASB block in main.c) ──────────── */

typedef struct { uint8_t byte, mask; const char *name; bool fatal; } asb_bit_t;

static const asb_bit_t ASB_BITS[] = {
    {2, 0x20, "cover open",          true},
    {2, 0x08, "offline",             true},
    {3, 0x40, "head overheated",     true},
    {3, 0x20, "unrecoverable error", true},
    {3, 0x08, "cutter error",        true},
    {3, 0x04, "mechanical error",    true},
    {4, 0x40, "buffer overflow",     true},
    {4, 0x08, "paper detect error",  true},
    {4, 0x04, "paper jam",           true},
    {4, 0x02, "head up",             true},
    {5, 0x08, "paper empty",         true},
    {5, 0x04, "paper near end",      false},
    {5, 0x02, "paper near end",      false},
};

bool job_log_asb_has_error(const uint8_t *asb) {
    for (size_t i = 0; i < sizeof(ASB_BITS) / sizeof(ASB_BITS[0]); i++) {
        if (ASB_BITS[i].fatal && (asb[ASB_BITS[i].byte] & ASB_BITS[i].mask)) return true;
    }
    return false;
}

void job_log_describe_asb(const uint8_t *asb, char *out, size_t size) {
    size_t pos = 0;
    out[0] = 0;
    const char *last = NULL;
    for (size_t i = 0; i < sizeof(ASB_BITS) / sizeof(ASB_BITS[0]); i++) {
        if (!(asb[ASB_BITS[i].byte] & ASB_BITS[i].mask)) continue;
        if (last && strcmp(last, ASB_BITS[i].name) == 0) continue;  // de-dup
        last = ASB_BITS[i].name;
        int n = snprintf(out + pos, size - pos, "%s%s", pos ? ", " : "", ASB_BITS[i].name);
        if (n < 0 || (size_t)n >= size - pos) break;
        pos += n;
    }
    if (pos == 0) snprintf(out, size, "ok");
}

/* ── Job tracking ─────────────────────────────────────────────────── */

// Close the current job (caller holds the lock).
static void finish_job_locked(void) {
    if (!s_cur.active) return;
    s_cur.active = false;
    job_t *j = &s_cur.job;
    j->dur_ms = (uint32_t)((s_cur.last_us - s_cur.start_us) / 1000);

    if (j->fwd_bytes < JOB_MIN_PRINT_BYTES && s_cur.fwd_failures == 0) {
        s_polls++;   // status poll / handshake only
        return;
    }

    if (s_cur.fwd_failures > 0)                         j->result = JOB_OFFLINE;
    else if (!s_cur.status_after_data || !j->have_asb)  j->result = JOB_UNCONFIRMED;
    else if (job_log_asb_has_error(j->asb))             j->result = JOB_PRINTER_ERROR;
    else                                                j->result = JOB_PRINTED;

    s_jobs[s_job_head] = *j;
    s_job_head = (s_job_head + 1) % JOB_LOG_SIZE;
    if (s_job_count < JOB_LOG_SIZE) s_job_count++;
    s_total_jobs++;

    if (s_cap_cur) {
        uint8_t *t = s_cap_last;      // swap: current capture becomes "last"
        s_cap_last = s_cap_cur;
        s_cap_cur = t;
        s_cap_last_len = s_cur.cap_len;
    }

    ESP_LOGI(TAG, "Job %u: %s, %u bytes from %s %s, %u to printer",
             (unsigned)s_total_jobs, RESULT_NAMES[j->result], (unsigned)j->rx_bytes,
             j->source, j->client, (unsigned)j->fwd_bytes);
}

// A packet that is only a status poll.  Tablets poll about once a second
// while idle; such packets must not start or extend a job, or the job never
// goes idle (and its capture fills with polls).
static bool is_status_poll(const uint8_t *d, uint16_t len) {
    static const uint8_t poll_ack[] = { 0x1B, 0x1D, 0x03, 0x04, 0x00, 0x00, 0x1B, 0x06, 0x01 };
    if (len == sizeof(poll_ack) || len == 6) {
        return memcmp(d, poll_ack, len) == 0;               // ESC GS ETX s=4 [+ ESC ACK SOH]
    }
    return len == 3 && d[0] == 0x10 && d[1] == 0x04;        // DLE EOT n
}

void job_log_note_rx(const char *source, const char *client,
                     const uint8_t *data, uint16_t len) {
    if (!ready()) return;
    int64_t now = esp_timer_get_time();
    LOCK();
    if (is_status_poll(data, len)) {
        if (!s_cur.active) s_polls++;
        UNLOCK();
        return;
    }
    // A different client means a new job even without an idle gap.
    if (s_cur.active && (strncmp(s_cur.job.source, source, sizeof(s_cur.job.source)) != 0 ||
                         strncmp(s_cur.job.client, client ? client : "", sizeof(s_cur.job.client)) != 0)) {
        finish_job_locked();
    }
    if (!s_cur.active) {
        memset(&s_cur, 0, sizeof(s_cur));
        s_cur.active = true;
        s_cur.start_us = now;
        s_cur.job.start_s = (uint32_t)(now / 1000000);
        strncpy(s_cur.job.source, source, sizeof(s_cur.job.source) - 1);
        strncpy(s_cur.job.client, client ? client : "", sizeof(s_cur.job.client) - 1);
    }
    s_cur.last_us = now;
    s_cur.job.rx_bytes += len;
    if (s_cap_cur && s_cur.cap_len < JOB_CAPTURE_MAX) {
        size_t n = JOB_CAPTURE_MAX - s_cur.cap_len;
        if (n > len) n = len;
        memcpy(s_cap_cur + s_cur.cap_len, data, n);
        s_cur.cap_len += n;
    }
    UNLOCK();
}

void job_log_note_forward(uint16_t len, bool ok) {
    if (!ready()) return;
    LOCK();
    if (s_cur.active) {
        s_cur.last_us = esp_timer_get_time();
        if (ok) s_cur.job.fwd_bytes += len;
        else    s_cur.fwd_failures++;
        s_cur.status_after_data = false;
    }
    UNLOCK();
}

void job_log_note_status(const uint8_t *asb) {
    if (!ready()) return;
    LOCK();
    memcpy(s_last_asb, asb, 9);
    s_have_last_asb = true;
    s_last_asb_us = esp_timer_get_time();
    if (s_cur.active) {
        s_cur.job.status_replies++;
        if (s_cur.job.fwd_bytes > 0) {
            memcpy(s_cur.job.asb, asb, 9);
            s_cur.job.have_asb = true;
            s_cur.status_after_data = true;
        }
    }
    UNLOCK();
}

void job_log_tick(void) {
    if (!ready()) return;
    LOCK();
    if (s_cur.active &&
        esp_timer_get_time() - s_cur.last_us >= (int64_t)JOB_IDLE_MS * 1000) {
        finish_job_locked();
    }
    UNLOCK();
}

/* ── Readers ──────────────────────────────────────────────────────── */

int job_log_jobs_json(char *buf, size_t size) {
    if (!ready() || size < 64) return 0;
    LOCK();
    size_t pos = 0;
#define OUT(...) do { int n_ = snprintf(buf + pos, size - pos, __VA_ARGS__); \
                      if (n_ > 0) pos += ((size_t)n_ < size - pos) ? (size_t)n_ : size - pos - 1; } while (0)
    OUT("{\"uptime_s\":%u,\"total_jobs\":%u,\"polls\":%u,\"capture_bytes\":%u,\"jobs\":[",
        (unsigned)(esp_timer_get_time() / 1000000), (unsigned)s_total_jobs,
        (unsigned)s_polls, (unsigned)s_cap_last_len);
    for (int i = 0; i < s_job_count && pos < size - 300; i++) {
        int idx = (s_job_head - 1 - i + JOB_LOG_SIZE) % JOB_LOG_SIZE;
        const job_t *j = &s_jobs[idx];
        char st[96];
        if (j->have_asb) job_log_describe_asb(j->asb, st, sizeof(st));
        else snprintf(st, sizeof(st), "-");
        OUT("%s{\"start_s\":%u,\"dur_ms\":%u,\"source\":\"%s\",\"client\":\"%s\","
            "\"rx\":%u,\"fwd\":%u,\"status_replies\":%u,\"result\":\"%s\",\"status\":\"%s\"}",
            i ? "," : "", (unsigned)j->start_s, (unsigned)j->dur_ms, j->source, j->client,
            (unsigned)j->rx_bytes, (unsigned)j->fwd_bytes, (unsigned)j->status_replies,
            RESULT_NAMES[j->result], st);
    }
    OUT("]}\n");
#undef OUT
    UNLOCK();
    return (int)pos;
}

bool job_log_last_status(uint8_t asb[9], uint32_t *age_s) {
    if (!ready()) return false;
    LOCK();
    bool have = s_have_last_asb;
    if (have) {
        memcpy(asb, s_last_asb, 9);
        *age_s = (uint32_t)((esp_timer_get_time() - s_last_asb_us) / 1000000);
    }
    UNLOCK();
    return have;
}

uint8_t *job_log_capture_copy(size_t *len) {
    *len = 0;
    if (!ready()) return NULL;
    LOCK();
    uint8_t *copy = NULL;
    if (s_cap_last && s_cap_last_len > 0) {
        copy = malloc(s_cap_last_len);
        if (copy) {
            memcpy(copy, s_cap_last, s_cap_last_len);
            *len = s_cap_last_len;
        }
    }
    UNLOCK();
    return copy;
}
