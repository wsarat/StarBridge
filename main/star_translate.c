/* star_translate.c — Star protocol translation layer

Star tablets (DoorDash, GrubHub, Square) send the Star Micronics protocol:
  • Standard ESC/POS for print data (text, barcodes, images) — generic printers understand this
  • Star proprietary commands for status/model info — generic printers DO NOT understand these

This module translates between the two so a cheap Chinese ESC/POS printer
(Xprinter XP-58, HP RT382, Epson TM-T80) can masquerade as a Star TSP143.

Usage:
  1. Set bridge mode to GENERIC_MODE (not default STARLINE_MODE)
  2. Call star_translate_command() from try_handle_locally() in main.c

Translation direction (tablet → generic printer):
  • Standard ESC/POS commands (text, barcodes, cut/feed) → pass through unchanged
  • Star proprietary status queries (DLE EOT, model info) → handled locally, generic printer queried
  • Star proprietary print data (raster mode selection) → forwarded as-is

Translation direction (generic printer → tablet):
  • Generic printers return single-byte DLE EOT responses (not Star's 9-byte ASB)
  • We SYNTHESIZE a fake 9-byte Star ASB frame from the single-byte response
    so the tablet thinks it's talking to a real Star printer (fake Cover/Open,
    Offline status, ETB counter)

Written for the StarBridge ESP32 firmware.  Handles: DoorDash, GrubHub, Square tablets.
*/

#include <string.h>
#include <stdlib.h>
#include <stddef.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"

#include "star_translate.h"
#include "wifi_client.h"      // network_printer_* API (connect, send, read, close)
#include "client_io.h"        // client_send(), client_send_status()

/* Forward declarations for symbols defined in main.c */
extern uint8_t etb_state;  // ETB counter from main.c (used in ASB synthesis)

static const char *TAG = "star_xlate";

/* ─── Constants ─────────────────────────────────────────────────── */

#define OFFLINE_ASB_LEN  STAR_ASB_LEN  // 9 bytes, always offline

/* ─── Shared state (protected by s_mutex) ───────────────────────── */

// Thread-safe mutex for mode and model configuration.
// Prevents race conditions when the HTTP server task changes mode
// while the BT task is translating commands.
static SemaphoreHandle_t s_mutex = NULL;

// Bridge mode (STARLINE_MODE or GENERIC_MODE).
static star_bridge_mode_t s_bridge_mode = STARLINE_MODE;

// Printer model name shown in Star model info response.
static char s_printer_model[32] = STAR_DEFAULT_PRINTER_MODEL;  // Default: Xprinter

// Paper-present override: true = report paper present (prevents hold-print stalls).
// Default: true.  Set via star_bridge_set_paper_present() or NVS restore.
static bool s_paper_present = true;

// Minimum interval between status queries (ms), to avoid flooding the printer.
// Default: 500ms.  Configurable via star_bridge_set_query_interval_ms().
static uint32_t s_query_interval_ms = 500;

// Timestamp of the last status query (FreeRTOS ticks).
static TickType_t s_last_query_tick = 0;

/* ─── Mutex helpers ─────────────────────────────────────────────── */

// Ensure the mutex is created (called once at first use).
static void ensure_mutex(void) {
    if (!s_mutex) {
        s_mutex = xSemaphoreCreateMutex();
        if (s_mutex) {
            ESP_LOGD(TAG, "Translation mutex created");
        }
    }
}

// Lock the mutex; returns true on success, false if timeout.
static bool lock_mutex(uint32_t timeout_ms) {
    ensure_mutex();
    if (!s_mutex) return false;
    return xSemaphoreTake(s_mutex, pdMS_TO_TICKS(timeout_ms)) == pdTRUE;
}

// Unlock the mutex.
static void unlock_mutex(void) {
    if (s_mutex) {
        xSemaphoreGive(s_mutex);
    }
}

/* ─── Mode / configuration API ──────────────────────────────────── */

void star_bridge_set_mode(star_bridge_mode_t mode) {
    if (!lock_mutex(100)) return;
    s_bridge_mode = mode;
    unlock_mutex();
}

star_bridge_mode_t star_bridge_get_mode(void) {
    if (!lock_mutex(100)) return STARLINE_MODE;
    star_bridge_mode_t m = s_bridge_mode;
    unlock_mutex();
    return m;
}

void star_bridge_set_printer_model(const char *model) {
    if (!lock_mutex(100)) return;
    if (model) {
        strncpy(s_printer_model, model, sizeof(s_printer_model) - 1);
        s_printer_model[sizeof(s_printer_model) - 1] = '\0';
    }
    unlock_mutex();
}

const char *star_bridge_get_printer_model(void) {
    if (!lock_mutex(100)) return STAR_DEFAULT_PRINTER_MODEL;
    const char *m = s_printer_model;
    unlock_mutex();
    return m;
}

// Paper-present override: true = report paper present (prevents hold-print stalls).
// Default: true.  Set via star_bridge_set_paper_present() or NVS restore.
void star_bridge_set_paper_present(bool present) {
    if (!lock_mutex(100)) return;
    s_paper_present = present;
    ESP_LOGI(TAG, "Paper present override set to %s", present ? "ON" : "OFF");
    unlock_mutex();
}

bool star_bridge_get_paper_present(void) {
    if (!lock_mutex(100)) return true;  // default: paper present
    bool p = s_paper_present;
    unlock_mutex();
    return p;
}

// Rate-limit config.
void star_bridge_set_query_interval_ms(uint32_t ms) {
    if (!lock_mutex(100)) return;
    s_query_interval_ms = ms;
    unlock_mutex();
}

uint32_t star_bridge_get_query_interval_ms(void) {
    if (!lock_mutex(100)) return 500;  // default
    uint32_t i = s_query_interval_ms;
    unlock_mutex();
    return i;
}

/* ─── Rate-limit check ─────────────────────────────────────────── */

// Returns true if enough time has passed since the last status query.
// If not, logs a rate-limit warning and returns false.
static bool check_query_rate_limit(void) {
    if (!lock_mutex(100)) return true;  // if mutex unavailable, allow query

    TickType_t now = xTaskGetTickCount();
    TickType_t elapsed = now - s_last_query_tick;
    TickType_t min_ticks = pdMS_TO_TICKS(s_query_interval_ms);

    if (s_last_query_tick != 0 && elapsed < min_ticks) {
        uint32_t remaining_ms = (uint32_t)(min_ticks - elapsed) * 1000 / configTICK_RATE_HZ;
        ESP_LOGD(TAG, "Status query rate-limited: %u ms since last (need %u)",
                 remaining_ms, s_query_interval_ms);
        unlock_mutex();
        return false;  // too soon
    }

    s_last_query_tick = now;
    unlock_mutex();
    return true;  // OK to query
}

/* ─── ASB helpers ───────────────────────────────────────────────── */

// Last ASB sent to the BT client — resent when a status query is rate-limited
// so the tablet always gets a reply (the SDK blocks waiting for one).
static uint8_t s_last_asb[STAR_ASB_LEN];
static bool    s_have_last_asb = false;

// When the printer last answered a status query.  For STATUS_GRACE_MS after
// that, a query that gets no reply repeats the last status instead of
// reporting offline.
#define STATUS_GRACE_MS 10000
static TickType_t s_last_good_tick = 0;

// Start a 9-byte ASB frame: raw[0]=0x23 encodes the length (9) for the SDK's
// fragment decoder, raw[1]=0x86 is the reserved byte real printers send.
static void asb_init(uint8_t *asb) {
    memset(asb, 0, STAR_ASB_LEN);
    asb[0] = 0x23;
    asb[1] = 0x86;
}

// Encode the ETB counter into raw[7] the way the SDK decodes it:
// counter bit0->0x02, bit1->0x04, bit2->0x08, bit3->0x20, bit4->0x40.
static uint8_t encode_etb(uint8_t c) {
    return (uint8_t)(((c & 0x01) << 1) | ((c & 0x02) << 1) | ((c & 0x04) << 1) |
                     ((c & 0x08) << 2) | ((c & 0x10) << 2));
}

static void send_asb(const uint8_t *asb) {
    memcpy(s_last_asb, asb, STAR_ASB_LEN);
    s_have_last_asb = true;
    client_send_status(asb);
}

/* ─── Send offline ASB (9 bytes) ────────────────────────────────── */

// Send a fixed offline ASB frame to the BT client.
// This is used when the printer is unreachable or doesn't respond.
static void send_offline_asb(void) {
    static const uint8_t offline_asb[STAR_ASB_LEN] = {
        0x23, 0x86, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
    };
    // raw[2] bit 3 = 0x08 → offline flag set
    send_asb(offline_asb);
}

/* ─── 9-byte Star ASB (Automatic Status Back) synthesis ─────────────

   The Star SDK expects 9-byte status frames from the printer:
     raw[0] = 0x23 (length → 9 bytes)
     raw[1] = 0x86 (LAN variant flag)
     raw[2..8] printer status fields

   A generic ESC/POS printer responds to DLE EOT n=1 with a SINGLE byte:
     0xx1xx10b  (spec format)
   Key bits:
     bit 3 (0x08) = offline status (1 = offline, 0 = online)
     bit 5 (0x20) = waiting for online recovery
     bit 6 (0x40) = paper feed button pressed

   We SYNTHESIZE the full 9-byte Star ASB from this single response byte,
   mapping generic printer status to Star ASB fields.  This is the core
   of making a generic printer masquerade as a Star TSP143.

   See the full ASB layout at main.c (search for "ASB Status Response").
*/

int star_translate_handle_dle_eot_response(const uint8_t *resp, int n) {
    /* Called when a generic printer returned a DLE EOT response.
     * We synthesize the 9-byte Star ASB frame the tablet expects. */

    if (!lock_mutex(100)) return -1;
    star_bridge_mode_t mode = s_bridge_mode;
    bool paper_present = s_paper_present;
    unlock_mutex();

    if (mode != GENERIC_MODE || !resp || n < 1) return -1;

    uint8_t asb[STAR_ASB_LEN];
    asb_init(asb);

    /* Parse the single-byte response (spec: 0xx1xx10b)
     * Bit 3 = offline status (most important for tablets) */
    bool offline = (resp[0] & 0x08) != 0;

    /* Map single-byte status to 9-byte Star ASB fields:
     * Byte 2: Cover Open(b5), Offline(b3), CompulsionSW(b2) */
    if (offline) asb[2] |= 0x08;  // bit 3 = offline

    /* Byte 6: PaperPresent(b1=0x02) — controlled by runtime config.
     * Default: true (paper present) — prevents hold-print stalls when
     * the generic printer's paper sensor isn't being queried.
     * Set via star_bridge_set_paper_present() or NVS restore. */
    if (paper_present) {
        asb[6] = 0x02;   // paper present (assume OK)
    } else {
        asb[6] = 0x00;   // paper absent (legacy for hold-print)
    }

    /* Byte 7: ETB counter — main.c's counter, in the SDK's bit encoding. */
    asb[7] = encode_etb(etb_state);

    /* Send the synthesized 9-byte Star ASB to the BT client */
    send_asb(asb);

    ESP_LOGD(TAG, "Synthesized Star ASB from DLE EOT 0x%02X → offline=%s",
             resp[0], offline ? "YES" : "no");

    return 0;
}

/* ─── Model info synthesis for Star tablets ───────────────────── */

void star_translate_synthesize_model_info(uint8_t *out, uint16_t *out_len) {
    /* The Star SDK expects model info in a specific format:
     *  1B 23 2A 2C <model>Ver<fw_ver> 0A 00
     * Example: "1B 23 2A 2C TSP143IIW-UEVer1.0 0A 00" (22 bytes)
     *
     * We synthesize a compatible response using the local printer model:
     *  "1B 23 2A 2C XP-58-UEVer1.0 0A 00" (20 bytes)
     * or whatever model string is configured.
     */

    static const uint8_t prefix_marker[] = { 0x1B, 0x23, 0x2A, 0x2C };
    static const char suffix[] = "-UEVer1.0";
    size_t prefix_len = sizeof(prefix_marker);
    char model[sizeof(s_printer_model)];

    if (!lock_mutex(100)) {
        *out_len = 0;
        return;
    }
    memcpy(model, s_printer_model, sizeof(model));  // copy under lock
    unlock_mutex();
    model[sizeof(model) - 1] = '\0';
    size_t mlen = strlen(model);

    /* Star format: prefix + model name + "-UEVer1.0" + terminator (0A 00) */
    size_t suffix_len = sizeof(suffix) - 1;  // exclude NUL terminator

    if (*out_len < prefix_len + mlen + suffix_len + 2) {
        *out_len = 0;
        return;
    }

    memcpy(out, prefix_marker, prefix_len);
    memcpy(out + prefix_len, model, mlen);

    memcpy(out + prefix_len + mlen, suffix, suffix_len);

    /* Star terminator: LF + NUL */
    out[prefix_len + mlen + suffix_len] = 0x0A;  // LF
    out[prefix_len + mlen + suffix_len + 1] = 0x00;  // NUL

    *out_len = prefix_len + mlen + suffix_len + 2;
}

/* ─── Unified query function (deduplicated) ──────────────────────

   This single function handles both DLE EOT and DLE DC4 queries:
     • Connects to the printer
     • Sends a DLE EOT n=1 probe
     • Reads the single-byte response
     • Synthesizes the appropriate 9-byte Star ASB

   This replaces the previous duplicated query_generic_for_status()
   and query_generic_for_dc4() functions.

   Parameters:
     query_type  = 0x01 → DLE EOT (general status)
                   = 0x02 → DLE DC4 (paper-end / error cause)
                   = 0x03..0x04 → DLE DC4 (forward or synthesize offline)

   Returns:
     0  = success (ASB already sent to BT client)
    -1  = failure (printer unreachable, no response)
*/

static int query_generic_for_status(uint8_t query_type) {
    /* Connect to the generic printer, send DLE EOT n=1 (printer status query),
     * read single-byte response, and synthesize 9-byte Star ASB.

     This is called for:
       - DLE EOT n=1..4 (tablet asks for status)
       - DLE DC4 n=1,2  (paper-end / error cause)

     Returns 0 on success (already sent to BT client), -1 on failure. */

    // Fix #9: Rate-limit status queries to avoid flooding the printer.
    if (!check_query_rate_limit()) {
        // The SDK blocks until it gets a reply, so answer with the last ASB
        // (or offline if we have never had one) instead of staying silent.
        if (s_have_last_asb) {
            uint8_t asb[STAR_ASB_LEN];
            memcpy(asb, s_last_asb, STAR_ASB_LEN);
            asb[7] = encode_etb(etb_state);  // keep ETB counter current
            send_asb(asb);
        } else {
            send_offline_asb();
        }
        return 0;
    }

    // Check #10: Use cached printer availability before connecting.
    if (!network_printer_available_flag()) {
        ESP_LOGD(TAG, "Printer not available — skipping status query");
        send_offline_asb();  // Fix #1: send offline ASB even when connect fails
        return -1;
    }

    // Hold the session lock for the whole check -> send -> read sequence so
    // the idle reaper or another task can't close the socket under us.
    network_printer_lock();

    /* Query over one connection that stays open while the tablet keeps
     * polling (about once a second); the idle reaper closes it a few seconds
     * after polling stops.  Some printers (Epson TM) take one to several
     * seconds to accept each NEW connection, so a connect-query-close per
     * poll falls behind and the replies time out; on an open connection they
     * answer in tens of milliseconds.  If a reused connection fails (the
     * printer may have dropped it), reconnect and try once more. */
    uint8_t probe[] = { 0x10, 0x04, 0x01 };  /* DLE EOT n=1 */
    uint8_t resp[16];
    int n = 0;
    for (int attempt = 0; attempt < 2 && n < 1; attempt++) {
        bool reused = network_printer_is_connected();
        if (reused) {
            network_printer_drain();  // drop stale bytes so the reply lines up
        } else if (network_printer_connect() != 0) {
            ESP_LOGW(TAG, "Printer connect failed for status query");
            break;
        }
        if (network_printer_send(probe, sizeof(probe)) < 0) {
            network_printer_close();
            if (!reused) break;
            continue;                 // reused connection was dead: reconnect
        }
        /* One status byte in 0xx1xx10b format.  Each read waits 200 ms;
         * the printer is sometimes slower than that. */
        for (int r = 0; r < 4 && n < 1 && network_printer_is_connected(); r++) {
            n = network_printer_read(resp, sizeof(resp));
        }
        if (n >= 1) break;
        // Slow but still connected: keep the connection (reconnecting is the
        // slow part); a late reply is drained before the next query.
        if (network_printer_is_connected() || !reused) break;
        // The printer closed a reused connection: reconnect once.
    }

    if (network_printer_is_connected()) {
        network_printer_touch();      // keep the session for the next poll
    }
    if (n >= 1) {
        s_last_good_tick = xTaskGetTickCount();
        star_translate_handle_dle_eot_response(resp, n);
    } else if (s_have_last_asb && s_last_good_tick != 0 &&
               xTaskGetTickCount() - s_last_good_tick < pdMS_TO_TICKS(STATUS_GRACE_MS)) {
        /* A slow reply is not an offline printer: repeat the last real
         * status for a little while rather than flip the tablet to offline. */
        ESP_LOGW(TAG, "No status reply from printer - repeating last status");
        uint8_t asb[STAR_ASB_LEN];
        memcpy(asb, s_last_asb, STAR_ASB_LEN);
        asb[7] = encode_etb(etb_state);
        send_asb(asb);
    } else {
        ESP_LOGW(TAG, "No response from generic printer for status query");
        send_offline_asb();
    }
    network_printer_unlock();
    return n >= 1 ? 0 : -1;
}

/* ─── Star print data → ESC/POS print data (Epson TM and compatibles) ──

   Raster-only Star printers (TSP100 family) are sent graphics, never text:

     Star Graphic mode:  ESC * r A            enter raster mode
                         b n1 n2 d1..dk       one raster line, k = n1 + n2*256
                         ESC * r Y n NUL      feed n dots (n is ASCII digits)
                         ESC * r <x> n NUL    settings (page length, EOT mode..)
                         ESC FF EOT           end of document (feed + cut)
                         ESC * r B            quit raster mode
     StarPRNT:           ESC GS S m xL xH yL yH n d1..dk   raster image
     Star line mode cut: ESC d n

   An ESC/POS printer understands none of these, and some collide with ESC/POS
   commands (Star's ESC d n cuts; ESC/POS feeds n lines).  Raster lines are
   collected into bands and sent as GS v 0 images, and cuts become GS V.
   Lines wider than an 80 mm printer (72 bytes = 576 dots) are clipped on the
   right.

   One converter instance (raster_xlate_t) serves the main printer in generic
   mode; the second printer (mirror_printer.c) gets its own through the
   escpos_conv_* stream API below.
*/

#define ESCPOS_MAX_WIDTH_BYTES 72                    // 576 dots, 80 mm paper
#define BAND_ROWS    32                              // rows per GS v 0 image
#define BAND_BYTES   (ESCPOS_MAX_WIDTH_BYTES * BAND_ROWS)
#define RASTER_PARAM_MAX 32                          // longest ESC * r ... NUL

typedef struct {
    star_forward_fn out;     // where the ESC/POS bytes go
    bool     raster;         // between ESC * r A and ESC * r B
    bool     printed;        // image data sent since the last cut
    uint16_t band_w;         // bytes per row of the band (clipped width)
    uint16_t band_rows;      // complete rows in the band
    uint16_t line_left;      // bytes of the current raster line still to come
    uint16_t line_col;       // bytes of the current raster line received
    uint32_t img_left;       // ESC GS S image bytes still to come
    uint16_t img_w;          // ESC GS S bytes per row (source width)
    uint16_t img_col;        // position within the current ESC GS S row
    uint8_t  band[BAND_BYTES];
} raster_xlate_t;

static raster_xlate_t s_main_x;   // main printer (generic mode)

static void xlate_reset(raster_xlate_t *x) {
    star_forward_fn out = x->out;
    memset(x, 0, offsetof(raster_xlate_t, band));
    x->out = out;
}

void star_translate_set_forward(star_forward_fn fn) {
    s_main_x.out = fn;
}

static void out(raster_xlate_t *x, const uint8_t *d, uint16_t n) {
    if (x->out && n) x->out(d, n);
}

// Print the complete rows collected so far as one GS v 0 image.  A raster
// line still being received moves to the start of the band.
static void band_flush(raster_xlate_t *x) {
    if (x->band_rows > 0 && x->band_w > 0) {
        uint8_t hdr[8] = { 0x1D, 0x76, 0x30, 0x00,
                           (uint8_t)(x->band_w & 0xFF), (uint8_t)(x->band_w >> 8),
                           (uint8_t)(x->band_rows & 0xFF), (uint8_t)(x->band_rows >> 8) };
        out(x, hdr, sizeof(hdr));
        out(x, x->band, (uint16_t)(x->band_w * x->band_rows));
        x->printed = true;
        if (x->line_left > 0) {
            memmove(x->band, x->band + x->band_rows * x->band_w, x->band_w);
        }
    }
    x->band_rows = 0;
}

static void escpos_feed_dots(raster_xlate_t *x, uint32_t dots) {
    while (dots > 0) {
        uint8_t n = dots > 255 ? 255 : (uint8_t)dots;
        uint8_t cmd[3] = { 0x1B, 0x4A, n };     // ESC J n: feed n dots
        out(x, cmd, sizeof(cmd));
        dots -= n;
    }
}

// Feed to the cutter and cut (GS V 65/66 0).
static void escpos_cut(raster_xlate_t *x, bool full) {
    band_flush(x);
    uint8_t cmd[4] = { 0x1D, 0x56, full ? 0x41 : 0x42, 0x00 };
    out(x, cmd, sizeof(cmd));
    x->printed = false;
    ESP_LOGI(TAG, "Cut -> GS V %s", full ? "full" : "partial");
}

// Start a raster line of k bytes.
static void line_begin(raster_xlate_t *x, uint16_t k) {
    uint16_t w = k > ESCPOS_MAX_WIDTH_BYTES ? ESCPOS_MAX_WIDTH_BYTES : k;
    if (k == 0) {                       // blank line
        if (x->band_w == 0) {
            escpos_feed_dots(x, 1);
            return;
        }
        w = x->band_w;
    }
    if (w != x->band_w) {
        band_flush(x);
        x->band_w = w;
    } else if ((uint32_t)(x->band_rows + 1) * w > BAND_BYTES) {
        band_flush(x);
    }
    memset(x->band + x->band_rows * w, 0, w);
    x->line_left = k;
    x->line_col = 0;
    if (k == 0) x->band_rows++;
}

static uint16_t line_data(raster_xlate_t *x, const uint8_t *d, uint16_t n) {
    uint16_t take = n < x->line_left ? n : x->line_left;
    uint8_t *row = x->band + x->band_rows * x->band_w;
    for (uint16_t i = 0; i < take; i++) {
        uint16_t col = x->line_col + i;
        if (col < x->band_w) row[col] = d[i];
    }
    x->line_col += take;
    x->line_left -= take;
    if (x->line_left == 0) x->band_rows++;
    return take;
}

static uint16_t image_data(raster_xlate_t *x, const uint8_t *d, uint16_t n) {
    uint16_t take = (uint32_t)n < x->img_left ? n : (uint16_t)x->img_left;
    if (x->img_w <= ESCPOS_MAX_WIDTH_BYTES) {
        out(x, d, take);
    } else {
        // Clip each row to the printable width.
        uint16_t i = 0;
        while (i < take) {
            uint16_t seg = x->img_w - x->img_col;
            if (seg > take - i) seg = take - i;
            if (x->img_col < ESCPOS_MAX_WIDTH_BYTES) {
                uint16_t keep = ESCPOS_MAX_WIDTH_BYTES - x->img_col;
                out(x, d + i, keep < seg ? keep : seg);
            }
            x->img_col = (uint16_t)((x->img_col + seg) % x->img_w);
            i += seg;
        }
    }
    x->img_left -= take;
    return take;
}

// Index of the NUL ending a parameter that starts at `from`, or -1.
static int find_param_end(const uint8_t *d, uint16_t len, uint16_t from) {
    for (uint16_t i = from; i < len && i < from + RASTER_PARAM_MAX; i++) {
        if (d[i] == 0x00) return i;
    }
    return -1;
}

static uint32_t parse_ascii_num(const uint8_t *d, int n) {
    uint32_t v = 0;
    for (int i = 0; i < n; i++) {
        if (d[i] >= '0' && d[i] <= '9') v = v * 10 + (d[i] - '0');
    }
    return v;
}

// Commands inside raster mode that the rest of the parser answers or
// forwards (status, checked block, model info, init).
static bool is_parser_command(const uint8_t *d, uint16_t len) {
    if (d[0] == 0x17) return true;                                    // ETB
    if (len < 2) return false;
    if (d[0] == 0x10) return d[1] == 0x04 || d[1] == 0x05 || d[1] == 0x18;
    if (d[0] != 0x1B) return false;
    switch (d[1]) {
    case 0x1D: return len >= 3 && d[2] == 0x03;     // ESC GS ETX
    case 0x23: return len >= 3 && d[2] == 0x2A;     // ESC # *
    case 0x1E: return len >= 3 && d[2] == 0x45;     // ESC RS E
    case 0x17: return len >= 3 && d[2] == 0x61;     // ESC ETB a
    case 0x06: case 0x40: return true;              // ESC ACK SOH, ESC @
    default:   return false;
    }
}

static bool xlate_streaming(const raster_xlate_t *x) {
    return x->img_left > 0 || x->line_left > 0;
}

/* Translate Star print data.  Returns bytes consumed (output already sent)
 * or 0 if the bytes are not print data handled here.  A command cut short
 * at the end of the buffer only arrives here when the caller is flushing
 * its tail; it is dropped. */
static int translate_print_data(raster_xlate_t *x, const uint8_t *d, uint16_t len) {
    if (x->img_left > 0)  return image_data(x, d, len);
    if (x->line_left > 0) return line_data(x, d, len);

    // ESC * r <x> ... — Star Graphic (raster) mode commands
    if (len >= 3 && d[0] == 0x1B && d[1] == 0x2A && d[2] == 0x72) {
        if (len < 4) return len;
        uint8_t c = d[3];
        switch (c) {
        case 'A':
            band_flush(x);
            x->raster = true;
            ESP_LOGD(TAG, "Star raster mode on");
            return 4;
        case 'B':
            band_flush(x);
            if (x->printed) escpos_cut(x, false);  // end of document
            x->raster = false;
            return 4;
        case 'R':                       // initialize raster mode
            band_flush(x);
            return 4;
        case 'C':                       // clear raster data not yet printed
            x->band_rows = 0;
            return 4;
        default:
            break;
        }
        uint16_t from = (c == 'm') ? 5 : 4;   // ESC * r m l / m r take 2 letters
        int end = find_param_end(d, len, from);
        if (end < 0) return (len >= from + RASTER_PARAM_MAX) ? 4 : len;
        if (c == 'Y') {                       // move vertically n dots
            band_flush(x);
            escpos_feed_dots(x, parse_ascii_num(d + from, end - from));
        }
        return end + 1;
    }

    // ESC FF n — Star form feed (n=0) / end of document (n=4: EOT mode, cut)
    if (len >= 2 && d[0] == 0x1B && d[1] == 0x0C) {
        if (len < 3) return len;
        band_flush(x);
        if (d[2] == 0x04) escpos_cut(x, false);
        return 3;
    }

    // ESC d n — Star cut: 0 full, 1 partial, 2 feed+full, 3 feed+partial.
    // (ESC/POS would read this as "feed n lines".)
    if (len >= 2 && d[0] == 0x1B && d[1] == 0x64) {
        if (len < 3) return len;
        escpos_cut(x, d[2] == 0 || d[2] == 2);
        return 3;
    }

    // ESC GS S m xL xH yL yH n d1..dk — StarPRNT raster image
    if (len >= 3 && d[0] == 0x1B && d[1] == 0x1D && d[2] == 0x53) {
        if (len < 9) return len;
        band_flush(x);
        uint16_t w = d[4] | (d[5] << 8);
        uint16_t h = d[6] | (d[7] << 8);
        ESP_LOGI(TAG, "StarPRNT image m=%u %ux%u n=%u -> GS v 0", d[3], w * 8, h, d[8]);
        if (w == 0 || h == 0) return 9;
        uint16_t ow = w > ESCPOS_MAX_WIDTH_BYTES ? ESCPOS_MAX_WIDTH_BYTES : w;
        uint8_t hdr[8] = { 0x1D, 0x76, 0x30, 0x00,
                           (uint8_t)(ow & 0xFF), (uint8_t)(ow >> 8),
                           (uint8_t)(h & 0xFF), (uint8_t)(h >> 8) };
        out(x, hdr, sizeof(hdr));
        x->img_left = (uint32_t)w * h;
        x->img_w = w;
        x->img_col = 0;
        x->printed = true;
        return 9;
    }

    if (!x->raster) return 0;

    // Inside raster mode: raster lines, a few parser commands, nothing else.
    if (d[0] == 'b' || d[0] == 'k') {
        if (len < 3) return len;
        line_begin(x, d[1] | (d[2] << 8));
        return 3;
    }
    if (is_parser_command(d, len)) {
        band_flush(x);      // print what came before, in order
        return 0;
    }
    if (d[0] == 0x1B || d[0] == 0x10) {
        ESP_LOGD(TAG, "Dropped in raster mode: %02X %02X", d[0], len > 1 ? d[1] : 0);
        return len >= 2 ? 2 : 1;
    }
    return 1;   // stray byte between raster lines
}

// Bytes needed to parse a print command that starts at d (> len), or 0.
static uint16_t xlate_incomplete_len(const raster_xlate_t *x, const uint8_t *d, uint16_t len) {
    if (len == 0 || xlate_streaming(x)) return 0;
    if (d[0] == 0x1B) {
        if (len < 2) return 2;
        switch (d[1]) {
        case 0x2A: {
            if (len < 3) return 3;
            if (d[2] != 0x72) return 0;
            if (len < 4) return 4;
            uint8_t c = d[3];
            if (c == 'A' || c == 'B' || c == 'R' || c == 'C') return 0;
            uint16_t from = (c == 'm') ? 5 : 4;
            if (len <= from) return from + 1;
            if (find_param_end(d, len, from) < 0 && len < from + RASTER_PARAM_MAX) return len + 1;
            return 0;
        }
        case 0x0C: case 0x64:
            return len < 3 ? 3 : 0;
        case 0x1D:
            if (len < 3) return 3;
            return (d[2] == 0x53 && len < 9) ? 9 : 0;
        default:
            return 0;
        }
    }
    if (x->raster && (d[0] == 'b' || d[0] == 'k') && len < 3) return 3;
    return 0;
}

bool star_translate_streaming(void) {
    return star_bridge_get_mode() == GENERIC_MODE && xlate_streaming(&s_main_x);
}

uint16_t star_translate_incomplete_len(const uint8_t *d, uint16_t len) {
    if (star_bridge_get_mode() != GENERIC_MODE) return 0;
    return xlate_incomplete_len(&s_main_x, d, len);
}

void star_translate_flush(void) {
    if (star_bridge_get_mode() == GENERIC_MODE) band_flush(&s_main_x);
}

void star_translate_reset(void) {
    xlate_reset(&s_main_x);
}

/* ─── Stream converter (second printer) ───────────────────────────────

   Converts the tablet's raw Star byte stream to ESC/POS on its own, without
   the main parser: print data as above, Star-only commands (status queries,
   checked-block counters, model info) dropped, everything else (text,
   ESC/POS commands) passed through.  A command split across two feeds is
   kept in `carry` until the rest arrives.
*/

struct escpos_conv {
    raster_xlate_t x;
    uint16_t carry_len;
    uint8_t  carry[64];
};

escpos_conv_t *escpos_conv_new(star_forward_fn out) {
    escpos_conv_t *c = calloc(1, sizeof(*c));
    if (c) c->x.out = out;
    return c;
}

void escpos_conv_free(escpos_conv_t *c) {
    free(c);
}

void escpos_conv_reset(escpos_conv_t *c) {
    if (!c) return;
    xlate_reset(&c->x);
    c->carry_len = 0;
}

void escpos_conv_flush(escpos_conv_t *c) {
    if (c) band_flush(&c->x);
}

// Bytes needed to recognise a Star-only command at d (> len), or 0.
static uint16_t star_only_need(const uint8_t *d, uint16_t len) {
    uint16_t need = 0;
    if (d[0] == 0x10) {
        if (len < 2) return 2;
        if (d[1] == 0x04 || d[1] == 0x05 || d[1] == 0x18) need = 3;
    } else if (d[0] == 0x1B) {
        if (len < 2) return 2;
        switch (d[1]) {
        case 0x1D: if (len < 3) return 3; if (d[2] == 0x03) need = 6; break;
        case 0x23: if (len < 3) return 3; if (d[2] == 0x2A) need = 5; break;
        case 0x1E: if (len < 3) return 3; if (d[2] == 0x45) need = 4; break;
        case 0x17: if (len < 3) return 3; if (d[2] == 0x61) need = 4; break;
        case 0x06: need = 3; break;
        default: break;
        }
    }
    return need > len ? need : 0;
}

// Length of the Star-only command at d (dropped), or 0.
static uint16_t star_only_len(const uint8_t *d, uint16_t len) {
    if (d[0] == 0x17) return 1;                                         // ETB
    if (len >= 3 && d[0] == 0x10 &&
        (d[1] == 0x04 || d[1] == 0x05 || d[1] == 0x18)) return 3;       // DLE EOT/ENQ/DC4
    if (len < 3 || d[0] != 0x1B) return 0;
    if (d[1] == 0x1D && d[2] == 0x03) return len >= 6 ? 6 : 0;          // ESC GS ETX s n1 n2
    if (d[1] == 0x23 && d[2] == 0x2A) return len >= 5 ? 5 : 0;          // ESC # * (model info)
    if (d[1] == 0x1E && d[2] == 0x45) return len >= 4 ? 4 : 0;          // ESC RS E n
    if (d[1] == 0x17 && d[2] == 0x61) return len >= 4 ? 4 : 0;          // ESC ETB a n
    if (d[1] == 0x06) return 3;                                         // ESC ACK SOH
    return 0;
}

// Convert from d; returns bytes consumed, or 0 if more bytes are needed.
static uint16_t conv_step(escpos_conv_t *c, const uint8_t *d, uint16_t len) {
    raster_xlate_t *x = &c->x;
    if (xlate_streaming(x)) return (uint16_t)translate_print_data(x, d, len);

    uint16_t need = xlate_incomplete_len(x, d, len);
    if (need == 0) need = star_only_need(d, len);
    if (need > len) return 0;

    int r = translate_print_data(x, d, len);
    if (r > 0) return (uint16_t)r;
    uint16_t drop = star_only_len(d, len);
    if (drop) return drop;

    // ESC/POS commands and text: pass through, up to the next byte that may
    // start a command.
    uint16_t i = (d[0] == 0x1B || d[0] == 0x10) ? (len >= 2 ? 2 : 1) : 1;
    while (i < len && d[i] != 0x1B && d[i] != 0x10 && d[i] != 0x17) i++;
    out(x, d, i);
    return i;
}

void escpos_conv_feed(escpos_conv_t *c, const uint8_t *data, uint16_t len) {
    if (!c || !data) return;
    uint16_t pos = 0;
    if (c->carry_len) {
        // Finish the split command with the first bytes of the new data.
        uint8_t tmp[sizeof(c->carry) + 64];
        uint16_t take = len < 64 ? len : 64;
        memcpy(tmp, c->carry, c->carry_len);
        memcpy(tmp + c->carry_len, data, take);
        uint16_t tl = c->carry_len + take, p = 0;
        while (p < c->carry_len) {
            uint16_t r = conv_step(c, tmp + p, tl - p);
            if (r > 0) { p += r; continue; }
            if (take == len && tl - p <= sizeof(c->carry)) {   // still incomplete
                memmove(c->carry, tmp + p, tl - p);
                c->carry_len = tl - p;
                return;
            }
            p++;   // not a command that fits: drop a byte
        }
        pos = p - c->carry_len;
        c->carry_len = 0;
    }
    while (pos < len) {
        uint16_t r = conv_step(c, data + pos, len - pos);
        if (r > 0) { pos += r; continue; }
        uint16_t rest = len - pos;
        if (rest <= sizeof(c->carry)) {
            memcpy(c->carry, data + pos, rest);
            c->carry_len = rest;
            return;
        }
        pos++;
    }
}

/* ─── Strip / handle Star proprietary commands for generic mode ── */

static int translate_star_command(const uint8_t *data, uint16_t len) {
    /* Translate Star proprietary commands to generic ESC/POS equivalents.
     * Returns >0 = consumed N bytes, <0  = forward -N bytes, 0   = unknown (pass through).
     * Only active in GENERIC_MODE; returns 0 in STARLINE_MODE. */

    // len 1 is allowed: a lone ETB can be the last byte of a buffer.
    if (len < 1 || s_bridge_mode == STARLINE_MODE) return 0;

    /* DLE ENQ, ESC GS ETX, ESC @, ESC I, raster mode etc. have fixed lengths
     * and are parsed by try_handle_locally() in main.c.  Only handle here
     * what generic mode treats differently.  Never guess a length from a
     * parameter byte. */

    /* ── ETB (17) / ESC RS E n (1B 1E 45 n) — Star checked-block counter ──
     * Star-only: the counter lives on the bridge (etb_state, reported in the
     * synthesized ASB), and a generic printer has no use for these bytes and
     * may print them as junk.  Update the counter here and don't forward. */
    if (data[0] == 0x17) {
        etb_state++;
        ESP_LOGD(TAG, "Consumed: ETB (counter=%d)", etb_state);
        return 1;
    }
    if (len >= 4 && data[0] == 0x1B && data[1] == 0x1E && data[2] == 0x45) {
        etb_state = 0;
        ESP_LOGD(TAG, "Consumed: ESC RS E (ETB reset)");
        return 4;
    }

    /* ── Star ASB enable/disable (1B 17 61 n) ──────────────────────
     * Generic ESC/POS printers don't do automatic status back; strip it. */
    if (len >= 4 && data[0] == 0x1B && data[1] == 0x17 && data[2] == 0x61) {
        ESP_LOGD(TAG, "Stripped: Star ASB enable/disable, n=%d", data[3]);
        return 4;
    }

    /* Unknown command starting with non-0x1B — pass through unchanged. */
    return 0;
}

/* ─── Main translation entry (called from try_handle_locally in main.c) */

int star_translate_command(const uint8_t *data, uint16_t len) {
    /* This is the main dispatch for Star protocol commands in GENERIC_MODE.

     Called from try_handle_locally() in main.c, which processes bytes from
     the BT client (Star tablet).  This function:

       1. Strips Star proprietary commands (no ESC/POS equivalent)
       2. Translates Star queries to generic printer queries + ASB synthesis
       3. Returns >0 = consumed (handled locally), <0  = forward to printer,
          0 = unknown (pass through as generic ESC/POS data)

     In STARLINE_MODE: returns 0 for all commands (no translation — Star passthrough mode unchanged).

     For generic ESC/POS printers, the key differences from Star:
       • DLE EOT response = 1 byte (not 9-byte ASB) → we synthesize Star ASB
       • Model info = not a native command (Star proprietary only) → we synthesize it
    */

    if (!data || len == 0) return 0;

    // Quick check: skip translation in STARLINE_MODE.
    {
        star_bridge_mode_t mode = star_bridge_get_mode();
        if (mode == STARLINE_MODE) return 0;
    }

    /* ── 0. Star print data (raster, cuts) → ESC/POS */
    {
        int r = translate_print_data(&s_main_x, data, len);
        if (r != 0) return r;
    }

    /* ── 1. Strip / handle Star proprietary commands (no ESC/OS equiv.) */
    int consumed = translate_star_command(data, len);

    /* ── 2. Handle Star commands that need printer queries + ASB synthesis */
    if (len >= 3) {

        /* ── DLE EOT n (10 04 01..04) — real-time status transmission
         *    The tablet asks for printer status.  We query the generic printer,
         *    get its single-byte response, synthesize 9-byte Star ASB. */

        if (data[0] == 0x10 && data[1] == 0x04) {
            uint8_t n = data[2];

            if (n >= 0x01 && n <= 0x04) {
                /* Query generic printer, synthesize Star ASB for the tablet. */
                query_generic_for_status(n);
                ESP_LOGD(TAG, "Handled DLE EOT n=%d → synthesized Star ASB", n);
                return 3;  /* consume 3 bytes */
            }

            if (n == 0x00) {
                /* Status type 0: general status (similar to n=1). */
                query_generic_for_status(n);
                return 3;  /* consume 3 bytes */
            }

            /* Unknown DLE EOT type — forward to printer. */
            return -3;  /* pass 3 bytes to WiFi printer (generic printers may handle) */
        }

        /* ── DLE DC4 n (10 18 01/02/03/04) — paper-end / error cause
         *    DLE DC4 is used for paper-end (n=1) and error cause (n=2)
         *    on serial/parallel interface printers.  n=3,4 are forwarded
         *    to the printer (generic printers may not understand them).
         *    (Fix #8: handle n=3,4 explicitly instead of silently
         *    returning -3.) */

        if (data[0] == 0x10 && data[1] == 0x18) {
            uint8_t n = data[2];

            if (n == 0x01 || n == 0x02) {
                /* Query printer, synthesize Star ASB for DC4 query type. */
                query_generic_for_status(n);
                ESP_LOGD(TAG, "Handled DLE DC4 n=%d → synthesized Star ASB", n);
                return 3;  /* consume 3 bytes */
            }

            // Fix #8: Handle DLE DC4 n=3,4 by forwarding to printer.
            ESP_LOGD(TAG, "Forwarding: DLE DC4 n=%d (unsupported by generic printers)", n);
            return -3;  /* pass 3 bytes to WiFi printer */
        }

        /* ── Peripheral polling (1B 1D 03 04) — Star proprietary
         *    The tablet sends this to poll printer status (cover, paper, etc.).
         *    Generic ESC/POS printers don't support this — we translate it to a
         *    DLE EOT query and synthesize the Star ASB response. */

        if (data[0] == 0x1B && data[1] == 0x1D && data[2] == 0x03 &&
            len >= 6 && data[3] == 0x04) {

            /* Handle the peripheral polling (s=4 = status).
             * This is called during beginCheckedBlock() in the Star SDK.
             * query_generic_for_status() queries the generic printer and sends
             * the synthesized 9-byte Star ASB to the BT client — the same
             * behavior as main.c's s=4 handler (query_printer_asb()). */
            query_generic_for_status(data[4]);

            ESP_LOGD(TAG, "Handled peripheral polling (Star ETX) → synthesized ASB");
            return 6;  /* consume 6 bytes */
        }

        /* ── Model info (1B 23 2A) — Star proprietary
         *    The tablet asks for printer model/firmware info.
         *    Generic printers don't support this — we synthesize a Star-compatible
         *    model info response using the configured printer model string. */

        if (data[0] == 0x1B && data[1] == 0x23 && data[2] == 0x2A) {
            uint8_t model_buf[STAR_MODEL_INFO_MAX_SIZE];
            uint16_t model_len = STAR_MODEL_INFO_MAX_SIZE;

            star_translate_synthesize_model_info(model_buf, &model_len);

            if (model_len > 0) {
                client_send(model_buf, model_len);
                ESP_LOGD(TAG, "Synthesized Star model info: %.*s", (int)model_len - 4,
                         model_buf + 4);
            }

            return (len >= 5) ? 5 : 3;  /* consume all bytes */
        }

        /* ── Paper width query (1B 1D 03 05 02) — Star proprietary
         *    The tablet asks for the paper width (in mm).  Generic printers
         *    don't report this — we return a synthetic response with the local paper width. */

        if (data[0] == 0x1B && data[1] == 0x1D && data[2] == 0x03 &&
            len >= 6 && data[3] == 0x05) {

            /* Paper width: usually 58mm (narrow) or 80mm (wide).
             * The Star SDK uses this to determine receipt layout. */
            uint8_t n2 = data[5];

            /* Response: 1B 1D 03 05 02 n2 n2 00 (8 bytes)
             * n2 = paper width in mm / 10, rounded. 58mm → 5.8 → 6 (0x06). */
            uint8_t width_mm = n2;  /* already in mm/10 from tablet's request */

            ESP_LOGD(TAG, "Paper width query: %dmm → synthetic response", width_mm);

            /* Forward to printer for real response if available, else fake it */
            uint8_t resp[] = { 0x1B, 0x1D, 0x03, 0x05, 0x02, width_mm, width_mm, 0x00 };
            client_send(resp, sizeof(resp));

            return 6;  /* consume 6 bytes */
        }
    }

    /* ── 3. Unknown Star command — pass through (generic ESC/POS data) */
    /*    Standard ESC/POS commands (text, barcodes, cut/feed) are not Star-specific.
     *    They look like normal ESC/POS data and should be forwarded to the printer. */

    return consumed;
}
