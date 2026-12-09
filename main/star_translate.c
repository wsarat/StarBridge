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
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"

#include "star_translate.h"
#include "wifi_client.h"      // network_printer_* API (connect, send, read, close)
#include "bt_spp_server.h"    // bt_spp_send()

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
    bt_spp_send(asb, STAR_ASB_LEN);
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

/* ─── Handle DLE DC4 response from generic printer, synthesize Star ASB */

int star_translate_handle_dle_dc4_response(const uint8_t *resp, int n, uint8_t query_type) {
    /* DLE DC4 returns different status bytes depending on type:
     * n=1  = paper-end (single byte, bit3 = paper-out)
     * n=2  = error cause (single byte, bits for cutter/overtemp/etc.)
     * Both have the 0xx1xx10b format (same as DLE EOT n=1). */

    if (!lock_mutex(100)) return -1;
    star_bridge_mode_t mode = s_bridge_mode;
    unlock_mutex();

    if (mode != GENERIC_MODE || !resp || n < 1) return -1;

    uint8_t asb[STAR_ASB_LEN];
    asb_init(asb);
    asb[7] = encode_etb(etb_state);

    /* Byte 2: offline bit (always present) */
    if (resp[0] & 0x08) asb[2] |= 0x08;

    /* Byte 5: paper-empty status (from DLE DC4 n=1 — paper sensor)
     * This is what Star SDK checks to detect paper-out. */
    if (query_type == 0x01) {
        /* DLE DC4 n=1 = paper-end status (bit 3 = paper out) */
        if (resp[0] & 0x08) asb[5] |= 0x08;  /* bit 3 = paper empty */
    }

    send_asb(asb);
    ESP_LOGD(TAG, "Synthesized Star ASB for DLE DC4 %02X → offline=%s paper_empty=%s",
             query_type, (resp[0] & 0x08) ? "yes" : "no",
             (query_type == 0x01 && (resp[0] & 0x08)) ? "yes" : "no");

    return 0;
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

    // If a print session is open, query over it (many printers accept only
    // one TCP client) and leave it open afterwards for the rest of the job.
    bool session_was_open = network_printer_is_connected();
    if (session_was_open) {
        network_printer_drain();  // drop stale bytes so the reply lines up
    } else if (network_printer_connect() != 0) {
        network_printer_unlock();
        // Fix #1: Send offline ASB when connect fails (tablet gets response).
        ESP_LOGW(TAG, "Printer connect failed for status query");
        send_offline_asb();
        return -1;
    }

    /* Send DLE EOT n=1 to get printer status from generic ESC/POS printer.
     * Most Chinese printers reply with one status byte in 0xx1xx10b format. */
    uint8_t probe[] = { 0x10, 0x04, 0x01 };  /* DLE EOT n=1 */

    int sent = network_printer_send(probe, sizeof(probe));
    if (sent < 0) {
        network_printer_close();
        network_printer_unlock();
        send_offline_asb();  // Fix #1: send offline ASB on send failure
        return -1;
    }

    /* Read single-byte DLE EOT response.  Most Chinese ESC/POS printers
     * return exactly one status byte in spec format: 0xx1xx10b. */
    uint8_t resp[16];

    /* network_printer_read() sets a 2-second timeout internally.
     * Generic printers typically respond within milliseconds or return 0 (timeout). */
    int n = network_printer_read(resp, sizeof(resp));

    /* Handle the response: synthesize 9-byte Star ASB and send to BT client. */
    if (n >= 1) {
        star_translate_handle_dle_eot_response(resp, n);
    } else {
        /* No response = printer unreachable or too slow.  Send offline ASB. */
        ESP_LOGW(TAG, "No response from generic printer for status query");
        send_offline_asb();  // Fix #1: send offline ASB on timeout
    }

    /* Close the transient session; keep an existing print session open. */
    if (session_was_open) {
        network_printer_touch();
    } else {
        network_printer_close();
    }
    network_printer_unlock();
    return 0;
}

/* ─── Strip / handle Star proprietary commands for generic mode ── */

static int translate_star_command(const uint8_t *data, uint16_t len) {
    /* Translate Star proprietary commands to generic ESC/POS equivalents.
     * Returns >0 = consumed N bytes, <0  = forward -N bytes, 0   = unknown (pass through).
     * Only active in GENERIC_MODE; returns 0 in STARLINE_MODE. */

    if (len < 2 || s_bridge_mode == STARLINE_MODE) return 0;

    /* DLE ENQ, ESC GS ETX, ESC RS E, ETB, ESC @, ESC I, raster mode etc.
     * have fixed lengths and are parsed by try_handle_locally() in main.c
     * (which also keeps the ETB counter).  Only strip what main.c doesn't
     * know about.  Never guess a length from a parameter byte here. */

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
                bt_spp_send(model_buf, model_len);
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
            bt_spp_send(resp, sizeof(resp));

            return 6;  /* consume 6 bytes */
        }
    }

    /* ── 3. Unknown Star command — pass through (generic ESC/POS data) */
    /*    Standard ESC/POS commands (text, barcodes, cut/feed) are not Star-specific.
     *    They look like normal ESC/POS data and should be forwarded to the printer. */

    return consumed;
}
