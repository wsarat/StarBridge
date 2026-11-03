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
#include "esp_log.h"

#include "star_translate.h"
#include "wifi_client.h"      // network_printer_* API (connect, send, read, close)
#include "bt_spp_server.h"    // bt_spp_send()

/* Forward declarations for symbols defined in main.c */
extern uint8_t etb_state;  // ETB counter from main.c (used in ASB synthesis)

static const char *TAG = "star_xlate";

/* ─── Mode / configuration (runtime, stored in NVS) ─────────────── */

static star_bridge_mode_t s_bridge_mode = STARLINE_MODE;
static char s_printer_model[32] = "XP-58";  // Default: Xprinter (cheapest ESC/POS printer)

void star_bridge_set_mode(star_bridge_mode_t mode) {
    s_bridge_mode = mode;
}

star_bridge_mode_t star_bridge_get_mode(void) {
    return s_bridge_mode;
}

void star_bridge_set_printer_model(const char *model) {
    if (model) {
        strncpy(s_printer_model, model, sizeof(s_printer_model) - 1);
        s_printer_model[sizeof(s_printer_model) - 1] = '\0';
    }
}

const char *star_bridge_get_printer_model(void) {
    return s_printer_model;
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

    if (s_bridge_mode != GENERIC_MODE || !resp || n < 1) return -1;

    uint8_t asb[ASB_STATUS_LEN];
    memset(asb, 0, ASB_STATUS_LEN);

    /* Parse the single-byte response (spec: 0xx1xx10b)
     * Bit 3 = offline status (most important for tablets) */
    bool offline = (resp[0] & 0x08) != 0;

    /* Map single-byte status to 9-byte Star ASB fields:
     * Byte 2: Cover Open(b5), Offline(b3), CompulsionSW(b2) */
    if (offline) asb[2] |= 0x08;  // bit 3 = offline

    /* Byte 6: PaperPresent(b1=0x02) — assume paper present (false=out-of-paper)
     * A real Star printer would check its own paper sensor.  We fake "paper present"
     * since we can't read the generic printer's actual paper sensor state without
     * querying it separately.  With RELAY_REAL_PAPER_PRESENT=1 in main.c, we relay
     * the real value; here we default to present (0x02) so hold-print doesn't stall. */
#if !RELAY_REAL_PAPER_PRESENT
    asb[6] = 0x00;   // force paper present = false (legacy for hold-print)
#else
    asb[6] = 0x02;   // paper present (assume OK)
#endif

    /* Byte 7: ETB counter — use main.c's counter (extern). */
    asb[7] = (uint8_t)etb_state;

    /* Send the synthesized 9-byte Star ASB to the BT client */
    bt_spp_send(asb, ASB_STATUS_LEN);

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

    uint8_t prefix_marker[] = { 0x1B, 0x23, 0x2A, 0x2C };
    size_t prefix_len = sizeof(prefix_marker);
    size_t mlen = strlen(s_printer_model);

    /* Star format: prefix + model name + "-UEVer1.0" + terminator (0A 00) */
    size_t suffix_len = sizeof("-UEVer1.0");

    if (*out_len < prefix_len + mlen + suffix_len + 2) {
        *out_len = 0;
        return;
    }

    memcpy(out, prefix_marker, prefix_len);
    memcpy(out + prefix_len, s_printer_model, mlen);

    const char *suffix = "-UEVer1.0";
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

    if (s_bridge_mode != GENERIC_MODE || !resp || n < 1) return -1;

    uint8_t asb[ASB_STATUS_LEN];
    memset(asb, 0, ASB_STATUS_LEN);

    /* Byte 2: offline bit (always present) */
    if (resp[0] & 0x08) asb[2] |= 0x08;

    /* Byte 5: paper-empty status (from DLE DC4 n=1 — paper sensor)
     * This is what Star SDK checks to detect paper-out. */
    if (query_type == 0x01) {
        /* DLE DC4 n=1 = paper-end status (bit 3 = paper out) */
        if (resp[0] & 0x08) asb[5] |= 0x08;  /* bit 3 = paper empty */
    }

    bt_spp_send(asb, ASB_STATUS_LEN);
    ESP_LOGD(TAG, "Synthesized Star ASB for DLE DC4 %02X → offline=%s paper_empty=%s",
             query_type, (resp[0] & 0x08) ? "yes" : "no",
             (query_type == 0x01 && (resp[0] & 0x08)) ? "yes" : "no");

    return 0;
}

/* ─── Query generic printer for status, synthesize Star ASB ────── */

static int query_generic_for_status(uint8_t dle_n) {
    /* Connect to the generic printer, send DLE EOT n=1 (printer status query),
     * read single-byte response, and synthesize 9-byte Star ASB.

     This is called for:
       - DLE EOT n=1..4 (tablet asks for status)
       - DLE DC4 n=1,2  (paper-end / error cause)

     Returns 0 on success (already sent to BT client), -1 on failure. */

    if (network_printer_connect() != 0) return -1;

    /* Send DLE EOT n=1 to get printer status from generic ESC/POS printer.
     * Most Chinese printers reply with one status byte in 0xx1xx10b format. */
    uint8_t probe[] = { 0x10, 0x04, 0x01 };  /* DLE EOT n=1 */

    int sent = network_printer_send(probe, sizeof(probe));
    if (sent < 0) {
        network_printer_close();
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
        static const uint8_t offline_asb[] = { 0x23, 0x86, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
        bt_spp_send(offline_asb, ASB_STATUS_LEN);
    }

    /* Close the session — tablet got its response (synthesized Star ASB). */
    network_printer_close();
    return 0;
}

/* ─── Query generic printer for DLE DC4 (paper-end / error cause) */

static int query_generic_for_dc4(uint8_t query_type) {
    /* Connect to generic printer, send DLE EOT n=1 (same as status query),
     * read single-byte response, and synthesize 9-byte Star ASB for DC4 type. */

    if (network_printer_connect() != 0) return -1;

    uint8_t probe[] = { 0x10, 0x04, 0x01 };
    int sent = network_printer_send(probe, sizeof(probe));
    if (sent < 0) {
        network_printer_close();
        return -1;
    }

    /* Read single-byte response and handle as DC4 query type. */
    uint8_t resp[16];
    int n = network_printer_read(resp, sizeof(resp));

    if (n >= 1) {
        star_translate_handle_dle_dc4_response(resp, n, query_type);
    } else {
        /* No response = offline.  Send offline Star ASB. */
        static const uint8_t offline_asb[] = { 0x23, 0x86, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
        bt_spp_send(offline_asb, ASB_STATUS_LEN);
    }

    network_printer_close();
    return 0;
}

/* ─── Strip / handle Star proprietary commands for generic mode ── */

static int translate_star_command(const uint8_t *data, uint16_t len) {
    /* Translate Star proprietary commands to generic ESC/POS equivalents.
     * Returns >0 = consumed N bytes, <0  = forward -N bytes, 0   = unknown (pass through).
     * Only active in GENERIC_MODE; returns 0 in STARLINE_MODE. */

    if (len < 2 || s_bridge_mode == STARLINE_MODE) return 0;

    /* ── Star ASB enable/disable (ESC GS a = 1B 17 61 n) ──────────
     * Generic ESC/POS printers don't use ASB (automatic status back).
     * Star tablets send this to enable/disable automatic status polling.
     * We just consume (strip) it — no response needed. */

    if (len >= 3 && data[0] == 0x1B && data[1] == 0x17 && data[2] == 0x61) {
        /* Skip all bytes: 3 header + n parameter */
        uint8_t n = data[3];  /* usually 0x01 (enable) or 0x00 (disable) */
        ESP_LOGD(TAG, "Stripped: ESC GS a (Star ASB enable/disable), n=%d", n);
        return 3 + n;  /* consume all bytes, no response */
    }

    /* ── Unknown Star prefix (1B 17) — forward to printer ─────────
     * If we can't classify a Star-specific command, forward it to the
     * generic printer.  Generic ESC/POS printers will just ignore commands
     * they don't recognize — this is safe and prevents errors. */

    if (data[0] == 0x1B && len >= 3) {
        uint8_t b2 = data[1];

        /* GS r (0x17) — printer status for serial interfaces.
         * Star tablets may send this to query serial interface status.
         * We forward it; the generic printer ignores it harmlessly. */
        if (b2 == 0x17) {
            uint8_t n = data[2];
            ESP_LOGD(TAG, "Forwarding: GS r (serial status), n=%d", n);
            return -(int)(3 + n);  /* forward: 3 header bytes + n param bytes */
        }

        /* Generic Star unknown prefix — forward to printer.
         * Most escape sequences sent by tablets are harmless to generic printers. */
        ESP_LOGD(TAG, "Forwarding unknown Star command: 1B %02X", b2);
        /* Try to forward a reasonable chunk; generic printers ignore unrecognized sequences. */
        return -(int)(3 + (len >= 4 ? data[2] : 0));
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

    if (!data || len == 0 || s_bridge_mode == STARLINE_MODE) return 0;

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

        /* ── DLE DC4 n (10 18 01/02) — paper-end / error cause
         *    Same as DLE EOT: query printer, get single-byte response,
         *    synthesize Star ASB.  DLE DC4 is used for paper-end (n=1)
         *    and error cause (n=2) on serial/parallel interface printers. */

        if (data[0] == 0x10 && data[1] == 0x18) {
            uint8_t n = data[2];

            if (n == 0x01 || n == 0x02) {
                /* Query printer, synthesize Star ASB for DC4 query type. */
                query_generic_for_dc4(n);
                ESP_LOGD(TAG, "Handled DLE DC4 n=%d → synthesized Star ASB", n);
                return 3;  /* consume 3 bytes */
            }

            /* Unknown DLE DC4 type — forward to printer. */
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
            uint8_t model_buf[MODEL_INFO_MAX_SIZE];
            uint16_t model_len = MODEL_INFO_MAX_SIZE;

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
    /*    Standard ESC/OS commands (text, barcodes, cut/feed) are not Star-specific.
     *    They look like normal ESC/POS data and should be forwarded to the printer. */

    return consumed;
}
