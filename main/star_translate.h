/* star_translate.h — Star protocol translation layer

Star tablets (DoorDash, GrubHub, Square) send the Star Micronics protocol:
  • Standard ESC/POS for print data (text, barcodes, images) — generic printers understand this
  • Star proprietary commands for status/model info — generic printers DO NOT understand these

This module translates between the two so a cheap Chinese ESC/POS printer
(Xprinter XP-58, HP RT382, Epson TM-T80) can masquerade as a Star TSP143.

Usage:
  1. Set bridge mode to GENERIC_MODE (not default STARLINE_MODE)
  2. Call star_translate_command() from try_handle_locally() in main.c

Translation direction (tablet → generic printer):
  • Standard ESC/POS commands: pass through unchanged
  • Star proprietary status queries (DLE EOT, model info): handled locally, generic printer queried
  • Star proprietary print data: forwarded as-is (generic printers support ESC/POS)

Translation direction (generic printer → tablet):
  • Generic printers return single-byte DLE EOT responses
  • We SYNTHESIZE a fake 9-byte Star ASB frame so the tablet thinks it's
    talking to a real Star printer (fake Cover Open, Offline, ETB counter)

Written for the StarBridge ESP32 firmware.
*/

#ifndef STAR_TRANSLATE_H
#define STAR_TRANSLATE_H

#include <stdint.h>
#include <stdbool.h>

/* ─── Constants (moved from wifi_client.h for proper encapsulation) ─── */

// Maximum size for synthesized model info response (e.g. "1B 23 2A 2C XP-58-UEVer1.0 0A 00").
#define STAR_MODEL_INFO_MAX_SIZE  64

// Length of a Star 9-byte ASB (Automatic Status Back) frame.
#define STAR_ASB_LEN              9

// Model name used when none is configured.
#define STAR_DEFAULT_PRINTER_MODEL "XP-58"

/* ─── Bridge mode selection ─────────────────────────────────────── */

typedef enum {
    STARLINE_MODE = 0,   // Passthrough: real Star TSP143 (default)
    GENERIC_MODE  = 1,   // Translation: generic ESC/POS printer
} star_bridge_mode_t;

/* ─── Mode / configuration API (called once at startup or from web UI) ─── */

// Set translation mode. Use GENERIC_MODE for cheap Chinese printers.
void star_bridge_set_mode(star_bridge_mode_t mode);

// Get current mode (0 = Star passthrough, 1 = generic translation).
star_bridge_mode_t star_bridge_get_mode(void);

// Set printer model name shown in Star model info response.
// Default: "XP-58" (Xprinter, cheapest ESC/POS receipt printer).
void star_bridge_set_printer_model(const char *model);

// Get current model string (for web UI / diagnostics).
const char *star_bridge_get_printer_model(void);

// Set whether the bridge reports paper as present (true) or absent (false).
// Default: true (paper present) — prevents hold-print stalls when
// the generic printer's paper sensor isn't being queried.
// Call from NVS restore or web UI PUT handler.
void star_bridge_set_paper_present(bool present);

// Get current paper-present override setting.
bool star_bridge_get_paper_present(void);

// Set minimum interval (in milliseconds) between status queries to avoid
// flooding the printer with connections.  Default: 500ms.
void star_bridge_set_query_interval_ms(uint32_t ms);

// Get current query interval (for diagnostics / web UI).
uint32_t star_bridge_get_query_interval_ms(void);

/* ─── Translation entry (called from try_handle_locally in main.c) ──────

   Called for each Star protocol command from the BT client.

   Returns:
     > 0  = consumed N bytes locally (response sent to BT client)
      -N  = forward -N bytes unchanged to WiFi printer
       0  = unknown Star command, pass through (generic ESC/POS data)

   In GENERIC_MODE:
     • Standard ESC/POS commands (text, barcodes, cut/feed) → forward to printer unchanged
     • Star proprietary status queries (DLE EOT n=1..4) → query printer, synthesize fake Star ASB
     • Model info queries (ESC # * 0A 00) → synthesize from local model string
     • DLE ENQ (error recovery) → forwarded to printer (generic printers ignore harmlessly)
     • DLE DC4 n=3,4 → forward to printer (generic printers may not understand)

   In STARLINE_MODE: returns 0 (no translation — Star passthrough mode unchanged).
*/

// Main dispatch — called from try_handle_locally() in main.c.
int star_translate_command(const uint8_t *data, uint16_t len);

/* ─── Print data translation (generic mode) ─────────────────────────

   Star raster graphics (ESC * r ... / b n1 n2 lines, StarPRNT ESC GS S)
   become ESC/POS GS v 0 images, Star cuts (ESC d n, ESC FF EOT) become
   GS V.  The translated bytes are sent with the forward function.
   All calls come from the parser, one buffer pass at a time.
*/

typedef bool (*star_forward_fn)(const uint8_t *data, uint16_t len);

// Where translated print data goes (main.c: forward_to_wifi_printer).
void star_translate_set_forward(star_forward_fn fn);

// True while the bytes that follow are image data of a command already
// started (never hold them back as a split command).
bool star_translate_streaming(void);

// If data starts with part of a print command the translator parses, the
// length needed to parse it (> len); otherwise 0.
uint16_t star_translate_incomplete_len(const uint8_t *data, uint16_t len);

// Print raster lines collected so far.  Call at the end of a buffer pass.
void star_translate_flush(void);

// Forget raster state (new client connection).
void star_translate_reset(void);

/* ─── Stream converter (second printer) ─────────────────────────────

   Converts the tablet's raw Star byte stream to ESC/POS independently of
   the main parser: raster/cuts as above, Star-only commands (status, checked
   block, model info) dropped, other bytes passed through.  Commands split
   across feeds are handled.  Output goes to the function given at creation.
   Not thread-safe: use an instance from one task.
*/
typedef struct escpos_conv escpos_conv_t;

escpos_conv_t *escpos_conv_new(star_forward_fn out);   // NULL if out of memory
void escpos_conv_free(escpos_conv_t *c);
void escpos_conv_reset(escpos_conv_t *c);              // forget state (new job)
void escpos_conv_feed(escpos_conv_t *c, const uint8_t *data, uint16_t len);
void escpos_conv_flush(escpos_conv_t *c);              // print collected raster lines

/* ─── ASB synthesis helpers (used internally by the translator) ──────

   These functions are exported for testing / diagnostics.  They are also
   called internally by the translator when querying a generic printer.
*/

// Handle a generic printer's single-byte DLE EOT response and synthesize
// a fake 9-byte Star ASB frame to send back to the tablet.
// Generic printers return: 0xx1xx10b (one byte: offline, paper status, etc.)
// We expand to 9-byte Star format that the tablet expects.
int star_translate_handle_dle_eot_response(const uint8_t *resp, int n);

// Synthesize a Star-compatible model info response from the local printer
// string (e.g., "XP-58" → "1B 23 2A 2C XP-58-UEVer1.0 0A 00").
void star_translate_synthesize_model_info(uint8_t *out, uint16_t *out_len);

#endif // STAR_TRANSLATE_H
