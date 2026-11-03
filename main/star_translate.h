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

/* Bridge mode selection */
typedef enum {
    STARLINE_MODE = 0,   // Passthrough: real Star TSP143 (default)
    GENERIC_MODE = 1,    // Translation: generic ESC/POS printer
} star_bridge_mode_t;

/* ─── Mode / configuration API (called once at startup or from web UI) ─── */

// Set translation mode. Use GENERIC_MODE for cheap Chinese printers.
void star_bridge_set_mode(star_bridge_mode_t mode);

// Get current mode (0 = Star passthrough, 1 = generic translation)
star_bridge_mode_t star_bridge_get_mode(void);

// Set printer model name shown in Star model info response.
// Default: "XP-58" (Xprinter, cheapest ESC/POS receipt printer).
void star_bridge_set_printer_model(const char *model);

// Get current model string (for web UI / diagnostics)
const char *star_bridge_get_printer_model(void);

/* ─── Translation entry (called from try_handle_locally in main.c) ──────

   Called for each Star protocol command from the BT client.
   
   Returns:
     > 0  = consumed N bytes locally (response sent to BT client)
      -N  = forward -N bytes unchanged to WiFi printer
       0  = unknown Star command, pass through (generic ESC/POS data)

   In GENERIC_MODE:
     • Standard ESC/OS commands (text, barcodes, cut/feed) → forward to printer unchanged
     • Star proprietary status queries (DLE EOT n=1..4) → query printer, synthesize fake Star ASB
     • Model info queries (ESC # * 0A 00) → synthesize from local model string
     • Error recovery (DLE ENQ n=1,2) → forward (generic printers ignore it harmlessly)

   In STARLINE_MODE: returns 0 (no translation — Star passthrough mode unchanged).
*/

// Main dispatch — called from try_handle_locally() in main.c.
int star_translate_command(const uint8_t *data, uint16_t len);

/* ─── ASB synthesis helpers (used internally by the translator) ────── */

// Handle a generic printer's single-byte DLE EOT response and synthesize
// a fake 9-byte Star ASB frame to send back to the tablet.
// Generic printers return: 0xx1xx10b (one byte: offline, paper status, etc.)
// We expand to 9-byte Star format that the tablet expects.
int star_translate_handle_dle_eot_response(const uint8_t *resp, int n);

// Synthesize a Star-compatible model info response from the local printer
// string (e.g., "XP-58" → "1B 23 2A 2C XP-58-UEVer1.0 0A 00").
void star_translate_synthesize_model_info(uint8_t *out, uint16_t *out_len);

#endif // STAR_TRANSLATE_H
