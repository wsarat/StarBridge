#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_system.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "bt_spp_server.h"
#include "wifi_client.h"
#include "nvs_settings.h"
#include "http_server.h"
#include "star_translate.h"
#include "mirror_printer.h"
#include "led_status.h"
#include "job_log.h"
#include "client_io.h"
#include "frontend.h"
#include "tcp_server.h"
#include "freertos/semphr.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_ota_ops.h"
#include "driver/gpio.h"

// Kconfig defaults if not set
#ifndef CONFIG_SETUP_BUTTON_GPIO
#define CONFIG_SETUP_BUTTON_GPIO 39
#endif

static const char *TAG = "main";

/* ── Reply channel (see client_io.h) ──────────────────────────────── */
// Set by whoever is processing a buffer; defaults to the BT tablet.
static client_send_fn s_client_send = bt_spp_send;

int client_send(const uint8_t *data, uint16_t len) {
    return s_client_send ? s_client_send(data, len) : -1;
}

void client_send_status(const uint8_t *asb) {
    job_log_note_status(asb);
    client_send(asb, 9);
}

static void log_hex(const char *prefix, const uint8_t *data, uint16_t len) {
    char hex_buf[512];
    int pos = 0;
    for (int i = 0; i < len && pos < sizeof(hex_buf) - 4; i++) {
        pos += snprintf(hex_buf + pos, sizeof(hex_buf) - pos, "%02X ", data[i]);
    }
    ESP_LOGI(TAG, "%s [%d bytes]: %s", prefix, len, hex_buf);
}

// ===================== ASB Status Response =====================
// Reverse-engineered from StarIOSDK x.b() at x.java:183-279
//
// First byte encodes length via x.a():
//   - bit 0 must be 1, bit 7 must be 0, bit 4 must be 0
//   - length = ((b2 & 0x0E) >> 1) | ((b2 & 0x60) >> 2)
//   - 0x23 → length = 9
//
// Layout:
//   raw[0] = length byte (0x23 = 9)
//   raw[1] = reserved (0x86)
//   raw[2] = Cover Open(b5), Offline(b3), Compulsion(b2)
//   raw[3] = OverTemp(b6), UnrecovErr(b5), CutterErr(b3), MechErr(b2)
//   raw[4] = BufOverflow(b6), PageModeErr(b5), PaperDetectErr(b3), JamErr(b2), HeadUpErr(b1)
//   raw[5] = BlackMark(b5), PaperEmpty(b3), NearEmptyInner(b2), NearEmptyOuter(b1)
//   raw[6] = PaperPresent(b1=0x02)
//   raw[7] = ETB counter (real ASB: taken from the printer, which sees the
//            ETB bytes we forward to it, so it stays in sync with etb_state)
//   raw[8] = Presenter state (0 = no presenter)
//
// paperPresent (raw[6] bit 1): in beginCheckedBlock() the Star SDK loops on
//   etbCounter==1 && !paperPresent
// See RELAY_REAL_PAPER_PRESENT further down for how this bridge handles it.
//
// NOTE: there is deliberately no synthetic "healthy" ASB buffer here any
// more.  Status replies either carry the printer's real ASB or, when the
// printer is unreachable, an offline ASB (send_printer_offline_asb()).
// ================================================================

// ===================== Default Model Info =====================
// SDK i() method (b.java:477) sends ESC # * 0A 00, expects response with:
//   Prefix marker: ESC # * , (1B 23 2A 2C) — comma as separator
//   Data: "TSP143IV-UEVer1.0" — x.c() splits on "Ver" for model/fw
//   Terminator: \n \0 (0A 00)
//
// Full response: 1B 23 2A 2C TSP143IV-UEVer1.0 0A 00 (23 bytes)
// ================================================================
static const uint8_t default_model_info[] = {
    0x1B, 0x23, 0x2A, 0x2C,
    'T', 'S', 'P', '1', '4', '3', 'I', 'V', '-', 'U', 'E',
    'V', 'e', 'r', '1', '.', '0',
    0x0A, 0x00
};

// Dynamic model info buffer (populated from WiFi printer query or NVS)
static uint8_t model_info_response[MODEL_INFO_MAX_SIZE];
static uint16_t model_info_response_len = 0;

// ===================== ETB State =====================
// ETB counter incremented when 0x17 (ETB) byte seen, reset by ESC RS E
// Visible to star_translate.c for ASB synthesis (byte 7 of Star ASB).
uint8_t etb_state = 0;

// The SDK decodes raw[7] of an ASB with:
//   ((b7 & 2)>>1) | ((b7 & 96)>>2) | ((b7 & 8)>>1) | ((b7 & 4)>>1)
// i.e. counter bit0 -> raw bit1 (0x02), bit1 -> raw bit2 (0x04),
//      bit2 -> raw bit3 (0x08), bit3 -> raw bit5 (0x20), bit4 -> raw bit6 (0x40).
// A relayed real ASB already comes from the printer in that encoding, so no
// local encode_etb()/send_asb() helpers are needed any more.

// ===================== NVS Model Info Cache =====================
// Stores model info per BT client MAC for persistence across reconnections
static nvs_handle_t nvs_model_handle = 0;
static bool nvs_model_open = false;

static void nvs_model_init(void) {
    esp_err_t err = nvs_open("model_cache", NVS_READWRITE, &nvs_model_handle);
    if (err == ESP_OK) {
        nvs_model_open = true;
        ESP_LOGI(TAG, "NVS model cache opened");
    } else {
        ESP_LOGW(TAG, "Failed to open NVS model cache: %d", err);
    }
}

// Build NVS key from MAC: "m_XX:XX:XX:XX:XX:XX"
static void mac_to_nvs_key(const uint8_t *mac, char *key, size_t key_len) {
    snprintf(key, key_len, "m_%02X%02X%02X%02X%02X%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

// Try to load model info for a given BT client MAC from NVS
// Returns true if found and loaded into model_info_response
static bool nvs_load_model_info(const uint8_t *mac) {
    if (!nvs_model_open || !mac) return false;

    char key[20];
    mac_to_nvs_key(mac, key, sizeof(key));

    size_t required_size = 0;
    esp_err_t err = nvs_get_blob(nvs_model_handle, key, NULL, &required_size);
    if (err != ESP_OK || required_size == 0 || required_size > MODEL_INFO_MAX_SIZE) {
        return false;
    }

    err = nvs_get_blob(nvs_model_handle, key, model_info_response, &required_size);
    if (err == ESP_OK) {
        model_info_response_len = required_size;
        ESP_LOGI(TAG, "Loaded model info from NVS for %s: %d bytes", key, model_info_response_len);
        return true;
    }
    return false;
}

// Save model info for a given BT client MAC to NVS
static void nvs_save_model_info(const uint8_t *mac, const uint8_t *data, uint16_t len) {
    if (!nvs_model_open || !mac || !data || len == 0) return;

    char key[20];
    mac_to_nvs_key(mac, key, sizeof(key));

    esp_err_t err = nvs_set_blob(nvs_model_handle, key, data, len);
    if (err == ESP_OK) {
        nvs_commit(nvs_model_handle);
        ESP_LOGI(TAG, "Saved model info to NVS for %s: %d bytes", key, len);
    } else {
        ESP_LOGW(TAG, "Failed to save model info to NVS: %d", err);
    }
}

// ===================== Model Info Resolution =====================
// Priority: NVS per-MAC → hardcoded default
// Note: WiFi printer cache not used because it uses length-byte format
// incompatible with SDK's comma-separator format.
static void resolve_model_info(const uint8_t *client_mac) {
    // Try NVS per-MAC first (may have old format, will be overwritten below)
    if (client_mac && nvs_load_model_info(client_mac)) {
        // Verify it's the correct format (starts with comma marker)
        if (model_info_response_len >= 4 && model_info_response[0] == 0x1B &&
            model_info_response[1] == 0x23 && model_info_response[2] == 0x2A &&
            model_info_response[3] == 0x2C) {
            ESP_LOGI(TAG, "Using model info from NVS cache");
            return;
        }
        ESP_LOGW(TAG, "NVS model info has old format, replacing");
    }

    // Fall back to hardcoded default (comma format with Ver)
    memcpy(model_info_response, default_model_info, sizeof(default_model_info));
    model_info_response_len = sizeof(default_model_info);
    ESP_LOGI(TAG, "Using hardcoded default model info");

    // Save to NVS for this MAC
    if (client_mac) {
        nvs_save_model_info(client_mac, model_info_response, model_info_response_len);
    }
}



/* ─── Forward declarations (network printer helpers) ────────────── */

// Forward command to network printer.  Returns false when the printer was
// unreachable (an offline ASB is then reported to the BT client).
static bool forward_to_wifi_printer(const uint8_t *data, uint16_t len);

// Report an unreachable/offline printer to the BT client as an offline ASB
// so the Android app can notify the user instead of assuming success.
static void send_printer_offline_asb(void);

/*
 * PaperPresent relay switch (ASB raw[6] bit1).
 *
 * 1 (chosen): relay the printer's REAL PaperPresent bit.  The printer has its
 * own paper sensor, so the status we send the Android client is now the truth
 * — no synthetic override.  This is the faithful option.
 *
 * 0 (legacy): force PaperPresent to 0 in relayed ASB responses.  It existed
 * because the Star SDK's beginCheckedBlock() loops on
 * `etbCounter==1 && !paperPresent` (hold-print: it waits for the printed paper
 * to be physically removed), and the old bridge had no paper sensor of its own,
 * so reporting "paper present" could make the client block forever waiting for
 * a removal the bridge never observed.
 *
 * Trade-off accepted: with 1, a client that enables hold-print will wait for
 * the paper-removal event reported by the real sensor.  If a deployment ever
 * sees the SDK stall there, flip this to 0.
 */
#define RELAY_REAL_PAPER_PRESENT 1

/*
 * On-demand status query: connect -> send ESC/POS ASB request -> read 9-byte
 * ASB response -> close.  Returns 0 on success (already relayed to BT client),
 * -1 on failure (an offline ASB is reported instead).
 *
 * This replaces the old synthetic "everything is healthy" reply: a status
 * request now carries the printer's real state, so an offline / cover-open /
 * paper-out printer is visible to the Android app.
 */
static int query_printer_asb(void) {
    uint8_t asb[ASB_STATUS_LEN];
    int n = -1;
    // Skip the connect (and its timeout) when the probe says it's down.
    if (network_printer_available_flag()) {
        n = network_printer_query_status(asb, sizeof(asb));
    }

    if (n >= ASB_STATUS_LEN && asb[0] == 0x23) {
#if !RELAY_REAL_PAPER_PRESENT
        asb[6] &= (uint8_t)~0x02;   // clear PaperPresent — see switch above
#endif
        log_hex("PRINTER_ASB", asb, ASB_STATUS_LEN);
        client_send_status(asb);
        ESP_LOGI(TAG, "  Relayed real ASB from printer");
        return 0;
    }

    // Printer unreachable or answered with a non-Star header.  Report the
    // failure rather than claiming the printer is healthy, so the Android
    // app can notify the user or queue the job for retry.
    ESP_LOGW(TAG, "  No usable ASB from printer (n=%d) - reporting offline", n);
    send_printer_offline_asb();
    return -1;
}

/*
 * ASB reply used when the network printer cannot be reached at print time.
 * Byte layout (see the ASB block at the top of this file):
 *   raw[2] bit3 = Offline.
 * Reporting Offline (rather than silently dropping the job) is what makes the
 * Android StarPRNT client's endCheckedBlock() fail and surface the error to
 * the user instead of pretending the receipt printed.
 */
static void send_printer_offline_asb(void) {
    static const uint8_t offline_asb[] = {
        0x23, 0x86, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
    };
    log_hex("PRINTER_OFFLINE_ASB", offline_asb, sizeof(offline_asb));
    client_send_status(offline_asb);
}

/* Lazy connect -> forward.  The session is left OPEN on purpose: one receipt
 * arrives as many chunks, and closing between chunks would reconnect per
 * fragment (and let a status query interleave mid-job).  The socket is reaped
 * by the idle timer in status_check_task() after NETWORK_PRINTER_IDLE_TIMEOUT_MS
 * of no traffic, so other devices still get their turn at the printer.
 * Returns true on success; on failure an offline ASB is reported to the BT
 * client so the app can notify the user / retry.
 */
// Set at the start of each buffer pass so a failing job reports offline to
// the BT client once, not once per forwarded chunk (unrequested status
// frames can get mixed in with the replies the SDK is waiting for).
static bool s_offline_reported_this_pass = false;

static void report_offline_once(void) {
    if (!s_offline_reported_this_pass) {
        s_offline_reported_this_pass = true;
        send_printer_offline_asb();
        led_status_set_error();   // red blinks: a print didn't go through
    }
}

static bool forward_to_wifi_printer(const uint8_t *data, uint16_t len) {
    // Fail fast when the last probe found the printer down: connecting here
    // can block for 5-30 s (connect timeout + MAC scan) per chunk, while BT
    // data piles up and is dropped.  Rediscovery runs in status_check_task.
    if (!network_printer_is_connected() && !network_printer_available_flag()) {
        ESP_LOGW(TAG, "Printer offline (probe) - not forwarding %d bytes", len);
        job_log_note_forward(len, false);
        report_offline_once();
        return false;
    }

    network_printer_lock();
    if (!network_printer_is_connected()) {
        if (network_printer_connect() != 0) {
            network_printer_unlock();
            ESP_LOGE(TAG, "Network printer unavailable - reporting offline to BT client");
            job_log_note_forward(len, false);
            report_offline_once();
            return false;
        }
    } else {
        // Session already open - drop stale bytes so responses stay aligned.
        network_printer_drain();
    }

    int sent = network_printer_send(data, len);
    network_printer_unlock();
    if (sent < 0) {
        ESP_LOGE(TAG, "Failed to forward %d bytes - reporting offline to BT client", len);
        job_log_note_forward(len, false);
        report_offline_once();
        return false;
    }

    job_log_note_forward((uint16_t)sent, true);
    ESP_LOGI(TAG, "Forwarded %d bytes to network printer", sent);
    return true;
}
// ===================== Local Command Handling =====================
// Reverse-engineered from StarIOSDK decompilation:
//
// Handshake sequence (b.java - Desktop BT / StarLine mode):
//   Query 1: 1B 1D 03 04 00 00  +  1B 06 01  (status + ACK SOH) → ASB
//   Query 2: 1B 23 2A 0A 00                  (model info) → model response
//   Query 3: 1B 2A 72 42 + 1B 1D 03 04 00 00 + 1B 1E 45 n1 n2 + 1B 1D 03 04 00 00 + 1B 06 01
//            (raster mode + status + ETB reset + status + ACK)
//
// Status commands (StarLine):
//   ESC GS ETX s=4  → ASB response (queried from WiFi printer)
//   ESC GS ETX s=0  → 1B 1D 03 00 n1 n2 etb_state 00
//   ESC GS ETX s=1  → 1B 1D 03 01 n1 n2 etb_state 00
//   ESC GS ETX s=5 n1=2 → 1B 1D 03 05 02 n2 n2 00
// ================================================================

// Scan forward from start+1 to find the next byte that could start a known
// command. This avoids forwarding unknown bytes one-at-a-time when print
// data is merged with control commands like ETB + ESC GS ETX s=4.
static uint16_t find_next_command_boundary(const uint8_t *data, uint16_t len, uint16_t start) {
    for (uint16_t i = start + 1; i < len; i++) {
        // A lone ESC/DLE as the very last byte may be the start of a command
        // split across BT packets — stop here so it can be held back.
        if ((data[i] == 0x1B || data[i] == 0x10) && i + 1 == len) return i;
        if (data[i] == 0x17) return i; // ETB
        if (data[i] == 0x10 && i + 1 < len &&
            (data[i+1] == 0x04 || data[i+1] == 0x05 || data[i+1] == 0x18)) return i; // DLE EOT/ENQ/DC4
        if (data[i] == 0x1B && i + 1 < len) {
            uint8_t b2 = data[i+1];
            if (b2 == 0x1D || b2 == 0x23 || b2 == 0x2A || b2 == 0x1E || b2 == 0x06 ||
                b2 == 0x40 || b2 == 0x49 || b2 == 0x17 ||
                b2 == 0x0C || b2 == 0x64) return i;   // ESC FF / ESC d: Star cuts
        }
    }
    return len;
}

// If data starts with a prefix of a command that try_handle_locally() (or the
// translator) parses, return how many bytes are needed to recognise it.
// Returns 0 when the command is complete or the bytes aren't a known command.
// Used to hold back a command split across two BT packets instead of
// forwarding its first half to the printer as print data.
static uint16_t incomplete_command_len(const uint8_t *d, uint16_t len) {
    // Generic mode: image data of a command already started, or a Star print
    // command the translator needs whole.
    if (star_translate_streaming()) return 0;
    uint16_t xlate_need = star_translate_incomplete_len(d, len);
    if (xlate_need > len) return xlate_need;

    uint16_t need = 0;
    if (d[0] == 0x10) {
        if (len < 2) return 2;
        if (d[1] == 0x04 || d[1] == 0x05 || d[1] == 0x18) need = 3;
    } else if (d[0] == 0x1B) {
        if (len < 2) return 2;
        switch (d[1]) {
        case 0x1D: if (len < 3) return 3; if (d[2] == 0x03) need = 6; break;
        case 0x23: if (len < 3) return 3; if (d[2] == 0x2A) need = 5; break;
        case 0x2A: if (len < 3) return 3; if (d[2] == 0x72) need = 4; break;
        case 0x1E: if (len < 3) return 3; if (d[2] == 0x45) need = 4; break;
        case 0x17: if (len < 3) return 3; if (d[2] == 0x61) need = 4; break;
        case 0x06: case 0x49: need = 3; break;
        default: break;
        }
    }
    return (len < need) ? need : 0;
}

// How long to wait for the rest of a split command before giving up and
// processing what we have.
#define SPLIT_CMD_HOLD_MS 150

static int try_handle_locally(const uint8_t *data, uint16_t len) {
    // Each handler checks its own length; len 1 must still reach the ETB
    // handler, or a trailing ETB is forwarded without being counted.
    if (len < 1) return 0;

    /* ─── Star-to-ESC/POS translation (generic printer support) ─────
     * In GENERIC_MODE: Star proprietary commands are translated to
     * generic ESC/POS equivalents (DLE EOT queries → synthetic Star ASB).
     * Standard ESC/POS print data (text, barcodes, images) passes through
     * unchanged to the WiFi printer.
     * In STARLINE_MODE: returns 0 immediately (no translation). */

    {
        int r = star_translate_command(data, len);
        if (r != 0) return r;  // handled by translator or pass through
    }

    // ESC GS ETX (1B 1D 03) — status/transaction commands
    if (len >= 3 && data[0] == 0x1B && data[1] == 0x1D && data[2] == 0x03) {
        if (len < 6) return 0;  // Need at least 6 bytes

        uint8_t s = data[3];
        uint8_t n1 = data[4];
        uint8_t n2 = data[5];

        if (s == 0x04) {
            // ESC GS ETX s=4 → peripheral polling → query real printer for ASB
            ESP_LOGI(TAG, "Local: ESC GS ETX s=4 → query printer ASB");
            query_printer_asb();
            return 6;

        } else if (s == 0x00 || s == 0x01) {
            // ESC GS ETX s=0/s=1 → end checked block (cancel/end)
            // Response: 1B 1D 03 s n1 n2 etb_state 00
            ESP_LOGI(TAG, "Local: ESC GS ETX s=%d → ETX response", s);
            uint8_t resp[] = {0x1B, 0x1D, 0x03, s, n1, n2, etb_state, 0x00};
            client_send(resp, sizeof(resp));
            return 6;

        } else if (s == 0x05 && n1 == 0x02) {
            // ESC GS ETX s=5 n1=2 → paper width query
            // Response: 1B 1D 03 05 02 n2 n2 00
            ESP_LOGI(TAG, "Local: ESC GS ETX s=5 n1=2 → paper width");
            uint8_t resp[] = {0x1B, 0x1D, 0x03, 0x05, 0x02, n2, n2, 0x00};
            client_send(resp, sizeof(resp));
            return 6;

        } else if (s == 0x03) {
            // ESC GS ETX s=3 → cancel checked block (no response)
            ESP_LOGI(TAG, "Consumed: ESC GS ETX s=3 (cancel)");
            return 6;

        } else {
            // Unknown ESC GS sub-command (e.g. 1B 1D 53 for Star Document/auth)
            ESP_LOGW(TAG, "Forwarding: unknown ESC GS s=%02X", s);
            return -6;
        }
    }

    // ESC # * (1B 23 2A) — model/firmware info query
    // App sends: 1B 23 2A 0A 00 (5 bytes)
    if (len >= 3 && data[0] == 0x1B && data[1] == 0x23 && data[2] == 0x2A) {
        ESP_LOGI(TAG, "Local: ESC # * → model info (%d bytes)", model_info_response_len);
        client_send(model_info_response, model_info_response_len);
        if (len >= 5) return 5;
        return 3;
    }

    // ESC * r B (1B 2A 72 42) — select raster mode (forwarded, NO ack)
    // Real Star printers don't ack this. Sending an ack corrupts the
    // response buffer that d() reads (ack starts with 0x1B which confuses
    // the fragment length decoder x.a()).
    if (len >= 4 && data[0] == 0x1B && data[1] == 0x2A && data[2] == 0x72 && data[3] == 0x42) {
        ESP_LOGI(TAG, "Forwarding: ESC * r B (raster mode)");
        return -4;
    }

    // ESC RS E (1B 1E 45 [n1]) — ETB reset, resets ETB counter locally
    // and forwards to WiFi printer to keep its ETB state in sync.
    // beginCheckedBlock sends 4 bytes: 1B 1E 45 00 (n1=0)
    // Always consume 4 bytes. The 5-byte handshake variant's extra 0x00
    // is left for the next iteration and forwarded harmlessly.
    if (len >= 4 && data[0] == 0x1B && data[1] == 0x1E && data[2] == 0x45) {
        ESP_LOGI(TAG, "Forwarding: ESC RS E (ETB reset)");
        etb_state = 0;
        return -4;
    }

    // ETB (0x17) — end transmission block, increments ETB counter locally
    // and forwards to WiFi printer to keep its ETB state in sync.
    if (data[0] == 0x17) {
        etb_state++;
        ESP_LOGI(TAG, "Forwarding: ETB (counter=%d)", etb_state);
        return -1;
    }

    // ESC ACK SOH (1B 06 01) — consume, no response, NOT forwarded
    if (len >= 3 && data[0] == 0x1B && data[1] == 0x06 && data[2] == 0x01) {
        ESP_LOGI(TAG, "Consumed: ESC ACK SOH");
        return 3;
    }

    // DLE E4 n (10 04 01..04) — real-time status transmission → query printer
    if (len >= 3 && data[0] == 0x10 && data[1] == 0x04 && data[2] >= 0x01 && data[2] <= 0x04) {
        ESP_LOGI(TAG, "Local: DLE E4 %02X → query printer ASB", data[2]);
        query_printer_asb();
        return 3;
    }

    // DLE E4 00 (10 04 00) — status type 0 → query printer
    if (len >= 3 && data[0] == 0x10 && data[1] == 0x04 && data[2] == 0x00) {
        ESP_LOGI(TAG, "Local: DLE E4 00 → query printer ASB");
        query_printer_asb();
        return 3;
    }

    // DLE ENQ (10 05 n) — error recovery (auto-cutter only).
    // Star printers do not send a response; the SDK just needs to get past
    // this command.  Forward to printer so it can recover from a cutter error
    // or reset (n=2), then return 3 to consume the full 3 bytes.
    if (len >= 3 && data[0] == 0x10 && data[1] == 0x05) {
        ESP_LOGI(TAG, "Local: DLE ENQ %02X (error recovery) — forwarding", data[2]);
        return -3;  // forward 3 bytes to WiFi printer
    }

    // DLE DC4 (10 18 n) — paper-end / error cause (serial interface).
    // Forward to printer for unknown types; n=1,2 answered by ASB query.
    if (len >= 3 && data[0] == 0x10 && data[1] == 0x18) {
        uint8_t n = data[2];
        if (n == 0x01 || n == 0x02) {
            ESP_LOGI(TAG, "Local: DLE DC4 %02X → query printer ASB", n);
            query_printer_asb();
            return 3;
        }
        ESP_LOGI(TAG, "Local: DLE DC4 %02X (unknown) — forwarding", n);
        return -3;  // forward to printer, consume 3 bytes
    }

    // GS r (1B 17 n) — printer status for serial interfaces.
    // TSP143 Ethernet does not use this, but Star SDK may send it.  Forward
    // to the network printer (which ignores it on Ethernet) and consume N bytes.
    if (len >= 3 && data[0] == 0x1B && data[1] == 0x17) {
        uint8_t n = data[2];
        ESP_LOGI(TAG, "Local: GS r (1B 17) n=%d — forwarding", n);
        return -(int)(3 + n);  // 3 header bytes + variable parameter bytes (n)
    }

    // ESC @ (1B 40) — initialize printer (forward to WiFi)
    if (len >= 2 && data[0] == 0x1B && data[1] == 0x40) {
        ESP_LOGI(TAG, "Forwarding: ESC @ (initialize)");
        return -2;
    }

    // ESC I n (1B 49 n) — cut/feed paper (forward to WiFi)
    if (len >= 3 && data[0] == 0x1B && data[1] == 0x49) {
        ESP_LOGI(TAG, "Forwarding: ESC I %02X", data[2]);
        return -3;
    }

    return 0;
}

/* ── Availability flag + session reaper + 5-second health check ────── *
 * Status of the most recent probe, readable by other modules (LED status,
 * web UI) so they can show a real "printer offline" state.
 */
static volatile bool s_printer_available = false;

bool network_printer_available_flag(void) {
    return s_printer_available;
}

/*
 * Runs at 1 Hz so an idle print session is reaped promptly, and probes the
 * printer every 5 seconds.
 *
 * The probe deliberately opens its own transient socket (see
 * network_printer_is_available), so it is skipped while a print session is
 * open — many receipt printers accept only one TCP client at a time and a
 * concurrent probe would either fail or steal the session.
 */
#define REDISCOVER_INTERVAL_S 60

static void status_check_task(void *arg) {
    (void)arg;
    int seconds = 5;               // probe immediately at startup
    int since_rediscover = REDISCOVER_INTERVAL_S;

    while (1) {
        // 1 Hz: reap an idle session so other devices can use the printer.
        // Locked so the BT task can't be mid-send on the socket we close.
        network_printer_lock();
        if (network_printer_session_idle_expired()) {
            ESP_LOGI(TAG, "Printer session idle %dms - closing so others can connect",
                     NETWORK_PRINTER_IDLE_TIMEOUT_MS);
            network_printer_close();
        }
        network_printer_unlock();

        job_log_tick();   // close the current job once it has gone idle

        if (since_rediscover < REDISCOVER_INTERVAL_S) since_rediscover++;

        // Every 5 s: lightweight availability probe.
        if (++seconds >= 5) {
            seconds = 0;
            // Hold the lock across check + probe so the BT task can't open a
            // print session while the probe's own socket is connected (many
            // printers accept only one TCP client).
            network_printer_lock();
            bool avail;
            if (network_printer_is_connected()) {
                // Session already proves reachability; don't open a 2nd socket.
                avail = true;
            } else {
                avail = network_printer_is_available();
            }
            network_printer_unlock();

            // Cached IP not answering: the printer may have a new DHCP lease.
            // Look it up by MAC here, in the background, rather than at
            // print time in the BT task.
            if (!avail && since_rediscover >= REDISCOVER_INTERVAL_S) {
                since_rediscover = 0;
                ESP_LOGI(TAG, "Printer not answering - rediscovering");
                if (network_printer_rediscover() == 0) {
                    avail = network_printer_is_available();
                }
            }

            if (avail != s_printer_available) {
                ESP_LOGI(TAG, "Network printer %s", avail ? "available" : "OFFLINE");
            }
            s_printer_available = avail;
        }

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

#define BT_BUF_SIZE 16384

/*
 * Parse buf[0..*buf_len): handle local commands, forward the rest to WiFi.
 * Return value convention from try_handle_locally:
 *   > 0: consumed N bytes locally, advance by N
 *   < 0: forward -N bytes to WiFi, advance by -N
 *   = 0: unknown at current position — find the next command boundary and
 *        forward the run of unknown bytes as one chunk.  This handles print
 *        data merged with control commands like ETB + ESC GS ETX (e.g.
 *        endCheckedBlock commands packed in the same buffer as receipt text).
 *
 * Unless flush_tail is set, a command cut off at the end of the buffer is
 * moved to the front of buf and kept (*buf_len = its length); returns true
 * in that case.  Otherwise *buf_len becomes 0 and it returns false.
 * Caller holds s_process_mutex and has set s_client_send.
 */
static bool process_buffer(uint8_t *buf, uint16_t *buf_len, bool flush_tail) {
    uint16_t len = *buf_len;
    uint16_t pos = 0;
    s_offline_reported_this_pass = false;

    while (pos < len) {
        uint16_t remaining = len - pos;
        if (!flush_tail && incomplete_command_len(buf + pos, remaining)) {
            // Keep the partial command for the next packet.
            mirror_feed(buf, pos);   // copy what was processed to the 2nd printer
            memmove(buf, buf + pos, remaining);
            *buf_len = remaining;
            ESP_LOGI(TAG, "Holding %d-byte partial command", remaining);
            return true;
        }
        int consumed = try_handle_locally(buf + pos, remaining);
        if (consumed > 0) {
            // Never step past the data actually received.
            pos += (consumed > remaining) ? remaining : (uint16_t)consumed;
        } else if (consumed < 0) {
            // Variable-length commands derive their length from a parameter
            // byte; cap it so we never read past the buffer.
            uint16_t fwd_len = (-consumed > remaining) ? remaining : (uint16_t)(-consumed);
            log_hex("WIFI_CMD", buf + pos, fwd_len);
            forward_to_wifi_printer(buf + pos, fwd_len);
            pos += fwd_len;
        } else {
            uint16_t boundary = find_next_command_boundary(buf, len, pos);
            uint16_t fwd_len = boundary - pos;
            log_hex("WIFI_TX", buf + pos, fwd_len);
            forward_to_wifi_printer(buf + pos, fwd_len);
            pos = boundary;
        }
    }
    mirror_feed(buf, len);   // copy to the second printer (if enabled)
    *buf_len = 0;
    return false;
}

/* ── Frontends (see frontend.h) ───────────────────────────────────── */

// One frontend is processed at a time: the parser state (ETB counter, model
// info, reply channel) and the printer session are shared.
static SemaphoreHandle_t s_process_mutex = NULL;

bool frontend_init(frontend_t *f, const char *source, client_send_fn send, uint16_t buf_size) {
    memset(f, 0, sizeof(*f));
    f->source = source;
    f->send = send;
    f->buf_size = buf_size;
    f->buf = malloc(buf_size);
    return f->buf != NULL;
}

static void frontend_process(frontend_t *f, bool flush_tail) {
    xSemaphoreTake(s_process_mutex, portMAX_DELAY);

    // New connection (on any frontend): reset per-connection state.
    static uint32_t last_conn_key = 0;
    if (f->conn_key != last_conn_key) {
        last_conn_key = f->conn_key;
        etb_state = 0;
        ESP_LOGI(TAG, "New %s client %s, resolving model info", f->source, f->client);
        resolve_model_info(f->client_mac);
        star_translate_reset();
        mirror_new_connection();
    }

    s_client_send = f->send;
    f->holding_tail = process_buffer(f->buf, &f->buf_len, flush_tail);
    star_translate_flush();   // print raster lines translated in this pass
    if (f->holding_tail) f->hold_since = xTaskGetTickCount();
    s_client_send = bt_spp_send;

    xSemaphoreGive(s_process_mutex);
}

void frontend_on_data(frontend_t *f, const uint8_t *data, uint16_t len) {
    job_log_note_rx(f->source, f->client, data, len);
    mirror_note_activity();
    f->holding_tail = false;   // new bytes: re-parse on the next idle gap

    if (f->buf_len + len > f->buf_size) {
        // Continuous stream (e.g. a large raster receipt) filled the buffer.
        // Run it through the normal parser rather than forwarding it raw, so
        // commands inside it are still handled.
        ESP_LOGI(TAG, "%s buffer full, processing %d bytes", f->source, f->buf_len);
        frontend_process(f, false);   // may keep a short tail
    }
    if (f->buf_len + len <= f->buf_size) {
        memcpy(f->buf + f->buf_len, data, len);
        f->buf_len += len;
    } else {
        ESP_LOGE(TAG, "Dropping %d-byte %s packet (larger than buffer)", len, f->source);
    }
}

void frontend_on_idle(frontend_t *f, bool force) {
    if (f->buf_len == 0) return;
    // Waiting for the rest of a split command: give it a little time, then
    // process what we have (it may just be print data).
    bool flush_tail = force || (f->holding_tail &&
        (xTaskGetTickCount() - f->hold_since) >= pdMS_TO_TICKS(SPLIT_CMD_HOLD_MS));
    if (f->holding_tail && !flush_tail) return;
    frontend_process(f, flush_tail);
}

static void bt_receive_task(void *arg) {
    (void)arg;
    static frontend_t bt;
    if (!frontend_init(&bt, "BT", bt_spp_send, BT_BUF_SIZE)) {
        ESP_LOGE(TAG, "Out of memory for BT receive buffer");
        vTaskDelete(NULL);
        return;
    }

    uint8_t *data = NULL;
    uint16_t len = 0;
    while (1) {
        if (bt_spp_receive(&data, &len, 20) == 0 && data) {
            log_hex("BT_RX", data, len);
            // Per-connection identity (conn id changes on every connect).
            bt.conn_key = bt_spp_connection_id();
            bt.client_mac = bt_spp_get_client_mac();
            bt.client[0] = 0;
            if (bt.client_mac) settings_mac_to_str(bt.client_mac, bt.client, sizeof(bt.client));
            frontend_on_data(&bt, data, len);
            bt_spp_free(data);
        } else {
            frontend_on_idle(&bt, false);
        }
    }
}

/* ── OTA confirmation ────────────────────────────────────────────── *
 * After a firmware update the new image boots in "pending verify" state.
 * If it runs for OTA_CONFIRM_DELAY_S without crashing it marks itself valid;
 * if it resets before that, the bootloader rolls back to the previous image.
 */
#define OTA_CONFIRM_DELAY_S 60

static void ota_confirm(void *arg) {
    (void)arg;
    if (esp_ota_mark_app_valid_cancel_rollback() == ESP_OK) {
        ESP_LOGI(TAG, "New firmware confirmed - rollback cancelled");
    }
}

static void ota_schedule_confirm(void) {
    const esp_partition_t *run = esp_ota_get_running_partition();
    esp_ota_img_states_t state;
    if (!run || esp_ota_get_state_partition(run, &state) != ESP_OK ||
        state != ESP_OTA_IMG_PENDING_VERIFY) {
        return;
    }
    ESP_LOGW(TAG, "Running new firmware - confirming in %d s", OTA_CONFIRM_DELAY_S);
    const esp_timer_create_args_t args = { .callback = ota_confirm, .name = "ota_ok" };
    esp_timer_handle_t t;
    if (esp_timer_create(&args, &t) == ESP_OK) {
        esp_timer_start_once(t, (uint64_t)OTA_CONFIRM_DELAY_S * 1000000);
    }
}

void app_main(void) {
    ESP_LOGI(TAG, "============================================");
    ESP_LOGI(TAG, "  Star TSP100IV BT-to-WiFi Bridge (ESP32)");
    ESP_LOGI(TAG, "============================================");

    // Initialize NVS
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // Initialize NVS settings and model cache
    settings_init();
    nvs_model_init();
    job_log_init();
    s_process_mutex = xSemaphoreCreateMutex();
    ota_schedule_confirm();

    // Load and show settings (includes bridge mode + model for generic support)
    settings_t settings;
    settings_load(&settings);

    /* Initialize bridge mode (generic ESC/POS translator). */
    star_translate_set_forward(forward_to_wifi_printer);
    mirror_init();
    mirror_configure(settings.mirror_enabled, settings.mirror_type, settings.mirror_ip,
                     settings.mirror_port, settings.mirror_mac);
    star_bridge_set_mode(
        settings.bridge_mode == SETTINGS_BRIDGE_MODE_GENERIC
            ? GENERIC_MODE : STARLINE_MODE);

    if (settings.printer_model[0]) {
        star_bridge_set_printer_model(settings.printer_model);
    }

    /* Apply translation layer runtime config from NVS. */
    star_bridge_set_paper_present(settings.paper_present);
    star_bridge_set_query_interval_ms(settings.query_interval_ms);

    ESP_LOGI(TAG, "  Network printer: %s:%d (mode=%s paper=%s interval=%u ms)", settings.printer_ip,
             settings.printer_port,
             settings.bridge_mode == SETTINGS_BRIDGE_MODE_GENERIC ? "GENERIC" : "STAR",
             settings.paper_present ? "ON" : "OFF", (unsigned int)settings.query_interval_ms);

    // Status LED: its task only reads state, so start it before WiFi/BT
    // come up so boot progress is visible.
    led_status_init();

    // ── Decide mode: AP (setup) vs STA ─────────────────────────────
    gpio_config_t btn_cfg = {
        .pin_bit_mask = BIT64(CONFIG_SETUP_BUTTON_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ONLY,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&btn_cfg);
    vTaskDelay(pdMS_TO_TICKS(50));  // debounce
    bool button_held = (gpio_get_level(CONFIG_SETUP_BUTTON_GPIO) == 0);  // active low

    if (button_held || !settings.wifi_ssid[0]) {
        // ── AP setup mode ──────────────────────────────────────────
        ESP_LOGI(TAG, "Setup mode: %s",
                 button_held ? "button held" : "no SSID configured");
        wifi_init_ap();
        http_server_start();
        ESP_LOGI(TAG, "============================================");
        ESP_LOGI(TAG, "  SETUP MODE — connect to AP: %s", CONFIG_AP_SSID);
        ESP_LOGI(TAG, "  Web UI: http://192.168.4.1/");
        ESP_LOGI(TAG, "============================================");
    } else {
        // ── Normal STA mode ────────────────────────────────────────
        wifi_init_sta();
        http_server_start();

        // NOTE: no boot-time connect to the network printer here.
        // The old code spawned a model-info query task and then immediately
        // closed the socket (a race that closed it before the task ran) — and
        // that cache was never read anyway: resolve_model_info() above rejects
        // the printer's length-byte format because the Star SDK expects the
        // comma-separator format.  Printer reachability is now established by
        // status_check_task() every 5 s instead of blocking boot for up to 5 s
        // when the printer happens to be powered off.

        // Initialize Bluetooth with Star OUI MAC
        ESP_LOGI(TAG, "Initializing Bluetooth...");
        bt_init_with_star_mac();

        // Start SPP server
        ESP_LOGI(TAG, "Starting SPP server...");
        bt_spp_start();

        // Start 5-second status checker task
        xTaskCreatePinnedToCore(status_check_task, "status", 4096, NULL, 2, NULL, 1);

        // Start BT receive task
        xTaskCreatePinnedToCore(bt_receive_task, "bt_rx", 4096, NULL, 3, NULL, 1);

        // Phase 2: WiFi Star printer emulation on port 9100 (opt-in)
        if (settings.tcp_server_enabled) {
            tcp_server_start();
        }

        ESP_LOGI(TAG, "============================================");
        ESP_LOGI(TAG, "  READY - Pair from Android (NoInputNoOutput)");
        ESP_LOGI(TAG, "  Printer name: %s", bt_get_printer_name());
        ESP_LOGI(TAG, "============================================");

        // Print web config URL
        esp_netif_t *netif = esp_netif_get_handle_from_ifkey("STA");
        if (netif) {
            esp_netif_ip_info_t ip_info;
            if (esp_netif_get_ip_info(netif, &ip_info) == ESP_OK) {
                char ip_str[16];
                snprintf(ip_str, sizeof(ip_str), IPSTR, IP2STR(&ip_info.ip));
                ESP_LOGI(TAG, "Web config: http://%s/", ip_str);
            }
        }
    }

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
