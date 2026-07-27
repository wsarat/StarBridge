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
#include "esp_netif.h"
#include "driver/gpio.h"

// Kconfig defaults if not set
#ifndef CONFIG_SETUP_BUTTON_GPIO
#define CONFIG_SETUP_BUTTON_GPIO 39
#endif

static const char *TAG = "main";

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
//   raw[7] = ETB counter (dynamic - updated from etb_state before send)
//   raw[8] = Presenter state (0 = no presenter)
//
// paperPresent (raw[6] bit 1): set to 1 when paper is present.
// In beginCheckedBlock while loop, the SDK waits for:
//   etbCounter==1 && !paperPresent
// Since this bridge has no paper sensor, we report paper as absent (0x00)
// so the loop exits immediately once ETB reaches 1.
// ================================================================
static uint8_t asb_status[] = {
    0x23, 0x86, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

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
static uint8_t etb_state = 0;

// Encode etb_state into raw[7] bit positions expected by SDK x.b():
//   SDK: ((b7 & 2)>>1) | ((b7 & 96)>>2) | ((b7 & 8)>>1) | ((b7 & 4)>>1)
//   Maps: counter bit0 → raw bit1 (0x02), bit1 → raw bit2 (0x04),
//         bit2 → raw bit3 (0x08), bit3 → raw bit5 (0x20), bit4 → raw bit6 (0x40)
static uint8_t encode_etb(uint8_t counter) {
    uint8_t r = 0;
    if (counter & 0x01) r |= 0x02;
    if (counter & 0x02) r |= 0x04;
    if (counter & 0x04) r |= 0x08;
    if (counter & 0x08) r |= 0x20;
    if (counter & 0x10) r |= 0x40;
    return r;
}

static void send_asb(void) {
    asb_status[7] = encode_etb(etb_state);
    bt_spp_send(asb_status, sizeof(asb_status));
}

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

// ===================== Printer Query Helpers =====================
// Forward command to WiFi printer and read response (for status queries)

// Mutex for printer socket access
static SemaphoreHandle_t printer_mutex = NULL;

static void forward_to_wifi_printer(const uint8_t *data, uint16_t len);

static int query_printer_asb(void) {
    if (xSemaphoreTake(printer_mutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
        // Reconnect if connection dropped
        if (!wifi_printer_is_connected()) {
            ESP_LOGW(TAG, "  Printer disconnected, reconnecting...");
            wifi_printer_connect();
        }
        if (wifi_printer_is_connected()) {
            // Drain stale data from socket (e.g. leftover model info response)
            wifi_printer_drain();
            uint8_t cmd[] = {0x1B, 0x1D, 0x03, 0x04, 0x00, 0x00};
            wifi_printer_send(cmd, sizeof(cmd));
            uint8_t asb[9];
            int n = wifi_printer_read(asb, sizeof(asb));
            xSemaphoreGive(printer_mutex);
            if (n >= 9 && asb[0] == 0x23) {
                // Clear paperPresent bit (raw[6] & ~0x02): some SDK code paths
                // (e.g. p.java) check !paperPresent and reject the printer if
                // paper is loaded. Keep all other status bits from real printer.
                asb[6] &= ~0x02;
                log_hex("PRINTER_ASB", asb, 9);
                bt_spp_send(asb, 9);
                ESP_LOGI(TAG, "  Relayed ASB from printer");
                return 0;
            }
            if (n >= 9) {
                ESP_LOGW(TAG, "  Printer response missing 0x23 header (got 0x%02X), using synthetic", asb[0]);
            } else {
                ESP_LOGW(TAG, "  No ASB response from printer, using synthetic");
            }
        } else {
            xSemaphoreGive(printer_mutex);
            ESP_LOGW(TAG, "  Printer still unavailable");
        }
    } else {
        ESP_LOGW(TAG, "  Could not lock printer mutex");
    }
    // Fallback: send synthetic ASB
    send_asb();
    return -1;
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
        if (data[i] == 0x17) return i; // ETB
        if (data[i] == 0x10 && i + 1 < len && data[i+1] == 0x04) return i; // DLE E4
        if (data[i] == 0x1B && i + 1 < len) {
            uint8_t b2 = data[i+1];
            if (b2 == 0x1D || b2 == 0x23 || b2 == 0x2A || b2 == 0x1E || b2 == 0x06 || b2 == 0x40 || b2 == 0x49) return i;
        }
    }
    return len;
}

static int try_handle_locally(const uint8_t *data, uint16_t len) {
    if (len < 2) return 0;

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
            bt_spp_send(resp, sizeof(resp));
            return 6;

        } else if (s == 0x05 && n1 == 0x02) {
            // ESC GS ETX s=5 n1=2 → paper width query
            // Response: 1B 1D 03 05 02 n2 n2 00
            ESP_LOGI(TAG, "Local: ESC GS ETX s=5 n1=2 → paper width");
            uint8_t resp[] = {0x1B, 0x1D, 0x03, 0x05, 0x02, n2, n2, 0x00};
            bt_spp_send(resp, sizeof(resp));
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
        bt_spp_send(model_info_response, model_info_response_len);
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

// Forward data to WiFi printer (raw pass-through)
static void forward_to_wifi_printer(const uint8_t *data, uint16_t len) {
    if (!wifi_printer_is_connected()) {
        ESP_LOGI(TAG, "WiFi printer not connected, attempting to connect...");
        if (wifi_printer_connect() != 0) {
            ESP_LOGE(TAG, "Failed to connect to WiFi printer");
            return;
        }
    }

    int sent = wifi_printer_send(data, len);
    if (sent < 0) {
        ESP_LOGE(TAG, "Failed to forward data to WiFi printer");
    }
}

// WiFi printer model info query task (runs once on connect)
static void query_printer_model_task(void *arg) {
    uint8_t resp_buf[MODEL_INFO_MAX_SIZE];
    int n = wifi_printer_query_model_info(resp_buf, sizeof(resp_buf));
    if (n > 0) {
        ESP_LOGI(TAG, "Printer model info cached: %d bytes", n);
    } else {
        ESP_LOGW(TAG, "Could not query printer model info");
    }
    vTaskDelete(NULL);
}

// Called when WiFi printer connects — query and cache model info
static void on_wifi_printer_connected(void) {
    xTaskCreatePinnedToCore(query_printer_model_task, "model_q", 4096, NULL, 2, NULL, 0);
}

// Maintenance task: reconnect WiFi printer if needed
static void maintenance_task(void *arg) {
    bool was_connected = false;
    while (1) {
        bool connected = wifi_printer_is_connected();
        if (!connected && was_connected) {
            ESP_LOGW(TAG, "WiFi printer connection lost");
        }
        if (!connected) {
            ESP_LOGI(TAG, "Attempting to reconnect to WiFi printer...");
            if (wifi_printer_connect() == 0) {
                on_wifi_printer_connected();
            }
        }
        was_connected = connected;
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}

#define BUF_SIZE 16384

static void bt_receive_task(void *arg) {
    uint8_t *buf = malloc(BUF_SIZE);
    uint16_t buf_len = 0;
    uint8_t *data = NULL;
    uint16_t len = 0;

    while (1) {
        if (bt_spp_receive(&data, &len, 20) == 0 && data) {
            log_hex("BT_RX", data, len);

            if (buf_len + len <= BUF_SIZE) {
                memcpy(buf + buf_len, data, len);
                buf_len += len;
            } else if (buf_len > 0) {
                ESP_LOGI(TAG, "Buffer full, flushing %d bytes to WiFi", buf_len);
                log_hex("WIFI_TX", buf, buf_len);
                forward_to_wifi_printer(buf, buf_len);
                buf_len = 0;
                if (len <= BUF_SIZE) {
                    memcpy(buf, data, len);
                    buf_len = len;
                }
            }
            bt_spp_free(data);
        } else {
            if (buf_len > 0) {
                // Track SPP connection state to reset session flags on reconnect
                static bool spp_was_connected = false;
                if (!spp_was_connected && bt_spp_is_connected()) {
                    spp_was_connected = true;
                    ESP_LOGI(TAG, "New BT client connected, resolving model info");
                    const uint8_t *client_mac = bt_spp_get_client_mac();
                    resolve_model_info(client_mac);
                } else if (!bt_spp_is_connected()) {
                    spp_was_connected = false;
                }

                // Process buffer: handle local commands, forward others to WiFi
                // Return value convention from try_handle_locally:
                //   > 0: consumed N bytes locally, advance by N
                //   < 0: forward -N bytes to WiFi, advance by -N
                //   = 0: unknown at current position — find the next command
                //        boundary and forward the run of unknown bytes as
                //        one chunk. This handles cases where print data is
                //        merged with control commands like ETB + ESC GS ETX
                //        (e.g., endCheckedBlock initial commands packed in
                //        the same buffer as receipt text).
                uint16_t pos = 0;
                while (pos < buf_len) {
                    int consumed = try_handle_locally(buf + pos, buf_len - pos);
                    if (consumed > 0) {
                        pos += consumed;
                    } else if (consumed < 0) {
                        uint16_t fwd_len = -consumed;
                        log_hex("WIFI_CMD", buf + pos, fwd_len);
                        forward_to_wifi_printer(buf + pos, fwd_len);
                        pos += fwd_len;
                    } else {
                        uint16_t boundary = find_next_command_boundary(buf, buf_len, pos);
                        uint16_t fwd_len = boundary - pos;
                        log_hex("WIFI_TX", buf + pos, fwd_len);
                        forward_to_wifi_printer(buf + pos, fwd_len);
                        pos = boundary;
                    }
                }
                buf_len = 0;
            }
        }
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

    // Load and show settings
    settings_t settings;
    settings_load(&settings);
    ESP_LOGI(TAG, "  WiFi printer: %s:%d", settings.printer_ip, settings.printer_port);

    // Initialize printer mutex
    printer_mutex = xSemaphoreCreateMutex();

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

        // Connect to WiFi printer and query model info
        if (wifi_printer_connect() == 0) {
            on_wifi_printer_connected();
        }

        // Initialize Bluetooth with Star OUI MAC
        ESP_LOGI(TAG, "Initializing Bluetooth...");
        bt_init_with_star_mac();

        // Start SPP server
        ESP_LOGI(TAG, "Starting SPP server...");
        bt_spp_start();

        // Start maintenance task
        xTaskCreatePinnedToCore(maintenance_task, "maint", 4096, NULL, 2, NULL, 0);

        // Start BT receive task
        xTaskCreatePinnedToCore(bt_receive_task, "bt_rx", 4096, NULL, 3, NULL, 1);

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
