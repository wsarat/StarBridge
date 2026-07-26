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

// ===================== Pending ASB Flag =====================
// Deferred ASB sending: when processing a buffer with multiple commands
// (e.g., beginCheckedBlock batch), we defer sending ASB until all commands
// in the buffer are processed. This ensures the ETB counter has been
// updated before the ASB is sent, and avoids sending multiple ASBs
// in one batch (which confuses the SDK's read buffer parser).
static bool pending_asb = false;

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
//   ESC GS ETX s=4  → ASB response (deferred if pending_asb set)
//   ESC GS ETX s=0  → 1B 1D 03 00 n1 n2 etb_state 00
//   ESC GS ETX s=1  → 1B 1D 03 01 n1 n2 etb_state 00
//   ESC GS ETX s=5 n1=2 → 1B 1D 03 05 02 n2 n2 00
// ================================================================
static int try_handle_locally(const uint8_t *data, uint16_t len) {
    if (len < 2) return 0;

    // ESC GS ETX (1B 1D 03) — status/transaction commands
    if (len >= 3 && data[0] == 0x1B && data[1] == 0x1D && data[2] == 0x03) {
        if (len < 6) return 0;  // Need at least 6 bytes

        uint8_t s = data[3];
        uint8_t n1 = data[4];
        uint8_t n2 = data[5];

        if (s == 0x04) {
            // ESC GS ETX s=4 → peripheral polling → ASB status (deferred)
            ESP_LOGI(TAG, "Local: ESC GS ETX s=4 → ASB pending");
            pending_asb = true;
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
            ESP_LOGW(TAG, "Unknown ESC GS ETX s=%02X, forwarding", s);
            return 0;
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

    // ESC * r B (1B 2A 72 42) — select raster mode (consumed, NO ack)
    // Real Star printers don't ack this. Sending an ack corrupts the
    // response buffer that d() reads (ack starts with 0x1B which confuses
    // the fragment length decoder x.a()).
    if (len >= 4 && data[0] == 0x1B && data[1] == 0x2A && data[2] == 0x72 && data[3] == 0x42) {
        ESP_LOGI(TAG, "Consumed: ESC * r B (raster mode)");
        return 4;
    }

    // ESC RS E (1B 1E 45 [n1]) — ETB reset, no response, resets ETB counter
    // beginCheckedBlock sends 4 bytes: 1B 1E 45 00 (n1=0)
    // Some handshakes send 5 bytes: 1B 1E 45 00 00 (n1=0, n2=0)
    // The 5-byte variant's extra byte is always 0x00 (n2). Since we can't
    // distinguish the two cases without look-ahead, and consuming 5 bytes
    // eats the ETB (0x17) that follows in beginCheckedBlock, always consume 4.
    // The extra 0x00 byte from the 5-byte variant will simply be forwarded.
    if (len >= 4 && data[0] == 0x1B && data[1] == 0x1E && data[2] == 0x45) {
        ESP_LOGI(TAG, "Consumed: ESC RS E (ETB reset)");
        etb_state = 0;
        return 4;
    }

    // ETB (0x17) — end transmission block, increments ETB counter, no response
    if (data[0] == 0x17) {
        etb_state++;
        ESP_LOGI(TAG, "Consumed: ETB (counter=%d)", etb_state);
        return 1;
    }

    // ESC ACK SOH (1B 06 01) — consume, no response
    if (len >= 3 && data[0] == 0x1B && data[1] == 0x06 && data[2] == 0x01) {
        ESP_LOGI(TAG, "Consumed: ESC ACK SOH");
        return 3;
    }

    // DLE E4 n (10 04 01..04) — real-time status transmission → ASB
    if (len >= 3 && data[0] == 0x10 && data[1] == 0x04 && data[2] >= 0x01 && data[2] <= 0x04) {
        ESP_LOGI(TAG, "Local: DLE E4 %02X → ASB status", data[2]);
        send_asb();
        return 3;
    }

    // DLE E4 00 (10 04 00) — status type 0 → ASB
    if (len >= 3 && data[0] == 0x10 && data[1] == 0x04 && data[2] == 0x00) {
        ESP_LOGI(TAG, "Local: DLE E4 00 → ASB status");
        send_asb();
        return 3;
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
                memcpy(buf + buf_len, data, len);
                buf_len += len;
            }
            bt_spp_free(data);
        } else {
            if (buf_len > 0) {
                // Track SPP connection state to reset session flags on reconnect
                static bool spp_was_connected = false;
                if (!spp_was_connected && bt_spp_is_connected()) {
                    spp_was_connected = true;
                    pending_asb = false;
                    ESP_LOGI(TAG, "New BT client connected, resolving model info");
                    const uint8_t *client_mac = bt_spp_get_client_mac();
                    resolve_model_info(client_mac);
                } else if (!bt_spp_is_connected()) {
                    spp_was_connected = false;
                    pending_asb = false;
                }

                // Process buffer: handle local commands, forward rest to WiFi
                uint16_t pos = 0;
                while (pos < buf_len) {
                    int consumed = try_handle_locally(buf + pos, buf_len - pos);
                    if (consumed > 0) {
                        pos += consumed;
                    } else {
                        break;
                    }
                }

                // Flush any pending ASB (deferred to ensure ETB counter is correct
                // before sending). Multiple ESC GS ETX s=4 in one batch are collapsed
                // into a single ASB with the final ETB state.
                if (pending_asb) {
                    ESP_LOGI(TAG, "Sending deferred ASB (etb=%d)", etb_state);
                    pending_asb = false;
                    send_asb();
                }

                // Forward remaining data to WiFi
                if (pos < buf_len) {
                    uint16_t wifi_len = buf_len - pos;
                    ESP_LOGI(TAG, "Idle flush %d bytes to WiFi (%d handled locally)", buf_len, pos);
                    log_hex("WIFI_TX", buf + pos, wifi_len);
                    forward_to_wifi_printer(buf + pos, wifi_len);
                } else {
                    ESP_LOGI(TAG, "All %d bytes handled locally, nothing to WiFi", buf_len);
                }
                buf_len = 0;
            }
        }
    }
}

void app_main(void) {
    ESP_LOGI(TAG, "============================================");
    ESP_LOGI(TAG, "  Star TSP100IV BT-to-WiFi Bridge (ESP32)");
    ESP_LOGI(TAG, "  WiFi printer: %s:%d", WIFI_PRINTER_IP, WIFI_PRINTER_PORT);
    ESP_LOGI(TAG, "============================================");

    // Initialize NVS
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // Initialize NVS model cache
    nvs_model_init();

    // Initialize WiFi first
    ESP_LOGI(TAG, "Initializing WiFi...");
    wifi_init_sta();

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

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
