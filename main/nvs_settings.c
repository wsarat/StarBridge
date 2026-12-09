#include <string.h>
#include <stdio.h>
#include "nvs_flash.h"
#include "esp_log.h"
#include "nvs_settings.h"

static const char *TAG = "settings";
static nvs_handle_t s_handle = 0;
static bool s_open = false;

void settings_mac_to_str(const uint8_t *mac, char *str, size_t len) {
    if (!mac || !str || len < SETTINGS_MAC_STR_LEN) return;
    snprintf(str, len, "%02X:%02X:%02X:%02X:%02X:%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

bool settings_str_to_mac(const char *str, uint8_t *mac) {
    if (!str || !mac) return false;
    unsigned int b[6];
    if (sscanf(str, "%02x:%02x:%02x:%02x:%02x:%02x",
               &b[0], &b[1], &b[2], &b[3], &b[4], &b[5]) == 6) {
        for (int i = 0; i < 6; i++) mac[i] = (uint8_t)b[i];
        return true;
    }
    return false;
}

void settings_init(void) {
    esp_err_t err = nvs_open("settings", NVS_READWRITE, &s_handle);
    if (err == ESP_OK) {
        s_open = true;
        ESP_LOGI(TAG, "Settings NVS opened");
    } else {
        ESP_LOGW(TAG, "Failed to open settings NVS: %s", esp_err_to_name(err));
    }
}

void settings_load(settings_t *s) {
    if (!s) return;
    memset(s, 0, sizeof(*s));
    s->printer_port = SETTINGS_DEFAULT_PORT;
    strncpy(s->printer_ip, SETTINGS_DEFAULT_IP, sizeof(s->printer_ip) - 1);
    s->printer_ip[sizeof(s->printer_ip) - 1] = 0;
    // Defaults for keys that may not exist in NVS yet (first boot, or
    // firmware upgraded from before these settings existed).  Must match
    // settings_reset().
    s->paper_present = true;
    s->query_interval_ms = 500;

    if (!s_open) return;

    size_t len = SETTINGS_MAC_LEN;
    nvs_get_blob(s_handle, "printer_mac", s->printer_mac, &len);
    if (s->printer_mac[0] != 0 || s->printer_mac[1] != 0 || s->printer_mac[2] != 0) {
        settings_mac_to_str(s->printer_mac, s->printer_mac_str, sizeof(s->printer_mac_str));
    }

    len = sizeof(s->printer_ip) - 1;
    nvs_get_str(s_handle, "printer_ip", s->printer_ip, &len);
    s->printer_ip[sizeof(s->printer_ip) - 1] = 0;

    nvs_get_u16(s_handle, "printer_port", &s->printer_port);
    if (s->printer_port == 0) s->printer_port = SETTINGS_DEFAULT_PORT;

    len = sizeof(s->wifi_ssid) - 1;
    nvs_get_str(s_handle, "wifi_ssid", s->wifi_ssid, &len);
    s->wifi_ssid[sizeof(s->wifi_ssid) - 1] = 0;
    // Sanitize: the old JSON parser bug stored "," as the SSID when the field
    // was empty.  Clear any such obviously corrupted value and erase from NVS.
    if (s->wifi_ssid[0] == ',') {
        s->wifi_ssid[0] = 0;
        nvs_erase_key(s_handle, "wifi_ssid");
        nvs_commit(s_handle);
    }

    len = sizeof(s->wifi_pass) - 1;
    nvs_get_str(s_handle, "wifi_pass", s->wifi_pass, &len);
    s->wifi_pass[sizeof(s->wifi_pass) - 1] = 0;
    if (s->wifi_pass[0] == ',') {
        s->wifi_pass[0] = 0;
        nvs_erase_key(s_handle, "wifi_pass");
        nvs_commit(s_handle);
    }

    /* Bridge mode (generic printer support) */
    nvs_get_u8(s_handle, "bridge_mode", &s->bridge_mode);
    if (s->bridge_mode > 1) s->bridge_mode = SETTINGS_BRIDGE_MODE_STARMICRONICS;

    len = sizeof(s->printer_model) - 1;
    nvs_get_str(s_handle, "printer_model", s->printer_model, &len);
    s->printer_model[sizeof(s->printer_model) - 1] = 0;

    /* Translation layer runtime config */
    uint8_t paper = 1;
    if (nvs_get_u8(s_handle, "paper_present", &paper) == ESP_OK) {
        s->paper_present = (paper != 0);
    }
    nvs_get_u32(s_handle, "query_interval_ms", &s->query_interval_ms);
    if (s->query_interval_ms == 0) s->query_interval_ms = 500;  // default 500ms

    if (s->printer_mac_str[0]) {
        ESP_LOGI(TAG, "Loaded settings: mac=%s ip=%s:%d mode=%s model=\"%s\" paper=%s interval=%u ms",
                 s->printer_mac_str, s->printer_ip, s->printer_port,
                 s->bridge_mode == SETTINGS_BRIDGE_MODE_GENERIC ? "GENERIC" : "STAR",
                 s->printer_model[0] ? s->printer_model : "(default)",
                 s->paper_present ? "ON" : "OFF", (unsigned int)s->query_interval_ms);
    } else {
        ESP_LOGI(TAG, "Loaded settings: ip=%s:%d mode=%s model=\"%s\" paper=%s interval=%u ms",
                 s->printer_ip, s->printer_port,
                 s->bridge_mode == SETTINGS_BRIDGE_MODE_GENERIC ? "GENERIC" : "STAR",
                 s->printer_model[0] ? s->printer_model : "(default)",
                 s->paper_present ? "ON" : "OFF", (unsigned int)s->query_interval_ms);
    }
}

void settings_save(const settings_t *s) {
    if (!s || !s_open) return;

    if (s->printer_mac[0] || s->printer_mac[1] || s->printer_mac[2]) {
        nvs_set_blob(s_handle, "printer_mac", s->printer_mac, SETTINGS_MAC_LEN);
    }
    nvs_set_str(s_handle, "printer_ip", s->printer_ip);
    nvs_set_u16(s_handle, "printer_port", s->printer_port);
    if (s->wifi_ssid[0]) nvs_set_str(s_handle, "wifi_ssid", s->wifi_ssid);
    if (s->wifi_pass[0]) nvs_set_str(s_handle, "wifi_pass", s->wifi_pass);

    /* Bridge mode and model (generic printer support) */
    nvs_set_u8(s_handle, "bridge_mode", s->bridge_mode);
    if (s->printer_model[0]) {
        nvs_set_str(s_handle, "printer_model", s->printer_model);
    } else {
        nvs_erase_key(s_handle, "printer_model");   // cleared → back to default
    }

    /* Translation layer runtime config */
    nvs_set_u8(s_handle, "paper_present", (uint8_t)s->paper_present);
    nvs_set_u32(s_handle, "query_interval_ms", s->query_interval_ms);

    nvs_commit(s_handle);

    ESP_LOGI(TAG, "Saved settings: mac=%s ip=%s:%d mode=%s model=\"%s\" paper=%s interval=%u ms",
             s->printer_mac_str, s->printer_ip, s->printer_port,
             s->bridge_mode == SETTINGS_BRIDGE_MODE_GENERIC ? "GENERIC" : "STAR",
             s->printer_model[0] ? s->printer_model : "(default)",
             s->paper_present ? "ON" : "OFF", (unsigned int)s->query_interval_ms);
}

void settings_save_printer_location(const char *ip, const uint8_t *mac) {
    if (!s_open) return;
    if (ip) nvs_set_str(s_handle, "printer_ip", ip);
    if (mac && (mac[0] || mac[1] || mac[2])) {
        nvs_set_blob(s_handle, "printer_mac", mac, SETTINGS_MAC_LEN);
    }
    nvs_commit(s_handle);
    ESP_LOGI(TAG, "Saved printer location: ip=%s%s", ip ? ip : "(unchanged)",
             mac ? " (+mac)" : "");
}

void settings_reset(settings_t *s) {
    if (s_open) nvs_erase_all(s_handle);
    if (s_open) nvs_commit(s_handle);

    if (s) {
        memset(s, 0, sizeof(*s));
        s->printer_port = SETTINGS_DEFAULT_PORT;
        strncpy(s->printer_ip, SETTINGS_DEFAULT_IP, sizeof(s->printer_ip) - 1);
        s->printer_ip[sizeof(s->printer_ip) - 1] = 0;
        s->bridge_mode = SETTINGS_BRIDGE_MODE_STARMICRONICS;  // default to Star mode
        s->paper_present = true;       // default: paper present (prevents hold-print stalls)
        s->query_interval_ms = 500;    // default: 500ms rate limit
    }
}
