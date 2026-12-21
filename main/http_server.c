#include <string.h>
#include <stdio.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <netdb.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <sys/poll.h>

#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "lwip/inet.h"

#include "http_server.h"
#include "nvs_settings.h"
#include "star_translate.h"
#include "wifi_client.h"
#include "bt_spp_server.h"
#include "job_log.h"
#include "esp_wifi.h"
#include "esp_timer.h"
#include "esp_app_desc.h"
#include "esp_heap_caps.h"
#include "mbedtls/base64.h"
#include "esp_ota_ops.h"
#include "tcp_server.h"

static const char *TAG = "httpd";

static httpd_handle_t s_server = NULL;
static settings_t s_current_settings;

static void load_settings(void) {
    settings_load(&s_current_settings);
}

// ─── LAN printer scan ───────────────────────────────────────────────

#define MAX_SCAN_RESULTS 32

typedef struct {
    char ip[16];
    uint8_t mac[PRINTER_MAC_LEN];
    char mac_str[SETTINGS_MAC_STR_LEN];
    int port;
} scan_result_t;

static scan_result_t s_scan_results[MAX_SCAN_RESULTS];
static int s_scan_count = 0;
static bool s_scanning = false;

static void scan_task(void *arg) {
    (void)arg;
    s_scan_count = 0;

    esp_netif_t *netif = wifi_get_sta_netif();
    if (!netif) {
        ESP_LOGE(TAG, "No STA netif for scan");
        s_scanning = false;
        vTaskDelete(NULL);
        return;
    }
    esp_netif_ip_info_t ip_info;
    if (esp_netif_get_ip_info(netif, &ip_info) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to get IP info");
        s_scanning = false;
        vTaskDelete(NULL);
        return;
    }

    char ips[MAX_SCAN_RESULTS][16];
    uint8_t macs[MAX_SCAN_RESULTS][PRINTER_MAC_LEN];
    int count = network_printer_scan(ip_info.ip.addr, ip_info.netmask.addr,
                                  ips, macs, MAX_SCAN_RESULTS);

    for (int i = 0; i < count && i < MAX_SCAN_RESULTS; i++) {
        strncpy(s_scan_results[i].ip, ips[i], 15);
        s_scan_results[i].ip[15] = 0;
        memcpy(s_scan_results[i].mac, macs[i], PRINTER_MAC_LEN);
        settings_mac_to_str(macs[i], s_scan_results[i].mac_str, SETTINGS_MAC_STR_LEN);
        s_scan_results[i].port = 9100;
        ESP_LOGI(TAG, "Found printer: %s  MAC: %s", s_scan_results[i].ip, s_scan_results[i].mac_str);
    }
    s_scan_count = count;

    ESP_LOGI(TAG, "Scan complete: %d printers found", count);
    s_scanning = false;
    vTaskDelete(NULL);
}

static void start_scan(void) {
    if (s_scanning) return;
    s_scanning = true;   // set before the task runs, so a second POST can't start another
    if (xTaskCreate(scan_task, "scan", 4096, NULL, 2, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Failed to start scan task");
        s_scanning = false;
    }
}

// ─── REST API handlers ──────────────────────────────────────────────

static esp_err_t json_error(httpd_req_t *req, const char *msg) {
    char buf[128];
    snprintf(buf, sizeof(buf), "{\"error\":\"%s\"}\n", msg);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, buf, strlen(buf));
    return ESP_OK;
}

// JSON-escape a string: replaces " with \", and drops control chars
static const char *json_esc(const char *s, char *out, size_t outlen) {
    if (!s) { out[0] = 0; return out; }
    size_t j = 0;
    for (size_t i = 0; s[i] && j < outlen - 2; i++) {
        if ((uint8_t)s[i] < 0x20) continue; // drop control chars
        if (s[i] == '"' || s[i] == '\\') {
            if (j + 3 > outlen - 1) break;
            out[j++] = '\\';
        }
        out[j++] = s[i];
    }
    out[j] = 0;
    return out;
}

// ─── Admin password (HTTP Basic auth) ───────────────────────────────
// When a password is set, every page and API call needs it (any user name).
// Setup (AP) mode is exempt: it can only be entered with physical access
// (setup button at power-on, or no WiFi configured), which is also how a
// forgotten password is recovered (setup mode → Reset Settings).
static bool authorized(httpd_req_t *req) {
    if (wifi_is_setup_mode() || !settings_admin_is_set()) return true;

    char hdr[192];
    size_t hlen = httpd_req_get_hdr_value_len(req, "Authorization");
    if (hlen == 0) return false;   // browser's first try: no delay
    bool ok = false;
    if (hlen < sizeof(hdr) &&
        httpd_req_get_hdr_value_str(req, "Authorization", hdr, sizeof(hdr)) == ESP_OK &&
        strncmp(hdr, "Basic ", 6) == 0) {
        unsigned char dec[144];
        size_t dlen = 0;
        if (mbedtls_base64_decode(dec, sizeof(dec) - 1, &dlen,
                                  (const unsigned char *)hdr + 6, strlen(hdr + 6)) == 0) {
            dec[dlen] = 0;
            char *colon = strchr((char *)dec, ':');
            ok = colon && settings_admin_check(colon + 1);
            memset(dec, 0, sizeof(dec));
        }
    }
    memset(hdr, 0, sizeof(hdr));
    if (!ok) {
        ESP_LOGW(TAG, "Wrong admin password for %s", req->uri);
        vTaskDelay(pdMS_TO_TICKS(1000));   // slow down guessing
    }
    return ok;
}

static esp_err_t send_unauthorized(httpd_req_t *req) {
    httpd_resp_set_status(req, "401 Unauthorized");
    httpd_resp_set_hdr(req, "WWW-Authenticate", "Basic realm=\"StarBridge\", charset=\"UTF-8\"");
    httpd_resp_set_type(req, "application/json");
    const char *msg = "{\"error\":\"password required\"}\n";
    httpd_resp_send(req, msg, strlen(msg));
    return ESP_OK;
}

#define REQUIRE_AUTH(req) do { if (!authorized(req)) return send_unauthorized(req); } while (0)

static esp_err_t api_settings_get_handler(httpd_req_t *req) {
    REQUIRE_AUTH(req);
    // Re-read NVS: wifi_client updates the printer IP/MAC when it
    // rediscovers the printer, so the boot-time copy may be stale.
    load_settings();
    char buf[512];
    char esc_ssid[72] = "";
    char esc_model[72] = "";
    char esc_ip[96] = "";
    json_esc(s_current_settings.wifi_ssid, esc_ssid, sizeof(esc_ssid));
    json_esc(s_current_settings.printer_model, esc_model, sizeof(esc_model));
    json_esc(s_current_settings.printer_ip, esc_ip, sizeof(esc_ip));
    int n = snprintf(buf, sizeof(buf),
        "{"
        "\"printer_mac\":\"%s\","
        "\"printer_ip\":\"%s\","
        "\"printer_port\":%d,"
        "\"wifi_ssid\":\"%s\","
        "\"bridge_mode\":%d,"
        "\"printer_model\":\"%s\","
        "\"paper_present\":%s,"
        "\"query_interval_ms\":%u,"
        "\"tcp_server\":%s"
        "}\n",
        s_current_settings.printer_mac_str,
        esc_ip,
        s_current_settings.printer_port,
        esc_ssid,
        s_current_settings.bridge_mode,
        esc_model,
        s_current_settings.paper_present ? "true" : "false",
        (unsigned int)s_current_settings.query_interval_ms,
        s_current_settings.tcp_server_enabled ? "true" : "false");
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, buf, n);
    return ESP_OK;
}

// ─── Minimal JSON field readers (flat object, as sent by the web UI) ──

// Locate "key": and return a pointer to the value (whitespace skipped).
static const char *json_find(const char *json, const char *key) {
    char pat[40];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    size_t plen = strlen(pat);
    for (const char *p = strstr(json, pat); p; p = strstr(p + 1, pat)) {
        const char *q = p + plen;
        while (*q == ' ' || *q == '\t' || *q == '\r' || *q == '\n') q++;
        if (*q != ':') continue;   // matched inside a value, keep looking
        q++;
        while (*q == ' ' || *q == '\t' || *q == '\r' || *q == '\n') q++;
        return q;
    }
    return NULL;
}

static int hexval(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

#define JSON_MISSING  (-1)   // key absent or not a string
#define JSON_INVALID  (-2)   // malformed or longer than the output buffer

// Read a string value, decoding JSON escapes (\" \\ \/ \b \f \n \r \t \uXXXX)
// so e.g. a WiFi password containing a backslash or quote is stored as typed.
// Returns the length, JSON_MISSING or JSON_INVALID.
static int json_get_str(const char *json, const char *key, char *out, size_t outlen) {
    const char *v = json_find(json, key);
    if (!v || *v != '"') return JSON_MISSING;
    v++;
    size_t j = 0;
    while (*v && *v != '"') {
        char tmp[3];
        size_t n = 1;
        char c = *v++;
        if (c == '\\') {
            char e = *v++;
            switch (e) {
            case '"':  c = '"';  break;
            case '\\': c = '\\'; break;
            case '/':  c = '/';  break;
            case 'b':  c = '\b'; break;
            case 'f':  c = '\f'; break;
            case 'n':  c = '\n'; break;
            case 'r':  c = '\r'; break;
            case 't':  c = '\t'; break;
            case 'u': {
                unsigned cp = 0;
                for (int k = 0; k < 4; k++) {
                    int h = hexval(v[k]);
                    if (h < 0) return JSON_INVALID;
                    cp = (cp << 4) | (unsigned)h;
                }
                v += 4;
                if (cp >= 0xD800 && cp <= 0xDFFF) return JSON_INVALID;  // no surrogates
                if (cp < 0x80) {
                    c = (char)cp;
                } else if (cp < 0x800) {
                    tmp[0] = (char)(0xC0 | (cp >> 6));
                    tmp[1] = (char)(0x80 | (cp & 0x3F));
                    n = 2;
                } else {
                    tmp[0] = (char)(0xE0 | (cp >> 12));
                    tmp[1] = (char)(0x80 | ((cp >> 6) & 0x3F));
                    tmp[2] = (char)(0x80 | (cp & 0x3F));
                    n = 3;
                }
                break;
            }
            default:
                return JSON_INVALID;
            }
        }
        if (j + n >= outlen) return JSON_INVALID;
        if (n == 1) out[j++] = c;
        else for (size_t k = 0; k < n; k++) out[j++] = tmp[k];
    }
    if (*v != '"') return JSON_INVALID;   // unterminated
    out[j] = 0;
    return (int)j;
}

static bool json_get_int(const char *json, const char *key, long *out) {
    const char *v = json_find(json, key);
    if (!v) return false;
    char *end;
    long x = strtol(v, &end, 10);
    if (end == v) return false;
    *out = x;
    return true;
}

static bool json_get_bool(const char *json, const char *key, bool *out) {
    const char *v = json_find(json, key);
    if (!v) return false;
    if (strncmp(v, "true", 4) == 0 || *v == '1')  { *out = true;  return true; }
    if (strncmp(v, "false", 5) == 0 || *v == '0') { *out = false; return true; }
    return false;
}

static esp_err_t api_settings_put_handler(httpd_req_t *req) {
    REQUIRE_AUTH(req);
    // Handlers run one at a time on the httpd task, so a static buffer is
    // safe and keeps it off the task stack.
    static char content[1024];

    int total = req->content_len;
    if (total <= 0) return json_error(req, "no data");
    if (total >= (int)sizeof(content)) return json_error(req, "request too large");
    int got = 0;
    while (got < total) {
        int r = httpd_req_recv(req, content + got, total - got);
        if (r == HTTPD_SOCK_ERR_TIMEOUT) continue;
        if (r <= 0) return json_error(req, "receive failed");
        got += r;
    }
    content[got] = 0;

    // Start from what is in NVS now, not the boot-time copy, so saving the
    // form doesn't write back a printer IP that has since been rediscovered.
    load_settings();
    settings_t old = s_current_settings;
    settings_t new = s_current_settings;
    char str[72];
    int n;
    long num;
    bool flag;

    // Empty strings mean "keep current" for MAC, IP, SSID and password.
    n = json_get_str(content, "printer_mac", str, sizeof(str));
    if (n == JSON_INVALID) return json_error(req, "invalid printer_mac");
    if (n > 0) {
        if (!settings_str_to_mac(str, new.printer_mac)) return json_error(req, "invalid printer_mac");
        settings_mac_to_str(new.printer_mac, new.printer_mac_str, sizeof(new.printer_mac_str));
    }

    n = json_get_str(content, "printer_ip", str, sizeof(str));
    if (n == JSON_INVALID) return json_error(req, "invalid printer_ip");
    if (n > 0) {
        struct in_addr a;
        if (inet_pton(AF_INET, str, &a) != 1) return json_error(req, "invalid printer_ip");
        strncpy(new.printer_ip, str, sizeof(new.printer_ip) - 1);
        new.printer_ip[sizeof(new.printer_ip) - 1] = 0;
    }

    if (json_get_int(content, "printer_port", &num)) {
        if (num < 1 || num > 65535) return json_error(req, "invalid printer_port");
        new.printer_port = (uint16_t)num;
    }

    n = json_get_str(content, "wifi_ssid", str, sizeof(str));
    if (n == JSON_INVALID || n >= (int)sizeof(new.wifi_ssid)) return json_error(req, "wifi_ssid too long (max 31)");
    if (n > 0) memcpy(new.wifi_ssid, str, n + 1);

    n = json_get_str(content, "wifi_pass", str, sizeof(str));
    if (n == JSON_INVALID || n >= (int)sizeof(new.wifi_pass)) return json_error(req, "wifi_pass too long (max 63)");
    if (n > 0 && n < 8) return json_error(req, "wifi_pass must be at least 8 characters");
    if (n > 0) memcpy(new.wifi_pass, str, n + 1);

    if (json_get_int(content, "bridge_mode", &num)) {
        if (num < 0 || num > 1) return json_error(req, "invalid bridge_mode");
        new.bridge_mode = (uint8_t)num;
    }

    // Model: present-but-empty clears it back to the default.
    n = json_get_str(content, "printer_model", str, sizeof(str));
    if (n == JSON_INVALID || n >= (int)sizeof(new.printer_model)) return json_error(req, "printer_model too long (max 31)");
    if (n >= 0) memcpy(new.printer_model, str, n + 1);

    if (json_get_bool(content, "paper_present", &flag)) new.paper_present = flag;

    if (json_get_bool(content, "tcp_server", &flag)) new.tcp_server_enabled = flag;

    if (json_get_int(content, "query_interval_ms", &num)) {
        if (num < 100) num = 100;      // min 100 ms
        if (num > 60000) num = 60000;  // max 60 s
        new.query_interval_ms = (uint32_t)num;
    }

    settings_save(&new);
    s_current_settings = new;

    /* Apply bridge settings immediately. */
    star_bridge_set_mode(
        new.bridge_mode == SETTINGS_BRIDGE_MODE_GENERIC ? GENERIC_MODE : STARLINE_MODE);
    star_bridge_set_printer_model(
        new.printer_model[0] ? new.printer_model : STAR_DEFAULT_PRINTER_MODEL);
    star_bridge_set_paper_present(new.paper_present);
    star_bridge_set_query_interval_ms(new.query_interval_ms);

    ESP_LOGI(TAG, "Settings updated: mac=%s ip=%s:%d mode=%s model=\"%s\" paper=%s interval=%u ms",
             new.printer_mac_str, new.printer_ip, new.printer_port,
             new.bridge_mode == SETTINGS_BRIDGE_MODE_GENERIC ? "GENERIC" : "STAR",
             new.printer_model[0] ? new.printer_model : "(default)",
             new.paper_present ? "ON" : "OFF", (unsigned int)new.query_interval_ms);

    // WiFi credentials only take effect on (re)start: reboot when they
    // changed, or in setup mode once an SSID is set.
    bool wifi_changed = strcmp(old.wifi_ssid, new.wifi_ssid) != 0 ||
                        strcmp(old.wifi_pass, new.wifi_pass) != 0;
    // The port 9100 server is started at boot, so toggling it needs a restart too.
    bool restart_needed = wifi_changed || (old.tcp_server_enabled != new.tcp_server_enabled);
    bool reboot = wifi_is_setup_mode() ? (new.wifi_ssid[0] != 0) : restart_needed;

    const char *resp = reboot ? "{\"status\":\"ok\",\"reboot\":true}\n"
                              : "{\"status\":\"ok\"}\n";
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, resp, strlen(resp));

    if (reboot) {
        ESP_LOGW(TAG, "Settings need a restart - rebooting to apply");
        vTaskDelay(pdMS_TO_TICKS(500));   // let the response go out
        esp_restart();
    } else {
        // Drop the current session so the next print connects with the new
        // settings.  Don't connect here: that can block the web server for
        // up to ~30 s (MAC scan) and races the BT task for the socket.
        network_printer_close();
    }

    return ESP_OK;
}

// ─── Status / test print / job log ──────────────────────────────────

static esp_err_t api_status_get_handler(httpd_req_t *req) {
    REQUIRE_AUTH(req);
    load_settings();
    char buf[1024];
    size_t pos = 0;
#define OUT(...) do { int n_ = snprintf(buf + pos, sizeof(buf) - pos, __VA_ARGS__); \
                      if (n_ > 0) pos += ((size_t)n_ < sizeof(buf) - pos) ? (size_t)n_ : sizeof(buf) - pos - 1; } while (0)

    OUT("{\"hostname\":\"%s\",\"firmware\":\"%s\",\"uptime_s\":%u,"
        "\"free_heap\":%u,\"min_free_heap\":%u,\"setup_mode\":%s,\"password_set\":%s,",
        wifi_get_hostname(), esp_app_get_description()->version,
        (unsigned)(esp_timer_get_time() / 1000000),
        (unsigned)esp_get_free_heap_size(), (unsigned)esp_get_minimum_free_heap_size(),
        wifi_is_setup_mode() ? "true" : "false",
        settings_admin_is_set() ? "true" : "false");

    // Firmware slots
    const esp_partition_t *run = esp_ota_get_running_partition();
    esp_ota_img_states_t ota_state = ESP_OTA_IMG_UNDEFINED;
    if (run) esp_ota_get_state_partition(run, &ota_state);
    OUT("\"ota\":{\"supported\":%s,\"running\":\"%s\",\"pending_verify\":%s},",
        esp_ota_get_next_update_partition(NULL) ? "true" : "false",
        run ? run->label : "?", ota_state == ESP_OTA_IMG_PENDING_VERIFY ? "true" : "false");

    // WiFi
    char ip[16] = "";
    esp_netif_t *netif = wifi_get_sta_netif();
    esp_netif_ip_info_t ip_info;
    if (netif && esp_netif_get_ip_info(netif, &ip_info) == ESP_OK && ip_info.ip.addr) {
        snprintf(ip, sizeof(ip), IPSTR, IP2STR(&ip_info.ip));
    }
    wifi_ap_record_t ap;
    int rssi = 0;
    if (wifi_is_connected() && esp_wifi_sta_get_ap_info(&ap) == ESP_OK) rssi = ap.rssi;
    char esc_ssid[72];
    json_esc(s_current_settings.wifi_ssid, esc_ssid, sizeof(esc_ssid));
    OUT("\"wifi\":{\"connected\":%s,\"ssid\":\"%s\",\"ip\":\"%s\",\"rssi\":%d},",
        wifi_is_connected() ? "true" : "false", esc_ssid, ip, rssi);

    // Printer
    OUT("\"printer\":{\"ip\":\"%s\",\"port\":%u,\"available\":%s,\"session_open\":%s,"
        "\"mode\":%u},",
        s_current_settings.printer_ip, (unsigned)s_current_settings.printer_port,
        network_printer_available_flag() ? "true" : "false",
        network_printer_is_connected() ? "true" : "false",
        (unsigned)s_current_settings.bridge_mode);

    // Bluetooth
    char client[18] = "";
    const uint8_t *m = bt_spp_get_client_mac();
    if (m) settings_mac_to_str(m, client, sizeof(client));
    OUT("\"bt\":{\"name\":\"%s\",\"ready\":%s,\"connected\":%s,\"client\":\"%s\"},",
        bt_get_printer_name(), bt_spp_is_ready() ? "true" : "false",
        bt_spp_is_connected() ? "true" : "false", client);

    // Phase 2 server
    OUT("\"tcp_server\":{\"enabled\":%s,\"running\":%s,\"port\":%d,\"client\":\"%s\"},",
        s_current_settings.tcp_server_enabled ? "true" : "false",
        tcp_server_running() ? "true" : "false", TCP_SERVER_PORT, tcp_server_client());

    // Last status reply sent to a client
    uint8_t asb[9];
    uint32_t age;
    if (job_log_last_status(asb, &age)) {
        char text[128];
        job_log_describe_asb(asb, text, sizeof(text));
        OUT("\"last_status\":{\"age_s\":%u,\"text\":\"%s\",\"error\":%s,"
            "\"raw\":\"%02X %02X %02X %02X %02X %02X %02X %02X %02X\"}}\n",
            (unsigned)age, text, job_log_asb_has_error(asb) ? "true" : "false",
            asb[0], asb[1], asb[2], asb[3], asb[4], asb[5], asb[6], asb[7], asb[8]);
    } else {
        OUT("\"last_status\":null}\n");
    }
#undef OUT
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, buf, pos);
    return ESP_OK;
}

static esp_err_t api_test_print_post_handler(httpd_req_t *req) {
    REQUIRE_AUTH(req);
    int rc = network_printer_test_print();
    if (rc == -1) return json_error(req, "printer offline");
    if (rc != 0) return json_error(req, "sending to the printer failed");
    const char *resp = "{\"status\":\"ok\"}\n";
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, resp, strlen(resp));
    return ESP_OK;
}

static esp_err_t api_jobs_get_handler(httpd_req_t *req) {
    REQUIRE_AUTH(req);
    const size_t size = 6144;
    char *buf = malloc(size);
    if (!buf) return json_error(req, "out of memory");
    int n = job_log_jobs_json(buf, size);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, buf, n);
    free(buf);
    return ESP_OK;
}

// Raw bytes the client sent for the last logged job (first 8 KB).
static esp_err_t api_capture_get_handler(httpd_req_t *req) {
    REQUIRE_AUTH(req);
    size_t len;
    uint8_t *data = job_log_capture_copy(&len);
    if (!data) {
        httpd_resp_set_status(req, "404 Not Found");
        return json_error(req, "no capture yet");
    }
    httpd_resp_set_type(req, "application/octet-stream");
    httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=\"last-job.bin\"");
    httpd_resp_send(req, (const char *)data, len);
    free(data);
    return ESP_OK;
}

// Set / change / remove the admin password.  Body: {"password":"..."};
// an empty password removes it.
static esp_err_t api_password_post_handler(httpd_req_t *req) {
    REQUIRE_AUTH(req);
    char content[256];
    int total = req->content_len;
    if (total <= 0 || total >= (int)sizeof(content)) return json_error(req, "invalid request");
    int got = 0;
    while (got < total) {
        int r = httpd_req_recv(req, content + got, total - got);
        if (r == HTTPD_SOCK_ERR_TIMEOUT) continue;
        if (r <= 0) return json_error(req, "receive failed");
        got += r;
    }
    content[got] = 0;

    char pw[72];
    int n = json_get_str(content, "password", pw, sizeof(pw));
    memset(content, 0, sizeof(content));
    if (n < 0 || n > 63) return json_error(req, "invalid password");
    if (n > 0 && n < 8) return json_error(req, "password must be at least 8 characters");
    bool ok = settings_admin_set(pw);
    memset(pw, 0, sizeof(pw));
    if (!ok) return json_error(req, "could not save password");

    const char *resp = "{\"status\":\"ok\"}\n";
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, resp, strlen(resp));
    return ESP_OK;
}

// Firmware update: the body is the raw .bin (build/star_tsp_bridge.bin).
// Written to the inactive OTA slot; the new firmware boots after a restart
// and must confirm itself (ota_confirm in main.c) or the bootloader rolls
// back to the current one on the next reset.
static esp_err_t api_ota_post_handler(httpd_req_t *req) {
    REQUIRE_AUTH(req);
    const esp_partition_t *part = esp_ota_get_next_update_partition(NULL);
    if (!part) return json_error(req, "no OTA partition - flash the OTA partition table over USB once");
    int total = req->content_len;
    if (total <= 0) return json_error(req, "empty upload");
    if ((size_t)total > part->size) return json_error(req, "firmware too large for the OTA slot");

    esp_ota_handle_t h;
    esp_err_t err = esp_ota_begin(part, OTA_WITH_SEQUENTIAL_WRITES, &h);
    if (err != ESP_OK) return json_error(req, "could not start update");
    ESP_LOGI(TAG, "OTA: receiving %d bytes into %s", total, part->label);

    static uint8_t chunk[4096];   // httpd handlers run one at a time
    int got = 0, timeouts = 0;
    bool first = true;
    while (got < total) {
        int want = total - got;
        if (want > (int)sizeof(chunk)) want = sizeof(chunk);
        int r = httpd_req_recv(req, (char *)chunk, want);
        if (r == HTTPD_SOCK_ERR_TIMEOUT && ++timeouts < 5) continue;
        if (r <= 0) {
            esp_ota_abort(h);
            return json_error(req, "upload interrupted");
        }
        timeouts = 0;
        if (first) {
            first = false;
            if (chunk[0] != 0xE9) {   // ESP image magic byte
                esp_ota_abort(h);
                return json_error(req, "not an ESP32 firmware image (.bin)");
            }
        }
        if (esp_ota_write(h, chunk, r) != ESP_OK) {
            esp_ota_abort(h);
            return json_error(req, "flash write failed");
        }
        got += r;
    }

    err = esp_ota_end(h);   // verifies the image (header, chip, checksum)
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "OTA: image invalid: %s", esp_err_to_name(err));
        return json_error(req, err == ESP_ERR_OTA_VALIDATE_FAILED
                               ? "firmware image failed verification" : "could not finish update");
    }
    if (esp_ota_set_boot_partition(part) != ESP_OK) {
        return json_error(req, "could not select the new firmware");
    }

    ESP_LOGW(TAG, "OTA: update written to %s - rebooting", part->label);
    const char *resp = "{\"status\":\"ok\",\"reboot\":true}\n";
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, resp, strlen(resp));
    vTaskDelay(pdMS_TO_TICKS(500));
    esp_restart();
    return ESP_OK;
}

static esp_err_t api_scan_post_handler(httpd_req_t *req) {
    REQUIRE_AUTH(req);
    start_scan();
    char resp[] = "{\"status\":\"started\"}\n";
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, resp, strlen(resp));
    return ESP_OK;
}

static esp_err_t api_reset_post_handler(httpd_req_t *req) {
    REQUIRE_AUTH(req);
    settings_reset(NULL);
    network_printer_close();
    ESP_LOGW(TAG, "Factory reset — rebooting");
    char resp[] = "{\"status\":\"ok\",\"reboot\":true}\n";
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, resp, strlen(resp));
    vTaskDelay(pdMS_TO_TICKS(500));
    esp_restart();
    return ESP_OK;
}

static esp_err_t api_scan_get_handler(httpd_req_t *req) {
    REQUIRE_AUTH(req);
    char buf[2048];
    int pos = 0;
    pos += snprintf(buf + pos, sizeof(buf) - pos,
        "{\"scanning\":%s,\"results\":[", s_scanning ? "true" : "false");
    for (int i = 0; i < s_scan_count && pos < (int)sizeof(buf) - 128; i++) {
        if (i > 0) pos += snprintf(buf + pos, sizeof(buf) - pos, ",");
        pos += snprintf(buf + pos, sizeof(buf) - pos,
            "{\"ip\":\"%s\",\"mac\":\"%s\",\"port\":%d}",
            s_scan_results[i].ip,
            s_scan_results[i].mac_str[0] ? s_scan_results[i].mac_str : "xx:xx:xx:xx:xx:xx",
            s_scan_results[i].port);
    }
    pos += snprintf(buf + pos, sizeof(buf) - pos, "]}\n");

    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, buf, pos);
    return ESP_OK;
}

// ─── HTML page ──────────────────────────────────────────────────────

static const char s_index_html[] =
"<!DOCTYPE html>"
"<html lang='en'>"
"<head>"
"<meta charset='UTF-8'>"
"<meta name='viewport' content='width=device-width,initial-scale=1'>"
"<title>Star TSP Bridge</title>"
"<style>"
"*{box-sizing:border-box;margin:0;padding:0}"
"body{font-family:-apple-system,system-ui,Segoe UI,Roboto,Helvetica,Arial,sans-serif;background:#f5f5f5;color:#333;padding:20px;max-width:680px;margin:0 auto}"
"h1{font-size:1.4rem;margin-bottom:4px;color:#1a1a1a}"
"p.sub{color:#666;font-size:.85rem;margin-bottom:20px}"
".card{background:#fff;border-radius:10px;padding:20px;margin-bottom:16px;box-shadow:0 1px 3px rgba(0,0,0,.12)}"
"label{font-size:.85rem;font-weight:600;display:block;margin-bottom:4px;color:#444}"
"input[type=text],input[type=number],input[type=password]{width:100%;padding:10px 12px;border:1px solid #ccc;border-radius:6px;font-size:.95rem;margin-bottom:12px}"
"input:focus{outline:0;border-color:#2563eb;box-shadow:0 0 0 2px rgba(37,99,235,.15)}"
".btn{display:inline-block;padding:10px 20px;border-radius:6px;border:0;font-size:.9rem;font-weight:600;cursor:pointer;text-decoration:none}"
".btn-primary{background:#2563eb;color:#fff}"
".btn-primary:hover{background:#1d4ed8}"
".btn-secondary{background:#e5e7eb;color:#333}"
".btn-secondary:hover{background:#d1d5db}"
".btn:disabled{opacity:.5;cursor:not-allowed}"
".btn-group{display:flex;gap:8px;flex-wrap:wrap;margin-top:12px}"
".status{font-size:.8rem;padding:8px 12px;border-radius:6px;margin-top:12px;display:none}"
".status.info{display:block;background:#dbeafe;color:#1e40af}"
".status.ok{display:block;background:#d1fae5;color:#065f46}"
".status.err{display:block;background:#fee2e2;color:#991b1b}"
".scan-item{padding:8px 12px;border-bottom:1px solid #f0f0f0;cursor:pointer;display:flex;justify-content:space-between;align-items:center}"
".scan-item:hover{background:#f0f4fe}"
".scan-item:last-child{border:0}"
".scan-item .ip{font-weight:600;font-size:.9rem}"
".scan-item .mac{color:#666;font-size:.78rem;font-family:monospace}"
".scan-item .port{color:#999;font-size:.78rem}"
".scan-item .selected{color:#2563eb;font-weight:700}"
"#scanResults{max-height:280px;overflow-y:auto;border:1px solid #e5e7eb;border-radius:6px;margin-bottom:12px;display:none}"
".restart-note{font-size:.75rem;color:#888;margin-top:8px}"
".btn-warning{background:#f59e0b;color:#fff}"
".btn-warning:hover{background:#d97706}"
"select{width:100%;padding:10px 12px;border:1px solid #ccc;border-radius:6px;font-size:.95rem;margin-bottom:12px;background:#fff}"
".check{display:flex;align-items:center;gap:8px;margin-bottom:12px;font-size:.9rem}"
"h2{font-size:1.05rem;margin-bottom:12px}"
".kv{display:grid;grid-template-columns:max-content 1fr;gap:4px 14px;font-size:.88rem}"
".kv dt{color:#666}.kv dd{margin:0}"
".dot{display:inline-block;width:9px;height:9px;border-radius:50%;margin-right:6px;background:#9ca3af}"
".dot.ok{background:#10b981}.dot.bad{background:#ef4444}.dot.warn{background:#f59e0b}"
"table{width:100%;border-collapse:collapse;font-size:.8rem}"
"th,td{text-align:left;padding:6px 4px;border-bottom:1px solid #f0f0f0;vertical-align:top}"
"th{color:#666;font-weight:600}"
".r-ok{color:#065f46}.r-bad{color:#991b1b}.r-warn{color:#92400e}"
".muted{color:#888;font-size:.8rem}"
"</style>"
"</head>"
"<body>"
"<h1>Star TSP Bridge</h1>"
"<p class='sub' id='sub'>ESP32 BT-to-WiFi Printer Bridge</p>"

"<div class='card'>"
"<h2>Status</h2>"
"<dl class='kv' id='status'><dt>Loading...</dt><dd></dd></dl>"
"<div class='btn-group'>"
"<button class='btn btn-primary' id='testBtn' onclick='testPrint()'>Print test page</button>"
"</div>"
"<div id='testStatus' class='status'></div>"
"</div>"

"<div class='card'>"
"<h2>Recent print jobs</h2>"
"<div id='jobs' class='muted'>Loading...</div>"
"<p class='muted' id='jobFoot' style='margin-top:8px'></p>"
"</div>"

"<div class='card'>"
"<h2>Printer Settings</h2>"
"<label for='mac'>Printer MAC</label>"
"<input type='text' id='mac' placeholder='00:11:62:XX:XX:XX'>"
"<label for='ip'>Cached IP <span style='font-weight:400;color:#888'>(auto-updated)</span></label>"
"<input type='text' id='ip' placeholder='192.168.1.100'>"
"<label for='port'>Port</label>"
"<input type='number' id='port' placeholder='9100'>"
"<label for='ssid'>WiFi SSID <span style='font-weight:400;color:#888'>(optional)</span></label>"
"<input type='text' id='ssid' placeholder='Leave blank to keep current'>"
"<label for='pass'>WiFi Password <span style='font-weight:400;color:#888'>(optional)</span></label>"
"<input type='password' id='pass' placeholder='Leave blank to keep current'>"
"<div class='btn-group'>"
"<button class='btn btn-primary' onclick='saveSettings()'>Save</button>"
"<button class='btn btn-secondary' onclick='loadSettings()'>Refresh</button>"
"</div>"
"<div id='saveStatus' class='status'></div>"
"</div>"

"<div class='card'>"
"<h2>Printer Type</h2>"
"<label for='mode'>Bridge mode</label>"
"<select id='mode' onchange='modeChanged()'>"
"<option value='0'>Star printer (passthrough)</option>"
"<option value='1'>Generic ESC/POS printer: Epson TM, Xprinter... (translate)</option>"
"</select>"
"<div id='genericOpts'>"
"<label for='model'>Model name reported to the tablet</label>"
"<input type='text' id='model' maxlength='31' placeholder='XP-58'>"
"<label class='check'><input type='checkbox' id='paper'> Report paper present</label>"
"<label for='interval'>Min. ms between status queries</label>"
"<input type='number' id='interval' min='100' max='60000' placeholder='500'>"
"</div>"
"<label class='check'><input type='checkbox' id='tcpsrv'> Also act as a WiFi Star printer (TCP port 9100, beta)</label>"
"<p class='muted' style='margin:-6px 0 12px'>For apps that print to a Star printer over WiFi: enter the bridge's IP "
"address in the app. Changing this restarts the bridge.</p>"
"<div class='btn-group'>"
"<button class='btn btn-primary' onclick='saveSettings()'>Save</button>"
"</div>"
"<div id='modeStatus' class='status'></div>"
"</div>"

"<div class='card'>"
"<h2>Discover Printers</h2>"
"<p style='font-size:.85rem;color:#666;margin-bottom:10px'>Scans the local network for printers on port 9100. Click a row to select it.</p>"
"<div id='scanResults'></div>"
"<div class='btn-group'>"
"<button class='btn btn-primary' id='scanBtn' onclick='startScan()'>Scan Network</button>"
"</div>"
"<div id='scanStatus' class='status'></div>"
"</div>"

"<div class='card'>"
"<h2>Firmware</h2>"
"<p class='muted' id='fwInfo' style='margin-bottom:10px'></p>"
"<input type='file' id='fwFile' accept='.bin' style='margin-bottom:12px'>"
"<div class='btn-group'>"
"<button class='btn btn-primary' id='fwBtn' onclick='uploadFw()'>Upload and install</button>"
"</div>"
"<div id='fwStatus' class='status'></div>"
"<p class='restart-note'>Use build/star_tsp_bridge.bin. The bridge restarts into the new firmware; "
"if it fails to start properly it goes back to the current one automatically.</p>"
"</div>"

"<div class='card'>"
"<h2>Security</h2>"
"<p class='muted' id='pwState' style='margin-bottom:10px'></p>"
"<label for='newpw'>New admin password <span style='font-weight:400;color:#888'>(8-63 characters)</span></label>"
"<input type='password' id='newpw' autocomplete='new-password'>"
"<label for='newpw2'>Repeat password</label>"
"<input type='password' id='newpw2' autocomplete='new-password'>"
"<div class='btn-group'>"
"<button class='btn btn-primary' onclick='setPassword(false)'>Set password</button>"
"<button class='btn btn-secondary' id='rmPw' onclick='setPassword(true)'>Remove password</button>"
"</div>"
"<div id='pwStatus' class='status'></div>"
"<p class='restart-note'>Forgot the password? Hold the setup button while powering on to start setup mode "
"(no password needed there), then use Reset Settings.</p>"
"</div>"

"<div class='card'>"
"<h2>Bridge Info</h2>"
"<div id='bridgeInfo' style='font-size:.85rem;color:#555'></div>"
"<div class='btn-group' style='margin-top:10px'>"
"<button class='btn btn-warning' onclick='if(confirm(\"This will erase all settings and reboot.\"))resetSettings()'>Reset Settings</button>"
"</div>"
"</div>"

"<script>"
"async function api(url,opts){"
"try{const r=await fetch(url,opts);return await r.json()}"
"catch(e){return{error:e.message}}}"

"async function loadSettings(){"
"const d=await api('/api/settings');"
"if(d.printer_mac)document.getElementById('mac').value=d.printer_mac;"
"if(d.printer_ip)document.getElementById('ip').value=d.printer_ip;"
"if(d.printer_port)document.getElementById('port').value=d.printer_port;"
"if(d.wifi_ssid)document.getElementById('ssid').value=d.wifi_ssid;"
"document.getElementById('pass').value='';"
"document.getElementById('mode').value=String(d.bridge_mode||0);"
"document.getElementById('model').value=d.printer_model||'';"
"document.getElementById('paper').checked=!!d.paper_present;"
"document.getElementById('interval').value=d.query_interval_ms||500;"
"document.getElementById('tcpsrv').checked=!!d.tcp_server;"
"modeChanged();"
"}"
"function modeChanged(){"
"document.getElementById('genericOpts').style.display="
"document.getElementById('mode').value==='1'?'block':'none';"
"}"

"async function saveSettings(){"
"const sts=[document.getElementById('saveStatus'),document.getElementById('modeStatus')];"
"const show=(c,t)=>sts.forEach(s=>{s.className='status '+c;s.textContent=t;s.style.display=''});"
"show('info','Saving...');"
"const v=id=>document.getElementById(id).value;"
"const body=JSON.stringify({"
"printer_mac:v('mac'),"
"printer_ip:v('ip'),"
"printer_port:parseInt(v('port'))||9100,"
"wifi_ssid:v('ssid'),"
"wifi_pass:v('pass'),"
"bridge_mode:parseInt(v('mode'))||0,"
"printer_model:v('model'),"
"paper_present:document.getElementById('paper').checked,"
"query_interval_ms:parseInt(v('interval'))||500,"
"tcp_server:document.getElementById('tcpsrv').checked"
"});"
"const d=await api('/api/settings',{method:'PUT',body});"
"if(d.status==='ok'){"
"show('ok',d.reboot?'Saved. Restarting the bridge to apply...':'Saved.');"
"if(!d.reboot)setTimeout(()=>sts.forEach(s=>s.style.display='none'),3000);"
"loadInfo()}"
"else{show('err','Error: '+(d.error||'unknown'))}"
"}"

"async function resetSettings(){"
"const d=await api('/api/reset',{method:'POST'});"
"alert(d.reboot?'Rebooting...':'Error: '+(d.error||'unknown'));"
"}"
"async function startScan(){"
"const btn=document.getElementById('scanBtn');"
"const st=document.getElementById('scanStatus');"
"const sr=document.getElementById('scanResults');"
"btn.disabled=true;st.className='status info';st.textContent='Scanning...';"
"await api('/api/scan',{method:'POST'});"

"const poll=setInterval(async()=>{"
"const d=await api('/api/scan');"
"sr.style.display='block';"
"sr.innerHTML='';"
"if(!d.results||!d.results.length){"
"sr.innerHTML='<div style=\"padding:12px;color:#999;font-size:.85rem\">No printers found</div>';"
"}else{"
"d.results.forEach(r=>{"
"const div=document.createElement('div');"
"div.className='scan-item';"
"const macDisplay=r.mac&&r.mac!=='xx:xx:xx:xx:xx:xx'?r.mac:'<em style=\"color:#999\">unknown</em>';"
"div.innerHTML='<span><span class=\"ip\">'+r.ip+'</span><br><span class=\"mac\">'+macDisplay+'</span></span><span class=\"port\">:'+r.port+'</span>';"
"div.onclick=function(){"
"document.getElementById('mac').value=r.mac;"
"document.getElementById('ip').value=r.ip;"
"document.getElementById('port').value=r.port;"
"sr.querySelectorAll('.scan-item').forEach(e=>e.classList.remove('selected'));"
"div.classList.add('selected')"
"};"
"sr.appendChild(div)"
"})"
"}"
"if(!d.scanning){"
"clearInterval(poll);"
"btn.disabled=false;"
"const n=d.results?d.results.length:0;"
"st.className='status '+(n?'ok':'info');"
"st.textContent=n+' printer'+(n!==1?'s':'')+' found';"
"setTimeout(()=>st.style.display='none',5000)"
"}"
"},800)"
"}"

"async function loadInfo(){"
"const div=document.getElementById('bridgeInfo');"
"const d=await api('/api/settings');"
"const lines=[];"
"if(d.printer_mac)lines.push('Printer MAC: '+d.printer_mac);"
"lines.push('Printer IP: '+(d.printer_ip||'(not set)')+':'+d.printer_port);"
"lines.push('Mode: '+(d.bridge_mode==1?'Generic ESC/POS':'Star'));"
"div.textContent='';"
"lines.forEach(t=>{const p=document.createElement('div');p.textContent=t;div.appendChild(p)});"
"}"

"const esc=s=>String(s).replace(/[&<>\"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','\"':'&quot;',\"'\":'&#39;'}[c]));"
"function dot(c){return '<span class=\"dot '+c+'\"></span>'}"
"function ago(s){if(s<60)return s+' s';if(s<3600)return Math.floor(s/60)+' min';return Math.floor(s/3600)+' h '+Math.floor(s%3600/60)+' min'}"

"async function loadStatus(){"
"const d=await api('/api/status');if(d.error)return;"
"document.getElementById('sub').textContent=d.hostname+' \u00b7 firmware '+d.firmware;"
"const p=d.printer,w=d.wifi,b=d.bt,ls=d.last_status;"
"const rows=["
"['Printer',dot(p.available?'ok':'bad')+(p.available?'reachable':'not reachable')+' \u00b7 '+esc(p.ip||'(not set)')+':'+p.port+(p.session_open?' \u00b7 printing':'')],"
"['Mode',p.mode==1?'Generic ESC/POS':'Star'],"
"['Last status',ls?dot(ls.error?'bad':'ok')+esc(ls.text)+' <span class=\"muted\">('+ago(ls.age_s)+' ago)</span>':'<span class=\"muted\">none yet</span>'],"
"['Bluetooth',dot(b.connected?'ok':(b.ready?'warn':'bad'))+(b.connected?'connected '+esc(b.client):(b.ready?'waiting for tablet':'starting'))+' \u00b7 '+esc(b.name)],"
"['WiFi printer',!d.tcp_server.enabled?'<span class=\"muted\">off</span>':(d.tcp_server.running?dot(d.tcp_server.client?'ok':'warn')+'port '+d.tcp_server.port+(d.tcp_server.client?' \u00b7 client '+esc(d.tcp_server.client):' \u00b7 waiting for app'):dot('bad')+'not running')],"
"['WiFi',d.setup_mode?'setup mode (access point)':dot(w.connected?'ok':'bad')+(w.connected?esc(w.ssid)+' \u00b7 '+w.ip+' \u00b7 '+w.rssi+' dBm':'not connected')],"
"['Uptime',ago(d.uptime_s)+' \u00b7 free RAM '+Math.round(d.free_heap/1024)+' KB']"
"];"
"if(!d.password_set&&!d.setup_mode)rows.push(['Security',dot('warn')+'no admin password \u2014 anyone on this network can change settings']);"
"document.getElementById('pwState').textContent=d.password_set?'An admin password is set. The browser asks for it when you open this page (any user name).':'No admin password is set.';"
"document.getElementById('rmPw').style.display=d.password_set?'':'none';"
"document.getElementById('fwInfo').textContent=d.ota.supported?"
"'Running '+d.firmware+' from slot '+d.ota.running+(d.ota.pending_verify?' (new, confirming...)':''):"
"'Updates over WiFi need the OTA partition table: flash once over USB with idf.py flash.';"
"document.getElementById('fwBtn').disabled=!d.ota.supported;"
"document.getElementById('status').innerHTML=rows.map(r=>'<dt>'+r[0]+'</dt><dd>'+r[1]+'</dd>').join('');"
"}"

"async function loadJobs(){"
"const d=await api('/api/jobs');if(d.error)return;"
"const el=document.getElementById('jobs');"
"if(!d.jobs.length){el.innerHTML='No print jobs since the bridge started.';}"
"else{"
"const now=Date.now();"
"const cls=r=>r==='printed'?'r-ok':(r.indexOf('sent')===0?'r-warn':'r-bad');"
"el.innerHTML='<table><tr><th>Time</th><th>From</th><th>Size</th><th>Result</th></tr>'+"
"d.jobs.map(j=>{const t=new Date(now-(d.uptime_s-j.start_s)*1000);"
"return '<tr><td>'+t.toLocaleTimeString()+'</td><td>'+esc(j.source)+' '+esc(j.client)+'</td>'+"
"'<td>'+(j.fwd/1024).toFixed(1)+' KB</td>'+"
"'<td class=\"'+cls(j.result)+'\">'+esc(j.result)+(j.status!=='-'&&j.status!=='ok'?' \u00b7 '+esc(j.status):'')+'</td></tr>'}).join('')+'</table>';"
"}"
"document.getElementById('jobFoot').innerHTML=d.total_jobs+' jobs, '+d.polls+' status polls since start'+"
"(d.capture_bytes?' \u00b7 <a href=\"/api/capture\">download raw data of last job</a> ('+(d.capture_bytes/1024).toFixed(1)+' KB)':'');"
"}"

"function uploadFw(){"
"const f=document.getElementById('fwFile').files[0],st=document.getElementById('fwStatus'),btn=document.getElementById('fwBtn');"
"const show=(c,t)=>{st.className='status '+c;st.textContent=t;st.style.display=''};"
"if(!f)return show('err','Choose a .bin file first.');"
"if(!confirm('Install '+f.name+' ('+Math.round(f.size/1024)+' KB)? The bridge will restart.'))return;"
"btn.disabled=true;"
"const x=new XMLHttpRequest();"
"x.open('POST','/api/ota');"
"x.upload.onprogress=e=>{if(e.lengthComputable)show('info','Uploading... '+Math.round(e.loaded*100/e.total)+'%')};"
"x.onload=()=>{let d={};try{d=JSON.parse(x.responseText)}catch(e){}"
"if(d.status==='ok'){show('ok','Installed. Restarting - this page reloads in 20 s.');setTimeout(()=>location.reload(),20000)}"
"else{btn.disabled=false;show('err','Update failed: '+(d.error||('HTTP '+x.status)))}};"
"x.onerror=()=>{btn.disabled=false;show('err','Upload failed (connection lost).')};"
"show('info','Uploading... 0%');x.send(f);"
"}"

"async function setPassword(remove){"
"const st=document.getElementById('pwStatus');"
"const a=document.getElementById('newpw'),b=document.getElementById('newpw2');"
"const show=(c,t)=>{st.className='status '+c;st.textContent=t;st.style.display=''};"
"if(remove){if(!confirm('Remove the admin password?'))return;}"
"else{if(a.value.length<8)return show('err','Password must be at least 8 characters.');"
"if(a.value!==b.value)return show('err','The passwords do not match.');}"
"const d=await api('/api/password',{method:'POST',body:JSON.stringify({password:remove?'':a.value})});"
"a.value='';b.value='';"
"if(d.status==='ok'){show('ok',remove?'Password removed.':'Password set. Reload the page and sign in with it (any user name).');loadStatus();}"
"else show('err','Error: '+(d.error||'unknown'));"
"}"

"async function testPrint(){"
"const btn=document.getElementById('testBtn'),st=document.getElementById('testStatus');"
"btn.disabled=true;st.className='status info';st.textContent='Sending test page...';st.style.display='';"
"const d=await api('/api/test_print',{method:'POST'});"
"btn.disabled=false;"
"if(d.status==='ok'){st.className='status ok';st.textContent='Test page sent to the printer.'}"
"else{st.className='status err';st.textContent='Test print failed: '+(d.error||'unknown')}"
"setTimeout(()=>st.style.display='none',6000);"
"}"

"loadSettings();loadInfo();loadStatus();loadJobs();"
"setInterval(()=>{loadStatus();loadJobs()},3000);"
"</script>"
"</body></html>";

static esp_err_t index_handler(httpd_req_t *req) {
    REQUIRE_AUTH(req);
    httpd_resp_set_type(req, "text/html");
    httpd_resp_send(req, s_index_html, strlen(s_index_html));
    return ESP_OK;
}

// ─── URI registrations ──────────────────────────────────────────────

static const httpd_uri_t uri_index = {
    .uri = "/",
    .method = HTTP_GET,
    .handler = index_handler,
};

static const httpd_uri_t uri_settings_get = {
    .uri = "/api/settings",
    .method = HTTP_GET,
    .handler = api_settings_get_handler,
};

static const httpd_uri_t uri_settings_put = {
    .uri = "/api/settings",
    .method = HTTP_PUT,
    .handler = api_settings_put_handler,
};

static const httpd_uri_t uri_scan_post = {
    .uri = "/api/scan",
    .method = HTTP_POST,
    .handler = api_scan_post_handler,
};

static const httpd_uri_t uri_scan_get = {
    .uri = "/api/scan",
    .method = HTTP_GET,
    .handler = api_scan_get_handler,
};

static const httpd_uri_t uri_status = {
    .uri = "/api/status", .method = HTTP_GET, .handler = api_status_get_handler,
};
static const httpd_uri_t uri_test_print = {
    .uri = "/api/test_print", .method = HTTP_POST, .handler = api_test_print_post_handler,
};
static const httpd_uri_t uri_jobs = {
    .uri = "/api/jobs", .method = HTTP_GET, .handler = api_jobs_get_handler,
};
static const httpd_uri_t uri_capture = {
    .uri = "/api/capture", .method = HTTP_GET, .handler = api_capture_get_handler,
};

static const httpd_uri_t uri_ota = {
    .uri = "/api/ota", .method = HTTP_POST, .handler = api_ota_post_handler,
};
static const httpd_uri_t uri_password = {
    .uri = "/api/password", .method = HTTP_POST, .handler = api_password_post_handler,
};

static const httpd_uri_t uri_reset = {
    .uri = "/api/reset",
    .method = HTTP_POST,
    .handler = api_reset_post_handler,
};

void http_server_start(void) {
    if (s_server) return;

    load_settings();

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = 80;
    config.lru_purge_enable = true;
    config.max_uri_handlers = 20;
    config.stack_size = 8192;   // status/settings handlers keep ~1-2 KB buffers
    config.max_open_sockets = 4;

    if (httpd_start(&s_server, &config) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start HTTP server");
        return;
    }

    httpd_register_uri_handler(s_server, &uri_index);
    httpd_register_uri_handler(s_server, &uri_settings_get);
    httpd_register_uri_handler(s_server, &uri_settings_put);
    httpd_register_uri_handler(s_server, &uri_scan_post);
    httpd_register_uri_handler(s_server, &uri_scan_get);
    httpd_register_uri_handler(s_server, &uri_reset);
    httpd_register_uri_handler(s_server, &uri_status);
    httpd_register_uri_handler(s_server, &uri_test_print);
    httpd_register_uri_handler(s_server, &uri_jobs);
    httpd_register_uri_handler(s_server, &uri_capture);
    httpd_register_uri_handler(s_server, &uri_password);
    httpd_register_uri_handler(s_server, &uri_ota);

    ESP_LOGI(TAG, "HTTP server started on port 80");
}

void http_server_stop(void) {
    if (s_server) {
        httpd_stop(s_server);
        s_server = NULL;
        ESP_LOGI(TAG, "HTTP server stopped");
    }
}
