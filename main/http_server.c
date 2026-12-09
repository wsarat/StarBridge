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
    s_scanning = true;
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
    xTaskCreate(scan_task, "scan", 4096, NULL, 2, NULL);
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

static esp_err_t api_settings_get_handler(httpd_req_t *req) {
    // Re-read NVS: wifi_client updates the printer IP/MAC when it
    // rediscovers the printer, so the boot-time copy may be stale.
    load_settings();
    char buf[512];
    char esc_ssid[64] = "";
    json_esc(s_current_settings.wifi_ssid, esc_ssid, sizeof(esc_ssid));
    int n = snprintf(buf, sizeof(buf),
        "{"
        "\"printer_mac\":\"%s\","
        "\"printer_ip\":\"%s\","
        "\"printer_port\":%d,"
        "\"wifi_ssid\":\"%s\","
        "\"bridge_mode\":%d,"
        "\"printer_model\":\"%s\","
        "\"paper_present\":%s,"
        "\"query_interval_ms\":%u"
        "}\n",
        s_current_settings.printer_mac_str,
        s_current_settings.printer_ip,
        s_current_settings.printer_port,
        esc_ssid,
        s_current_settings.bridge_mode,
        s_current_settings.printer_model[0] ? s_current_settings.printer_model : "default",
        s_current_settings.paper_present ? "true" : "false",
        (unsigned int)s_current_settings.query_interval_ms);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, buf, n);
    return ESP_OK;
}

static esp_err_t api_settings_put_handler(httpd_req_t *req) {
    char content[384];
    int ret = httpd_req_recv(req, content, sizeof(content) - 1);
    if (ret <= 0) return json_error(req, "no data");
    content[ret] = 0;

    // Start from what is in NVS now, not the boot-time copy, so saving the
    // form doesn't write back a printer IP that has since been rediscovered.
    load_settings();
    settings_t new = s_current_settings;

    // parse printer_mac
    char *mc = strstr(content, "\"printer_mac\"");
    if (mc) {
        char *val = strchr(mc, ':');
        if (val) {
            val++;
            while (*val == ' ' || *val == '\t') val++;
            if (*val == '"') val++;
            char *end = val;
            while (*end && *end != '"') end++;
            if (end > val) {
                char tmp[32];
                int len = (end - val < 31) ? (end - val) : 31;
                memcpy(tmp, val, len);
                tmp[len] = 0;
                if (settings_str_to_mac(tmp, new.printer_mac)) {
                    settings_mac_to_str(new.printer_mac, new.printer_mac_str,
                                        sizeof(new.printer_mac_str));
                }
            }
        }
    }

    // parse printer_ip
    char *ipk = strstr(content, "\"printer_ip\"");
    if (ipk) {
        char *val = strchr(ipk, ':');
        if (val) {
            val++;
            while (*val == ' ' || *val == '\t') val++;
            if (*val == '"') val++;
            char *end = val;
            while (*end && *end != '"') end++;
            if (end > val && (end - val) < (int)sizeof(new.printer_ip)) {
                memcpy(new.printer_ip, val, end - val);
                new.printer_ip[end - val] = 0;
            }
        }
    }

    // parse printer_port
    char *pk = strstr(content, "\"printer_port\"");
    if (pk) {
        char *val = strchr(pk, ':');
        if (val) {
            val++;
            while (*val == ' ' || *val == '\t') val++;
            new.printer_port = (uint16_t)atoi(val);
        }
    }

    // parse wifi_ssid
    char *sk = strstr(content, "\"wifi_ssid\"");
    if (sk) {
        char *val = strchr(sk, ':');
        if (val) {
            val++;
            while (*val == ' ' || *val == '\t') val++;
            if (*val == '"') val++;
            char *end = val;
            while (*end && *end != '"') end++;
            if (end > val && (end - val) < (int)sizeof(new.wifi_ssid)) {
                memcpy(new.wifi_ssid, val, end - val);
                new.wifi_ssid[end - val] = 0;
            }
        }
    }

    char *psk = strstr(content, "\"wifi_pass\"");
    if (psk) {
        char *val = strchr(psk, ':');
        if (val) {
            val++;
            while (*val == ' ' || *val == '\t') val++;
            if (*val == '"') val++;
            char *end = val;
            while (*end && *end != '"') end++;
            if (end > val && (end - val) < (int)sizeof(new.wifi_pass)) {
                memcpy(new.wifi_pass, val, end - val);
                new.wifi_pass[end - val] = 0;
            }
        }
    }

    // parse bridge_mode (0=Star, 1=Generic)
    char *bmk = strstr(content, "\"bridge_mode\"");
    if (bmk) {
        char *val = strchr(bmk, ':');
        if (val) {
            val++;
            while (*val == ' ' || *val == '\t') val++;
            int mode = atoi(val);
            if (mode >= 0 && mode <= 1) new.bridge_mode = (uint8_t)mode;
        }
    }

    // parse printer_model (string)
    char *pmk = strstr(content, "\"printer_model\"");
    if (pmk) {
        char *val = strchr(pmk, ':');
        if (val) {
            val++;
            while (*val == ' ' || *val == '\t') val++;
            if (*val == '"') val++;
            char *end = val;
            while (*end && *end != '"') end++;
            if (end > val && (end - val) < (int)sizeof(new.printer_model)) {
                memcpy(new.printer_model, val, end - val);
                new.printer_model[end - val] = 0;
            } else {
                new.printer_model[0] = 0;  // empty string → use default
            }
        }
    }

    // parse paper_present (boolean)
    char *pkm = strstr(content, "\"paper_present\"");
    if (pkm) {
        char *val = strchr(pkm, ':');
        if (val) {
            val++;
            while (*val == ' ' || *val == '\t') val++;
            if (strncmp(val, "true", 4) == 0 || strncmp(val, "1", 1) == 0) {
                new.paper_present = true;
            } else if (strncmp(val, "false", 5) == 0 || strncmp(val, "0", 1) == 0) {
                new.paper_present = false;
            }
        }
    }

    // parse query_interval_ms (integer, min 100ms)
    char *qim = strstr(content, "\"query_interval_ms\"");
    if (qim) {
        char *val = strchr(qim, ':');
        if (val) {
            val++;
            while (*val == ' ' || *val == '\t') val++;
            uint32_t interval = (uint32_t)atoi(val);
            if (interval < 100) interval = 100;  // min 100ms
            if (interval > 60000) interval = 60000;  // max 60s
            new.query_interval_ms = interval;
        }
    }

    settings_save(&new);
    s_current_settings = new;

    /* Apply bridge mode change immediately (in case user switched from Star→Generic). */
    star_bridge_set_mode(
        new.bridge_mode == SETTINGS_BRIDGE_MODE_GENERIC ? GENERIC_MODE : STARLINE_MODE);
    star_bridge_set_printer_model(
        new.printer_model[0] ? new.printer_model : STAR_DEFAULT_PRINTER_MODEL);

    /* Apply translation layer runtime config immediately. */
    star_bridge_set_paper_present(new.paper_present);
    star_bridge_set_query_interval_ms(new.query_interval_ms);

    ESP_LOGI(TAG, "Settings updated: mac=%s ip=%s:%d mode=%s model=\"%s\" paper=%s interval=%u ms",
             new.printer_mac_str, new.printer_ip, new.printer_port,
             new.bridge_mode == SETTINGS_BRIDGE_MODE_GENERIC ? "GENERIC" : "STAR",
             new.printer_model[0] ? new.printer_model : "(default)",
             new.paper_present ? "ON" : "OFF", (unsigned int)new.query_interval_ms);

    char resp[] = "{\"status\":\"ok\"}\n";
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, resp, strlen(resp));

    // In setup mode, reboot after saving so the ESP starts in STA mode
    // (the response is already sent, browser will reconnect after reboot).
    if (wifi_is_setup_mode() && new.wifi_ssid[0]) {
        ESP_LOGW(TAG, "Setup mode — rebooting to connect WiFi in STA mode");
        vTaskDelay(pdMS_TO_TICKS(500));
        esp_restart();
    } else {
        // Drop the current session so the next print connects with the new
        // settings.  Don't connect here: that can block the web server for
        // up to ~30 s (MAC scan) and races the BT task for the socket.
        network_printer_close();
    }

    return ESP_OK;
}

static esp_err_t api_scan_post_handler(httpd_req_t *req) {
    start_scan();
    char resp[] = "{\"status\":\"started\"}\n";
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, resp, strlen(resp));
    return ESP_OK;
}

static esp_err_t api_reset_post_handler(httpd_req_t *req) {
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
"</style>"
"</head>"
"<body>"
"<h1>Star TSP Bridge</h1>"
"<p class='sub'>ESP32 BT-to-WiFi Printer Bridge — Configuration</p>"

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
"<h2>Discover Printers</h2>"
"<p style='font-size:.85rem;color:#666;margin-bottom:10px'>Scans the local network for printers on port 9100. Click a row to select it.</p>"
"<div id='scanResults'></div>"
"<div class='btn-group'>"
"<button class='btn btn-primary' id='scanBtn' onclick='startScan()'>Scan Network</button>"
"</div>"
"<div id='scanStatus' class='status'></div>"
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
"}"

"async function saveSettings(){"
"const st=document.getElementById('saveStatus');"
"st.className='status info';st.textContent='Saving...';"
"const body=JSON.stringify({"
"printer_mac:document.getElementById('mac').value,"
"printer_ip:document.getElementById('ip').value,"
"printer_port:parseInt(document.getElementById('port').value)||9100,"
"wifi_ssid:document.getElementById('ssid').value,"
"wifi_pass:document.getElementById('pass').value"
"});"
"const d=await api('/api/settings',{method:'PUT',body});"
"if(d.status==='ok'){st.className='status ok';st.textContent='Saved! Reconnecting...';setTimeout(()=>st.style.display='none',3000)}"
"else{st.className='status err';st.textContent='Error: '+(d.error||'unknown')}"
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
"const s=d.printer_mac?'<strong>MAC:</strong> '+d.printer_mac+'<br>':'';"
"div.innerHTML=s+'<strong>IP:</strong> '+d.printer_ip+':'+d.printer_port+'<br>';"
"}"

"loadSettings();loadInfo();"
"</script>"
"</body></html>";

static esp_err_t index_handler(httpd_req_t *req) {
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
    config.max_uri_handlers = 9;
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

    ESP_LOGI(TAG, "HTTP server started on port 80");
}

void http_server_stop(void) {
    if (s_server) {
        httpd_stop(s_server);
        s_server = NULL;
        ESP_LOGI(TAG, "HTTP server stopped");
    }
}
