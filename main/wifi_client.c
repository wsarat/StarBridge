#include <string.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "lwip/err.h"
#include "lwip/sockets.h"
#include "lwip/netdb.h"
#include "lwip/inet.h"
#include "lwip/netif.h"
#include "lwip/etharp.h"
#include "wifi_client.h"
#include "nvs_settings.h"
#include "star_translate.h"   // star_bridge_get_mode() for the scan filter
#include "esp_mac.h"
#include "esp_app_desc.h"
#include "mdns.h"
#include <sys/poll.h>
#include <sys/select.h>
#include <stdbool.h>

// Kconfig defaults if not set via menuconfig
#ifndef CONFIG_SETUP_BUTTON_GPIO
#define CONFIG_SETUP_BUTTON_GPIO 39
#endif
#ifndef CONFIG_AP_SSID
#define CONFIG_AP_SSID "StarBridge-Setup"
#endif
#ifndef CONFIG_AP_CHANNEL
#define CONFIG_AP_CHANNEL 6
#endif

static const char *TAG = "wifi_client";

static EventGroupHandle_t s_wifi_event_group;
#define WIFI_CONNECTED_BIT BIT0
#define WIFI_FAIL_BIT      BIT1

// Failed attempts before the LED shows "WiFi failed" (the driver keeps
// retrying regardless).  CONFIG_ESP_WIFI_MAX_RETRY is not an ESP-IDF option,
// only an example-project one, so fall back to a fixed value.
#ifdef CONFIG_ESP_WIFI_MAX_RETRY
#define WIFI_MAX_RETRY CONFIG_ESP_WIFI_MAX_RETRY
#else
#define WIFI_MAX_RETRY 5
#endif

static int printer_sock = -1;

/* printer_sock is used by the BT task (print forwarding), the status task
 * (idle reaper / probe), the translator and the HTTP server.  Every access
 * goes through this recursive mutex so a socket can't be closed, and its fd
 * number reused, while another task is in the middle of using it. */
static SemaphoreHandle_t s_sock_mutex = NULL;

void network_printer_lock(void) {
    if (s_sock_mutex) xSemaphoreTakeRecursive(s_sock_mutex, portMAX_DELAY);
}

void network_printer_unlock(void) {
    if (s_sock_mutex) xSemaphoreGiveRecursive(s_sock_mutex);
}
static esp_netif_t *s_sta_netif = NULL;
static bool s_setup_mode = false;
static bool s_common_inited = false;
static bool s_sta_started = false;
// Consecutive failed connection attempts since the last successful one.
static volatile int s_retry_count = 0;

/* Forward declarations for session idle-tracking (defined further down). */
void network_printer_touch(void);
bool network_printer_session_idle_expired(void);

// "StarBridge-XXXX" from the last two bytes of the factory (eFuse) MAC, so
// every bridge gets a stable, distinct name.  Used for DHCP, mDNS and the UI.
static char s_hostname[24] = "";

const char *wifi_get_hostname(void) {
    if (!s_hostname[0]) {
        uint8_t mac[6] = {0};
        if (esp_efuse_mac_get_default(mac) == ESP_OK) {
            snprintf(s_hostname, sizeof(s_hostname), "StarBridge-%02X%02X", mac[4], mac[5]);
        } else {
            snprintf(s_hostname, sizeof(s_hostname), "StarBridge");
        }
    }
    return s_hostname;
}

esp_netif_t *wifi_get_sta_netif(void) {
    return s_sta_netif;
}

bool wifi_is_setup_mode(void) {
    return s_setup_mode;
}

bool wifi_is_connected(void) {
    return s_wifi_event_group &&
           (xEventGroupGetBits(s_wifi_event_group) & WIFI_CONNECTED_BIT);
}

// Still in the first round of attempts.  After WIFI_MAX_RETRY failures in a
// row this reports false (shown as "WiFi failed"), although the driver keeps
// reconnecting in the background.
bool wifi_is_connecting(void) {
    return s_sta_started && !wifi_is_connected() && s_retry_count < WIFI_MAX_RETRY;
}

static void event_handler(void* arg, esp_event_base_t event_base,
                          int32_t event_id, void* event_data) {
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        s_sta_started = true;
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        if (s_retry_count < 1000) s_retry_count++;
        ESP_LOGI(TAG, "STA disconnected, auto-reconnecting...");
        esp_wifi_connect();
        xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
        xEventGroupSetBits(s_wifi_event_group, WIFI_FAIL_BIT);
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t* event = (ip_event_got_ip_t*) event_data;
        ESP_LOGI(TAG, "Got IP: " IPSTR, IP2STR(&event->ip_info.ip));
        s_retry_count = 0;
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

static void wifi_common_init(void) {
    if (s_common_inited) return;
    s_common_inited = true;

    s_sock_mutex = xSemaphoreCreateRecursiveMutex();
    s_wifi_event_group = xEventGroupCreate();
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    esp_event_handler_instance_t instance_any_id;
    esp_event_handler_instance_t instance_got_ip;
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                                        &event_handler, NULL, &instance_any_id));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                                        &event_handler, NULL, &instance_got_ip));
}

// mDNS: reachable as <hostname>.local (e.g. starbridge-a1b2.local) in both
// STA and setup (AP) mode, and advertised as an HTTP service.
static void mdns_start(void) {
    esp_err_t err = mdns_init();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "mDNS init failed: %s", esp_err_to_name(err));
        return;
    }
    mdns_hostname_set(wifi_get_hostname());
    mdns_instance_name_set(wifi_get_hostname());
    mdns_service_add(NULL, "_http", "_tcp", 80, NULL, 0);
    ESP_LOGI(TAG, "mDNS: http://%s.local/", wifi_get_hostname());
}

void wifi_init_ap(void) {
    s_setup_mode = true;
    wifi_common_init();
    esp_netif_create_default_wifi_ap();

    wifi_config_t wifi_config = {
        .ap = {
            .ssid = CONFIG_AP_SSID,
            .ssid_len = strlen(CONFIG_AP_SSID),
            .channel = CONFIG_AP_CHANNEL,
            .max_connection = 4,
            .authmode = WIFI_AUTH_OPEN,
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "AP mode started, SSID: %s, IP: 192.168.4.1", CONFIG_AP_SSID);
    mdns_start();
}

void wifi_init_sta(void) {
    settings_t s;
    settings_load(&s);

    ESP_LOGI(TAG, "Initializing WiFi STA...");
    wifi_common_init();
    s_sta_netif = esp_netif_create_default_wifi_sta();
    // DHCP hostname: many routers then resolve it by name, too.
    esp_netif_set_hostname(s_sta_netif, wifi_get_hostname());

    wifi_config_t wifi_config = {
        .sta = {
            .threshold.authmode = WIFI_AUTH_WPA2_PSK,
            .sae_pwe_h2e = WPA3_SAE_PWE_BOTH,
        },
    };

    strncpy((char *)wifi_config.sta.ssid, s.wifi_ssid, sizeof(wifi_config.sta.ssid));
    strncpy((char *)wifi_config.sta.password, s.wifi_pass, sizeof(wifi_config.sta.password));

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "WiFi STA mode started, connecting to SSID: %s", s.wifi_ssid);
    mdns_start();

    EventBits_t bits = xEventGroupWaitBits(s_wifi_event_group,
                                           WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
                                           pdFALSE, pdFALSE,
                                           pdMS_TO_TICKS(10000));

    if (bits & WIFI_CONNECTED_BIT) {
        ESP_LOGI(TAG, "Connected to AP SSID:%s", s.wifi_ssid);
    } else if (bits & WIFI_FAIL_BIT) {
        ESP_LOGE(TAG, "Failed to connect to SSID:%s", s.wifi_ssid);
    } else {
        ESP_LOGE(TAG, "WiFi connection timeout");
    }
}

// ── TCP connect to a given IP:port ──────────────────────────────────

#define TCP_CONNECT_TIMEOUT_S 3

static int tcp_connect_to(const char *ip, uint16_t port) {
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return -1;

    struct addrinfo hints = { .ai_family = AF_INET, .ai_socktype = SOCK_STREAM };
    struct addrinfo *result;
    int ret = getaddrinfo(ip, NULL, &hints, &result);
    if (ret != 0 || result == NULL) {
        close(fd);
        return -1;
    }

    struct sockaddr_in addr;
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    addr.sin_addr.s_addr = ((struct sockaddr_in *)result->ai_addr)->sin_addr.s_addr;
    freeaddrinfo(result);

    struct timeval tv = { .tv_sec = 5, .tv_usec = 0 };
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    // lwIP's blocking connect() ignores socket timeouts and keeps resending
    // the SYN (CONFIG_LWIP_TCP_SYNMAXRTX times, with backoff), which can take
    // minutes for a powered-off printer.  Connect non-blocking and wait with
    // select() for a bounded time instead.
    int flags = fcntl(fd, F_GETFL, 0);
    fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    ret = connect(fd, (struct sockaddr *)&addr, sizeof(addr));
    if (ret < 0 && errno != EINPROGRESS) {
        close(fd);
        return -1;
    }
    if (ret < 0) {
        fd_set wfds;
        FD_ZERO(&wfds);
        FD_SET(fd, &wfds);
        struct timeval ctv = { .tv_sec = TCP_CONNECT_TIMEOUT_S, .tv_usec = 0 };
        int err = 0;
        socklen_t elen = sizeof(err);
        if (select(fd + 1, NULL, &wfds, NULL, &ctv) <= 0 ||
            getsockopt(fd, SOL_SOCKET, SO_ERROR, &err, &elen) < 0 || err != 0) {
            close(fd);
            return -1;
        }
    }
    fcntl(fd, F_SETFL, flags);   // back to blocking for send/recv

    int keepalive = 1;
    setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &keepalive, sizeof(keepalive));
    return fd;
}

int net_tcp_connect(const char *ip, uint16_t port) {
    return tcp_connect_to(ip, port);
}

// ── Main connect (uses settings) ───────────────────────────────────

static bool ip_on_current_subnet(const char *ip_str, uint32_t base, uint32_t netmask) {
    struct in_addr a;
    if (inet_aton(ip_str, &a) == 0) return false;
    return (a.s_addr & netmask) == (base & netmask);
}

static int connect_and_remember(const char *ip, settings_t *s) {
    int fd = tcp_connect_to(ip, s->printer_port);
    if (fd < 0) return -1;
    printer_sock = fd;
    network_printer_touch();   // start the idle timer for this session
    if (strcmp(s->printer_ip, ip) != 0) {
        strncpy(s->printer_ip, ip, sizeof(s->printer_ip) - 1);
        s->printer_ip[sizeof(s->printer_ip) - 1] = 0;
        settings_save_printer_location(s->printer_ip, NULL);
    }
    return 0;
}

static int network_printer_connect_locked(void);

int network_printer_connect(void) {
    network_printer_lock();
    int r = network_printer_connect_locked();
    network_printer_unlock();
    return r;
}

static int network_printer_connect_locked(void) {
    if (printer_sock >= 0) {
        ESP_LOGW(TAG, "Already connected to printer");
        return 0;
    }

    settings_t s;
    settings_load(&s);

    // Current DHCP-assigned STA address
    uint32_t base = 0, netmask = 0;
    if (s_sta_netif) {
        esp_netif_ip_info_t ip_info;
        if (esp_netif_get_ip_info(s_sta_netif, &ip_info) == ESP_OK &&
            ip_info.ip.addr != 0) {
            base = ip_info.ip.addr;
            netmask = ip_info.netmask.addr;
        }
    }

    // 1. Try cached IP — only if it is on the current subnet (DHCP network)
    bool cached_on_subnet = s.printer_ip[0] &&
                            base != 0 &&
                            ip_on_current_subnet(s.printer_ip, base, netmask);

    if (s.printer_ip[0]) {
        if (base != 0 && !cached_on_subnet) {
            ESP_LOGW(TAG, "Cached IP %s not on current subnet, skipping",
                     s.printer_ip);
        } else {
            ESP_LOGI(TAG, "Trying cached IP %s:%d", s.printer_ip, s.printer_port);
            if (connect_and_remember(s.printer_ip, &s) == 0) {
                ESP_LOGI(TAG, "Connected via cached IP %s:%d",
                         s.printer_ip, s.printer_port);
                return 0;
            }
            ESP_LOGW(TAG, "Cached IP %s failed", s.printer_ip);
        }
    }

    // 2. If we have a MAC, scan for it
    if (s.printer_mac[0] || s.printer_mac[1] || s.printer_mac[2]) {
        ESP_LOGI(TAG, "Scanning for printer MAC %s...", s.printer_mac_str);
        char found_ip[16] = {0};
        if (network_printer_find_by_mac(s.printer_mac, found_ip, sizeof(found_ip)) == 0) {
            if (connect_and_remember(found_ip, &s) == 0) {
                ESP_LOGI(TAG, "Connected via MAC scan %s:%d", found_ip, s.printer_port);
                return 0;
            }
        }
    } else if (base != 0 && netmask != 0) {
        // 3. No MAC — scan current DHCP subnet for Star printers on port 9100
        char found[4][16];
        uint8_t found_macs[4][PRINTER_MAC_LEN];
        ESP_LOGI(TAG, "No MAC saved — scanning DHCP subnet for printer...");
        int n = network_printer_scan(base, netmask, found, found_macs, 4);
        for (int i = 0; i < n; i++) {
            if (connect_and_remember(found[i], &s) == 0) {
                // Remember MAC too so future connects are fast
                if (memcmp(s.printer_mac, found_macs[i], PRINTER_MAC_LEN) != 0) {
                    memcpy(s.printer_mac, found_macs[i], PRINTER_MAC_LEN);
                    settings_mac_to_str(s.printer_mac, s.printer_mac_str,
                                        sizeof(s.printer_mac_str));
                    settings_save_printer_location(NULL, s.printer_mac);
                }
                ESP_LOGI(TAG, "Connected via subnet scan %s:%d",
                         found[i], s.printer_port);
                return 0;
            }
        }
    }

    ESP_LOGE(TAG, "Could not connect to printer");
    return -1;
}

// ── LAN scan for printers ──────────────────────────────────────────
// Scans subnet for open port 9100 using non-blocking connect +
// polling SO_ERROR + getpeername for reliable completion detection.

// Host range [*first, *last] to scan around base_ip, in host byte order
// (addresses from esp_netif / lwIP are in network order).  Networks wider
// than /24 are limited to our own /24: a /16 would be 65k hosts and take
// hours.  Network and broadcast addresses are excluded.
static void scan_range(uint32_t base_ip, uint32_t netmask,
                       uint32_t *first, uint32_t *last) {
    uint32_t b = ntohl(base_ip);
    uint32_t m = ntohl(netmask);
    if (m < 0xFFFFFF00u) m = 0xFFFFFF00u;
    uint32_t net = b & m;
    *first = net + 1;
    *last  = (net | ~m) - 1;   // /31 and /32 give an empty range
}

int network_printer_scan(uint32_t base_ip, uint32_t netmask,
                         char results[][16], uint8_t macs[][PRINTER_MAC_LEN],
                         int max_results) {
    int count = 0;
    bool star_only = (star_bridge_get_mode() == STARLINE_MODE);

    uint32_t first, last;
    scan_range(base_ip, netmask, &first, &last);
    ESP_LOGI(TAG, "Scanning %u.%u.%u.%u - %u.%u.%u.%u",
             (unsigned)(first >> 24), (unsigned)((first >> 16) & 0xFF),
             (unsigned)((first >> 8) & 0xFF), (unsigned)(first & 0xFF),
             (unsigned)(last >> 24), (unsigned)((last >> 16) & 0xFF),
             (unsigned)((last >> 8) & 0xFF), (unsigned)(last & 0xFF));

#define SCAN_BATCH 8

    for (uint32_t host_start = first; host_start <= last && count < max_results;
         host_start += SCAN_BATCH) {
        struct {
            int fd;
            uint32_t ip;
            char ip_str[16];
        } batch[SCAN_BATCH];
        int nbatch = 0;

        for (uint32_t i = 0; i < SCAN_BATCH && (host_start + i) <= last; i++) {
            if (i > 0) vTaskDelay(pdMS_TO_TICKS(50));
            uint32_t candidate = htonl(host_start + i);   // network order
            if (candidate == base_ip) continue;

            int fd = socket(AF_INET, SOCK_STREAM, 0);
            if (fd < 0) continue;

            int flags = fcntl(fd, F_GETFL, 0);
            fcntl(fd, F_SETFL, flags | O_NONBLOCK);

            struct sockaddr_in dst;
            dst.sin_family = AF_INET;
            dst.sin_port = htons(9100);
            dst.sin_addr.s_addr = candidate;

            connect(fd, (struct sockaddr *)&dst, sizeof(dst));

            batch[nbatch].fd = fd;
            batch[nbatch].ip = candidate;
            uint8_t *b = (uint8_t *)&candidate;
            snprintf(batch[nbatch].ip_str, 16, "%u.%u.%u.%u",
                     b[0], b[1], b[2], b[3]);
            nbatch++;
        }

        if (nbatch == 0) continue;

        // Poll all sockets in one select() call every 100ms for up to 400ms.
        for (int pol = 0; pol < 4; pol++) {
            vTaskDelay(pol > 0 ? pdMS_TO_TICKS(100) : 0);
            fd_set writefds;
            FD_ZERO(&writefds);
            int maxfd = 0;
            for (int i = 0; i < nbatch; i++) {
                if (batch[i].fd >= 0) {
                    FD_SET(batch[i].fd, &writefds);
                    if (batch[i].fd > maxfd) maxfd = batch[i].fd;
                }
            }
            struct timeval tv = { .tv_sec = 0, .tv_usec = 0 };
            if (select(maxfd + 1, NULL, &writefds, NULL, &tv) <= 0) continue;
            for (int i = 0; i < nbatch; i++) {
                if (batch[i].fd < 0 || !FD_ISSET(batch[i].fd, &writefds)) continue;
                // select says writable — check MAC and close immediately
                uint8_t found_mac[PRINTER_MAC_LEN];
                memset(found_mac, 0, PRINTER_MAC_LEN);
                struct netif *ni = netif_default;
                if (ni) {
                    ip4_addr_t ip4;
                    ip4.addr = batch[i].ip;
                    struct eth_addr *eth_ret = NULL;
                    const ip4_addr_t *ip_ret;
                    if (etharp_find_addr(ni, &ip4, &eth_ret, &ip_ret) >= 0 && eth_ret) {
                        memcpy(found_mac, eth_ret->addr, PRINTER_MAC_LEN);
                    }
                }
                // Star mode: only accept Star OUI (00:11:62).  Generic mode:
                // accept any device on port 9100 (Xprinter, MUNBYN, ... have
                // their own vendor OUIs).
                static const uint8_t STAR_OUI[3] = {0x00, 0x11, 0x62};
                if (star_only && memcmp(found_mac, STAR_OUI, 3) != 0) {
                    ESP_LOGI(TAG, "Scanned %s — skip (MAC not Star: %02X:%02X:%02X...)",
                             batch[i].ip_str, found_mac[0], found_mac[1], found_mac[2]);
                } else {
                    ESP_LOGI(TAG, "Scan FOUND printer at %s", batch[i].ip_str);
                    strncpy(results[count], batch[i].ip_str, 15);
                    results[count][15] = 0;
                    if (macs) {
                        memcpy(macs[count], found_mac, PRINTER_MAC_LEN);
                    }
                    count++;
                }
                close(batch[i].fd);
                batch[i].fd = -1;
            }
            if (count >= max_results) break;
        }

        for (int i = 0; i < nbatch; i++) {
            if (batch[i].fd >= 0) close(batch[i].fd);
        }
        if (count >= max_results) break;
    }

    ESP_LOGI(TAG, "Scan finished: %d printers found", count);
    return count;
#undef SCAN_BATCH
}

// ── Find printer by MAC ───────────────────────────────────────────

int network_printer_find_by_mac(const uint8_t *mac, char *ip_out, size_t ip_len) {
    if (!mac || !ip_out) return -1;

    esp_netif_t *netif = esp_netif_get_handle_from_ifkey("STA");
    if (!netif) return -1;

    esp_netif_ip_info_t ip_info;
    if (esp_netif_get_ip_info(netif, &ip_info) != ESP_OK) return -1;

    uint32_t base = ip_info.ip.addr;
    uint32_t first, last;
    scan_range(base, ip_info.netmask.addr, &first, &last);

    for (uint32_t host = first; host <= last; host++) {
        uint32_t candidate = htonl(host);   // network order
        if (candidate == base) continue;

        // First check ARP cache — fast path
        struct netif *lwip_netif = netif_default;
        if (lwip_netif) {
            ip4_addr_t ip4;
            ip4.addr = candidate;
            struct eth_addr *eth_ret = NULL;
            const ip4_addr_t *ip_ret;
            if (etharp_find_addr(lwip_netif, &ip4, &eth_ret, &ip_ret) >= 0 && eth_ret) {
                if (memcmp(eth_ret->addr, mac, PRINTER_MAC_LEN) == 0) {
                    struct in_addr a = { .s_addr = candidate };
                    const char *s = inet_ntoa(a);
                    strncpy(ip_out, s, ip_len - 1);
                    ip_out[ip_len - 1] = 0;
                    ESP_LOGI(TAG, "Found printer MAC in ARP at %s", ip_out);
                    return 0;
                }
            }
        }

        // Try TCP connect to force ARP resolution
        int fd = socket(AF_INET, SOCK_STREAM, 0);
        if (fd < 0) continue;

        fcntl(fd, F_SETFL, O_NONBLOCK);
        struct sockaddr_in dst;
        dst.sin_family = AF_INET;
        dst.sin_port = htons(9100);
        dst.sin_addr.s_addr = candidate;

        connect(fd, (struct sockaddr *)&dst, sizeof(dst));
        struct pollfd pfd = { .fd = fd, .events = POLLOUT };
        int pret = poll(&pfd, 1, 100);

        if (pret > 0 && (pfd.revents & POLLOUT)) {
            // Connected — check ARP again
            if (lwip_netif) {
                ip4_addr_t ip4;
                ip4.addr = candidate;
                struct eth_addr *eth_ret = NULL;
                const ip4_addr_t *ip_ret;
                if (etharp_find_addr(lwip_netif, &ip4, &eth_ret, &ip_ret) >= 0 && eth_ret) {
                    if (memcmp(eth_ret->addr, mac, PRINTER_MAC_LEN) == 0) {
                        close(fd);
                        struct in_addr a = { .s_addr = candidate };
                        const char *s = inet_ntoa(a);
                        strncpy(ip_out, s, ip_len - 1);
                        ip_out[ip_len - 1] = 0;
                        ESP_LOGI(TAG, "Found printer MAC via TCP at %s", ip_out);
                        return 0;
                    }
                }
            }
        }
        close(fd);
    }

    ESP_LOGW(TAG, "Printer MAC not found on network");
    return -1;
}

// ── Send / Read / Close / Drain ──────────────────────────────────

int network_printer_send(const uint8_t *data, uint16_t len) {
    network_printer_lock();
    if (printer_sock < 0) {
        network_printer_unlock();
        ESP_LOGW(TAG, "Not connected to printer");
        return -1;
    }

    uint16_t sent = 0;
    while (sent < len) {
        int ret = send(printer_sock, data + sent, len - sent, 0);
        if (ret < 0) {
            ESP_LOGE(TAG, "Failed to send to printer: errno %d", errno);
            close(printer_sock);
            printer_sock = -1;
            network_printer_unlock();
            return -1;
        }
        sent += ret;
    }

    network_printer_touch();   // keep the idle reaper from closing mid-job
    network_printer_unlock();
    ESP_LOGI(TAG, "Sent %d bytes to printer", sent);
    return sent;
}

int network_printer_read(uint8_t *buf, uint16_t bufsize) {
    network_printer_lock();
    if (printer_sock < 0) {
        network_printer_unlock();
        ESP_LOGW(TAG, "Not connected to printer");
        return -1;
    }

    struct timeval tv = { .tv_sec = 0, .tv_usec = 200000 };
    setsockopt(printer_sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    int ret = recv(printer_sock, buf, bufsize, 0);
    if (ret == 0) {
        ESP_LOGW(TAG, "Printer closed connection");
        close(printer_sock);
        printer_sock = -1;
    }
    network_printer_unlock();
    if (ret <= 0) {
        return 0;
    }

    ESP_LOGI(TAG, "Read %d bytes from printer", ret);
    return ret;
}

void network_printer_drain(void) {
    network_printer_lock();
    if (printer_sock < 0) {
        network_printer_unlock();
        return;
    }
    uint8_t drain_buf[64];
    struct timeval tv = { .tv_sec = 0, .tv_usec = 10000 };
    setsockopt(printer_sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    while (recv(printer_sock, drain_buf, sizeof(drain_buf), 0) > 0) { }
    struct timeval tv_normal = { .tv_sec = 0, .tv_usec = 200000 };
    setsockopt(printer_sock, SOL_SOCKET, SO_RCVTIMEO, &tv_normal, sizeof(tv_normal));
    network_printer_unlock();
}

void network_printer_close(void) {
    network_printer_lock();
    if (printer_sock >= 0) {
        close(printer_sock);
        printer_sock = -1;
        ESP_LOGI(TAG, "Printer connection closed");
    }
    network_printer_unlock();
}

bool network_printer_is_connected(void) {
    network_printer_lock();
    bool c = printer_sock >= 0;
    network_printer_unlock();
    return c;
}

/* ── Session idle tracking ────────────────────────────────────────── *
 * A print job is forwarded as many small chunks.  We must NOT close the
 * TCP socket between chunks (that would reconnect per fragment and let a
 * status query interleave mid-job).  Instead the session stays open while
 * traffic keeps arriving, and is reaped by an idle timer.
 * NETWORK_PRINTER_IDLE_TIMEOUT_MS lives in wifi_client.h.
 */

static TickType_t s_last_activity = 0;

// Reset the idle timer — call after any successful send on the session.
void network_printer_touch(void) {
    s_last_activity = xTaskGetTickCount();
}

// True when an open session has seen no traffic for longer than the timeout.
bool network_printer_session_idle_expired(void) {
    if (printer_sock < 0) return false;
    return (xTaskGetTickCount() - s_last_activity)
           > pdMS_TO_TICKS(NETWORK_PRINTER_IDLE_TIMEOUT_MS);
}

/* ── On-demand status query (connect → query ASB → close) ─────────── *
 * Uses a purely *local* socket.  It deliberately never touches the
 * persistent session variable (printer_sock): a transient status query
 * must not corrupt the session state machine, and must not be closed out
 * from under an in-flight print job.
 */
static int transient_connect_to_printer(void) {
    settings_t s;
    settings_load(&s);

    if (s.printer_ip[0] == '\0') return -1;
    if (s.printer_port == 0) s.printer_port = SETTINGS_DEFAULT_PORT;

    int fd = tcp_connect_to(s.printer_ip, s.printer_port);
    if (fd >= 0) {
        ESP_LOGI(TAG, "Transient query socket opened to %s:%d",
                 s.printer_ip, s.printer_port);
    }
    return fd;
}

// Read until a full ASB has arrived (TCP may split it), the peer closes,
// or the 3 s timeout expires.  Returns bytes read, or -1 if none.
static int recv_asb(int fd, uint8_t *buf, uint16_t bufsize) {
    struct timeval tv = { .tv_sec = 3, .tv_usec = 0 };
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    int got = 0;
    while (got < ASB_STATUS_LEN) {
        int r = recv(fd, buf + got, bufsize - got, 0);
        if (r <= 0) break;
        got += r;
    }
    return got > 0 ? got : -1;
}

// Sends an ESC/POS peripheral-polling status request (ESC GS ETX s=4) and
// reads the 9-byte ASB response.  If a print session is open, the query goes
// over it and the session stays open: many printers accept only one TCP
// client, so a second connection mid-job would fail and a successful print
// would be reported as failed.  Otherwise a transient socket is used and
// closed.  Returns bytes read (>0) on success, -1 otherwise.
int network_printer_query_status(uint8_t *buf, uint16_t bufsize) {
    if (!buf || bufsize < ASB_STATUS_LEN) return -1;

    // Star SPP peripheral polling: ESC GS ETX (1B 1D 03) s=4 n1=0x00 n2=0x00
    uint8_t cmd[] = { 0x1B, 0x1D, 0x03, 0x04, 0x00, 0x00 };
    int n;

    network_printer_lock();
    if (printer_sock >= 0) {
        network_printer_drain();   // drop stale/unsolicited bytes first
        if (network_printer_send(cmd, sizeof(cmd)) < 0 || printer_sock < 0) {
            network_printer_unlock();
            return -1;
        }
        n = recv_asb(printer_sock, buf, ASB_STATUS_LEN);
        // restore the session's normal read timeout
        struct timeval tv_normal = { .tv_sec = 0, .tv_usec = 200000 };
        setsockopt(printer_sock, SOL_SOCKET, SO_RCVTIMEO, &tv_normal, sizeof(tv_normal));
        network_printer_touch();
        network_printer_unlock();
    } else {
        network_printer_unlock();
        int fd = transient_connect_to_printer();
        if (fd < 0) return -1;
        if (send(fd, cmd, sizeof(cmd), 0) < 0) {
            close(fd);
            return -1;
        }
        n = recv_asb(fd, buf, ASB_STATUS_LEN);
        close(fd);   // local socket only — persistent session untouched
    }

    if (n < 0) {
        ESP_LOGW(TAG, "Status query failed (errno %d)", errno);
        return -1;
    }
    if (n > 0 && buf[0] != 0x23) {
        // Not a Star ASB header — caller decides how to fall back.
        ESP_LOGW(TAG, "Status response missing 0x23 header (got 0x%02X)", buf[0]);
    }

    ESP_LOGI(TAG, "Query status returned %d bytes", n);
    return n;  // -1 if error, or number of status bytes (<= 9)
}

/* ── Quick health check (connect → probe → close) ─────────────────── */

// Connects to port 9100 with a short timeout, sends DLE EOT (10 04) n=1.
// If the printer responds, it is "available".  Closes either way and returns true/false.
bool network_printer_is_available(void) {
    settings_t s;
    settings_load(&s);

    if (s.printer_ip[0] == '\0' || s.printer_port == 0) return false;

    int fd = tcp_connect_to(s.printer_ip, s.printer_port);
    if (fd < 0) {
        ESP_LOGI(TAG, "Network printer probe: not responding");
        return false;
    }

    // DLE EOT n=1 → real-time printer status (minimal probe).
    // Most Star/ESC-POS printers reply with 1 byte even when offline,
    // or simply close the connection.  Either way tells us it's alive.
    uint8_t probe_cmd[] = { 0x10, 0x04, 0x01 };
    if (send(fd, probe_cmd, sizeof(probe_cmd), 0) < 0) {
        ESP_LOGI(TAG, "Network printer probe: send failed (errno %d)", errno);
        close(fd);
        return false;
    }

    // Quick read with 200ms timeout (health check, not full query).
    struct timeval tv = { .tv_sec = 0, .tv_usec = 200000 };
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    uint8_t resp[16];
    int n = recv(fd, resp, sizeof(resp), 0);

    close(fd);

    // The TCP connect and send succeeded, so the printer is reachable.  Not
    // every printer answers DLE EOT (a Star printer in Star mode may stay
    // silent), so a read timeout must not count as "offline".
    bool ok = true;
    if (ok && n >= 1) {
        // DLE EOT n=1 returns a single byte: 0xx1xx10b (spec)
        // Bit 3 (0x08) = offline — Star SDK sets this bit when printer is offline.
        // We distinguish "printer alive but offline" from "no printer at all".
        bool offline = (resp[0] & 0x08) != 0;
        ESP_LOGI(TAG, "Network printer probe: n=%d offline_bit=%s (alive)",
                 n, offline ? "yes" : "no");
    } else {
        ESP_LOGD(TAG, "Network printer probe: alive, no status reply (n=%d)", n);
    }
    return ok;
}

// ── Test print (web UI) ──────────────────────────────────────────
// Sends a short plain-text receipt.  Holds the session lock throughout so
// it can't interleave with a job from the tablet.
int network_printer_test_print(void) {
    if (!network_printer_available_flag()) return -1;

    settings_t s;
    settings_load(&s);
    bool generic = (star_bridge_get_mode() == GENERIC_MODE);

    char text[384];
    int n = snprintf(text, sizeof(text),
        "StarBridge test print\n"
        "------------------------------\n"
        "Bridge:   %s\n"
        "Firmware: %s\n"
        "Mode:     %s\n"
        "Printer:  %s:%u\n"
        "\n"
        "If you can read this, the bridge\n"
        "can reach the printer.\n"
        "\n\n\n",
        wifi_get_hostname(), esp_app_get_description()->version,
        generic ? "Generic ESC/POS" : "Star", s.printer_ip, (unsigned)s.printer_port);
    if (n < 0 || n >= (int)sizeof(text)) n = (int)sizeof(text) - 1;

    static const uint8_t init[] = { 0x1B, 0x40 };                    // ESC @
    static const uint8_t cut_star[] = { 0x1B, 0x64, 0x03 };          // ESC d 3: feed + partial cut
    static const uint8_t cut_escpos[] = { 0x1D, 0x56, 0x42, 0x03 };  // GS V 66 3: feed + cut

    network_printer_lock();
    bool opened = false;
    if (printer_sock < 0) {
        if (network_printer_connect() != 0) {
            network_printer_unlock();
            return -1;
        }
        opened = true;
    }
    int rc = 0;
    if (network_printer_send(init, sizeof(init)) < 0 ||
        network_printer_send((const uint8_t *)text, (uint16_t)n) < 0 ||
        (generic ? network_printer_send(cut_escpos, sizeof(cut_escpos))
                 : network_printer_send(cut_star, sizeof(cut_star))) < 0) {
        rc = -2;
    }
    if (opened) network_printer_close();
    network_printer_unlock();
    ESP_LOGI(TAG, "Test print %s", rc == 0 ? "sent" : "failed");
    return rc;
}

// ── Background rediscovery (status task) ─────────────────────────
// When the cached IP stops answering, look the printer up by its saved MAC
// and store the new IP, so print-time connects don't have to scan.
// Slow (up to ~25 s): call only from a background task, never the BT task.
int network_printer_rediscover(void) {
    settings_t s;
    settings_load(&s);

    if (!(s.printer_mac[0] || s.printer_mac[1] || s.printer_mac[2])) {
        // No printer chosen yet: scan the subnet (Star OUI only in Star
        // mode, any port-9100 device in generic mode).  Adopt it only if
        // exactly one is found, so we never guess between several devices.
        uint32_t base = 0, netmask = 0;
        esp_netif_ip_info_t ip_info;
        if (s_sta_netif && esp_netif_get_ip_info(s_sta_netif, &ip_info) == ESP_OK &&
            ip_info.ip.addr != 0) {
            base = ip_info.ip.addr;
            netmask = ip_info.netmask.addr;
        }
        if (base == 0) return -1;

        char found[2][16];
        uint8_t found_macs[2][PRINTER_MAC_LEN];
        int n = network_printer_scan(base, netmask, found, found_macs, 2);
        if (n != 1) {
            if (n > 1) ESP_LOGW(TAG, "Several printers found - pick one in the web UI");
            return -1;
        }
        ESP_LOGI(TAG, "Auto-selected printer %s", found[0]);
        settings_save_printer_location(found[0], found_macs[0]);
        return 0;
    }

    char found_ip[16] = {0};
    if (network_printer_find_by_mac(s.printer_mac, found_ip, sizeof(found_ip)) != 0) {
        return -1;
    }
    if (strcmp(s.printer_ip, found_ip) != 0) {
        ESP_LOGI(TAG, "Printer moved: %s -> %s", s.printer_ip, found_ip);
        settings_save_printer_location(found_ip, NULL);
    }
    return 0;
}

// ── Model info query / cache ─────────────────────────────────────

static uint8_t cached_model_info[MODEL_INFO_MAX_SIZE];
static uint16_t cached_model_info_len = 0;

int network_printer_query_model_info(uint8_t *buf, uint16_t bufsize) {
    network_printer_lock();
    if (printer_sock < 0) {
        network_printer_unlock();
        ESP_LOGW(TAG, "Not connected to printer, cannot query model info");
        return -1;
    }

    const uint8_t cmd[] = {0x1B, 0x23, 0x2A, 0x0A, 0x00};
    int sent = network_printer_send(cmd, sizeof(cmd));
    if (sent < 0 || printer_sock < 0) {
        network_printer_unlock();
        ESP_LOGE(TAG, "Failed to send model info query");
        return -1;
    }

    struct timeval tv = { .tv_sec = 2, .tv_usec = 0 };
    setsockopt(printer_sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    int n = recv(printer_sock, buf, bufsize, 0);

    struct timeval tv_normal = { .tv_sec = 0, .tv_usec = 200000 };
    setsockopt(printer_sock, SOL_SOCKET, SO_RCVTIMEO, &tv_normal, sizeof(tv_normal));
    network_printer_unlock();

    if (n < 0) {
        ESP_LOGW(TAG, "No model info response from printer");
        return -1;
    }
    if (n == 0) {
        ESP_LOGW(TAG, "Printer closed connection during model info query");
        return -1;
    }

    ESP_LOGI(TAG, "Got model info from printer: %d bytes", n);

    if (n <= MODEL_INFO_MAX_SIZE) {
        memcpy(cached_model_info, buf, n);
        cached_model_info_len = n;
    }

    return n;
}

const uint8_t *network_printer_get_cached_model_info(uint16_t *len) {
    if (cached_model_info_len == 0) {
        *len = 0;
        return NULL;
    }
    *len = cached_model_info_len;
    return cached_model_info;
}
