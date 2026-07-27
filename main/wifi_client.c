#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "lwip/err.h"
#include "lwip/sockets.h"
#include "lwip/netdb.h"
#include "lwip/sockets.h"
#include "wifi_client.h"

static const char *TAG = "wifi_client";

// WiFi event group
static EventGroupHandle_t s_wifi_event_group;
#define WIFI_CONNECTED_BIT BIT0
#define WIFI_FAIL_BIT      BIT1

// WiFi credentials (set via menuconfig or NVS)
#define WIFI_SSID      CONFIG_ESP_WIFI_SSID
#define WIFI_PASS      CONFIG_ESP_WIFI_PASSWORD
#define WIFI_MAX_RETRY CONFIG_ESP_WIFI_MAX_RETRY

// TCP socket for printer
static int printer_sock = -1;

// WiFi event handler
static void event_handler(void* arg, esp_event_base_t event_base,
                          int32_t event_id, void* event_data) {
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        esp_wifi_connect();
        xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
        xEventGroupSetBits(s_wifi_event_group, WIFI_FAIL_BIT);
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t* event = (ip_event_got_ip_t*) event_data;
        ESP_LOGI(TAG, "Got IP: " IPSTR, IP2STR(&event->ip_info.ip));
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

void wifi_init_sta(void) {
    ESP_LOGI(TAG, "Initializing WiFi...");

    s_wifi_event_group = xEventGroupCreate();

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    esp_event_handler_instance_t instance_any_id;
    esp_event_handler_instance_t instance_got_ip;
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                                        &event_handler, NULL, &instance_any_id));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                                        &event_handler, NULL, &instance_got_ip));

    wifi_config_t wifi_config = {
        .sta = {
            .threshold.authmode = WIFI_AUTH_WPA2_PSK,
            .sae_pwe_h2e = WPA3_SAE_PWE_BOTH,
        },
    };

    // Set SSID and password from config
    strncpy((char *)wifi_config.sta.ssid, WIFI_SSID, sizeof(wifi_config.sta.ssid));
    strncpy((char *)wifi_config.sta.password, WIFI_PASS, sizeof(wifi_config.sta.password));

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "WiFi STA mode started");

    // Wait for connection
    EventBits_t bits = xEventGroupWaitBits(s_wifi_event_group,
                                           WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
                                           pdFALSE,
                                           pdFALSE,
                                           pdMS_TO_TICKS(10000));

    if (bits & WIFI_CONNECTED_BIT) {
        ESP_LOGI(TAG, "Connected to AP SSID:%s", WIFI_SSID);
    } else if (bits & WIFI_FAIL_BIT) {
        ESP_LOGE(TAG, "Failed to connect to SSID:%s", WIFI_SSID);
    } else {
        ESP_LOGE(TAG, "WiFi connection timeout");
    }
}

int wifi_printer_connect(void) {
    if (printer_sock >= 0) {
        ESP_LOGW(TAG, "Already connected to printer");
        return 0;
    }

    ESP_LOGI(TAG, "Connecting to printer at %s:%d", WIFI_PRINTER_IP, WIFI_PRINTER_PORT);

    struct sockaddr_in addr;
    printer_sock = socket(AF_INET, SOCK_STREAM, 0);
    if (printer_sock < 0) {
        ESP_LOGE(TAG, "Failed to create socket: errno %d", errno);
        return -1;
    }

    // DNS lookup
    struct addrinfo hints = {
        .ai_family = AF_INET,
        .ai_socktype = SOCK_STREAM,
    };
    struct addrinfo *result;
    int ret = getaddrinfo(WIFI_PRINTER_IP, NULL, &hints, &result);
    if (ret != 0 || result == NULL) {
        ESP_LOGE(TAG, "DNS lookup failed for %s", WIFI_PRINTER_IP);
        close(printer_sock);
        printer_sock = -1;
        return -1;
    }

    addr.sin_family = AF_INET;
    addr.sin_port = htons(WIFI_PRINTER_PORT);
    addr.sin_addr.s_addr = ((struct sockaddr_in *)result->ai_addr)->sin_addr.s_addr;
    freeaddrinfo(result);

    // Set timeout
    struct timeval tv = { .tv_sec = 5, .tv_usec = 0 };
    setsockopt(printer_sock, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    setsockopt(printer_sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    ret = connect(printer_sock, (struct sockaddr *)&addr, sizeof(addr));
    if (ret < 0) {
        ESP_LOGE(TAG, "Failed to connect to printer: errno %d", errno);
        close(printer_sock);
        printer_sock = -1;
        return -1;
    }

    // Enable keepalive
    int keepalive = 1;
    setsockopt(printer_sock, SOL_SOCKET, SO_KEEPALIVE, &keepalive, sizeof(keepalive));

    ESP_LOGI(TAG, "Connected to printer");
    return 0;
}

int wifi_printer_send(const uint8_t *data, uint16_t len) {
    if (printer_sock < 0) {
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
            return -1;
        }
        sent += ret;
    }

    ESP_LOGI(TAG, "WiFi sent %d bytes to printer", sent);
    return sent;
}

int wifi_printer_read(uint8_t *buf, uint16_t bufsize) {
    if (printer_sock < 0) {
        ESP_LOGW(TAG, "Not connected to printer");
        return -1;
    }

    // Short timeout so we don't block the bridge
    struct timeval tv = { .tv_sec = 0, .tv_usec = 200000 };
    setsockopt(printer_sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    int ret = recv(printer_sock, buf, bufsize, 0);
    if (ret < 0) {
        // EAGAIN/EWOULDBLOCK means no response within timeout - that's OK
        return 0;
    }
    if (ret == 0) {
        ESP_LOGW(TAG, "Printer closed connection");
        close(printer_sock);
        printer_sock = -1;
        return 0;
    }

    ESP_LOGI(TAG, "WiFi read %d bytes", ret);
    return ret;
}

void wifi_printer_drain(void) {
    if (printer_sock < 0) return;
    uint8_t drain_buf[64];
    struct timeval tv = { .tv_sec = 0, .tv_usec = 10000 };
    setsockopt(printer_sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    while (recv(printer_sock, drain_buf, sizeof(drain_buf), 0) > 0) { }
    struct timeval tv_normal = { .tv_sec = 0, .tv_usec = 200000 };
    setsockopt(printer_sock, SOL_SOCKET, SO_RCVTIMEO, &tv_normal, sizeof(tv_normal));
}

void wifi_printer_close(void) {
    if (printer_sock >= 0) {
        close(printer_sock);
        printer_sock = -1;
        ESP_LOGI(TAG, "Printer connection closed");
    }
}

bool wifi_printer_is_connected(void) {
    return printer_sock >= 0;
}

// Cached model info from WiFi printer
static uint8_t cached_model_info[MODEL_INFO_MAX_SIZE];
static uint16_t cached_model_info_len = 0;

int wifi_printer_query_model_info(uint8_t *buf, uint16_t bufsize) {
    if (!wifi_printer_is_connected()) {
        ESP_LOGW(TAG, "Not connected to printer, cannot query model info");
        return -1;
    }

    // ESC # * 0A 00 — request model/firmware info
    const uint8_t cmd[] = {0x1B, 0x23, 0x2A, 0x0A, 0x00};
    int sent = wifi_printer_send(cmd, sizeof(cmd));
    if (sent < 0) {
        ESP_LOGE(TAG, "Failed to send model info query");
        return -1;
    }

    // Read response with generous timeout
    struct timeval tv = { .tv_sec = 2, .tv_usec = 0 };
    setsockopt(printer_sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    int n = recv(printer_sock, buf, bufsize, 0);

    // Restore normal timeout
    struct timeval tv_normal = { .tv_sec = 0, .tv_usec = 200000 };
    setsockopt(printer_sock, SOL_SOCKET, SO_RCVTIMEO, &tv_normal, sizeof(tv_normal));

    if (n < 0) {
        ESP_LOGW(TAG, "No model info response from printer");
        return -1;
    }
    if (n == 0) {
        ESP_LOGW(TAG, "Printer closed connection during model info query");
        return -1;
    }

    ESP_LOGI(TAG, "Got model info from printer: %d bytes", n);

    // Cache it
    if (n <= MODEL_INFO_MAX_SIZE) {
        memcpy(cached_model_info, buf, n);
        cached_model_info_len = n;
    }

    return n;
}

const uint8_t *wifi_printer_get_cached_model_info(uint16_t *len) {
    if (cached_model_info_len == 0) {
        *len = 0;
        return NULL;
    }
    *len = cached_model_info_len;
    return cached_model_info;
}
