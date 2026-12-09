/* tcp_server.c — see tcp_server.h */

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "lwip/sockets.h"
#include "lwip/inet.h"
#include "tcp_server.h"
#include "frontend.h"

static const char *TAG = "tcp_srv";

#define TCP_BUF_SIZE         8192
#define TCP_CLIENT_IDLE_MS   60000   // drop a client silent for this long

static volatile bool s_running = false;
static volatile int  s_client_fd = -1;
static char s_client_ip[16] = "";

bool tcp_server_running(void) {
    return s_running;
}

const char *tcp_server_client(void) {
    return s_client_fd >= 0 ? s_client_ip : "";
}

// Reply channel for the connected TCP client (see client_io.h).
static int tcp_client_send(const uint8_t *data, uint16_t len) {
    int fd = s_client_fd;
    if (fd < 0) return -1;
    uint16_t sent = 0;
    while (sent < len) {
        int r = send(fd, data + sent, len - sent, 0);
        if (r <= 0) return -1;
        sent += r;
    }
    return sent;
}

static void serve_client(frontend_t *f, int fd, uint32_t conn_key) {
    struct timeval tv = { .tv_sec = 0, .tv_usec = 20000 };   // 20 ms idle tick
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    int one = 1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));  // status replies go out at once

    f->conn_key = conn_key;
    f->client_mac = NULL;
    strncpy(f->client, s_client_ip, sizeof(f->client) - 1);
    f->client[sizeof(f->client) - 1] = 0;
    f->buf_len = 0;
    f->holding_tail = false;

    uint8_t rx[1024];
    TickType_t last_rx = xTaskGetTickCount();
    while (1) {
        int r = recv(fd, rx, sizeof(rx), 0);
        if (r > 0) {
            last_rx = xTaskGetTickCount();
            frontend_on_data(f, rx, (uint16_t)r);
        } else if (r < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            frontend_on_idle(f, false);
            if ((xTaskGetTickCount() - last_rx) > pdMS_TO_TICKS(TCP_CLIENT_IDLE_MS)) {
                ESP_LOGI(TAG, "Client %s idle - closing", s_client_ip);
                break;
            }
        } else {
            break;   // closed by the client, or an error
        }
    }
    frontend_on_idle(f, true);   // process whatever is left
}

static void tcp_server_task(void *arg) {
    (void)arg;
    static frontend_t f;
    if (!frontend_init(&f, "TCP", tcp_client_send, TCP_BUF_SIZE)) {
        ESP_LOGE(TAG, "Out of memory for TCP buffer");
        vTaskDelete(NULL);
        return;
    }

    int ls = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (ls < 0) {
        ESP_LOGE(TAG, "socket() failed: errno %d", errno);
        vTaskDelete(NULL);
        return;
    }
    int one = 1;
    setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    struct sockaddr_in addr = {
        .sin_family = AF_INET,
        .sin_port = htons(TCP_SERVER_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    if (bind(ls, (struct sockaddr *)&addr, sizeof(addr)) < 0 || listen(ls, 1) < 0) {
        ESP_LOGE(TAG, "bind/listen on port %d failed: errno %d", TCP_SERVER_PORT, errno);
        close(ls);
        vTaskDelete(NULL);
        return;
    }
    s_running = true;
    ESP_LOGI(TAG, "Listening on port %d (Star WiFi printer emulation)", TCP_SERVER_PORT);

    uint32_t seq = 0;
    while (1) {
        struct sockaddr_in peer;
        socklen_t plen = sizeof(peer);
        int fd = accept(ls, (struct sockaddr *)&peer, &plen);
        if (fd < 0) {
            ESP_LOGW(TAG, "accept() failed: errno %d", errno);
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
        inet_ntoa_r(peer.sin_addr, s_client_ip, sizeof(s_client_ip));
        s_client_fd = fd;
        ESP_LOGI(TAG, "Client connected: %s", s_client_ip);

        // conn_key: top bit set so it never equals a Bluetooth connection id.
        seq = (seq + 1) & 0x7FFFFFFF;
        serve_client(&f, fd, 0x80000000u | seq);

        s_client_fd = -1;
        close(fd);
        ESP_LOGI(TAG, "Client disconnected: %s", s_client_ip);
    }
}

void tcp_server_start(void) {
    xTaskCreatePinnedToCore(tcp_server_task, "tcp_srv", 6144, NULL, 3, NULL, 1);
}
