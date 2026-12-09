/* led_status.c — status LED (single WS2812 / SK6812, e.g. M5Stack ATOM Lite)
 *
 * Driven with the ESP-IDF RMT TX driver and a bytes encoder: one 24-bit
 * GRB frame per update.  A background task picks a blink pattern from the
 * bridge state every 100 ms.
 *
 * Patterns (highest priority first):
 *   Setup (AP) mode     red blink = no client, solid red = client connected
 *   Error               3 red blinks for 2 s after a failed print
 *   BT data flowing     green/blue alternating
 *   BT client connected solid blue
 *   Otherwise (no BT client), alternating every 2.5 s with "BT waiting"
 *   (3 blue blinks) once the SPP server is up:
 *     printer reachable     solid green
 *     WiFi up, no printer   1 green blink
 *     WiFi connecting       2 green blinks
 *     WiFi failed           3 green blinks
 */

#include "led_status.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "driver/rmt_tx.h"
#include "wifi_client.h"
#include "bt_spp_server.h"

static const char *TAG = "led";

#ifndef CONFIG_LED_GPIO
#define CONFIG_LED_GPIO 27
#endif

#define TICK_MS              100
#define BT_ACTIVE_TIMEOUT_MS 300
#define ERROR_SHOW_MS        2000

/* RMT at 10 MHz → 0.1 µs per tick.  WS2812/SK6812 bit timing:
 *   0 bit: 0.3 µs high, 0.9 µs low
 *   1 bit: 0.6 µs high, 0.6 µs low
 * The >80 µs low reset gap comes for free between 100 ms updates. */
#define RMT_RES_HZ (10 * 1000 * 1000)
#define T0H 3
#define T0L 9
#define T1H 6
#define T1L 6

static rmt_channel_handle_t s_chan = NULL;
static rmt_encoder_handle_t s_encoder = NULL;

static volatile TickType_t s_error_until = 0;
static volatile bool s_error_set = false;

void led_status_set_error(void) {
    s_error_until = xTaskGetTickCount() + pdMS_TO_TICKS(ERROR_SHOW_MS);
    s_error_set = true;
}

static bool error_active(void) {
    if (!s_error_set) return false;
    // Signed difference so tick-counter wraparound is handled.
    if ((int32_t)(s_error_until - xTaskGetTickCount()) > 0) return true;
    s_error_set = false;
    return false;
}

static void led_send_rgb(uint8_t r, uint8_t g, uint8_t b) {
    if (!s_chan) return;
    uint8_t grb[3] = { g, r, b };   // WS2812/SK6812 wire order
    rmt_transmit_config_t cfg = { .loop_count = 0 };
    if (rmt_transmit(s_chan, s_encoder, grb, sizeof(grb), &cfg) == ESP_OK) {
        rmt_tx_wait_all_done(s_chan, 10);
    }
}

static esp_err_t led_rmt_init(int gpio) {
    rmt_tx_channel_config_t chan_cfg = {
        .gpio_num = gpio,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = RMT_RES_HZ,
        .mem_block_symbols = 64,
        .trans_queue_depth = 2,
    };
    esp_err_t err = rmt_new_tx_channel(&chan_cfg, &s_chan);
    if (err != ESP_OK) return err;

    rmt_bytes_encoder_config_t enc_cfg = {
        .bit0 = { .level0 = 1, .duration0 = T0H, .level1 = 0, .duration1 = T0L },
        .bit1 = { .level0 = 1, .duration0 = T1H, .level1 = 0, .duration1 = T1L },
        .flags.msb_first = 1,
    };
    err = rmt_new_bytes_encoder(&enc_cfg, &s_encoder);
    if (err != ESP_OK) return err;

    return rmt_enable(s_chan);
}

typedef struct {
    uint8_t r, g, b;
    uint8_t ticks;   // duration in TICK_MS units
} step_t;

#define PATTERN(p) (p), (int)(sizeof(p) / sizeof((p)[0]))

static const step_t pattern_green_3x[] = {
    {0,255,0, 3},{0,0,0, 3},
    {0,255,0, 3},{0,0,0, 3},
    {0,255,0, 3},{0,0,0, 7},
};

static const step_t pattern_green_2x[] = {
    {0,255,0, 3},{0,0,0, 3},
    {0,255,0, 3},{0,0,0, 7},
};

static const step_t pattern_green_1x[] = {
    {0,255,0, 3},{0,0,0, 9},
};

static const step_t solid_green[] = {{0,255,0, 10}};

static const step_t solid_blue[] = {{0,0,255, 10}};

static const step_t pattern_bt_waiting[] = {
    {0,0,255, 3},{0,0,0, 3},
    {0,0,255, 3},{0,0,0, 3},
    {0,0,255, 3},{0,0,0, 5},
};

static const step_t pattern_bt_active[] = {
    {0,255,0, 2},{0,0,255, 2},
};

static const step_t pattern_error[] = {
    {255,0,0, 3},{0,0,0, 3},
    {255,0,0, 3},{0,0,0, 3},
    {255,0,0, 3},{0,0,0, 5},
};

static const step_t pattern_ap_noclient[] = {
    {255,0,0, 5},{0,0,0, 5},
};

static const step_t solid_red[] = {{255,0,0, 10}};

static void pick(const step_t **pat, int *steps, const step_t *p, int n) {
    *pat = p;
    *steps = n;
}

static void led_task(void *arg) {
    (void)arg;
    const step_t *cur_pat = NULL;
    int cur_steps = 0, cur_idx = -1, cur_rem = 0;

    // Alternation between the WiFi/printer pattern and "BT waiting".
    enum { PHASE_WIFI, PHASE_BT } phase = PHASE_WIFI;
    TickType_t phase_start = xTaskGetTickCount();

    led_send_rgb(0, 0, 0);

    while (1) {
        const step_t *pat = NULL;
        int steps = 0;

        if (wifi_is_setup_mode()) {
            wifi_sta_list_t list;
            bool has_client = (esp_wifi_ap_get_sta_list(&list) == ESP_OK && list.num > 0);
            if (has_client) pick(&pat, &steps, PATTERN(solid_red));
            else            pick(&pat, &steps, PATTERN(pattern_ap_noclient));
        } else {
            bool bt_ok = bt_spp_is_connected();

            if (error_active()) {
                pick(&pat, &steps, PATTERN(pattern_error));
            } else if (bt_ok && bt_spp_is_active(BT_ACTIVE_TIMEOUT_MS)) {
                pick(&pat, &steps, PATTERN(pattern_bt_active));
            } else if (bt_ok) {
                pick(&pat, &steps, PATTERN(solid_blue));
            } else {
                bool bt_ready = bt_spp_is_ready();
                TickType_t now = xTaskGetTickCount();
                if (bt_ready && (now - phase_start) >= pdMS_TO_TICKS(2500)) {
                    phase_start = now;
                    phase = (phase == PHASE_WIFI) ? PHASE_BT : PHASE_WIFI;
                }

                if (bt_ready && phase == PHASE_BT) {
                    pick(&pat, &steps, PATTERN(pattern_bt_waiting));
                } else if (network_printer_available_flag()) {
                    // The printer socket is only open during a job, so use
                    // the 5-second availability probe result.
                    pick(&pat, &steps, PATTERN(solid_green));
                } else if (wifi_is_connected()) {
                    pick(&pat, &steps, PATTERN(pattern_green_1x));
                } else if (wifi_is_connecting()) {
                    pick(&pat, &steps, PATTERN(pattern_green_2x));
                } else {
                    pick(&pat, &steps, PATTERN(pattern_green_3x));
                }
            }
        }

        if (pat != cur_pat) {
            cur_pat = pat;
            cur_steps = steps;
            cur_idx = -1;
            cur_rem = 0;
        }

        if (cur_rem <= 0) {
            cur_idx = (cur_idx + 1) % cur_steps;
            cur_rem = cur_pat[cur_idx].ticks;
        }

        led_send_rgb(cur_pat[cur_idx].r, cur_pat[cur_idx].g, cur_pat[cur_idx].b);
        cur_rem--;
        vTaskDelay(pdMS_TO_TICKS(TICK_MS));
    }
}

void led_status_init(void) {
    esp_err_t err = led_rmt_init(CONFIG_LED_GPIO);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "LED init on GPIO %d failed: %s", CONFIG_LED_GPIO, esp_err_to_name(err));
        return;
    }
    xTaskCreatePinnedToCore(led_task, "led", 3072, NULL, 1, NULL, 0);
    ESP_LOGI(TAG, "LED status on GPIO %d", CONFIG_LED_GPIO);
}
