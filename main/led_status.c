#include "led_status.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "hal/rmt_hal.h"
#include "hal/rmt_ll.h"
#include "soc/rmt_struct.h"
#include "soc/gpio_sig_map.h"
#include "esp32/rom/gpio.h"
#include "esp_private/periph_ctrl.h"
#include "wifi_client.h"
#include "bt_spp_server.h"

static const char *TAG = "led";

#ifndef CONFIG_LED_GPIO
#define CONFIG_LED_GPIO 27
#endif

#define TICK_MS 100
#define RMT_CH 0
#define MEM_WORDS 64
#define BT_ACTIVE_TIMEOUT_MS 300

#define T0H 3
#define T0L 9
#define T1H 6
#define T1L 6

extern uint32_t RMTMEM[];

static TickType_t error_until_tick = 0;

void led_status_set_error(void) {
    error_until_tick = xTaskGetTickCount() + pdMS_TO_TICKS(2000);
}

static void rmt_send_grb(uint8_t r, uint8_t g, uint8_t b) {
    while (RMT.conf_ch[RMT_CH].conf1.tx_start) { }

    uint8_t grb[] = { g, r, 0, b };
    uint32_t *mem = &RMTMEM[RMT_CH * MEM_WORDS];

    for (int i = 0; i < MEM_WORDS; i++) mem[i] = 0;

    for (int i = 0; i < 32; i++) {
        int byte_idx = i / 8;
        int bit = (grb[byte_idx] >> (7 - i % 8)) & 1;
        mem[i] = (bit ? ((T1H << 0) | (1 << 15) | (T1L << 16) | (0 << 31))
                      : ((T0H << 0) | (1 << 15) | (T0L << 16) | (0 << 31)));
    }

    rmt_ll_tx_reset_pointer(&RMT, RMT_CH);
    rmt_ll_tx_start(&RMT, RMT_CH);
}

static void rmt_init(int gpio) {
    PERIPH_RCC_ATOMIC() {
        rmt_ll_enable_bus_clock(0, true);
        rmt_ll_reset_register(0);
    }

    rmt_hal_context_t hal = { .regs = &RMT };
    rmt_hal_init(&hal);

    rmt_ll_set_group_clock_src(&RMT, RMT_CH, RMT_CLK_SRC_APB, 8, 0, 0);
    rmt_ll_tx_reset_channels_clock_div(&RMT, 1 << RMT_CH);
    rmt_ll_tx_set_channel_clock_div(&RMT, RMT_CH, 8);
    rmt_ll_tx_set_mem_blocks(&RMT, RMT_CH, 1);
    rmt_ll_tx_reset_pointer(&RMT, RMT_CH);
    rmt_ll_tx_enable_loop(&RMT, RMT_CH, false);
    rmt_ll_tx_fix_idle_level(&RMT, RMT_CH, 0, true);

    rom_gpio_pad_select_gpio(gpio);
    rom_gpio_matrix_out(gpio, RMT_SIG_OUT0_IDX, 0, 0);
}

typedef struct {
    uint8_t r, g, b;
    uint8_t ticks;
} step_t;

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

static const step_t *cur_pat;
static int cur_steps, cur_idx, cur_rem;

static void led_task(void *arg) {
    vTaskDelay(pdMS_TO_TICKS(50));

    rmt_send_grb(0,0,0);
    vTaskDelay(pdMS_TO_TICKS(100));

    while (1) {
        const step_t *prev_pat = cur_pat;
        bool setup = wifi_is_setup_mode();

        if (setup) {
            wifi_sta_list_t list;
            bool has_client = (esp_wifi_ap_get_sta_list(&list) == ESP_OK && list.num > 0);
            if (has_client) {
                cur_pat = solid_red;
                cur_steps = 1;
            } else {
                cur_pat = pattern_ap_noclient;
                cur_steps = sizeof(pattern_ap_noclient) / sizeof(pattern_ap_noclient[0]);
            }
        } else {
            bool in_error = (xTaskGetTickCount() < error_until_tick);
            bool wifi_ok = wifi_is_connected();
            bool wifi_connecting = wifi_is_connecting();
            bool bt_ok = bt_spp_is_connected();
            // On-demand TCP: the printer socket is only open during a print
            // job, so "is_connected" would almost always be false here.  Use
            // the 5-second availability probe result instead.
            bool printer_ok = network_printer_available_flag();
            bool bt_active = bt_spp_is_active(BT_ACTIVE_TIMEOUT_MS);
            bool bt_ready = bt_spp_is_ready();

            if (in_error) {
                cur_pat = pattern_error;
                cur_steps = sizeof(pattern_error) / sizeof(pattern_error[0]);
            } else if (bt_ok && bt_active) {
                cur_pat = pattern_bt_active;
                cur_steps = sizeof(pattern_bt_active) / sizeof(pattern_bt_active[0]);
            } else if (bt_ok) {
                cur_pat = solid_blue;
                cur_steps = 1;
            } else {
                static enum { PHASE_WIFI, PHASE_BT } phase = PHASE_WIFI;
                static uint32_t phase_start = 0;
                uint32_t now = xTaskGetTickCount();
                if (bt_ready && (now - phase_start) >= pdMS_TO_TICKS(2500)) {
                    phase_start = now;
                    phase = (phase == PHASE_WIFI) ? PHASE_BT : PHASE_WIFI;
                }
                bool bt_phase = (phase == PHASE_BT) && bt_ready;

                if (bt_phase) {
                    cur_pat = pattern_bt_waiting;
                    cur_steps = sizeof(pattern_bt_waiting) / sizeof(pattern_bt_waiting[0]);
                } else if (printer_ok) {
                    cur_pat = solid_green;
                    cur_steps = 1;
                } else if (wifi_ok) {
                    cur_pat = pattern_green_1x;
                    cur_steps = sizeof(pattern_green_1x) / sizeof(pattern_green_1x[0]);
                } else if (wifi_connecting) {
                    cur_pat = pattern_green_2x;
                    cur_steps = sizeof(pattern_green_2x) / sizeof(pattern_green_2x[0]);
                } else if (bt_ready) {
                    cur_pat = pattern_bt_waiting;
                    cur_steps = sizeof(pattern_bt_waiting) / sizeof(pattern_bt_waiting[0]);
                } else {
                    cur_pat = pattern_green_3x;
                    cur_steps = sizeof(pattern_green_3x) / sizeof(pattern_green_3x[0]);
                }
            }
        }

        if (cur_pat != prev_pat) {
            cur_rem = 0;
            cur_idx = -1;
            prev_pat = cur_pat;
        }

        if (cur_rem <= 0) {
            cur_idx = (cur_idx + 1) % cur_steps;
            cur_rem = cur_pat[cur_idx].ticks;
        }

        rmt_send_grb(cur_pat[cur_idx].r, cur_pat[cur_idx].g, cur_pat[cur_idx].b);
        cur_rem--;
        vTaskDelay(pdMS_TO_TICKS(TICK_MS));
    }
}

void led_status_init(void) {
    rmt_init(CONFIG_LED_GPIO);
    rmt_send_grb(0, 0, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    xTaskCreatePinnedToCore(led_task, "led", 2048, NULL, 1, NULL, 0);
    ESP_LOGI(TAG, "LED status on GPIO %d", CONFIG_LED_GPIO);
}
