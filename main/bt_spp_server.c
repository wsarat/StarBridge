#include <string.h>
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_bt_device.h"
#include "esp_gap_bt_api.h"
#include "esp_spp_api.h"
#include "esp_mac.h"
#include "esp_efuse.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "bt_spp_server.h"

static const char *TAG = "bt_spp";

// Printer name buffer (last 5 hex digits from hw BT MAC)
static char printer_name[16] = {0};

// SPP connection state
static uint32_t spp_handle = 0;
static bool spp_connected = false;
static uint8_t client_mac[6] = {0};
static bool client_mac_valid = false;
// Incremented on every new client connection, so the BT task can reset
// per-connection state (ETB counter, model info) even if it never sees the
// disconnected state in between.
static volatile uint32_t s_conn_id = 0;
// SPP server is listening (for the status LED).
static volatile bool s_spp_ready = false;
// Tick of the last data received from / sent to the client.
static volatile TickType_t s_last_data_tick = 0;

uint32_t bt_spp_connection_id(void) {
    return s_conn_id;
}

// Data receive queue (passes pointer + length)
typedef struct {
    uint8_t *data;
    uint16_t len;
} bt_rx_item_t;

static QueueHandle_t bt_rx_queue = NULL;
#define BT_RX_QUEUE_SIZE 50

const char* bt_get_printer_name(void) {
    return printer_name;
}

// GAP callback
static void bt_gap_cb(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param) {
    switch (event) {
    case ESP_BT_GAP_AUTH_CMPL_EVT:
        ESP_LOGI(TAG, "Auth complete: %s",
                 param->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS ? "OK" : "FAIL");
        break;

    case ESP_BT_GAP_PIN_REQ_EVT:
        ESP_LOGI(TAG, "PIN request from " MACSTR, MAC2STR(param->pin_req.bda));
        esp_bt_pin_code_t pin = {0x30, 0x30, 0x30, 0x30};  // "0000"
        esp_bt_gap_pin_reply(param->pin_req.bda, true, 4, pin);
        break;

    case ESP_BT_GAP_CFM_REQ_EVT:
        ESP_LOGI(TAG, "SSP confirm request");
        esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, true);
        break;

    case ESP_BT_GAP_KEY_REQ_EVT:
        ESP_LOGI(TAG, "Key request from " MACSTR, MAC2STR(param->key_req.bda));
        // Key request - just accept it
        break;

    case ESP_BT_GAP_MODE_CHG_EVT:
        ESP_LOGI(TAG, "Mode changed: discoverable=%d connectable=%d",
                 param->mode_chg.mode & 0x02,
                 param->mode_chg.mode & 0x01);
        break;

    default:
        ESP_LOGI(TAG, "GAP event: %d", event);
        break;
    }
}

// Set printer Class of Device (0x040680).
// NOTE: esp_spp_enhanced_init() runs bta_jv_enable() which OVERWRITES the
// major/minor CoD to 0x1F00 (unclassified) — see espressif/esp-idf#13286.
// So this must be called AFTER ESP_SPP_INIT_EVT / SPP start, not just at init.
static void set_printer_cod(void) {
    //   service  = Rendering (0x20)
    //   major    = Imaging   (6)
    //   minor    = Printer   (0x20)  -> device class 0x0680
    // Android matches BluetoothClass.Device.PRINTER (1664 = 0x0680).
    esp_bt_cod_t cod = {0};
    cod.minor = 0x20;
    cod.major = ESP_BT_COD_MAJOR_DEV_IMAGING;
    cod.service = ESP_BT_COD_SRVC_RENDERING;
    esp_err_t ret = esp_bt_gap_set_cod(cod, ESP_BT_SET_COD_ALL);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Set COD failed: %d", ret);
    }

    esp_bt_cod_t cur_cod = {0};
    if (esp_bt_gap_get_cod(&cur_cod) == ESP_OK) {
        ESP_LOGI(TAG, "Active COD: service=%d major=%d minor=0x%02X",
                 cur_cod.service, cur_cod.major, cur_cod.minor);
    }
}

// SPP callback
static void spp_cb(esp_spp_cb_event_t event, esp_spp_cb_param_t *param) {
    switch (event) {
    case ESP_SPP_INIT_EVT:
        ESP_LOGI(TAG, "SPP initialized");
        // SPP stack init overwrote CoD — restore printer class now
        set_printer_cod();
        break;

    case ESP_SPP_START_EVT:
        ESP_LOGI(TAG, "SPP server started");
        s_spp_ready = true;
        // bta_av registration can overwrite CoD again — restore + re-announce
        set_printer_cod();
        esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);
        break;

    case ESP_SPP_DISCOVERY_COMP_EVT:
        ESP_LOGI(TAG, "Discovery complete");
        break;

    case ESP_SPP_OPEN_EVT:
        ESP_LOGI(TAG, "SPP client connected");
        spp_handle = param->open.handle;
        spp_connected = true;
        memcpy(client_mac, param->open.rem_bda, 6);
        client_mac_valid = true;
        ESP_LOGI(TAG, "Client MAC: " MACSTR, MAC2STR(client_mac));
        break;

    case ESP_SPP_CLOSE_EVT:
        ESP_LOGI(TAG, "SPP client disconnected");
        spp_connected = false;
        spp_handle = 0;
        client_mac_valid = false;
        memset(client_mac, 0, sizeof(client_mac));
        break;

    case ESP_SPP_DATA_IND_EVT: {
        s_last_data_tick = xTaskGetTickCount();
        if (param->data_ind.len > 0 && param->data_ind.data) {
            uint8_t *buf = malloc(param->data_ind.len);
            if (buf) {
                memcpy(buf, param->data_ind.data, param->data_ind.len);
                bt_rx_item_t item = { .data = buf, .len = param->data_ind.len };
                if (xQueueSend(bt_rx_queue, &item, 0) != pdTRUE) {
                    ESP_LOGW(TAG, "RX queue full, dropping data");
                    free(buf);
                }
            }
        }
        break;
    }

    case ESP_SPP_CONG_EVT:
        if (param->cong.cong) {
            ESP_LOGW(TAG, "Congestion ON");
        }
        break;

    case ESP_SPP_WRITE_EVT:
        break;

    case ESP_SPP_SRV_OPEN_EVT:
        // Server role: this (not ESP_SPP_OPEN_EVT) is the event an incoming
        // tablet connection produces, so record the client here.
        ESP_LOGI(TAG, "Server opened, handle=%lu", param->srv_open.handle);
        spp_handle = param->srv_open.handle;
        memcpy(client_mac, param->srv_open.rem_bda, 6);
        client_mac_valid = true;
        spp_connected = true;
        s_conn_id++;
        ESP_LOGI(TAG, "Client MAC: " MACSTR, MAC2STR(client_mac));
        break;

    default:
        ESP_LOGI(TAG, "SPP event: %d", event);
        break;
    }
}

void bt_init_with_star_mac(void) {
    ESP_LOGI(TAG, "Initializing Bluetooth with Star OUI MAC...");

    // Create RX queue
    bt_rx_queue = xQueueCreate(BT_RX_QUEUE_SIZE, sizeof(bt_rx_item_t));

    // Read EFUSE MAC for printer name BEFORE setting Star OUI
    uint8_t hw_mac[6];
    esp_err_t efuse_ret = esp_efuse_mac_get_default(hw_mac);
    if (efuse_ret == ESP_OK) {
        snprintf(printer_name, sizeof(printer_name), "TSP100IV-%02X%02X%02X",
                 hw_mac[3], hw_mac[4], hw_mac[5]);
        ESP_LOGI(TAG, "EFUSE MAC: " MACSTR, MAC2STR(hw_mac));
    } else {
        strcpy(printer_name, "TSP100IV-?????");
        ESP_LOGW(TAG, "Could not read EFUSE MAC: %d", efuse_ret);
    }

    // Set Star OUI MAC address BEFORE controller init
    uint8_t star_mac[6] = {
        STAR_OUI_B0, STAR_OUI_B1, STAR_OUI_B2,
        STAR_OUI_B3, STAR_OUI_B4, STAR_OUI_B5
    };
    esp_err_t ret_mac = esp_base_mac_addr_set(star_mac);
    ESP_LOGI(TAG, "Set base MAC result: %d (MAC: " MACSTR ")", ret_mac, MAC2STR(star_mac));

    // Classic Bluetooth only (SPP): BLE is never used, and its controller
    // memory goes back to the heap, which the WiFi + BT + web server need.
    ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_BLE));
    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bt_controller_init(&bt_cfg));
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT));

    // Initialize Bluedroid
    ESP_ERROR_CHECK(esp_bluedroid_init());
    ESP_ERROR_CHECK(esp_bluedroid_enable());

    // Verify the BT MAC is now Star OUI
    const uint8_t *bt_mac = esp_bt_dev_get_address();
    if (bt_mac) {
        ESP_LOGI(TAG, "BT MAC: " MACSTR, MAC2STR(bt_mac));
    }

    // Set device name
    ESP_ERROR_CHECK(esp_bt_gap_set_device_name(printer_name));
    ESP_LOGI(TAG, "Device name: %s", printer_name);

    // Set Class of Device = 0x040680
    //   service  = Rendering (0x20)
    //   major    = Imaging   (6)
    //   minor    = Printer   (0x20)  -> device class 0x0680
    // Android matches BluetoothClass.Device.PRINTER (0x0680) on major+minor,
    // so the imaging Printer minor class (0x20) is required to be listed
    // as a Bluetooth printer. ESP_BT_SET_COD_ALL also writes service bits.
    esp_bt_cod_t cod = {0};
    cod.minor = 0x20;                                // Imaging minor: Printer
    cod.major = ESP_BT_COD_MAJOR_DEV_IMAGING;        // Major device class: Imaging (6)
    cod.service = ESP_BT_COD_SRVC_RENDERING;         // Service class: Rendering (0x20)
    esp_err_t ret = esp_bt_gap_set_cod(cod, ESP_BT_SET_COD_ALL);
    ESP_LOGI(TAG, "Set COD result: %d", ret);

    // Verify what the controller actually reports
    esp_bt_cod_t cur_cod = {0};
    if (esp_bt_gap_get_cod(&cur_cod) == ESP_OK) {
        ESP_LOGI(TAG, "Active COD: service=%d major=%d minor=0x%02X",
                 cur_cod.service, cur_cod.major, cur_cod.minor);
    }

    // Register GAP callback
    ESP_ERROR_CHECK(esp_bt_gap_register_callback(bt_gap_cb));

    // Register SPP callback
    ESP_ERROR_CHECK(esp_spp_register_callback(spp_cb));

    ESP_LOGI(TAG, "Bluetooth initialized with Star OUI MAC");
}

void bt_spp_start(void) {
    ESP_LOGI(TAG, "Starting SPP server...");

    // Initialize SPP with callback mode
    esp_spp_cfg_t spp_cfg = {
        .mode = ESP_SPP_MODE_CB,
        .enable_l2cap_ertm = false,
        .tx_buffer_size = 0,
    };
    ESP_ERROR_CHECK(esp_spp_enhanced_init(&spp_cfg));

    // Start SPP server
    esp_spp_sec_t sec_mask = ESP_SPP_SEC_AUTHENTICATE;
    esp_spp_role_t role = ESP_SPP_ROLE_SLAVE;
    esp_spp_start_srv(sec_mask, role, 0, "Serial Port");

    // Set discoverable + connectable
    esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);

    ESP_LOGI(TAG, "SPP server started on channel %d", SPP_CHANNEL);
}

int bt_spp_send(const uint8_t *data, uint16_t len) {
    if (!spp_connected || spp_handle == 0) {
        ESP_LOGW(TAG, "Not connected, cannot send data");
        return -1;
    }

    esp_err_t ret = esp_spp_write(spp_handle, len, (uint8_t *)data);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to write data: %d", ret);
        return -1;
    }

    s_last_data_tick = xTaskGetTickCount();
    ESP_LOGI(TAG, "Sent %d bytes", len);
    return len;
}

bool bt_spp_is_ready(void) {
    return s_spp_ready;
}

bool bt_spp_is_active(uint32_t timeout_ms) {
    if (!spp_connected || s_last_data_tick == 0) return false;
    return (xTaskGetTickCount() - s_last_data_tick) < pdMS_TO_TICKS(timeout_ms);
}

bool bt_spp_is_connected(void) {
    return spp_connected;
}

const uint8_t *bt_spp_get_client_mac(void) {
    if (!client_mac_valid) {
        return NULL;
    }
    return client_mac;
}

int bt_spp_receive(uint8_t **data, uint16_t *len, uint32_t timeout_ms) {
    bt_rx_item_t item;
    if (xQueueReceive(bt_rx_queue, &item, pdMS_TO_TICKS(timeout_ms)) == pdTRUE) {
        *data = item.data;
        *len = item.len;
        return 0;
    }
    return -1;
}

void bt_spp_free(uint8_t *data) {
    if (data) {
        free(data);
    }
}
