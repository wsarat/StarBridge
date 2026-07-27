#ifndef NVS_SETTINGS_H
#define NVS_SETTINGS_H

#include <stdint.h>
#include <stdbool.h>

#define SETTINGS_MAC_LEN       6
#define SETTINGS_MAC_STR_LEN   18
#define SETTINGS_PRINTER_IP_MAX  40
#define SETTINGS_DEFAULT_PORT    9100
#define SETTINGS_DEFAULT_IP      "192.168.7.232"

typedef struct {
    uint8_t  printer_mac[SETTINGS_MAC_LEN];   // 0 if unset
    char     printer_mac_str[SETTINGS_MAC_STR_LEN];
    char     printer_ip[SETTINGS_PRINTER_IP_MAX];  // cached IP
    uint16_t printer_port;
    char     wifi_ssid[32];
    char     wifi_pass[64];
} settings_t;

void settings_init(void);
void settings_load(settings_t *s);
void settings_save(const settings_t *s);
void settings_reset(settings_t *s);
void settings_mac_to_str(const uint8_t *mac, char *str, size_t len);
bool settings_str_to_mac(const char *str, uint8_t *mac);

#endif
