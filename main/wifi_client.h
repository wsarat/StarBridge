#ifndef WIFI_CLIENT_H
#define WIFI_CLIENT_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_netif.h"

#define MODEL_INFO_MAX_SIZE 64
#define PRINTER_MAC_LEN     6

void wifi_init_sta(void);
void wifi_init_ap(void);
bool wifi_is_setup_mode(void);
esp_netif_t *wifi_get_sta_netif(void);

int  wifi_printer_connect(void);
int  wifi_printer_send(const uint8_t *data, uint16_t len);
int  wifi_printer_read(uint8_t *buf, uint16_t bufsize);
void wifi_printer_drain(void);
void wifi_printer_close(void);
bool wifi_printer_is_connected(void);

int  wifi_printer_query_model_info(uint8_t *buf, uint16_t bufsize);
const uint8_t *wifi_printer_get_cached_model_info(uint16_t *len);

// Scan subnet for printers on port 9100, returns count (max results)
// For each found printer, fills ip, mac (from ARP cache)
int  wifi_printer_scan(uint32_t base_ip, uint32_t netmask,
                       char results[][16], uint8_t macs[][PRINTER_MAC_LEN],
                       int max_results);

// Find a printer by MAC, returns 0 and fills ip if found
int  wifi_printer_find_by_mac(const uint8_t *mac, char *ip_out, size_t ip_len);

#endif
