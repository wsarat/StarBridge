#ifndef WIFI_CLIENT_H
#define WIFI_CLIENT_H

#include <stdint.h>
#include <stdbool.h>

// WiFi printer configuration
#define WIFI_PRINTER_IP   "192.168.7.232"
#define WIFI_PRINTER_PORT 9100

// Max model info response size
#define MODEL_INFO_MAX_SIZE 64

// Initialize WiFi in station mode
void wifi_init_sta(void);

// Connect to WiFi printer via TCP
int wifi_printer_connect(void);

// Send data to WiFi printer
int wifi_printer_send(const uint8_t *data, uint16_t len);

// Read data from WiFi printer
int wifi_printer_read(uint8_t *buf, uint16_t bufsize);

// Drain any pending data in the socket receive buffer (short timeout)
void wifi_printer_drain(void);

// Close WiFi printer connection
void wifi_printer_close(void);

// Check if WiFi printer is connected
bool wifi_printer_is_connected(void);

// Query model info from WiFi printer (sends ESC # * 0A 00, reads response)
// Returns length of response, or -1 on error
int wifi_printer_query_model_info(uint8_t *buf, uint16_t bufsize);

// Get cached model info from last WiFi printer query
// Returns pointer to cached data and sets len to cached length, or NULL if not cached
const uint8_t *wifi_printer_get_cached_model_info(uint16_t *len);

#endif // WIFI_CLIENT_H
