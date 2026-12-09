#ifndef BT_SPP_SERVER_H
#define BT_SPP_SERVER_H

#include <stdint.h>
#include <stdbool.h>

// Star Micronics OUI: 00:11:62
// Custom suffix to avoid collision with real Star devices
#define STAR_OUI_B0 0x00
#define STAR_OUI_B1 0x11
#define STAR_OUI_B2 0x62
#define STAR_OUI_B3 0x72
#define STAR_OUI_B4 0x5A
#define STAR_OUI_B5 0x40  // Custom suffix

#define SPP_CHANNEL   1
#define PRINTER_COD   0x040680  // Imaging / Printer

// Get printer name (last 5 hex digits from hw BT MAC)
const char* bt_get_printer_name(void);

// Initialize Bluetooth with Star OUI MAC
void bt_init_with_star_mac(void);

// Start SPP server
void bt_spp_start(void);

// Send data to connected client
int bt_spp_send(const uint8_t *data, uint16_t len);

// Receive data from BT client (returns 0 on success, -1 on timeout)
int bt_spp_receive(uint8_t **data, uint16_t *len, uint32_t timeout_ms);

// Free received data buffer
void bt_spp_free(uint8_t *data);

// Check if client is connected
bool bt_spp_is_connected(void);

// Get connected client's BT MAC address (6 bytes)
// Returns pointer to internal buffer, or NULL if not connected
const uint8_t *bt_spp_get_client_mac(void);

// Changes every time a new client connects (0 = no connection yet).
uint32_t bt_spp_connection_id(void);

// SPP server is up and listening for clients.
bool bt_spp_is_ready(void);

// Data was received from or sent to the client within the last timeout_ms.
bool bt_spp_is_active(uint32_t timeout_ms);

#endif // BT_SPP_SERVER_H
