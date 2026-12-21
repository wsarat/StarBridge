#ifndef NVS_SETTINGS_H
#define NVS_SETTINGS_H

#include <stdint.h>
#include <stdbool.h>

/* ─── Connection settings ─────────────────────────────────────── */
#define SETTINGS_MAC_LEN       6
#define SETTINGS_MAC_STR_LEN   18
#define SETTINGS_PRINTER_IP_MAX  40
#define SETTINGS_DEFAULT_PORT    9100
#define SETTINGS_DEFAULT_IP      ""   // none: set via web UI or found by scan

/* ─── Bridge mode (generic printer support) ───────────────────── */
#define SETTINGS_BRIDGE_MODE_STARMICRONICS   0  // Star TSP143 passthrough (default)
#define SETTINGS_BRIDGE_MODE_GENERIC         1  // Generic ESC/POS translation

/* ─── Settings struct (persisted in NVS) ─────────────────────── */
typedef struct {
    /* Printer connection (WiFi) */
    uint8_t  printer_mac[SETTINGS_MAC_LEN];   // 0 if unset
    char     printer_mac_str[SETTINGS_MAC_STR_LEN];
    char     printer_ip[SETTINGS_PRINTER_IP_MAX];  // cached IP (DHCP)
    uint16_t printer_port;

    /* WiFi STA config */
    char     wifi_ssid[32];
    char     wifi_pass[64];

    /* Bridge mode (generic printer support) */
    uint8_t  bridge_mode;         // 0=Star, 1=Generic ESC/POS
    char     printer_model[32];   // e.g. "XP-58", "HP_RT382"

    /* Translation layer runtime config (persisted in NVS) */
    bool     paper_present;       // true = report paper present (prevents hold-print stalls)
    uint32_t query_interval_ms;   // min ms between status queries (rate limit)

    /* Phase 2: also act as a WiFi Star printer on TCP port 9100 */
    bool     tcp_server_enabled;

    /* Second printer: a copy of every receipt (mirror_printer.h) */
    bool     mirror_enabled;
    uint8_t  mirror_type;                         // 0=Star, 1=ESC/POS
    char     mirror_ip[SETTINGS_PRINTER_IP_MAX];
    uint16_t mirror_port;
    uint8_t  mirror_mac[SETTINGS_MAC_LEN];        // 0 if unset
    char     mirror_mac_str[SETTINGS_MAC_STR_LEN];
} settings_t;

void settings_init(void);
void settings_load(settings_t *s);
void settings_save(const settings_t *s);
// Write only the printer IP and (if mac is non-NULL) MAC.  Use this from
// background discovery instead of settings_save(), which writes every field
// and would revert changes made in the web UI since the settings were loaded.
void settings_save_printer_location(const char *ip, const uint8_t *mac);
// Same for the second printer (its IP after it was found by MAC).
void settings_save_mirror_location(const char *ip);
void settings_reset(settings_t *s);

/* Admin password for the web UI (stored as a salted hash). */
bool settings_admin_is_set(void);
// Set (8..63 chars, checked by the caller) or remove (NULL/"") the password.
bool settings_admin_set(const char *password);
// True if password matches, or if no password is set.
bool settings_admin_check(const char *password);
void settings_mac_to_str(const uint8_t *mac, char *str, size_t len);
bool settings_str_to_mac(const char *str, uint8_t *mac);

#endif
