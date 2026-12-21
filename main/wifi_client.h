#ifndef WIFI_CLIENT_H
#define WIFI_CLIENT_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_netif.h"

#define MODEL_INFO_MAX_SIZE 64
#define PRINTER_MAC_LEN     6
#define ASB_STATUS_LEN      9

/* An open print session is closed after this long with no traffic, so other
 * devices can use the same printer.  A receipt is forwarded as many chunks,
 * so this must be longer than the gap between chunks of one job. */
#define NETWORK_PRINTER_IDLE_TIMEOUT_MS 3000

void wifi_init_sta(void);
void wifi_init_ap(void);
bool wifi_is_setup_mode(void);
const char *wifi_get_hostname(void);   // "StarBridge-XXXX" (last 2 MAC bytes)
bool wifi_is_connected(void);    // STA has an IP
bool wifi_is_connecting(void);   // STA still trying (first WIFI_MAX_RETRY attempts)
esp_netif_t *wifi_get_sta_netif(void);

// Open a TCP connection with a bounded connect time (3 s) and 5 s send /
// receive timeouts.  Returns the socket or -1.
int net_tcp_connect(const char *ip, uint16_t port);

/* ── Network printer: on-demand connect, query, and close ───────────── */
// Recursive lock around the shared print-session socket.  All
// network_printer_* session calls take it internally; hold it yourself only
// to make a multi-step sequence (check -> connect -> send -> read) atomic.
void network_printer_lock(void);
void network_printer_unlock(void);

// Send a plain-text test receipt.  0 = sent, -1 = printer offline,
// -2 = send failed.
int  network_printer_test_print(void);

// Find the printer by its saved MAC and update the cached IP; with no MAC
// saved, adopt the only printer found on the subnet.  Slow (subnet scan);
// background tasks only.  Returns 0 if found.
int  network_printer_rediscover(void);

// Connect to target printer on LAN (port 9100). Cached IP used first,
// then MAC-scan fallback.  Returns 0 on success, -1 otherwise.
int  network_printer_connect(void);

// Reset the idle timer for the open session (called after each successful send).
void network_printer_touch(void);

// True when an open session has been idle longer than
// NETWORK_PRINTER_IDLE_TIMEOUT_MS and should be closed.
bool network_printer_session_idle_expired(void);

// Result of the most recent 5-second availability probe.  Set by the status
// task in main.c, readable by LED status / web UI.
bool network_printer_available_flag(void);

// Send ESC/POS data to an already-connected printer socket.
int  network_printer_send(const uint8_t *data, uint16_t len);

// Read a response from the printer socket.
int  network_printer_read(uint8_t *buf, uint16_t bufsize);

// Drain any stale bytes still sitting in the socket read buffer.
void network_printer_drain(void);

// Explicitly close the TCP socket back to the printer.
void network_printer_close(void);

// True when a persistent session is currently open (rarely used now).
bool network_printer_is_connected(void);

// ── On-demand status query (connect → query ASB → close) ─────────────
// Connects to the printer, sends an ESC/POS peripheral-polling status
// request (ESC GS ETX s=4 or DLE EOT n), reads the 9-byte ASB response,
// then immediately closes the socket.  Caller owns the buffer.
int  network_printer_query_status(uint8_t *buf, uint16_t bufsize);

// ── Quick health check (connect → probe → close) ────────────────────
// Connects to port 9100 with a short timeout, sends a minimal status
// probe (DLE EOT  n=1).  If the printer responds, it is "available".
// Closes the socket either way and returns true/false.
bool network_printer_is_available(void);

/* ── Network scan helpers (LAN discovery, static only) ──────────────── */
// Scan subnet for printers on port 9100, returns count (max results).
// For each found printer, fills IP + MAC (from ARP cache).
int  network_printer_scan(uint32_t base_ip, uint32_t netmask,
                          char results[][16], uint8_t macs[][PRINTER_MAC_LEN],
                          int max_results);

// Find a printer by its MAC, returns 0 and fills IP if found.
int  network_printer_find_by_mac(const uint8_t *mac, char *ip_out, size_t ip_len);

/* ── Model-info cache (legacy — transient session only) ────────────── */
int  network_printer_query_model_info(uint8_t *buf, uint16_t bufsize);
const uint8_t *network_printer_get_cached_model_info(uint16_t *len);

#endif
