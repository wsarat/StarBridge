/* tcp_server.h — Phase 2: act as a WiFi Star printer on TCP port 9100
 *
 * Apps that print to a Star printer over WiFi (raw TCP, port 9100) can
 * point at the bridge instead.  Data goes through the same parser as the
 * Bluetooth path: status queries are answered, print data is forwarded to
 * the configured printer (Star passthrough or generic ESC/POS translation).
 *
 * One client at a time, like a real printer; further connections wait in
 * the listen backlog until the current client disconnects.
 */
#ifndef TCP_SERVER_H
#define TCP_SERVER_H

#include <stdbool.h>

#define TCP_SERVER_PORT 9100

// Start the server task (call once, in STA mode).
void tcp_server_start(void);

bool tcp_server_running(void);
// IP of the connected client, or "" if none.
const char *tcp_server_client(void);

#endif
