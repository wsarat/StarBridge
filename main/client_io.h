/* client_io.h — reply channel for the client whose data is being processed
 *
 * Commands are parsed by the same code whether they came from the Bluetooth
 * tablet or (Phase 2) a TCP client on port 9100.  Replies (status frames,
 * model info, ...) must go back to whichever client sent the command, so the
 * parser calls client_send() instead of a transport directly.
 */
#ifndef CLIENT_IO_H
#define CLIENT_IO_H

#include <stdint.h>

typedef int (*client_send_fn)(const uint8_t *data, uint16_t len);

// Send a reply to the current client.  Returns bytes sent or -1.
int client_send(const uint8_t *data, uint16_t len);

// Send a 9-byte status (ASB) reply and record it in the job log.
void client_send_status(const uint8_t *asb);

#endif
