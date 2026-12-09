/* frontend.h — a client connection feeding the command parser
 *
 * The Bluetooth tablet and (Phase 2) TCP clients on port 9100 both send the
 * same Star protocol.  Each connection has a frontend_t that assembles
 * incoming packets into a buffer and runs it through the shared parser in
 * main.c when the data pauses.  Only one frontend is processed at a time, so
 * a Bluetooth job and a TCP job never interleave on the printer.
 */
#ifndef FRONTEND_H
#define FRONTEND_H

#include <stdint.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "client_io.h"

typedef struct {
    const char     *source;       // "BT" or "TCP" (job log)
    char            client[18];   // MAC or IP of the connected client
    client_send_fn  send;         // reply channel for this client
    uint32_t        conn_key;     // changes per connection: resets per-connection state
    const uint8_t  *client_mac;   // BT only: per-client model info cache key (or NULL)

    uint8_t        *buf;
    uint16_t        buf_size;
    uint16_t        buf_len;
    bool            holding_tail; // a split command waits for its remaining bytes
    TickType_t      hold_since;
} frontend_t;

// Allocate the buffer.  Returns false if out of memory.
bool frontend_init(frontend_t *f, const char *source, client_send_fn send, uint16_t buf_size);

// New bytes from the client.
void frontend_on_data(frontend_t *f, const uint8_t *data, uint16_t len);

// No data for a short while (~20 ms): process what has been buffered.
// force: process everything now (e.g. the client disconnected).
void frontend_on_idle(frontend_t *f, bool force);

#endif
