/* mirror_printer.h — copy every receipt to a second network printer
 *
 * The main printer (wifi_client.c) is the one the tablet talks to: its
 * status is what the tablet sees.  When a second printer is enabled, every
 * print job the tablet sends is also copied to it:
 *   • a Star printer gets the tablet's bytes unchanged;
 *   • an ESC/POS printer (Epson TM, Xprinter...) gets them converted
 *     (star_translate.h stream converter).
 *
 * The copy runs in its own task with its own connection and a bounded queue,
 * so a slow or switched-off second printer never holds up the tablet or the
 * main printer.  Problems with the second printer are not reported to the
 * tablet; they show in the web UI (mirror_get_status).
 */
#ifndef MIRROR_PRINTER_H
#define MIRROR_PRINTER_H

#include <stdint.h>
#include <stdbool.h>

#define MIRROR_TYPE_STAR    0
#define MIRROR_TYPE_ESCPOS  1

typedef struct {
    bool     enabled;
    uint8_t  type;              // MIRROR_TYPE_*
    char     ip[40];
    uint16_t port;
    bool     connected;         // connection open now
    bool     available;         // last connect / send worked
    uint32_t jobs_ok;           // jobs copied completely
    uint32_t jobs_failed;       // jobs (partly) lost
    uint32_t last_job_age_s;    // seconds since the last job finished (0 = none yet)
    bool     last_job_ok;
    char     last_error[64];    // "" if none
} mirror_status_t;

// Start the task.  Call once at boot, before mirror_configure().
void mirror_init(void);

// Apply settings (from NVS / web UI).  mac may be NULL or all zero.
void mirror_configure(bool enabled, uint8_t type, const char *ip, uint16_t port,
                      const uint8_t *mac);

// Print data from the tablet (raw Star bytes), in order.  Status polls are
// ignored.  Never blocks for long: if the second printer can't keep up the
// data is dropped and the job is counted as failed.
void mirror_feed(const uint8_t *data, uint16_t len);

// Tablet traffic seen (including status polls): keeps the connection to the
// second printer open so the next job doesn't wait for a connect.
void mirror_note_activity(void);

// A new tablet connection: start conversion from a clean state.
void mirror_new_connection(void);

// Queue a short test page.  Returns false if the second printer is off.
bool mirror_test_print(void);

void mirror_get_status(mirror_status_t *st);

#endif
