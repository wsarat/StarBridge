/* job_log.h — print job log, last printer status and raw capture
 *
 * A "job" is a burst of data from one client (Bluetooth tablet, or a TCP
 * client in Phase 2) that ends after JOB_IDLE_MS without traffic.  Bursts
 * that forward almost nothing to the printer (status polls, handshakes) are
 * only counted, not logged, so periodic polling doesn't flush real jobs out
 * of the log.
 *
 * The raw bytes the client sent for the most recent logged job are kept
 * (first JOB_CAPTURE_MAX bytes) for download from the web UI — useful for
 * analysing what an app actually sends.
 */
#ifndef JOB_LOG_H
#define JOB_LOG_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define JOB_LOG_SIZE      20
#define JOB_IDLE_MS       2000
#define JOB_CAPTURE_MAX   8192
#define JOB_MIN_PRINT_BYTES 64   // forwarded bytes below this = status poll

void job_log_init(void);

/* ── Called from the data path ─────────────────────────────────────── */
// Data received from a client.  source: "BT" or "TCP"; client: MAC or IP.
void job_log_note_rx(const char *source, const char *client,
                     const uint8_t *data, uint16_t len);
// Bytes forwarded to the printer (ok=false: printer unreachable/send failed).
void job_log_note_forward(uint16_t len, bool ok);
// A 9-byte status (ASB) sent back to the client — real, synthesized or offline.
void job_log_note_status(const uint8_t *asb);

// Called at 1 Hz (status task): closes the current job once it is idle.
void job_log_tick(void);

/* ── Readers (web server) ──────────────────────────────────────────── */
// JSON object with the job list (newest first) and counters.  Returns length.
int  job_log_jobs_json(char *buf, size_t size);
// Most recent ASB sent to any client.  Returns false if none yet.
bool job_log_last_status(uint8_t asb[9], uint32_t *age_s);
// Copy of the last job's raw capture (malloc'd, caller frees).  NULL if none.
uint8_t *job_log_capture_copy(size_t *len);

// Human-readable problems in an ASB ("cover open, paper empty"), or "ok".
void job_log_describe_asb(const uint8_t *asb, char *out, size_t size);
// True if the ASB reports a condition that stops printing.
bool job_log_asb_has_error(const uint8_t *asb);

#endif
