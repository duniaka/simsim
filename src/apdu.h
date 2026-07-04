#ifndef APDU_H
#define APDU_H

#include <stddef.h>
#include <stdint.h>

/* Layer 3 — APDU/command: turn one received command frame into a response.
 * cmd/n:      the decoded command bytes (CLA INS P1 P2 P3 [data...]).
 * reply/cap:  response bytes to send back; cap is the buffer size.
 * Returns the number of reply bytes written. */
size_t apdu_process(const uint8_t *cmd, size_t n, uint8_t *reply, size_t cap);

#endif
