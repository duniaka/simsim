#ifndef READER_H
#define READER_H

#include <stdbool.h>

/* Layer 0 — reader signals: the RST line the terminal drives into our card
 * (PA4), plus the card-present contact (PA7). Hides the raw GPIO from main. */
void reader_init(void);       /* configure pins + RST rising-edge interrupt */
bool reader_rst_pending(void); /* true if a RST rising edge is pending */
void reader_rst_ack(void);     /* clear the pending RST edge */
bool reader_rst_is_high(void); /* current RST line level (live) */

#endif
