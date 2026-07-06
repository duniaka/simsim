#ifndef SIM_H
#define SIM_H

#include <stddef.h>
#include <stdint.h>

/* Layer 4 — session state machine: reset/ATR/RX lifecycle wiring the layers:
 *   RST line (PA4) -> spi.c (sample I/O) -> iso7816.c (decode T=0 frames)
 *   -> card_apdu (reply) -> iso7816.c (encode) -> spi.c (send) */

void sim_init(void);       /* init the reader + spi layers, reset the machine */
void sim_step(void);       /* run one state-machine iteration; call from the main loop */
void sim_force_atr(void);  /* queue an immediate ATR (shell `send_atr` command) */

/* The card's brain: produce a response APDU for one command APDU (bytes written
 * to resp, 0..resp_cap). Called by the reader path (sim.c/do_rx_cmd). Wire it as
 * the apdu_webusb_init handler too if the browser should reach the card brain. */
size_t card_apdu(const uint8_t *cmd, size_t clen, uint8_t *resp, size_t resp_cap);

#endif
