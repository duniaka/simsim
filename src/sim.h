#ifndef SIM_H
#define SIM_H

/* Layer 4 — session state machine: reset/ATR/RX lifecycle wiring the layers:
 *   reader.c (RST) -> spi.c (sample I/O) -> iso7816.c (decode T=0 frames)
 *   -> apdu.c (command -> reply) -> iso7816.c (encode) -> spi.c (send) */

void sim_init(void);       /* init the reader + spi layers, reset the machine */
void sim_step(void);       /* run one state-machine iteration; call from the main loop */
void sim_force_atr(void);  /* queue an immediate ATR (shell `send_atr` command) */

#endif
