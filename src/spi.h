#ifndef SPI_H
#define SPI_H

#include <stddef.h>
#include <stdint.h>

/* Layer 1 — SPI sampling: SPI1 slave clocked by the reader oversamples the
 * ISO 7816 I/O line into a circular DMA buffer (RX), and drives it (TX). */

void     spi_init(void);      /* configure SPI1 slave + DMA streams */
void     spi_start_rx(void);  /* (re)start circular RX sampling; resets the sample counter */
void     spi_stop_rx(void);   /* stop RX sampling (before switching the line to TX) */

/* Clock out an iso7816_encode()d waveform onto the I/O line. Blocks until
 * the last bit is on the wire, then switches the line back to RX direction. */
void     spi_send(const uint8_t *buf, size_t len);

void     spi_wait_etu(int etu);  /* busy-wait `etu` etus by counting reader clock edges */

/* Total samples captured since spi_start_rx (ever-increasing bit index).
 * Side effect: tallies DMA ring wraps — call exactly once per main-loop
 * iteration, and at least once per ring wrap or a lap is silently lost. */
uint64_t spi_rx_sample_count(void);

uint32_t spi_rx_mask(void);      /* byte-index wrap mask for the RX ring (size-1, pow2) */
int      spi_rx_has_overrun(void);       /* nonzero if the SPI overrun flag tripped (data lost) */
const uint8_t *spi_rx_buf(void); /* the circular RX sample buffer (byte-packed, LSB-first) */

#endif
