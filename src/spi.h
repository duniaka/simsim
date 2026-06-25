#ifndef SPI_H
#define SPI_H

#include <stddef.h>
#include <stdint.h>

void     spi_init(void);
void     spi_start_rx(void);
void     spi_stop_rx(void);
void     spi_send(const uint8_t *buf, size_t len);
void     spi_wait_etu(int etu);
uint64_t spi_rx_bits_written(void);
int      spi_rx_bit(uint64_t pos);
uint32_t spi_rx_ndtr(void);
int      spi_rx_ovr(void);
const uint8_t *spi_rx_buf(void);

#endif
