/* Entry point. Everything happens in the layers below:
 *   reader.c  — RST line + card-present GPIO
 *   spi.c     — oversample/drive the ISO 7816 I/O line via SPI slave + DMA
 *   iso7816.c — T=0 codec: waveform <-> bytes <-> command frames
 *   apdu.c    — command frame -> reply
 *   sim.c     — session state machine orchestrating the above */
#include <stdio.h>

#include "sim.h"

int main(void)
{
	sim_init();
	printf("Card simulator ready\n");

	while (1)
		sim_step();
}
