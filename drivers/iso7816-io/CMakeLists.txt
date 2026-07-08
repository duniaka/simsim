# SPDX-License-Identifier: Apache-2.0
#
# ISO 7816 I/O module: char decoder (L1) + SPI/DMA byte transceiver (L2) +
# card-session FSM (L2). Exports its headers app-wide and stands up the library.

zephyr_include_directories(.)

zephyr_library()
zephyr_library_sources(iso7816_io_decode.c iso7816_io.c iso7816_session.c)
