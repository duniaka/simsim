# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)

set(BOARD "blackpill_f411ce")

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(sim_scan)

add_subdirectory_ifdef(CONFIG_UART_ISO7816 drivers/uart)

target_sources(app PRIVATE src/main.c src/sim.c src/commands.c src/reader.c src/spi.c src/iso7816.c src/apdu.c)
