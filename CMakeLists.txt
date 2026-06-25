# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(sim_scan)

list(APPEND DTS_ROOT ${CMAKE_CURRENT_SOURCE_DIR})

add_subdirectory_ifdef(CONFIG_UART_ISO7816 drivers/uart)

target_sources(app PRIVATE src/main.c src/spi.c src/iso7816.c)
