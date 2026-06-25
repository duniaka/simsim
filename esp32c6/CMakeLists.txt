# SPDX-License-Identifier: Apache-2.0
#
# ESP32-C6 port of the ISO-7816 SIM card simulator.
#
# This is a separate Zephyr application that REUSES the hardware-independent
# ISO-7816 codec from ../src (iso7816.c / iso7816.h) and the spi.h driver
# contract, while providing its own ESP32-C6 specific SPI "bit-engine" driver
# (src/spi.c) and a portable main.c.
#
# The original STM32 (blackpill_f411ce) application in the repository root is
# left completely untouched.

cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(sim_scan_esp32c6)

list(APPEND DTS_ROOT ${CMAKE_CURRENT_SOURCE_DIR})

# Reuse the shared, hardware-independent ISO-7816 codec and the spi.h contract
# from the original project without copying them.
target_include_directories(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../src)

target_sources(app PRIVATE
	src/main.c
	src/spi.c
	${CMAKE_CURRENT_SOURCE_DIR}/../src/iso7816.c
)
