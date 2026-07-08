# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)

# STM32F411CE-only: LL-driven SPI1/DMA2 on PA5/PA6. Refuse other boards
# instead of silently overriding a requested one.
if(NOT DEFINED BOARD)
  set(BOARD "blackpill_f411ce")
elseif(NOT BOARD MATCHES "^blackpill_f411ce")
  message(FATAL_ERROR "sim_scan is STM32F411CE-only; board '${BOARD}' is unsupported.")
endif()

# Out-of-tree drivers, pulled in as Zephyr modules so their zephyr_library()
# targets are linked (an app-level add_subdirectory runs too late for that).
# Each module exports its own headers (zephyr_include_directories) so the app
# resolves <iso7816_io.h> / <apdu_webusb.h> without an app-level include path.
list(APPEND EXTRA_ZEPHYR_MODULES ${CMAKE_CURRENT_SOURCE_DIR}/drivers/apdu-webusb)
list(APPEND EXTRA_ZEPHYR_MODULES ${CMAKE_CURRENT_SOURCE_DIR}/drivers/iso7816-io)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(sim_scan)

# Redesigned app layer: main (entry) + bridge (composition root) + the two pure
# protocol codecs. Listed sources are added only once they exist, so the tree
# configures while the stack is still header-only.
target_sources(app PRIVATE src/main.c)
foreach(src src/bridge.c src/proto_encode.c src/proto_decode.c)
  if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/${src})
    target_sources(app PRIVATE ${src})
  endif()
endforeach()
target_include_directories(app PRIVATE src)

# Firmware version for the HELLO frame (specs/protocol.md).
execute_process(COMMAND git describe --always --dirty
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  OUTPUT_VARIABLE FW_VERSION OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
if(NOT FW_VERSION)
  set(FW_VERSION "unknown")
endif()
target_compile_definitions(app PRIVATE FW_VERSION="${FW_VERSION}")
