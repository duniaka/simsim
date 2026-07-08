# SPDX-License-Identifier: Apache-2.0
#
# ISO 7816 I/O module: char decoder (L1) + SPI/DMA byte transceiver (L2) +
# card-session FSM (L2). Header-only until the .c files land — export the
# headers app-wide now, and only stand up the library once a source exists so
# the tree still configures.

zephyr_include_directories(.)

set(iso7816_io_srcs)
foreach(src iso7816_io_decode.c iso7816_io.c iso7816_session.c)
  if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/${src})
    list(APPEND iso7816_io_srcs ${src})
  endif()
endforeach()

if(iso7816_io_srcs)
  zephyr_library()
  zephyr_library_sources(${iso7816_io_srcs})
endif()
