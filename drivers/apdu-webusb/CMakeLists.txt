# SPDX-License-Identifier: Apache-2.0
#
# WebUSB APDU transport module (vendor class, bulk OUT/IN). Header-only until
# apdu_webusb.c lands — export the header app-wide now, and only stand up the
# library once the source exists so the tree still configures.

zephyr_include_directories(.)

if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/apdu_webusb.c)
  zephyr_library()
  zephyr_library_sources(apdu_webusb.c)
endif()
