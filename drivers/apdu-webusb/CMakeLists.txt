# SPDX-License-Identifier: Apache-2.0
#
# WebUSB APDU transport module (vendor class, bulk OUT/IN). Exports its header
# app-wide and stands up the library.

zephyr_include_directories(.)

zephyr_library()
zephyr_library_sources(apdu_webusb.c)
