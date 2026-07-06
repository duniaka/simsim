# SPDX-License-Identifier: Apache-2.0

if(CONFIG_APDU_WEBUSB)
  zephyr_library_named(apdu_webusb)
  zephyr_library_sources(apdu-webusb.c)
  zephyr_include_directories(${CMAKE_CURRENT_SOURCE_DIR})
endif()
