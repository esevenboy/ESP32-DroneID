# SPDX-License-Identifier: GPL-3.0-or-later
if(NOT IDF_TARGET STREQUAL "esp32s3")
    message(FATAL_ERROR "This project only supports the esp32s3 target (idf.py set-target esp32s3)")
endif()

idf_component_register(SRCS "app_main.c"
                       REQUIRES droneid esp_sdr_nm sdr_os_lite esp_driver_usb_serial_jtag esp_driver_uart
                                esp_timer heap)
