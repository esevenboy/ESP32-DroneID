# SPDX-License-Identifier: GPL-3.0-or-later
#
# DJI DroneID receiver for the ESP32-S3 (receive only, 2.4 GHz).
#
# The radio driver is NoModem's esp_sdr component (third_party/NoModem, AGPL-3.0), built from the submodule by
# components/esp_sdr_nm. Boards whose USB port is a USB-UART bridge (CH343, CP2102) need the UART console:
#   idf.py -B build/s3-uart -D SDKCONFIG=build/s3-uart/sdkconfig -D CONSOLE_UART=1 set-target esp32s3 build
cmake_minimum_required(VERSION 3.16)

get_filename_component(REPO_ROOT "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)
set(EXTRA_COMPONENT_DIRS "${REPO_ROOT}/components")
# All dependencies are vendored as submodules; the component manager is not used.
set(ENV{IDF_COMPONENT_MANAGER} 0)

set(SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.defaults")
if(CONSOLE_UART)
    list(APPEND SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.defaults.console_uart")
endif()

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
idf_build_set_property(MINIMAL_BUILD ON)
project(droneid_s3)

# Post-link check: the image must not contain any of the driver's transmit code.
add_custom_command(TARGET ${CMAKE_PROJECT_NAME}.elf POST_BUILD
    COMMAND ${CMAKE_COMMAND} -DNM=${CMAKE_NM} -DELF=$<TARGET_FILE:${CMAKE_PROJECT_NAME}.elf>
            -P ${CMAKE_CURRENT_LIST_DIR}/cmake/check_no_tx.cmake)
