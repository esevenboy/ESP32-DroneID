# SPDX-License-Identifier: GPL-3.0-or-later
#
# DJI DroneID receiver for the ESP32-C5 (receive only).
#
# The radio capture layer is ESPARGOS ESP-SDR (third_party/esp-sdr, GPL-3.0-or-later), built unmodified from the
# submodule. Board variants are selected with an extra sdkconfig defaults file, for example:
#   idf.py -B build/c5-zero -D SDKCONFIG=build/c5-zero/sdkconfig \
#          -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;boards/waveshare-c5-zero.defaults" set-target esp32c5 build
cmake_minimum_required(VERSION 3.16)

get_filename_component(REPO_ROOT "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)
set(ESP_SDR_DIR "${REPO_ROOT}/third_party/esp-sdr")
if(NOT EXISTS "${ESP_SDR_DIR}/main/families/c5_c6_c61/receiver.c")
    message(FATAL_ERROR "ESP-SDR not found in ${ESP_SDR_DIR}: run `git submodule update --init --recursive`")
endif()

set(EXTRA_COMPONENT_DIRS "${REPO_ROOT}/components" "${ESP_SDR_DIR}/components/esp-dsp")
# All dependencies are vendored as submodules; the component manager is not used.
set(ENV{IDF_COMPONENT_MANAGER} "0")

# Firmware version, reported by INFO? (management protocol) and CFG? ("fw": "c5-<version>"). A test build can
# override it with -D PROJECT_VER=1.1.1-test.
if(NOT DEFINED PROJECT_VER)
    set(PROJECT_VER "1.1.0")
endif()

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
idf_build_set_property(MINIMAL_BUILD ON)
project(droneid_c5)
