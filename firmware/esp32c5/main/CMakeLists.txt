# SPDX-License-Identifier: GPL-3.0-or-later
#
# Application component: ESP-SDR's C5 receiver (capture, tuning, gain, USB serial) plus the DroneID receiver.
#
# ESP-SDR's receiver.c is not compiled directly: droneid_receiver.c includes it and adds the DroneID application in the
# same translation unit, because the application needs receiver.c's static capture and tuning helpers. This mirrors
# the esp32c5 configuration of ${ESP_SDR_DIR}/main/CMakeLists.txt, minus its spectrum analyser, whose 26 KB of
# buffers do not fit in static SRAM together with the decoder.

if(NOT IDF_TARGET STREQUAL "esp32c5")
    message(FATAL_ERROR "This project only supports the esp32c5 target (idf.py set-target esp32c5)")
endif()

set(sdr "${ESP_SDR_DIR}/main")
set(sdr_sources
    "${sdr}/common/burst_serial.c"
    "${sdr}/common/burst_gpio.c"
    "${sdr}/common/burst_version.c"
    "${sdr}/common/spectrum_stats.c"
    "${sdr}/common/rx_recalibration.c"
    "${sdr}/common/rx_calibration_state.c")

idf_component_register(SRCS "droneid_receiver.c" "c5_detect.c" "spectrum_stub.c" ${sdr_sources}
                       INCLUDE_DIRS "."
                       PRIV_INCLUDE_DIRS "${sdr}" "${sdr}/common" "${sdr}/targets/esp32c5" "${sdr}/diagnostics"
                       REQUIRES droneid fwmgmt esp_driver_gpio esp_driver_rmt esp_driver_uart esp_driver_usb_serial_jtag
                                esp_hw_support esp_phy esp_wifi esp_timer nvs_flash esp-dsp)

target_compile_options(${COMPONENT_LIB} PRIVATE -O2)

# Firmware version (PROJECT_VER of the project CMakeLists.txt): "fw" field of CFG and DRONEID is "c5-<version>".
idf_build_get_property(project_ver PROJECT_VER)
target_compile_definitions(${COMPONENT_LIB} PRIVATE DID_VERSION="${project_ver}")

# Version record reported by ESP-SDR's VERSION command: revision of this repository and build time.
idf_build_get_property(python PYTHON)
set(version_header "${CMAKE_CURRENT_BINARY_DIR}/generated/build_version.h")
add_custom_target(droneid_build_version
    COMMAND "${python}" "${ESP_SDR_DIR}/tools/generate_version.py"
            --root "${REPO_ROOT}" --profile "esp32c5-droneid" --output "${version_header}"
    BYPRODUCTS "${version_header}"
    VERBATIM)
add_dependencies(${COMPONENT_LIB} droneid_build_version)
target_include_directories(${COMPONENT_LIB} PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/generated")

# Link-time hooks required by ESP-SDR on the C5 (same as upstream).
target_link_options(${COMPONENT_LIB} INTERFACE
    "-T${sdr}/targets/esp32c5/sram_guard.ld"
    "-Wl,--wrap=phy_chip_set_chan_ana")
include("${sdr}/common/rx_calibration_link.cmake")
