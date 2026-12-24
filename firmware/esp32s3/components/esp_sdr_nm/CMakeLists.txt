# SPDX-License-Identifier: GPL-3.0-or-later
# esp_sdr_nm: NoModem's radio driver (components/esp_sdr, based on ESPARGOS esp-sdr), built directly from the
# third_party/NoModem git submodule. Its sources are not copied into this repository.
# Receive only: esp_sdr_tx.c is not compiled; rx_only_stubs.c provides the 3 functions that esp_sdr.c references,
# all returning an error. The final link is checked afterwards (cmake/check_no_tx.cmake).
if(DEFINED ENV{NOMODEM_DIR})
  set(NOMODEM_DIR "$ENV{NOMODEM_DIR}")
else()
  get_filename_component(NOMODEM_DIR "${CMAKE_CURRENT_LIST_DIR}/../../../../third_party/NoModem" ABSOLUTE)
endif()
if(NOT EXISTS "${NOMODEM_DIR}/components/esp_sdr/src/esp_sdr_rx_span.c")
  message(FATAL_ERROR "esp_sdr_nm: NoModem not found in ${NOMODEM_DIR}: run "
                      "`git submodule update --init --recursive` (or set NOMODEM_DIR)")
endif()
set(SDR "${NOMODEM_DIR}/components/esp_sdr")

idf_component_register(SRCS "${SDR}/src/esp_sdr.c" "${SDR}/src/esp_sdr_rx.c" "${SDR}/src/esp_sdr_rx_span.c"
                            "rx_only_stubs.c"
                       INCLUDE_DIRS "${SDR}/include"
                       PRIV_INCLUDE_DIRS "${SDR}/src" "${NOMODEM_DIR}/third_party/esp-sdr"
                       REQUIRES sdr_os_lite
                       PRIV_REQUIRES esp_phy esp_wifi esp_hw_support esp_timer heap soc)

# The driver code uses helpers with side effects inside macros; IDF's -Werror is disabled for it.
target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-error -Wno-unused-function -O2)
# The capture banks 0x3fcb0000..0x3fce0000 must stay outside the static image (as upstream).
target_link_options(${COMPONENT_LIB} INTERFACE "-T${SDR}/radio_guard.ld")
