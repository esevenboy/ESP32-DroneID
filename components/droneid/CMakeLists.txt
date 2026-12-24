# SPDX-License-Identifier: GPL-3.0-or-later
#
# DroneID burst detector (cyclic-prefix correlation) and burst decoder, shared by the ESP32-S3 and ESP32-C5 firmware.
# The same sources build for both chips; the per-chip variant is selected with the DDEC_* macros below.

set(srcs "cp_detect.c" "droneid_dec.c")
get_filename_component(esp_dsp "${CMAKE_CURRENT_LIST_DIR}/../../third_party/esp-sdr/components/esp-dsp" ABSOLUTE)

if(IDF_TARGET STREQUAL "esp32s3")
    # ESP32-S3: floating-point radix-4 FFT from esp-dsp (Apache-2.0), hand-written for the Xtensa LX7 FPU.
    # Only this one file is needed, so the esp-dsp component itself is not built.
    if(NOT EXISTS "${esp_dsp}/modules/fft/float/dsps_fft4r_fc32_aes3_.S")
        message(FATAL_ERROR "esp-dsp not found in ${esp_dsp}: run `git submodule update --init --recursive`")
    endif()
    set(fft_asm "${esp_dsp}/modules/fft/float/dsps_fft4r_fc32_aes3_.S")
    list(APPEND srcs "${fft_asm}")
endif()

idf_component_register(SRCS ${srcs}
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES esp_hw_support)

# Hot code: keep it at -O2 even if the project is configured for size.
target_compile_options(${COMPONENT_LIB} PRIVATE -O2)

if(IDF_TARGET STREQUAL "esp32s3")
    set_source_files_properties("${fft_asm}" PROPERTIES
        COMPILE_DEFINITIONS "CONFIG_DSP_OPTIMIZED=1"
        INCLUDE_DIRECTORIES "${esp_dsp}/modules/fft/include;${esp_dsp}/modules/common/include")
elseif(IDF_TARGET STREQUAL "esp32c5")
    # ESP32-C5 (RISC-V without FPU): integer FFT, narrower timing search, shorter sample copy and a single
    # decoding attempt, so that a burst is decoded in ~130 ms. PUBLIC: droneid_dec.h sizes depend on them.
    target_compile_definitions(${COMPONENT_LIB} PUBLIC
        DDEC_INTFFT=1 DDEC_SEARCH=96 DDEC_COPY_SAMPLES=13000 DDEC_TRUNC=2200 DDEC_ATTEMPTS=1)
endif()
