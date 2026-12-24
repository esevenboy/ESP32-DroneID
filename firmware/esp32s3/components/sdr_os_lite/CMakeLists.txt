# SPDX-License-Identifier: GPL-3.0-or-later
idf_component_register(SRCS "sdr_os_lite.c"
                       INCLUDE_DIRS "include"
                       REQUIRES esp_timer esp_hw_support esp_rom freertos log xtensa)
