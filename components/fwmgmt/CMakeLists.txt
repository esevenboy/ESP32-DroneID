# SPDX-License-Identifier: GPL-3.0-or-later
#
# Firmware management over the serial line (identification, OTA, firmware selection), shared by every firmware of
# the project. Use it together with partitions_ota.csv and CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE (see fwmgmt.h).
idf_component_register(SRCS "fwmgmt.c"
                       INCLUDE_DIRS "."
                       REQUIRES app_update esp_app_format esp_partition spi_flash esp_timer esp_hw_support esp_rom)
