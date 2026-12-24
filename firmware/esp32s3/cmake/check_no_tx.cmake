# SPDX-License-Identifier: GPL-3.0-or-later
# Receive-only firmware: fail the build if transmit code from the esp_sdr driver (esp_sdr_tx.c: DAC playback,
# TX power) gets linked in. The stubs in rx_only_stubs.c (esp_sdr_dac_begin/end, esp_sdr_tx_loop_end) do not
# touch the radio and are allowed.
execute_process(COMMAND ${NM} ${ELF} OUTPUT_VARIABLE syms RESULT_VARIABLE rc)
if(NOT rc EQUAL 0)
  message(FATAL_ERROR "check_no_tx: nm failed on ${ELF}")
endif()
string(REGEX MATCHALL " [TtWw] (esp_sdr_tx_fire_frame|esp_sdr_tx_set_gain|esp_sdr_tx_cpu_own|esp_sdr_tx_loop_buf|esp_sdr_dac_buf|esp_sdr_tx_prepare|esp_sdr_tx_front_end|force_tx_gain)[^\n]*" tx "${syms}")
if(tx)
  message(FATAL_ERROR "check_no_tx: transmit code linked into a receive-only image:${tx}")
endif()
message(STATUS "check_no_tx: OK (no transmit code from the driver)")
