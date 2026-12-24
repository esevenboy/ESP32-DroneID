/* SPDX-License-Identifier: GPL-3.0-or-later */
/* DroneID firmware for the C5: stubs out ESP-SDR's spectrum feature (it does not fit in static SRAM together with
 * the decoder). */
#include "spectrum.h"
bool spectrum_command(const char *line, unsigned frequency_mhz, spectrum_acquire_fn acquire) {
    (void)line;
    (void)frequency_mhz;
    (void)acquire;
    return false;
}
bool spectrum_fft_init(void) { return false; }
