/* SPDX-License-Identifier: GPL-3.0-or-later */
/* RECEIVE-ONLY firmware: esp_sdr.c (NoModem) defines esp_sdr_tx_loop_begin_on()/end_on(), which call these
 * functions from esp_sdr_tx.c. That file is NOT compiled; these replacements never touch the radio and return
 * an error, so no code path can transmit. Nothing in this firmware calls them. */
#include <errno.h>

#include <esp_sdr/esp_sdr.h>

int esp_sdr_dac_begin(enum esp_sdr_rate rate);
void esp_sdr_dac_end(void);

int esp_sdr_dac_begin(enum esp_sdr_rate rate)
{
	(void)rate;
	return -ENOTSUP;
}

void esp_sdr_dac_end(void)
{
}

void esp_sdr_tx_loop_end(void)
{
}
