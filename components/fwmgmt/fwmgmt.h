/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Firmware management over the serial line: identification, over-the-wire updates (OTA) and firmware selection.
 *
 * Every firmware of this project family (DroneID, and later FPV and Remote ID detectors) links this component and
 * passes its command lines to fwmgmt_command(), so that a host (for example a Raspberry Pi with several boards on USB)
 * can ask any board what it runs, install another firmware in the free OTA slot and switch between the installed
 * firmwares, without knowing which firmware is running. The protocol is described in docs/management-protocol.md.
 *
 * All firmwares must use the same partition table (partitions_ota.csv in this directory) and enable
 * CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE, and must call fwmgmt_mark_valid() once they are up: a new firmware that
 * resets before that is rolled back by the bootloader to the previous one.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>

typedef struct {
	/* Read up to len bytes that have already arrived; return the count (0 when none). Must not block. */
	size_t (*read)(void *buf, size_t len);
	/* Write the whole buffer (blocking). */
	void (*write)(const void *buf, size_t len);
	const char *app;   /* firmware family: "droneid", "fpv", "remoteid-wifi", "remoteid-bt", ... */
	const char *board; /* board id, e.g. "waveshare-c5-zero" */
	const char *caps;  /* JSON array of capabilities, e.g. "[\"droneid\",\"2.4GHz\",\"5.8GHz\"]" */
} fwmgmt_io_t;

void fwmgmt_init(const fwmgmt_io_t *io);

/* Confirm the running image (cancels the rollback of a freshly installed firmware). Safe to call at every boot. */
void fwmgmt_mark_valid(void);

/* The INFO record (without the "INFO " prefix), as JSON. Returns its length, or < 0 if it does not fit. */
int fwmgmt_info_json(char *buf, size_t cap);

/* True for the management commands that a running receiver can answer without stopping (INFO?, PART?). */
bool fwmgmt_is_query(const char *line);

/*
 * Handle a management command line (INFO?, PART?, OTA ..., BOOT ..., REBOOT). Returns false if the line is not one.
 * OTA DATA reads its binary payload through io->read. BOOT and REBOOT reply and then restart the chip.
 */
bool fwmgmt_command(const char *line);
