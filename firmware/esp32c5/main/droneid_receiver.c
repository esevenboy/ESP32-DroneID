/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * ESP32-C5 DroneID receiver: ESP-SDR's C5 receiver and the DroneID application in one translation unit.
 *
 * ESP-SDR (third_party/esp-sdr, main/families/c5_c6_c61/receiver.c) brings the radio up, captures I/Q snapshots and
 * serves its line-based command protocol on the USB serial port. It is included here unmodified, and the DroneID
 * application (droneid_app.inc) is appended so that it can use receiver.c's static capture, tuning and gain helpers.
 *
 * Two hooks attach the application without patching ESP-SDR:
 *  - While receiver.c is compiled, burst_serial_serve() is renamed to droneid_serve(). receiver.c's app_main() calls
 *    it once the radio is ready; droneid_serve() starts the DroneID receiver right away and, when a command line
 *    stops it, falls back to ESP-SDR's own serve loop.
 *  - droneid_handle_command() handles the DroneID commands (DRONEID, ANT) and the management commands (INFO?, PART?,
 *    OTA, BOOT, REBOOT: components/fwmgmt) and passes everything else to receiver.c's handle_command(). CFG commands are handled inside the running receiver and never get here.
 *  - While receiver.c is compiled, esp_wifi_init() is renamed to droneid_wifi_init(), which first clears the Wi-Fi
 *    settings that a previous firmware may have left in NVS (see below).
 */

#include "esp_wifi.h"
#include "nvs.h"

/*
 * The Wi-Fi driver loads its stored settings from the NVS namespace "nvs.net80211" in esp_wifi_init(), before
 * receiver.c switches it to RAM storage. A board that ran another firmware before this one can carry settings that
 * break the receiver: for example band_mode = 5 GHz only makes receiver.c's esp_wifi_set_channel(1, ...) fail with
 * ESP_ERR_INVALID_ARG, and the board resets in a loop. The installers keep NVS (to keep the DroneID settings), so
 * clear that namespace here; this firmware never uses stored Wi-Fi settings, and the "droneid" namespace is untouched.
 */
static esp_err_t droneid_wifi_init(const wifi_init_config_t *config) {
	nvs_handle_t h;
	if (nvs_open("nvs.net80211", NVS_READWRITE, &h) == ESP_OK) {
		if (nvs_erase_all(h) == ESP_OK) nvs_commit(h);
		nvs_close(h);
	}
	return esp_wifi_init(config);
}

#define burst_serial_serve droneid_serve
#define esp_wifi_init droneid_wifi_init
#include "families/c5_c6_c61/receiver.c"
#undef esp_wifi_init
#undef burst_serial_serve

#include <math.h>
#include <stdarg.h>

#include "fwmgmt.h"

#include "droneid_app.inc"

/* Management protocol (fwmgmt): raw reads from the USB-Serial-JTAG FIFO; replies go through the receiver's output
 * buffer while it runs, so that they never split one of its lines. */
static size_t droneid_mgmt_read(void *buf, size_t len) {
	return usb_serial_jtag_ll_read_rxfifo(buf, len > 64 ? 64 : len);
}
static void droneid_mgmt_write(const void *buf, size_t len) {
	if (did_rx) did_out(buf, len);
	else burst_serial_send(buf, len);
}

/* The prototype in burst_serial.h was renamed above; declare the real serve loop. */
void burst_serial_serve(void (*handle)(char *line));

static void droneid_handle_command(char *line) {
	/* DRONEID runs the receiver and returns with the line that stopped it (empty when nothing is left to do). */
	while (!strncmp(line, "DRONEID", 7) && droneid_app_command(line, 128))
		if (!line[0]) return;
	if (did_ant_command(line)) return;
	if (fwmgmt_command(line)) return;
	handle_command(line);
}

void droneid_serve(void (*handle)(char *line)) {
	(void)handle; /* receiver.c's handle_command(), wrapped by droneid_handle_command() */
	char line[128];
	usb_serial_jtag_ll_txfifo_flush(); /* drop what the previous boot left in the TX FIFO */
	did_defaults();
	fwmgmt_init(&(fwmgmt_io_t){.read = droneid_mgmt_read,
	                           .write = droneid_mgmt_write,
	                           .app = "droneid",
	                           .board = DID_BOARD,
	                           .caps = "[\"droneid\",\"2.4GHz\",\"5.8GHz\"]"});
	fwmgmt_mark_valid(); /* the radio is up: keep this firmware (cancels the rollback after an OTA update) */
	droneid_run(line, sizeof(line)); /* the receiver starts at boot; the first command line stops it */
	if (line[0]) droneid_handle_command(line);
	burst_serial_serve(droneid_handle_command);
}
