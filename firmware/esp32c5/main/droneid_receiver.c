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
 *  - droneid_handle_command() handles the DroneID commands (DRONEID, ANT) and passes everything else to
 *    receiver.c's handle_command(). CFG commands are handled inside the running receiver and never get here.
 */

#define burst_serial_serve droneid_serve
#include "families/c5_c6_c61/receiver.c"
#undef burst_serial_serve

#include <math.h>
#include <stdarg.h>

#include "droneid_app.inc"

/* The prototype in burst_serial.h was renamed above; declare the real serve loop. */
void burst_serial_serve(void (*handle)(char *line));

static void droneid_handle_command(char *line) {
	/* DRONEID runs the receiver and returns with the line that stopped it (empty when nothing is left to do). */
	while (!strncmp(line, "DRONEID", 7) && droneid_app_command(line, 128))
		if (!line[0]) return;
	if (did_ant_command(line)) return;
	handle_command(line);
}

void droneid_serve(void (*handle)(char *line)) {
	(void)handle; /* receiver.c's handle_command(), wrapped by droneid_handle_command() */
	char line[128];
	usb_serial_jtag_ll_txfifo_flush(); /* drop what the previous boot left in the TX FIFO */
	did_defaults();
	droneid_run(line, sizeof(line)); /* the receiver starts at boot; the first command line stops it */
	if (line[0]) droneid_handle_command(line);
	burst_serial_serve(droneid_handle_command);
}
