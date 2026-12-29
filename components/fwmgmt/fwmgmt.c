/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Firmware management over the serial line. See fwmgmt.h and docs/management-protocol.md. */
#include "fwmgmt.h"

#include <inttypes.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_app_desc.h"
#include "esp_app_format.h"
#include "esp_chip_info.h"
#include "esp_flash.h"
#include "esp_idf_version.h"
#include "esp_mac.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_rom_crc.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define FWMGMT_PROTO 1
#define FWMGMT_CHUNK 4096           /* largest OTA DATA payload */
#define FWMGMT_DATA_TIMEOUT_US 2000000 /* gap allowed inside an OTA DATA payload */

static fwmgmt_io_t io;

static struct {
	bool active;
	esp_ota_handle_t handle;
	const esp_partition_t *part;
	uint32_t size, off, crc, want_crc;
	uint8_t *buf;
	size_t chunk;
} ota;

void fwmgmt_init(const fwmgmt_io_t *cfg) { io = *cfg; }

static void put(const char *s) { io.write(s, strlen(s)); }

static void putf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void putf(const char *fmt, ...) {
	char b[256];
	va_list ap;
	va_start(ap, fmt);
	int n = vsnprintf(b, sizeof(b), fmt, ap);
	va_end(ap);
	if (n > 0) io.write(b, (size_t)n < sizeof(b) ? (size_t)n : sizeof(b) - 1);
}

static const char *state_name(const esp_partition_t *p) {
	esp_ota_img_states_t st;
	if (esp_ota_get_state_partition(p, &st) != ESP_OK) return "none"; /* never selected through otadata */
	switch (st) {
	case ESP_OTA_IMG_NEW: return "new";
	case ESP_OTA_IMG_PENDING_VERIFY: return "pending";
	case ESP_OTA_IMG_VALID: return "valid";
	case ESP_OTA_IMG_INVALID: return "invalid";
	case ESP_OTA_IMG_ABORTED: return "aborted";
	default: return "undefined";
	}
}

void fwmgmt_mark_valid(void) {
	esp_ota_img_states_t st;
	if (esp_ota_get_state_partition(esp_ota_get_running_partition(), &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY)
		esp_ota_mark_app_valid_cancel_rollback();
}

int fwmgmt_info_json(char *b, size_t cap) {
	const esp_app_desc_t *d = esp_app_get_description();
	const esp_partition_t *run = esp_ota_get_running_partition(), *boot = esp_ota_get_boot_partition();
	esp_chip_info_t chip;
	esp_chip_info(&chip);
	uint8_t mac[8] = {0}; /* ESP_MAC_BASE is 6 bytes (esp_efuse_mac_get_default writes 8 on 802.15.4 chips) */
	esp_read_mac(mac, ESP_MAC_BASE);
	uint32_t flash = 0;
	esp_flash_get_physical_size(NULL, &flash);
	char sha[17];
	esp_app_get_elf_sha256(sha, sizeof(sha));
	int n = snprintf(b, cap,
	                 "{\"proto\":%d,\"app\":\"%s\",\"ver\":\"%s\",\"project\":\"%s\",\"chip\":\"%s\",\"chip_rev\":%u,"
	                 "\"board\":\"%s\",\"mac\":\"%02x:%02x:%02x:%02x:%02x:%02x\",\"flash\":%" PRIu32 ","
	                 "\"running\":\"%s\",\"boot\":\"%s\",\"state\":\"%s\",\"build\":\"%s %s\",\"idf\":\"%s\","
	                 "\"elf_sha\":\"%s\",\"reset\":%d,\"uptime_s\":%" PRId64 ",\"caps\":%s}",
	                 FWMGMT_PROTO, io.app, d->version, d->project_name, CONFIG_IDF_TARGET, (unsigned)chip.revision,
	                 io.board, mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], flash, run ? run->label : "?",
	                 boot ? boot->label : "?", run ? state_name(run) : "?", d->date, d->time, d->idf_ver, sha,
	                 (int)esp_reset_reason(), esp_timer_get_time() / 1000000, io.caps ? io.caps : "[]");
	return n < (int)cap ? n : -1;
}

bool fwmgmt_is_query(const char *line) { return !strcmp(line, "INFO?") || !strcmp(line, "PART?"); }

static void cmd_info(void) {
	char b[640];
	int n = fwmgmt_info_json(b, sizeof(b));
	if (n < 0) {
		put("ERR info_length\n");
		return;
	}
	put("INFO ");
	io.write(b, (size_t)n);
	put("\n");
}

static void cmd_part(void) {
	const esp_partition_t *run = esp_ota_get_running_partition(), *boot = esp_ota_get_boot_partition(),
	                      *next = esp_ota_get_next_update_partition(NULL);
	putf("PART {\"running\":\"%s\",\"boot\":\"%s\",\"next\":\"%s\",\"slots\":[", run ? run->label : "?",
	     boot ? boot->label : "?", next ? next->label : "");
	bool first = true;
	esp_partition_iterator_t it = esp_partition_find(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_ANY, NULL);
	for (; it; it = esp_partition_next(it)) {
		const esp_partition_t *p = esp_partition_get(it);
		esp_app_desc_t d;
		putf("%s{\"label\":\"%s\",\"addr\":%" PRIu32 ",\"size\":%" PRIu32 ",\"state\":\"%s\"", first ? "" : ",",
		     p->label, p->address, p->size, state_name(p));
		if (esp_ota_get_partition_description(p, &d) == ESP_OK)
			putf(",\"project\":\"%.32s\",\"ver\":\"%.32s\",\"build\":\"%.16s %.16s\"}", d.project_name, d.version,
			     d.date, d.time);
		else
			put(",\"project\":null}");
		first = false;
	}
	esp_partition_iterator_release(it);
	put("]}\n");
}

static void ota_stop(void) {
	if (ota.active) esp_ota_abort(ota.handle);
	free(ota.buf);
	memset(&ota, 0, sizeof(ota));
}

/* Read exactly n bytes into dst (NULL: discard). False on a gap longer than FWMGMT_DATA_TIMEOUT_US. */
static bool read_exact(uint8_t *dst, size_t n) {
	uint8_t junk[64];
	int64_t last = esp_timer_get_time(), yield = last;
	while (n) {
		size_t got = io.read(dst ? dst : junk, dst ? n : (n < sizeof(junk) ? n : sizeof(junk)));
		int64_t now = esp_timer_get_time();
		if (got) {
			if (dst) dst += got;
			n -= got;
			last = now;
		} else if (now - last > FWMGMT_DATA_TIMEOUT_US) {
			return false;
		}
		if (now - yield > 20000) { /* let the idle task feed the task watchdog */
			vTaskDelay(1);
			yield = esp_timer_get_time();
		}
	}
	return true;
}

/* An application image has its esp_app_desc_t right after the image header and the first segment header. */
static bool is_app_image(const uint8_t *p, size_t len) {
	const size_t at = sizeof(esp_image_header_t) + sizeof(esp_image_segment_header_t);
	uint32_t magic;
	if (len < at + sizeof(magic) || p[0] != ESP_IMAGE_HEADER_MAGIC) return false;
	memcpy(&magic, p + at, sizeof(magic));
	return magic == ESP_APP_DESC_MAGIC_WORD;
}

static void cmd_ota_begin(const char *args) {
	unsigned long size = 0, crc = 0;
	if (sscanf(args, "%lu %lx", &size, &crc) != 2 || !size) {
		put("ERR ota usage: OTA BEGIN <size> <crc32hex>\n");
		return;
	}
	ota_stop();
	const esp_partition_t *p = esp_ota_get_next_update_partition(NULL);
	if (!p) {
		put("ERR ota no_slot\n");
		return;
	}
	if (size > p->size) {
		putf("ERR ota too_big %" PRIu32 "\n", p->size);
		return;
	}
	for (ota.chunk = FWMGMT_CHUNK; ota.chunk >= 512 && !(ota.buf = malloc(ota.chunk)); ota.chunk /= 2) {
	}
	if (!ota.buf) {
		put("ERR ota no_mem\n");
		return;
	}
	esp_err_t e = esp_ota_begin(p, OTA_WITH_SEQUENTIAL_WRITES, &ota.handle);
	if (e != ESP_OK) {
		putf("ERR ota begin %s\n", esp_err_to_name(e));
		ota_stop();
		return;
	}
	ota.active = true;
	ota.part = p;
	ota.size = size;
	ota.want_crc = crc;
	putf("OK OTA BEGIN %s %u\n", p->label, (unsigned)ota.chunk);
}

static void cmd_ota_data(const char *args) {
	unsigned long off = 0, len = 0, crc = 0;
	if (sscanf(args, "%lu %lu %lx", &off, &len, &crc) != 3) {
		put("ERR ota usage: OTA DATA <offset> <length> <crc32hex>\n");
		return;
	}
	/* The payload follows the line in any case: consume it before replying, so that it is never parsed as text. */
	const bool fits = ota.active && len && len <= ota.chunk;
	if (!read_exact(fits ? ota.buf : NULL, len)) {
		put("ERR ota timeout\n");
		return;
	}
	if (!ota.active) {
		put("ERR ota not_started\n");
	} else if (!fits) {
		putf("ERR ota length %u\n", (unsigned)ota.chunk);
	} else if (off != ota.off || ota.off + len > ota.size) {
		putf("ERR ota offset %" PRIu32 "\n", ota.off);
	} else if (esp_rom_crc32_le(0, ota.buf, len) != crc) {
		putf("ERR ota crc %" PRIu32 "\n", ota.off);
	} else if (off == 0 && !is_app_image(ota.buf, len)) {
		put("ERR ota not_an_app\n"); /* e.g. a bootloader or a merged image: valid for the chip, but not an app */
		ota_stop();
	} else {
		esp_err_t e = esp_ota_write(ota.handle, ota.buf, len);
		if (e != ESP_OK) {
			putf("ERR ota write %s\n", esp_err_to_name(e));
			ota_stop();
			return;
		}
		ota.crc = esp_rom_crc32_le(ota.crc, ota.buf, len);
		ota.off += len;
		putf("OK OTA %" PRIu32 "\n", ota.off);
	}
}

static void cmd_ota_end(void) {
	if (!ota.active) {
		put("ERR ota not_started\n");
		return;
	}
	if (ota.off != ota.size) {
		putf("ERR ota incomplete %" PRIu32 "\n", ota.off);
		return;
	}
	if (ota.crc != ota.want_crc) {
		put("ERR ota crc_total\n");
		ota_stop();
		return;
	}
	const esp_partition_t *p = ota.part;
	esp_err_t e = esp_ota_end(ota.handle); /* checks the image: chip, segments, digest */
	ota.active = false;
	ota_stop();
	if (e != ESP_OK) {
		putf("ERR ota image %s\n", esp_err_to_name(e));
		return;
	}
	esp_app_desc_t d;
	if (esp_ota_get_partition_description(p, &d) != ESP_OK) {
		put("ERR ota not_an_app\n");
		return;
	}
	putf("OK OTA END %s {\"project\":\"%.32s\",\"ver\":\"%.32s\"}\n", p->label, d.project_name, d.version);
}

static void restart_after_reply(void) {
	vTaskDelay(pdMS_TO_TICKS(200)); /* let the host read the reply */
	esp_restart();
}

static void cmd_boot(const char *label) {
	const esp_partition_t *p = esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_ANY, label);
	if (!p) {
		put("ERR boot no_such_slot\n");
		return;
	}
	ota_stop();
	esp_err_t e = esp_ota_set_boot_partition(p); /* refuses a slot without a valid image */
	if (e != ESP_OK) {
		putf("ERR boot %s\n", esp_err_to_name(e));
		return;
	}
	putf("OK BOOT %s\n", p->label);
	restart_after_reply();
}

bool fwmgmt_command(const char *line) {
	if (!strcmp(line, "INFO?")) cmd_info();
	else if (!strcmp(line, "PART?")) cmd_part();
	else if (!strncmp(line, "OTA BEGIN ", 10)) cmd_ota_begin(line + 10);
	else if (!strncmp(line, "OTA DATA ", 9)) cmd_ota_data(line + 9);
	else if (!strcmp(line, "OTA END")) cmd_ota_end();
	else if (!strcmp(line, "OTA ABORT")) {
		ota_stop();
		put("OK OTA ABORT\n");
	} else if (!strncmp(line, "BOOT ", 5)) cmd_boot(line + 5);
	else if (!strcmp(line, "REBOOT")) {
		put("OK REBOOT\n");
		restart_after_reply();
	} else return false;
	return true;
}
