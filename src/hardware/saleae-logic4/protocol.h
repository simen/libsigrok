/*
 * This file is part of the libsigrok project.
 *
 * Copyright (C) 2026 Simen Svale Skogsrud
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#ifndef LIBSIGROK_HARDWARE_SALEAE_LOGIC4_PROTOCOL_H
#define LIBSIGROK_HARDWARE_SALEAE_LOGIC4_PROTOCOL_H

#include <stdint.h>
#include <glib.h>
#include <libusb.h>
#include <libsigrok/libsigrok.h>
#include "libsigrok-internal.h"

#define LOG_PREFIX "saleae-logic4"

#define LOGIC4_VID		0x21a9
#define LOGIC4_PID		0x1003

#define USB_INTERFACE		0
#define USB_CONFIGURATION	1
#define FX2_FIRMWARE		"saleae-logic4-fx2.fw"

#define MAX_RENUM_DELAY_MS	5000
#define NUM_SIMUL_TRANSFERS	32
#define MIN_SIMUL_TRANSFERS	8
#define MAX_EMPTY_TRANSFERS	4

#define LOGIC4_BASE_CLOCK	SR_MHZ(48)
#define LOGIC4_ANALOG_RATE	SR_MHZ(6)

struct dev_context {
	/* Timestamp of last firmware upload for renumeration wait. */
	int64_t fw_updated;

	/* Rolling 32-bit LFSR seed for EP1 obfuscation. */
	uint32_t seed;
	/* TRUE after the first ATECC Sign following a reseed updates seed. */
	gboolean seed_derived;

	/* 64-bit device ID read from boot EEPROM offset 8. */
	uint64_t device_id;

	uint64_t cur_samplerate;
	uint64_t capture_ratio;
	struct sr_sw_limits limits;

	/* Active channels configured at acquisition start. */
	gboolean logic_enabled;
	gboolean analog_enabled;
	GSList *enabled_analog_channels;

	/* Soft trigger state. */
	struct soft_trigger_logic *stl;
	gboolean trigger_fired;

	/* Async USB acquisition state. */
	gboolean acq_aborted;
	gboolean stop_pending;
	gboolean device_stopped;
	gboolean session_started;
	gboolean usb_source_added;
	int submitted_transfers;
	int empty_transfer_count;
	unsigned int num_transfers;
	struct libusb_transfer **transfers;
	struct sr_context *ctx;

	/* Sample unpacking buffers. */
	uint8_t *logic_buffer;
	float *analog_buffer;
};

SR_PRIV gboolean logic4_check_conf_profile(libusb_device *dev);
SR_PRIV int logic4_init_device(struct sr_dev_inst *sdi);
SR_PRIV int logic4_start_acquisition(const struct sr_dev_inst *sdi,
	uint8_t div);
SR_PRIV int logic4_stop_acquisition(const struct sr_dev_inst *sdi);
SR_PRIV void logic4_abort_acquisition(struct dev_context *devc);

#endif
