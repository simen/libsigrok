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

#include <config.h>
#include <stdint.h>
#include <string.h>
#include <glib.h>
#include <libusb.h>
#include <libsigrok/libsigrok.h>
#include "libsigrok-internal.h"
#include "protocol.h"

/* USB endpoints */
#define EP1_OUT				(1 | LIBUSB_ENDPOINT_OUT)
#define EP1_IN				(1 | LIBUSB_ENDPOINT_IN)
#define EP2_IN				(2 | LIBUSB_ENDPOINT_IN)

#define EP1_TIMEOUT_MS			1000
#define EP1_MAX_PACKET			64

/* Fixed seed used to obfuscate reseed packets on EP1 OUT. */
#define DEFAULT_SEED			UINT32_C(0x354b248e)

/* EP1 opcodes */
#define CMD_START_ACQUISITION		0x01
#define CMD_STOP_ACQUISITION		0x02
#define CMD_READ_EEPROM			0x07
#define CMD_PING			0x7d
#define CMD_GET_REVID			0x82
#define CMD_SET_ANALOG_PWM		0x83
#define CMD_SET_ANALOG_ENABLE		0x84
#define CMD_I2C_WRITE			0x87
#define CMD_I2C_READ			0x88
#define CMD_I2C_WAKE			0x89

#define READ_EEPROM_COOKIE1		0x33
#define READ_EEPROM_COOKIE2		0x81
#define PING_PATTERN			0x55

/* I2C tunnel constants for the onboard ATECC508A/608A. */
#define ATECC_I2C_ADDR			0xc0
#define I2C_MAX_CHUNK			0x31
#define I2C_FLAG_START			0x01
#define I2C_FLAG_STOP			0x02

/*
 * Sample decoding layout (verified against hardware signals):
 *
 * Digital mode (CMD_START_ACQUISITION with div >= 3):
 *   Each raw EP2 byte holds two consecutive 4-bit samples (4 digital channels):
 *   low nibble is the earlier sample, high nibble is the later sample, and
 *   bit n maps to channel Dn (n = 0..3).
 *
 * Mixed analog mode (CMD_START_ACQUISITION with div = 0, 6 MHz):
 *   16-bit GPIF word stream (12 MB/s): byte 0 (low byte) carries two 4-bit
 *   digital samples (same nibble/bit layout) and byte 1 (high byte) carries
 *   the 8-bit ADC code for analog channel A0, nominally scaled 0..5 V
 *   (uncalibrated; CMD_SET_ANALOG_PWM 0x83 bias/offset is left at default).
 */
#define LOGIC4_DIGITAL_FIRST_NIBBLE(b)		((uint8_t)((b) & 0x0f))
#define LOGIC4_DIGITAL_SECOND_NIBBLE(b)		((uint8_t)(((b) >> 4) & 0x0f))
#define LOGIC4_ANALOG_WORD_DIGITAL(w0, w1)	((void)(w1), (w0))
#define LOGIC4_ANALOG_WORD_NIBBLE(b)		LOGIC4_DIGITAL_FIRST_NIBBLE(b)
#define LOGIC4_ANALOG_WORD_ADC(w0, w1)		((void)(w0), (w1))
#define LOGIC4_ANALOG_VMIN			0.0f
#define LOGIC4_ANALOG_VMAX			5.0f

static inline float decode_analog_sample(uint8_t adc_code)
{
	float span = LOGIC4_ANALOG_VMAX - LOGIC4_ANALOG_VMIN;

	return LOGIC4_ANALOG_VMIN + ((float)adc_code / 255.0f) * span;
}

static size_t unpack_digital_samples(uint8_t *dest, const uint8_t *src,
	size_t src_bytes)
{
	size_t i;

	for (i = 0; i < src_bytes; i++) {
		dest[2 * i] = LOGIC4_DIGITAL_FIRST_NIBBLE(src[i]);
		dest[2 * i + 1] = LOGIC4_DIGITAL_SECOND_NIBBLE(src[i]);
	}

	return src_bytes * 2;
}

static size_t unpack_mixed_samples(uint8_t *logic_dest, float *analog_dest,
	const uint8_t *src, size_t src_bytes)
{
	size_t i, num_words;
	uint8_t dbyte, abyte;

	num_words = src_bytes / 2;
	for (i = 0; i < num_words; i++) {
		dbyte = LOGIC4_ANALOG_WORD_DIGITAL(src[2 * i], src[2 * i + 1]);
		abyte = LOGIC4_ANALOG_WORD_ADC(src[2 * i], src[2 * i + 1]);
		/*
		 * Mixed mode produces one 8-bit ADC sample per 6 MHz word and
		 * two 12 MHz digital nibbles in the digital byte. Since
		 * libsigrok shares one samplerate (6 MHz) across logic and
		 * analog packets in a session, take one digital sample per
		 * 6 MHz word when logic channels are also enabled.
		 */
		if (logic_dest)
			logic_dest[i] = LOGIC4_ANALOG_WORD_NIBBLE(dbyte);
		analog_dest[i] = decode_analog_sample(abyte);
	}

	return num_words;
}

/* ---------------- EP1 rolling-LFSR obfuscation ---------------- */

static uint8_t key_byte(uint32_t seed, size_t idx)
{
	return (uint8_t)((seed >> (8 * (idx & 3))) & 0xff);
}

static uint32_t lfsr_step(uint32_t s)
{
	uint32_t fb;

	fb = (s ^ (s >> 1) ^ (s >> 21) ^ (s >> 31)) & 1;
	return (s >> 1) | (fb << 31);
}

static uint32_t advance_seed(uint32_t s)
{
	unsigned int i, steps;

	steps = (s & 0x1f) + 0x23;
	for (i = 0; i < steps; i++)
		s = lfsr_step(s);

	return s;
}

static int ep1_reseed(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc;
	struct sr_usb_dev_inst *usb;
	uint8_t n[4], pkt[5];
	uint32_t new_seed;
	int ret, xfer;

	devc = sdi->priv;
	usb = sdi->conn;

	new_seed = g_random_int();
	if (new_seed == 0)
		new_seed = DEFAULT_SEED;

	n[0] = new_seed & 0xff;
	n[1] = (new_seed >> 8) & 0xff;
	n[2] = (new_seed >> 16) & 0xff;
	n[3] = (new_seed >> 24) & 0xff;

	/*
	 * Reseed packets are 5 raw bytes XORed with DEFAULT_SEED. Bit 5 of
	 * byte 0 must be 1 on the wire so the FX2 firmware recognises a reseed
	 * rather than a normal command. Reseeding also resets the firmware's
	 * start/auth counters and unlocks post-Sign seed derivation.
	 */
	pkt[0] = (uint8_t)(((n[0] & 0xd7) | 0x20) ^
		(key_byte(DEFAULT_SEED, 0) & 0xd7));
	pkt[1] = n[0] ^ key_byte(DEFAULT_SEED, 1);
	pkt[2] = n[1] ^ key_byte(DEFAULT_SEED, 2);
	pkt[3] = n[2] ^ key_byte(DEFAULT_SEED, 3);
	pkt[4] = n[3] ^ key_byte(DEFAULT_SEED, 4);

	ret = libusb_bulk_transfer(usb->devhdl, EP1_OUT, pkt, sizeof(pkt),
		&xfer, EP1_TIMEOUT_MS);
	if (ret != 0) {
		sr_err("Failed to send EP1 reseed: %s.",
			libusb_error_name(ret));
		return SR_ERR;
	}
	if (xfer != (int)sizeof(pkt)) {
		sr_err("Short EP1 reseed transfer: %d != %zu.",
			xfer, sizeof(pkt));
		return SR_ERR;
	}

	devc->seed = new_seed;
	devc->seed_derived = FALSE;

	sr_spew("EP1 reseeded to 0x%08x.", devc->seed);

	return SR_OK;
}

static int do_ep1_command(const struct sr_dev_inst *sdi,
	const uint8_t *cmd, size_t cmd_len,
	uint8_t *reply, size_t reply_len)
{
	struct dev_context *devc;
	struct sr_usb_dev_inst *usb;
	uint8_t buf[EP1_MAX_PACKET];
	size_t i, wire_len;
	int ret, xfer;

	devc = sdi->priv;
	usb = sdi->conn;

	if (!cmd || cmd_len < 1 || cmd_len > EP1_MAX_PACKET - 1 ||
	    reply_len > EP1_MAX_PACKET || (reply_len > 0 && !reply))
		return SR_ERR_ARG;

	/*
	 * Normal command wire format: [ctrl, opcode, params...], where
	 * ctrl = opcode & 0xd7 (bit 5 MUST be 0 on the wire, otherwise the
	 * firmware interprets the packet as a reseed).
	 */
	wire_len = cmd_len + 1;
	buf[0] = (cmd[0] & 0xd7) ^ (key_byte(devc->seed, 0) & 0xd7);
	for (i = 0; i < cmd_len; i++)
		buf[i + 1] = cmd[i] ^ key_byte(devc->seed, i + 1);

	ret = libusb_bulk_transfer(usb->devhdl, EP1_OUT, buf, (int)wire_len,
		&xfer, EP1_TIMEOUT_MS);
	if (ret != 0) {
		sr_err("Failed to send EP1 command 0x%02x: %s.",
			cmd[0], libusb_error_name(ret));
		return SR_ERR;
	}
	if (xfer != (int)wire_len) {
		sr_err("Short EP1 OUT transfer for 0x%02x: %d != %zu.",
			cmd[0], xfer, wire_len);
		return SR_ERR;
	}

	devc->seed = advance_seed(devc->seed);

	if (reply_len == 0)
		return SR_OK;

	ret = libusb_bulk_transfer(usb->devhdl, EP1_IN, buf, sizeof(buf),
		&xfer, EP1_TIMEOUT_MS);
	if (ret != 0) {
		sr_err("Failed to receive reply for EP1 command 0x%02x: %s.",
			cmd[0], libusb_error_name(ret));
		return SR_ERR;
	}
	if (xfer != (int)reply_len) {
		sr_err("Unexpected EP1 IN length for 0x%02x: %d != %zu.",
			cmd[0], xfer, reply_len);
		return SR_ERR;
	}

	for (i = 0; i < reply_len; i++)
		reply[i] = buf[i] ^ key_byte(devc->seed, i);

	devc->seed = advance_seed(devc->seed);

	return SR_OK;
}

static int logic4_ping(const struct sr_dev_inst *sdi, uint8_t pattern)
{
	uint8_t cmd[2], reply, expected;
	int ret;

	cmd[0] = CMD_PING;
	cmd[1] = pattern;

	ret = do_ep1_command(sdi, cmd, sizeof(cmd), &reply, 1);
	if (ret != SR_OK)
		return ret;

	expected = (uint8_t)~pattern;
	if (reply != expected) {
		sr_err("Invalid ping response: 0x%02x != 0x%02x.",
			reply, expected);
		return SR_ERR;
	}

	return SR_OK;
}

static void flush_ep1_in(const struct sr_dev_inst *sdi)
{
	struct sr_usb_dev_inst *usb;
	uint8_t junk[EP1_MAX_PACKET];
	int i, ret, xfer;

	usb = sdi->conn;

	/*
	 * Drain any stale EP1 IN reply left over from a previously killed
	 * process so the reseed+ping sync below reads its own reply.
	 */
	for (i = 0; i < 16; i++) {
		xfer = 0;
		ret = libusb_bulk_transfer(usb->devhdl, EP1_IN, junk,
			sizeof(junk), &xfer, 10);
		if (ret != 0)
			break;
		sr_spew("Flushed %d stale bytes from EP1 IN.", xfer);
	}
}

static int logic4_reseed_and_sync(const struct sr_dev_inst *sdi)
{
	int attempt, ret;

	flush_ep1_in(sdi);

	for (attempt = 0; attempt < 5; attempt++) {
		ret = ep1_reseed(sdi);
		if (ret != SR_OK)
			continue;
		ret = logic4_ping(sdi, PING_PATTERN);
		if (ret == SR_OK)
			return SR_OK;
	}

	sr_err("Failed to synchronize EP1 command channel after 5 attempts.");
	return SR_ERR;
}

static int logic4_read_eeprom(const struct sr_dev_inst *sdi,
	uint8_t addr, uint8_t len, uint8_t *buf)
{
	uint8_t cmd[5];

	if (len == 0 || len > 0x40)
		return SR_ERR_ARG;

	cmd[0] = CMD_READ_EEPROM;
	cmd[1] = READ_EEPROM_COOKIE1;
	cmd[2] = READ_EEPROM_COOKIE2;
	cmd[3] = addr;
	cmd[4] = len;

	return do_ep1_command(sdi, cmd, sizeof(cmd), buf, len);
}

static int logic4_set_analog_enable(const struct sr_dev_inst *sdi,
	gboolean enable)
{
	uint8_t cmd[2];

	/* PA0 is active-low: host sends 0 to enable, 1 to disable. */
	cmd[0] = CMD_SET_ANALOG_ENABLE;
	cmd[1] = enable ? 0 : 1;

	return do_ep1_command(sdi, cmd, sizeof(cmd), NULL, 0);
}

/* ---------------- ATECC508A/608A I2C tunnel & handshake ---------------- */

static int logic4_i2c_wake(const struct sr_dev_inst *sdi)
{
	uint8_t cmd[1];

	cmd[0] = CMD_I2C_WAKE;
	return do_ep1_command(sdi, cmd, sizeof(cmd), NULL, 0);
}

static int logic4_i2c_write(const struct sr_dev_inst *sdi,
	uint8_t addr, const uint8_t *data, size_t len)
{
	uint8_t cmd[4 + I2C_MAX_CHUNK];
	size_t offset, chunk;
	uint8_t flags;
	int ret;

	offset = 0;
	while (offset < len) {
		chunk = len - offset;
		if (chunk > I2C_MAX_CHUNK)
			chunk = I2C_MAX_CHUNK;

		flags = 0;
		if (offset == 0)
			flags |= I2C_FLAG_START;
		if (offset + chunk == len)
			flags |= I2C_FLAG_STOP;

		cmd[0] = CMD_I2C_WRITE;
		cmd[1] = addr;
		cmd[2] = (uint8_t)chunk;
		cmd[3] = flags;
		memcpy(cmd + 4, data + offset, chunk);

		ret = do_ep1_command(sdi, cmd, 4 + chunk, NULL, 0);
		if (ret != SR_OK)
			return ret;

		offset += chunk;
	}

	return SR_OK;
}

static int logic4_i2c_read(const struct sr_dev_inst *sdi,
	uint8_t addr, uint8_t *data, size_t len)
{
	uint8_t cmd[4];
	size_t offset, chunk;
	uint8_t flags;
	int ret;

	offset = 0;
	while (offset < len) {
		chunk = len - offset;
		if (chunk > I2C_MAX_CHUNK)
			chunk = I2C_MAX_CHUNK;

		flags = 0;
		if (offset == 0)
			flags |= I2C_FLAG_START;
		if (offset + chunk == len)
			flags |= I2C_FLAG_STOP;

		cmd[0] = CMD_I2C_READ;
		cmd[1] = addr;
		cmd[2] = (uint8_t)chunk;
		cmd[3] = flags;

		ret = do_ep1_command(sdi, cmd, sizeof(cmd),
			data + offset, chunk);
		if (ret != SR_OK)
			return ret;

		offset += chunk;
	}

	return SR_OK;
}

/* ATECC508A/608A CRC-16: polynomial 0x8005, bits processed LSB-first. */
static uint16_t atecc_crc16(const uint8_t *data, size_t len)
{
	uint16_t crc;
	size_t i;
	unsigned int bit;
	uint8_t d, c;

	crc = 0;
	for (i = 0; i < len; i++) {
		for (bit = 0; bit < 8; bit++) {
			d = (data[i] >> bit) & 1;
			c = (crc >> 15) & 1;
			crc <<= 1;
			if (d != c)
				crc ^= 0x8005;
		}
	}

	return crc;
}

/*
 * Build an ATECC command packet:
 *   [word_addr=0x03, count, opcode, p1, p2_lo, p2_hi, data..., crc_lo, crc_hi]
 * Returns total packet length.
 */
static size_t atecc_build_packet(uint8_t *out, uint8_t opcode,
	uint8_t p1, uint16_t p2, const uint8_t *data, size_t data_len)
{
	uint16_t crc;
	size_t body_len;

	body_len = 5 + data_len;
	out[0] = 0x03;
	out[1] = (uint8_t)(body_len + 2);
	out[2] = opcode;
	out[3] = p1;
	out[4] = (uint8_t)(p2 & 0xff);
	out[5] = (uint8_t)(p2 >> 8);
	if (data_len > 0)
		memcpy(out + 6, data, data_len);

	crc = atecc_crc16(out + 1, body_len);
	out[1 + body_len] = (uint8_t)(crc & 0xff);
	out[2 + body_len] = (uint8_t)(crc >> 8);

	return 3 + body_len;
}

/*
 * Derive the new EP1 obfuscation seed that the Logic 4 FX2 firmware computes
 * after the first ATECC Nonce+Sign handshake following each reseed.
 *
 * The firmware hashes the 54-byte buffer:
 *   buf = NumIn(20) || RandOut(32) || SignCRC(2)
 * by XORing little-endian 32-bit words at offsets 4, 8, ..., 44 (skipping
 * bytes 0..3 and 48..51) and XORing the final 2 bytes into the low 16 bits.
 */
static uint32_t derive_post_sign_seed(const uint8_t numin[20],
	const uint8_t randout[32], const uint8_t sign_crc[2])
{
	uint8_t buf[54];
	uint32_t seed;
	size_t off;

	memcpy(buf, numin, 20);
	memcpy(buf + 20, randout, 32);
	memcpy(buf + 52, sign_crc, 2);

	seed = 0;
	for (off = 4; off < 48; off += 4)
		seed ^= read_u32le(buf + off);
	seed ^= (uint32_t)buf[52] | ((uint32_t)buf[53] << 8);

	return seed;
}

/*
 * Perform the mandatory ATECC508A/608A Nonce+Sign handshake through the FX2
 * firmware's I2C tunnel.
 *
 * Interoperability note: the Logic 4 FX2 firmware maintains counters of start
 * commands (0x01 / 0x83) and completed ATECC Nonce+Sign exchanges since the
 * last EP1 reseed. If a start command is issued without a matching handshake,
 * the firmware locks EP1 until the firmware is re-uploaded or power-cycled.
 * No secret key is required on the host and the returned signature is not
 * verified; the firmware only requires observing a valid Nonce (0x16) and
 * Sign (0x41) exchange on I2C 0xC0, and updates the EP1 seed from the
 * exchange after the first Sign following each reseed.
 */
static int logic4_authenticate(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc;
	uint8_t wake_resp[4], nonce_resp[35], sign_resp[67];
	uint8_t numin[20], pkt[32], idle;
	size_t pkt_len, i;
	uint32_t rnd;
	uint16_t crc;
	int ret, attempt;

	devc = sdi->priv;
	idle = 0x02;

	/* Wake ATECC and verify wake status token (04 11 33 43). */
	for (attempt = 0; attempt < 2; attempt++) {
		ret = logic4_i2c_wake(sdi);
		if (ret != SR_OK)
			return ret;
		g_usleep(3 * 1000);

		ret = logic4_i2c_read(sdi, ATECC_I2C_ADDR, wake_resp,
			sizeof(wake_resp));
		if (ret != SR_OK)
			return ret;

		if (wake_resp[0] == 0x04 && wake_resp[1] == 0x11 &&
		    wake_resp[2] == 0x33 && wake_resp[3] == 0x43)
			break;

		sr_dbg("Unexpected ATECC wake response: "
			"%02x %02x %02x %02x (attempt %d).",
			wake_resp[0], wake_resp[1], wake_resp[2], wake_resp[3],
			attempt + 1);
		/* Put device into idle and retry wake once. */
		(void)logic4_i2c_write(sdi, ATECC_I2C_ADDR, &idle, 1);
		g_usleep(2 * 1000);
	}
	if (attempt == 2) {
		sr_err("ATECC wake failed.");
		return SR_ERR;
	}

	/* Generate 20 random bytes for Nonce NumIn. */
	for (i = 0; i < sizeof(numin); i += 4) {
		rnd = g_random_int();
		numin[i] = rnd & 0xff;
		numin[i + 1] = (rnd >> 8) & 0xff;
		numin[i + 2] = (rnd >> 16) & 0xff;
		numin[i + 3] = (rnd >> 24) & 0xff;
	}

	/* Send Nonce command (opcode 0x16, mode 0x00, param2 0x0000). */
	pkt_len = atecc_build_packet(pkt, 0x16, 0x00, 0x0000,
		numin, sizeof(numin));
	ret = logic4_i2c_write(sdi, ATECC_I2C_ADDR, pkt, pkt_len);
	if (ret != SR_OK)
		return ret;
	g_usleep(30 * 1000);

	/* Read 35-byte Nonce response: [0x23, RandOut(32), CRC16(2)]. */
	ret = logic4_i2c_read(sdi, ATECC_I2C_ADDR, nonce_resp,
		sizeof(nonce_resp));
	if (ret != SR_OK)
		return ret;

	crc = atecc_crc16(nonce_resp, 33);
	if (nonce_resp[0] != 0x23 || crc != read_u16le(nonce_resp + 33)) {
		sr_err("Invalid ATECC Nonce response (count=0x%02x).",
			nonce_resp[0]);
		return SR_ERR;
	}

	/* Send Sign command (opcode 0x41, mode 0x80 external, slot 0). */
	pkt_len = atecc_build_packet(pkt, 0x41, 0x80, 0x0000, NULL, 0);
	ret = logic4_i2c_write(sdi, ATECC_I2C_ADDR, pkt, pkt_len);
	if (ret != SR_OK)
		return ret;
	g_usleep(250 * 1000);

	/*
	 * Read 67-byte Sign response in <=0x31-byte chunks (49 + 18).
	 * The firmware replaces the EP1 seed right after encrypting the reply
	 * to the final STOP-flagged read chunk of the first Sign after reseed.
	 */
	ret = logic4_i2c_read(sdi, ATECC_I2C_ADDR, sign_resp,
		sizeof(sign_resp));
	if (ret != SR_OK)
		return ret;

	crc = atecc_crc16(sign_resp, 65);
	if (sign_resp[0] != 0x43 || crc != read_u16le(sign_resp + 65)) {
		sr_err("Invalid ATECC Sign response (count=0x%02x).",
			sign_resp[0]);
		return SR_ERR;
	}

	if (!devc->seed_derived) {
		devc->seed = derive_post_sign_seed(numin, nonce_resp + 1,
			sign_resp + 65);
		devc->seed_derived = TRUE;
		sr_spew("Derived post-Sign EP1 seed 0x%08x.", devc->seed);
	}

	/* Put ATECC back to idle (encrypted under the derived seed). */
	ret = logic4_i2c_write(sdi, ATECC_I2C_ADDR, &idle, 1);
	if (ret != SR_OK)
		return ret;

	/* Verify seed synchronisation before issuing start. */
	ret = logic4_ping(sdi, 0x3c);
	if (ret != SR_OK) {
		sr_err("EP1 ping failed after ATECC handshake.");
		return ret;
	}

	return SR_OK;
}

/* ---------------- Device detection & initialisation ---------------- */

/** @private */
SR_PRIV gboolean logic4_check_conf_profile(libusb_device *dev)
{
	struct libusb_device_descriptor des;
	struct libusb_device_handle *hdl;
	unsigned char strdesc[64];
	gboolean ret;

	hdl = NULL;
	ret = FALSE;

	if (libusb_get_device_descriptor(dev, &des) != 0)
		return FALSE;

	if (des.iManufacturer == 0 || des.iProduct == 0)
		return FALSE;

	if (libusb_open(dev, &hdl) != 0)
		return FALSE;

	if (libusb_get_string_descriptor_ascii(hdl, des.iManufacturer,
	    strdesc, sizeof(strdesc)) < 0)
		goto out;
	if (strcmp((const char *)strdesc, "Saleae LLC") != 0)
		goto out;

	if (libusb_get_string_descriptor_ascii(hdl, des.iProduct,
	    strdesc, sizeof(strdesc)) < 0)
		goto out;
	if (strcmp((const char *)strdesc, "Logic Student") != 0)
		goto out;

	ret = TRUE;

out:
	if (hdl)
		libusb_close(hdl);

	return ret;
}

/** @private */
SR_PRIV int logic4_init_device(struct sr_dev_inst *sdi)
{
	struct dev_context *devc;
	uint8_t rev[2], eeprom_id[8], cmd[1];
	int ret;

	devc = sdi->priv;

	ret = logic4_reseed_and_sync(sdi);
	if (ret != SR_OK)
		return ret;

	/* Stop any leftover acquisition and reset FIFOs (e.g. after crash). */
	cmd[0] = CMD_STOP_ACQUISITION;
	ret = do_ep1_command(sdi, cmd, sizeof(cmd), NULL, 0);
	if (ret != SR_OK)
		return ret;

	cmd[0] = CMD_GET_REVID;
	ret = do_ep1_command(sdi, cmd, sizeof(cmd), rev, sizeof(rev));
	if (ret == SR_OK)
		sr_dbg("FX2 REVID=0x%02x REVCTL=0x%02x.", rev[0], rev[1]);

	/*
	 * Observed bus quirk (root cause unknown): the boot EEPROM and the
	 * ATECC508A/608A share the FX2 I2C bus, and the first EEPROM read
	 * after prior I2C activity can return corrupted bytes (bit 4 cleared).
	 * Perform a warmup read of offsets 0..7, then read the 64-bit device
	 * ID at offsets 8..15 twice and accept it only when both reads match.
	 */
	(void)logic4_read_eeprom(sdi, 0, sizeof(eeprom_id), eeprom_id);
	{
		uint8_t eeprom_id2[8];
		int attempt;

		ret = SR_ERR;
		for (attempt = 0; attempt < 3; attempt++) {
			if (logic4_read_eeprom(sdi, 8, sizeof(eeprom_id),
			    eeprom_id) != SR_OK)
				continue;
			if (logic4_read_eeprom(sdi, 8, sizeof(eeprom_id2),
			    eeprom_id2) != SR_OK)
				continue;
			if (memcmp(eeprom_id, eeprom_id2,
			    sizeof(eeprom_id)) == 0) {
				ret = SR_OK;
				break;
			}
			sr_dbg("EEPROM device ID read mismatch (attempt %d).",
				attempt + 1);
		}
	}
	if (ret == SR_OK) {
		devc->device_id = read_u64le(eeprom_id);
		g_free(sdi->serial_num);
		sdi->serial_num = g_strdup_printf("%016" PRIx64,
			devc->device_id);
		sr_info("Saleae Logic 4 device ID: %s.", sdi->serial_num);
	} else {
		sr_warn("Failed to read consistent device ID from EEPROM.");
	}

	return SR_OK;
}

/* ---------------- Acquisition & async USB transfer pool ---------------- */

static uint64_t bytes_per_sec(const struct dev_context *devc)
{
	if (devc->analog_enabled)
		return LOGIC4_ANALOG_RATE * 2;

	return devc->cur_samplerate / 2;
}

static size_t get_buffer_size(const struct dev_context *devc)
{
	uint64_t bps;
	size_t s;

	/* Target ~10 ms per transfer, rounded up to 512-byte USB HS packet. */
	bps = bytes_per_sec(devc);
	s = (size_t)((bps * 10) / 1000);
	if (s < 512)
		s = 512;
	s = (s + 511) & ~(size_t)511;
	if (s > 256 * 1024)
		s = 256 * 1024;

	return s;
}

static unsigned int get_number_of_transfers(const struct dev_context *devc)
{
	uint64_t bps;
	size_t buf_size;
	unsigned int n;

	/*
	 * Queue ~500 ms of transfers, clamped to
	 * [MIN_SIMUL_TRANSFERS, NUM_SIMUL_TRANSFERS].
	 */
	bps = bytes_per_sec(devc);
	buf_size = get_buffer_size(devc);
	n = (unsigned int)((bps / 2) / buf_size);
	if (n < MIN_SIMUL_TRANSFERS)
		n = MIN_SIMUL_TRANSFERS;
	if (n > NUM_SIMUL_TRANSFERS)
		n = NUM_SIMUL_TRANSFERS;

	return n;
}

static unsigned int get_timeout_ms(const struct dev_context *devc)
{
	uint64_t total_bytes, bps;
	unsigned int timeout;

	bps = bytes_per_sec(devc);
	total_bytes = (uint64_t)get_buffer_size(devc) *
		get_number_of_transfers(devc);
	timeout = (unsigned int)((total_bytes * 1000) / bps);
	timeout += timeout / 4;
	if (timeout < 1000)
		timeout = 1000;

	return timeout;
}

/** @private */
SR_PRIV void logic4_abort_acquisition(struct dev_context *devc)
{
	int i;

	devc->acq_aborted = TRUE;

	if (!devc->transfers)
		return;

	for (i = (int)devc->num_transfers - 1; i >= 0; i--) {
		if (devc->transfers[i])
			libusb_cancel_transfer(devc->transfers[i]);
	}
}

/** @private */
SR_PRIV int logic4_stop_acquisition(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc;
	uint8_t cmd[1];
	int ret;

	devc = sdi->priv;

	cmd[0] = CMD_STOP_ACQUISITION;
	ret = do_ep1_command(sdi, cmd, sizeof(cmd), NULL, 0);
	if (ret != SR_OK)
		sr_warn("Failed to send stop command (0x02).");

	if (devc->analog_enabled)
		(void)logic4_set_analog_enable(sdi, FALSE);

	return ret;
}

static void finish_acquisition(struct sr_dev_inst *sdi)
{
	struct dev_context *devc;

	devc = sdi->priv;

	if (devc->session_started) {
		devc->session_started = FALSE;
		std_session_send_df_end(sdi);
	}

	if (devc->usb_source_added) {
		devc->usb_source_added = FALSE;
		usb_source_remove(sdi->session, devc->ctx);
	}

	devc->num_transfers = 0;
	g_free(devc->transfers);
	devc->transfers = NULL;

	g_free(devc->logic_buffer);
	devc->logic_buffer = NULL;

	g_free(devc->analog_buffer);
	devc->analog_buffer = NULL;

	if (devc->stl) {
		soft_trigger_logic_free(devc->stl);
		devc->stl = NULL;
	}
}

static void free_transfer(struct libusb_transfer *transfer)
{
	struct sr_dev_inst *sdi;
	struct dev_context *devc;
	unsigned int i;

	sdi = transfer->user_data;
	devc = sdi->priv;

	g_free(transfer->buffer);
	transfer->buffer = NULL;
	libusb_free_transfer(transfer);

	if (devc->transfers) {
		for (i = 0; i < devc->num_transfers; i++) {
			if (devc->transfers[i] == transfer) {
				devc->transfers[i] = NULL;
				break;
			}
		}
	}

	devc->submitted_transfers--;
	if (devc->submitted_transfers == 0)
		finish_acquisition(sdi);
}

static void resubmit_transfer(struct libusb_transfer *transfer)
{
	struct sr_dev_inst *sdi;
	struct dev_context *devc;
	int ret;

	sdi = transfer->user_data;
	devc = sdi->priv;

	ret = libusb_submit_transfer(transfer);
	if (ret == LIBUSB_SUCCESS)
		return;

	sr_err("Failed to resubmit transfer: %s.", libusb_error_name(ret));
	devc->acq_aborted = TRUE;
	devc->stop_pending = TRUE;
	free_transfer(transfer);
}

static void send_samples(const struct sr_dev_inst *sdi,
	size_t offset, size_t num_samples)
{
	struct dev_context *devc;
	struct sr_datafeed_packet packet;
	struct sr_datafeed_logic logic;
	struct sr_datafeed_analog analog;
	struct sr_analog_encoding encoding;
	struct sr_analog_meaning meaning;
	struct sr_analog_spec spec;

	if (num_samples == 0)
		return;

	devc = sdi->priv;

	if (devc->logic_enabled && devc->logic_buffer) {
		packet.type = SR_DF_LOGIC;
		packet.payload = &logic;
		logic.length = num_samples;
		logic.unitsize = 1;
		logic.data = devc->logic_buffer + offset;
		sr_session_send(sdi, &packet);
	}

	if (devc->analog_enabled && devc->analog_buffer) {
		sr_analog_init(&analog, &encoding, &meaning, &spec, 2);
		analog.meaning->channels = devc->enabled_analog_channels;
		analog.meaning->mq = SR_MQ_VOLTAGE;
		analog.meaning->unit = SR_UNIT_VOLT;
		analog.meaning->mqflags = 0;
		analog.num_samples = num_samples;
		analog.data = devc->analog_buffer + offset;

		packet.type = SR_DF_ANALOG;
		packet.payload = &analog;
		sr_session_send(sdi, &packet);
	}
}

static size_t clamp_samples_to_limit(const struct dev_context *devc,
	size_t num_samples)
{
	uint64_t remaining;

	if (devc->limits.limit_samples == 0)
		return num_samples;

	if (devc->limits.samples_read >= devc->limits.limit_samples)
		return 0;

	remaining = devc->limits.limit_samples - devc->limits.samples_read;
	if ((uint64_t)num_samples > remaining)
		return (size_t)remaining;

	return num_samples;
}

static void LIBUSB_CALL receive_transfer(struct libusb_transfer *transfer)
{
	struct sr_dev_inst *sdi;
	struct dev_context *devc;
	gboolean packet_has_error;
	size_t raw_bytes, new_samples, num_samples;
	int trigger_offset, pre_trigger_samples;

	sdi = transfer->user_data;
	devc = sdi->priv;

	if (devc->acq_aborted) {
		free_transfer(transfer);
		return;
	}

	sr_spew("receive_transfer(): status %s received %d bytes.",
		libusb_error_name(transfer->status), transfer->actual_length);

	packet_has_error = FALSE;
	switch (transfer->status) {
	case LIBUSB_TRANSFER_NO_DEVICE:
		sr_err("Device disconnected during acquisition.");
		devc->acq_aborted = TRUE;
		devc->device_stopped = TRUE;
		devc->stop_pending = TRUE;
		free_transfer(transfer);
		return;
	case LIBUSB_TRANSFER_STALL:
		sr_err("EP2 transfer stalled after %" PRIu64 " samples; "
			"aborting acquisition.", devc->limits.samples_read);
		devc->acq_aborted = TRUE;
		devc->stop_pending = TRUE;
		free_transfer(transfer);
		return;
	case LIBUSB_TRANSFER_COMPLETED:
	case LIBUSB_TRANSFER_TIMED_OUT:
		break;
	default:
		packet_has_error = TRUE;
		break;
	}

	if (transfer->actual_length <= 0 || packet_has_error) {
		devc->empty_transfer_count++;
		if (devc->empty_transfer_count >= MAX_EMPTY_TRANSFERS) {
			/*
			 * On FIFO overflow the FX2 GPIF stops automatically
			 * (EP2GPIFPFSTOP=1) and EP2 stops producing data,
			 * causing transfers to time out empty. Detection
			 * takes MAX_EMPTY_TRANSFERS * timeout (~1 s).
			 */
			sr_err("Device FIFO overflow or USB error (status=%s) "
				"after %" PRIu64 " samples; aborting "
				"acquisition.",
				libusb_error_name(transfer->status),
				devc->limits.samples_read);
			devc->acq_aborted = TRUE;
			devc->stop_pending = TRUE;
			free_transfer(transfer);
		} else {
			resubmit_transfer(transfer);
		}
		return;
	}

	devc->empty_transfer_count = 0;
	raw_bytes = (size_t)transfer->actual_length;

	if (devc->analog_enabled) {
		if (raw_bytes & 1)
			sr_warn("Odd byte count (%zu) in 16-bit mixed mode; "
				"dropping trailing byte.", raw_bytes);
		new_samples = unpack_mixed_samples(
			devc->logic_enabled ? devc->logic_buffer : NULL,
			devc->analog_buffer, transfer->buffer, raw_bytes);
	} else {
		new_samples = unpack_digital_samples(devc->logic_buffer,
			transfer->buffer, raw_bytes);
	}

	if (new_samples == 0) {
		resubmit_transfer(transfer);
		return;
	}

	if (devc->trigger_fired) {
		num_samples = clamp_samples_to_limit(devc, new_samples);
		send_samples(sdi, 0, num_samples);
		sr_sw_limits_update_samples_read(&devc->limits, num_samples);
	} else {
		trigger_offset = soft_trigger_logic_check(devc->stl,
			devc->logic_buffer, new_samples, &pre_trigger_samples);
		if (trigger_offset > -1) {
			devc->trigger_fired = TRUE;
			sr_sw_limits_acquisition_start(&devc->limits);
			sr_sw_limits_update_samples_read(&devc->limits,
				(uint64_t)pre_trigger_samples);

			num_samples = clamp_samples_to_limit(devc,
				new_samples - (size_t)trigger_offset);
			send_samples(sdi, (size_t)trigger_offset, num_samples);
			sr_sw_limits_update_samples_read(&devc->limits,
				num_samples);
		}
	}

	if (devc->trigger_fired && sr_sw_limits_check(&devc->limits)) {
		devc->acq_aborted = TRUE;
		devc->stop_pending = TRUE;
		free_transfer(transfer);
		return;
	}

	resubmit_transfer(transfer);
}

static int receive_data(int fd, int revents, void *cb_data)
{
	struct timeval tv;
	const struct sr_dev_inst *sdi;
	struct sr_dev_driver *di;
	struct drv_context *drvc;
	struct dev_context *devc;

	(void)fd;
	(void)revents;

	sdi = cb_data;
	di = sdi->driver;
	drvc = di->context;
	devc = sdi->priv;

	tv.tv_sec = 0;
	tv.tv_usec = 0;
	libusb_handle_events_timeout(drvc->sr_ctx->libusb_ctx, &tv);

	/*
	 * Synchronous EP1 bulk transfers inside logic4_stop_acquisition() run
	 * libusb event handling internally, so EP2 callbacks can run nested
	 * inside it. This is safe because acq_aborted is always set to TRUE
	 * before stop_pending is raised, turning nested callbacks into
	 * free-only.
	 */
	if (devc->stop_pending) {
		devc->stop_pending = FALSE;
		devc->acq_aborted = TRUE;
		if (!devc->device_stopped) {
			devc->device_stopped = TRUE;
			logic4_stop_acquisition(sdi);
		}
		logic4_abort_acquisition(devc);
	}

	return TRUE;
}

static void drain_aborted_transfers(struct dev_context *devc)
{
	struct timeval tv;

	logic4_abort_acquisition(devc);
	while (devc->submitted_transfers > 0) {
		tv.tv_sec = 0;
		tv.tv_usec = 50 * 1000;
		libusb_handle_events_timeout(devc->ctx->libusb_ctx, &tv);
	}
}

/** @private */
SR_PRIV int logic4_start_acquisition(const struct sr_dev_inst *sdi,
	uint8_t div)
{
	struct sr_dev_driver *di;
	struct drv_context *drvc;
	struct dev_context *devc;
	struct sr_usb_dev_inst *usb;
	struct sr_trigger *trigger;
	struct libusb_transfer *transfer;
	uint8_t cmd[2];
	unsigned int i, num_transfers, timeout;
	size_t buf_size, max_samples;
	unsigned char *buf;
	int ret, pre_trigger_samples;

	di = sdi->driver;
	drvc = di->context;
	devc = sdi->priv;
	usb = sdi->conn;

	/*
	 * Reseed, sync, and perform the mandatory ATECC handshake before
	 * every acquisition start so the firmware never trips its EP1 lockout.
	 */
	ret = logic4_reseed_and_sync(sdi);
	if (ret != SR_OK)
		return ret;

	ret = logic4_authenticate(sdi);
	if (ret != SR_OK)
		return ret;

	ret = logic4_set_analog_enable(sdi, devc->analog_enabled);
	if (ret != SR_OK)
		return ret;

	devc->ctx = drvc->sr_ctx;
	devc->acq_aborted = FALSE;
	devc->stop_pending = FALSE;
	devc->device_stopped = FALSE;
	devc->session_started = FALSE;
	devc->usb_source_added = FALSE;
	devc->empty_transfer_count = 0;
	devc->submitted_transfers = 0;

	/*
	 * Note: in mixed mode, soft_trigger_logic's pre-trigger buffer covers
	 * logic channels only, so analog channel A0 gets no pre-trigger
	 * samples.
	 */
	trigger = sr_session_trigger_get(sdi->session);
	if (trigger) {
		pre_trigger_samples = 0;
		if (devc->limits.limit_samples > 0)
			pre_trigger_samples = (int)((devc->capture_ratio *
				devc->limits.limit_samples) / 100);
		devc->stl = soft_trigger_logic_new(sdi, trigger,
			pre_trigger_samples);
		if (!devc->stl) {
			ret = SR_ERR_MALLOC;
			goto err_cleanup;
		}
		devc->trigger_fired = FALSE;
	} else {
		devc->trigger_fired = TRUE;
	}

	buf_size = get_buffer_size(devc);
	num_transfers = get_number_of_transfers(devc);
	timeout = get_timeout_ms(devc);

	if (devc->analog_enabled) {
		max_samples = buf_size / 2;
		devc->analog_buffer = g_try_malloc(max_samples * sizeof(float));
		if (!devc->analog_buffer) {
			sr_err("Analog buffer malloc failed.");
			ret = SR_ERR_MALLOC;
			goto err_cleanup;
		}
		if (devc->logic_enabled) {
			devc->logic_buffer = g_try_malloc(max_samples);
			if (!devc->logic_buffer) {
				sr_err("Logic buffer malloc failed.");
				ret = SR_ERR_MALLOC;
				goto err_cleanup;
			}
		}
	} else {
		devc->logic_buffer = g_try_malloc(buf_size * 2);
		if (!devc->logic_buffer) {
			sr_err("Logic buffer malloc failed.");
			ret = SR_ERR_MALLOC;
			goto err_cleanup;
		}
	}

	devc->transfers = g_try_malloc0(
		sizeof(*devc->transfers) * num_transfers);
	if (!devc->transfers) {
		sr_err("USB transfers array malloc failed.");
		ret = SR_ERR_MALLOC;
		goto err_cleanup;
	}

	devc->num_transfers = num_transfers;
	for (i = 0; i < num_transfers; i++) {
		buf = g_try_malloc(buf_size);
		if (!buf) {
			sr_err("USB transfer buffer malloc failed.");
			ret = SR_ERR_MALLOC;
			goto err_cancel;
		}
		transfer = libusb_alloc_transfer(0);
		if (!transfer) {
			sr_err("Failed to allocate libusb transfer.");
			g_free(buf);
			ret = SR_ERR_MALLOC;
			goto err_cancel;
		}
		libusb_fill_bulk_transfer(transfer, usb->devhdl, EP2_IN,
			buf, (int)buf_size, receive_transfer, (void *)sdi,
			timeout);
		ret = libusb_submit_transfer(transfer);
		if (ret != 0) {
			sr_err("Failed to submit EP2 transfer: %s.",
				libusb_error_name(ret));
			libusb_free_transfer(transfer);
			g_free(buf);
			ret = SR_ERR;
			goto err_cancel;
		}
		devc->transfers[i] = transfer;
		devc->submitted_transfers++;
	}

	usb_source_add(sdi->session, devc->ctx, timeout,
		receive_data, (void *)sdi);
	devc->usb_source_added = TRUE;

	/*
	 * Send SR_DF_HEADER and start software limits before sending
	 * CMD_START_ACQUISITION, because the synchronous EP1 transfer runs
	 * libusb event handling and could deliver EP2 data immediately.
	 */
	std_session_send_df_header(sdi);
	devc->session_started = TRUE;
	sr_sw_limits_acquisition_start(&devc->limits);

	cmd[0] = CMD_START_ACQUISITION;
	cmd[1] = div;
	ret = do_ep1_command(sdi, cmd, sizeof(cmd), NULL, 0);
	if (ret != SR_OK) {
		sr_err("Failed to send start acquisition command.");
		goto err_cancel;
	}

	sr_dbg("Acquisition started: rate=%" PRIu64 " Hz div=%u analog=%d "
		"buf=%zu xfers=%u timeout=%u ms.",
		devc->cur_samplerate, div, devc->analog_enabled,
		buf_size, num_transfers, timeout);

	return SR_OK;

err_cancel:
	if (devc->submitted_transfers > 0) {
		if (devc->analog_enabled)
			(void)logic4_set_analog_enable(sdi, FALSE);
		devc->device_stopped = TRUE;
		drain_aborted_transfers(devc);
		return ret;
	}
	if (devc->usb_source_added) {
		devc->usb_source_added = FALSE;
		usb_source_remove(sdi->session, devc->ctx);
	}

err_cleanup:
	if (devc->session_started) {
		devc->session_started = FALSE;
		std_session_send_df_end(sdi);
	}
	devc->num_transfers = 0;
	g_free(devc->transfers);
	devc->transfers = NULL;
	g_free(devc->logic_buffer);
	devc->logic_buffer = NULL;
	g_free(devc->analog_buffer);
	devc->analog_buffer = NULL;
	if (devc->stl) {
		soft_trigger_logic_free(devc->stl);
		devc->stl = NULL;
	}
	if (devc->analog_enabled)
		(void)logic4_set_analog_enable(sdi, FALSE);

	return ret;
}
