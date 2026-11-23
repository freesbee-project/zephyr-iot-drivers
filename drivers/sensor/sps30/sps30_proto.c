/* SPDX-License-Identifier: Apache-2.0 */

#include <errno.h>

#include <iot_drivers/sps30_proto.h>

#define DELIM  0x7EU
#define ESCAPE 0x7DU

static uint8_t checksum(const uint8_t *bytes, size_t len)
{
	uint8_t sum = 0;

	for (size_t i = 0; i < len; i++) {
		sum = (uint8_t)(sum + bytes[i]);
	}
	return (uint8_t)~sum;
}

static bool put_stuffed(uint8_t byte, uint8_t *out, size_t out_size, size_t *pos)
{
	switch (byte) {
	case 0x7E:
	case 0x7D:
	case 0x11:
	case 0x13:
		if (*pos + 2U > out_size) {
			return false;
		}
		out[(*pos)++] = ESCAPE;
		out[(*pos)++] = byte ^ 0x20U;
		return true;
	default:
		if (*pos + 1U > out_size) {
			return false;
		}
		out[(*pos)++] = byte;
		return true;
	}
}

size_t sps30_request(uint8_t cmd, const uint8_t *data, uint8_t len, uint8_t *out,
		     size_t out_size)
{
	uint8_t raw[3U + SPS30_MAX_DATA];
	size_t pos = 0;

	if (len > SPS30_MAX_DATA) {
		return 0;
	}
	raw[0] = SPS30_ADDRESS;
	raw[1] = cmd;
	raw[2] = len;
	for (uint8_t i = 0; i < len; i++) {
		raw[3 + i] = data[i];
	}

	if (out_size < 1U) {
		return 0;
	}
	out[pos++] = DELIM;
	for (size_t i = 0; i < 3U + len; i++) {
		if (!put_stuffed(raw[i], out, out_size, &pos)) {
			return 0;
		}
	}
	if (!put_stuffed(checksum(raw, 3U + len), out, out_size, &pos) || pos + 1U > out_size) {
		return 0;
	}
	out[pos++] = DELIM;
	return pos;
}

void sps30_parser_init(struct sps30_parser *p)
{
	p->in_frame = false;
	p->escape = false;
	p->len = 0;
}

static void drop(struct sps30_parser *p)
{
	p->in_frame = false;
	p->escape = false;
	p->len = 0;
}

static int finish(struct sps30_parser *p, struct sps30_frame *out)
{
	/* ADR CMD STATE LEN DATA... CHK */
	uint8_t len = p->len;

	if (len < 5U || len != 5U + p->buf[3] || checksum(p->buf, len - 1U) != p->buf[len - 1U]) {
		return -EBADMSG;
	}
	out->address = p->buf[0];
	out->command = p->buf[1];
	out->state = p->buf[2];
	out->length = p->buf[3];
	for (uint8_t i = 0; i < out->length; i++) {
		out->data[i] = p->buf[4 + i];
	}
	return 1;
}

int sps30_parser_push(struct sps30_parser *p, uint8_t byte, struct sps30_frame *out)
{
	int ret;

	if (byte == DELIM) {
		if (!p->in_frame || p->len == 0) {
			/* opening delimiter (or the closing one of an empty frame) */
			drop(p);
			p->in_frame = true;
			return 0;
		}
		ret = p->escape ? -EBADMSG : finish(p, out);
		drop(p);
		return ret;
	}
	if (!p->in_frame) {
		return 0;
	}

	if (p->escape) {
		p->escape = false;
		switch (byte) {
		case 0x5E:
			byte = 0x7E;
			break;
		case 0x5D:
			byte = 0x7D;
			break;
		case 0x31:
			byte = 0x11;
			break;
		case 0x33:
			byte = 0x13;
			break;
		default:
			drop(p);
			return -EBADMSG;
		}
	} else if (byte == ESCAPE) {
		p->escape = true;
		return 0;
	}

	if (p->len >= sizeof(p->buf)) {
		drop(p);
		return -EMSGSIZE;
	}
	p->buf[p->len++] = byte;
	return 0;
}

int sps30_f32_to_milli(const uint8_t be[4], int32_t *milli)
{
	uint32_t bits = ((uint32_t)be[0] << 24) | ((uint32_t)be[1] << 16) |
			((uint32_t)be[2] << 8) | be[3];
	int exponent = (int)((bits >> 23) & 0xFFU);
	uint64_t mant = bits & 0x7FFFFFU;
	uint64_t value;
	int shift;

	if (exponent == 0xFF) {
		return -EINVAL;
	}
	if (exponent == 0) {
		/* zero and subnormals: far below a thousandth */
		*milli = 0;
		return 0;
	}

	mant |= 0x800000U;
	shift = exponent - 150; /* value = mant * 2^shift */
	if (shift >= 0) {
		if (shift > 7) { /* beyond 2^31 thousandths */
			return -ERANGE;
		}
		value = (mant * 1000U) << shift;
	} else if (-shift >= 64) {
		value = 0;
	} else {
		value = (mant * 1000U) >> -shift;
	}

	if (value > (bits >> 31 ? 2147483648ULL : 2147483647ULL)) {
		return -ERANGE;
	}
	*milli = bits >> 31 ? (int32_t)(-(int64_t)value) : (int32_t)value;
	return 0;
}

int sps30_parse_values(const uint8_t *data, size_t len, int32_t milli[SPS30_VALUE_COUNT])
{
	if (len != SPS30_VALUES_LEN) {
		return -EBADMSG;
	}
	for (size_t i = 0; i < SPS30_VALUE_COUNT; i++) {
		int err = sps30_f32_to_milli(&data[4 * i], &milli[i]);

		if (err != 0) {
			return err;
		}
	}
	return 0;
}
