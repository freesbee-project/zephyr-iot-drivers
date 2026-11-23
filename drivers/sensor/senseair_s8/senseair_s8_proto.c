/* SPDX-License-Identifier: Apache-2.0 */

#include <errno.h>
#include <stdbool.h>
#include <string.h>

#include <iot_drivers/senseair_s8_proto.h>

uint16_t s8_crc16(const uint8_t *bytes, size_t len)
{
	uint16_t crc = 0xFFFF;

	for (size_t i = 0; i < len; i++) {
		crc ^= bytes[i];
		for (int bit = 0; bit < 8; bit++) {
			crc = (crc & 1U) ? (uint16_t)((crc >> 1) ^ 0xA001U) : (uint16_t)(crc >> 1);
		}
	}
	return crc;
}

size_t s8_read_input_request(uint8_t address, uint16_t first, uint8_t count,
			     uint8_t out[S8_REQUEST_LEN])
{
	uint16_t crc;

	if (count == 0 || count > S8_MAX_REGS) {
		return 0;
	}
	out[0] = address;
	out[1] = S8_FN_READ_INPUT;
	out[2] = first >> 8;
	out[3] = first & 0xFF;
	out[4] = 0;
	out[5] = count;
	crc = s8_crc16(out, 6);
	out[6] = crc & 0xFF; /* the CRC goes low byte first */
	out[7] = crc >> 8;
	return S8_REQUEST_LEN;
}

void s8_parser_init(struct s8_parser *p, uint8_t address, uint8_t count)
{
	p->address = address;
	p->count = count;
	p->len = 0;
	p->expect = 0;
	p->exception = 0;
}

static bool address_matches(const struct s8_parser *p, uint8_t byte)
{
	return p->address == S8_ADDRESS_ANY || byte == p->address;
}

/*
 * Take one byte. On a failure other than an exception answer, buf[0..len-1]
 * holds the bytes of the frame that failed.
 */
static int step(struct s8_parser *p, uint8_t byte, uint16_t *regs)
{
	if (p->len == 0) {
		if (address_matches(p, byte)) {
			p->buf[p->len++] = byte;
		}
		return 0;
	}

	p->buf[p->len++] = byte;
	if (p->len == 2) {
		if (byte == S8_FN_READ_INPUT) {
			p->expect = 5U + 2U * p->count;
		} else if (byte == (S8_FN_READ_INPUT | S8_FN_ERROR_FLAG)) {
			p->expect = 5U;
		} else {
			return -EPROTO;
		}
	} else if (p->len == 3 && p->buf[1] == S8_FN_READ_INPUT && byte != 2U * p->count) {
		return -EPROTO;
	}
	if (p->len < p->expect || p->len < 2) {
		return 0;
	}

	if (s8_crc16(p->buf, p->expect - 2U) !=
	    (uint16_t)(p->buf[p->expect - 2U] | ((uint16_t)p->buf[p->expect - 1U] << 8))) {
		return -EBADMSG;
	}
	if (p->buf[1] != S8_FN_READ_INPUT) {
		p->exception = p->buf[2];
		p->len = 0;
		return -EIO;
	}
	for (uint8_t i = 0; i < p->count; i++) {
		regs[i] = (uint16_t)((p->buf[3 + 2 * i] << 8) | p->buf[4 + 2 * i]);
	}
	p->len = 0;
	return 1;
}

/*
 * A failed frame is dropped one byte at a time: with S8_ADDRESS_ANY any byte
 * can start an answer, so the bytes after the first must be looked at again
 * for the real start.
 */
int s8_parser_push(struct s8_parser *p, uint8_t byte, uint16_t *regs)
{
	uint8_t work[2U * S8_MAX_FRAME];
	size_t n;
	size_t pos = 0;
	int first = step(p, byte, regs);
	int result;

	if (first >= 0 || first == -EIO) {
		return first;
	}
	result = first;

	n = p->len - 1U;
	memcpy(work, &p->buf[1], n);
	p->len = 0;
	while (pos < n) {
		int ret = step(p, work[pos++], regs);

		if (ret == 1) {
			result = 1;
		} else if (ret < 0 && ret != -EIO) {
			size_t m = p->len - 1U;

			memmove(&work[m], &work[pos], n - pos);
			memcpy(work, &p->buf[1], m);
			n = m + (n - pos);
			pos = 0;
			p->len = 0;
		}
	}
	return result;
}
