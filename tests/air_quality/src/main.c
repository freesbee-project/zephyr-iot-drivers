/* SPDX-License-Identifier: Apache-2.0 */

#include <errno.h>
#include <string.h>

#include <zephyr/ztest.h>

#include <iot_drivers/senseair_s8_proto.h>
#include <iot_drivers/sps30_proto.h>

/* ---- Senseair S8 ---- */

/* An answer to a four-register read: status, alarm, output, CO2 */
static size_t s8_answer(uint8_t out[13], uint8_t address, uint16_t status, int16_t co2)
{
	uint16_t crc;

	out[0] = address;
	out[1] = S8_FN_READ_INPUT;
	out[2] = 8;
	out[3] = status >> 8;
	out[4] = status & 0xFF;
	out[5] = 0;
	out[6] = 0;
	out[7] = 0;
	out[8] = 0;
	out[9] = (uint16_t)co2 >> 8;
	out[10] = (uint16_t)co2 & 0xFF;
	crc = s8_crc16(out, 11);
	out[11] = crc & 0xFF;
	out[12] = crc >> 8;
	return 13;
}

/* Stops at a completed answer; otherwise the last error, or 0 */
static int s8_feed(struct s8_parser *p, const uint8_t *bytes, size_t len, uint16_t *regs)
{
	int last = 0;

	for (size_t i = 0; i < len; i++) {
		int ret = s8_parser_push(p, bytes[i], regs);

		if (ret == 1) {
			return 1;
		}
		if (ret < 0) {
			last = ret;
		}
	}
	return last;
}

ZTEST(senseair_s8, test_request_matches_the_datasheet)
{
	/* "Read input register 4 (CO2)" from the S8 manual */
	static const uint8_t expected[] = {0xFE, 0x04, 0x00, 0x03, 0x00, 0x01, 0xD5, 0xC5};
	uint8_t req[S8_REQUEST_LEN];

	zassert_equal(s8_read_input_request(0xFE, S8_REG_CO2, 1, req), S8_REQUEST_LEN);
	zassert_mem_equal(req, expected, sizeof(expected));
}

ZTEST(senseair_s8, test_request_rejects_a_bad_count)
{
	uint8_t req[S8_REQUEST_LEN];

	zassert_equal(s8_read_input_request(0xFE, 0, 0, req), 0);
	zassert_equal(s8_read_input_request(0xFE, 0, S8_MAX_REGS + 1, req), 0);
}

ZTEST(senseair_s8, test_parse_answer)
{
	struct s8_parser p;
	uint8_t a[13];
	uint16_t regs[4];

	s8_parser_init(&p, S8_ADDRESS_ANY, 4);
	s8_answer(a, 0xFE, 0, 612);
	zassert_equal(s8_feed(&p, a, sizeof(a), regs), 1);
	zassert_equal(regs[0], 0);
	zassert_equal(regs[S8_REG_CO2], 612);
}

ZTEST(senseair_s8, test_noise_before_the_answer_is_skipped)
{
	struct s8_parser p;
	static const uint8_t noise[] = {0x00, 0x11, 0x22};
	uint8_t a[13];
	uint16_t regs[4];

	s8_parser_init(&p, 0x10, 4);
	s8_answer(a, 0x10, 0, 450);
	zassert_equal(s8_feed(&p, noise, sizeof(noise), regs), 0);
	zassert_equal(s8_feed(&p, a, sizeof(a), regs), 1);
	zassert_equal(regs[S8_REG_CO2], 450);
}

ZTEST(senseair_s8, test_another_address_is_ignored)
{
	struct s8_parser p;
	uint8_t a[13];
	uint16_t regs[4];

	s8_parser_init(&p, 0x10, 4);
	s8_answer(a, 0x11, 0, 450);
	zassert_equal(s8_feed(&p, a, sizeof(a), regs), 0);
}

ZTEST(senseair_s8, test_bad_crc_then_a_good_answer)
{
	struct s8_parser p;
	uint8_t a[13];
	uint16_t regs[4];

	s8_parser_init(&p, S8_ADDRESS_ANY, 4);
	s8_answer(a, 0xFE, 0, 700);
	a[10] ^= 0x01;
	zassert_equal(s8_feed(&p, a, sizeof(a), regs), -EBADMSG);

	s8_answer(a, 0xFE, 0, 700);
	zassert_equal(s8_feed(&p, a, sizeof(a), regs), 1);
	zassert_equal(regs[S8_REG_CO2], 700);
}

ZTEST(senseair_s8, test_wrong_byte_count_resynchronizes)
{
	struct s8_parser p;
	uint8_t a[13];
	uint16_t regs[4];
	int ret;

	s8_parser_init(&p, S8_ADDRESS_ANY, 4);
	/* the answer to a one-register read, where four were asked */
	ret = s8_feed(&p, (const uint8_t[]){0xFE, 0x04, 0x02}, 3, regs);
	zassert_equal(ret, -EPROTO);

	s8_answer(a, 0xFE, 0, 400);
	zassert_equal(s8_feed(&p, a, sizeof(a), regs), 1);
}

ZTEST(senseair_s8, test_exception_answer)
{
	struct s8_parser p;
	uint8_t e[5] = {0xFE, 0x84, 0x02};
	uint16_t crc = s8_crc16(e, 3);
	uint16_t regs[4];

	e[3] = crc & 0xFF;
	e[4] = crc >> 8;
	s8_parser_init(&p, S8_ADDRESS_ANY, 4);
	zassert_equal(s8_feed(&p, e, sizeof(e), regs), -EIO);
	zassert_equal(p.exception, 2);
}

ZTEST(senseair_s8, test_negative_co2_keeps_its_sign_in_the_register)
{
	struct s8_parser p;
	uint8_t a[13];
	uint16_t regs[4];

	s8_parser_init(&p, S8_ADDRESS_ANY, 4);
	s8_answer(a, 0xFE, S8_STATUS_OUT_OF_RANGE, -5);
	zassert_equal(s8_feed(&p, a, sizeof(a), regs), 1);
	zassert_equal((int16_t)regs[S8_REG_CO2], -5);
	zassert_equal(regs[0] & S8_STATUS_ERROR_MASK, 0, "out of range is not an error");
}

/* ---- Sensirion SPS30 ---- */

static void put_be32(uint8_t *b, uint32_t v)
{
	b[0] = v >> 24;
	b[1] = v >> 16;
	b[2] = v >> 8;
	b[3] = v;
}

/* The bytes of an answer, stuffed the way the sensor does it */
static size_t sps30_answer(uint8_t *out, size_t out_size, uint8_t cmd, uint8_t state,
			   const uint8_t *data, uint8_t len)
{
	uint8_t raw[4 + SPS30_MAX_DATA + 1];
	uint8_t sum = 0;
	size_t pos = 0;

	raw[0] = 0;
	raw[1] = cmd;
	raw[2] = state;
	raw[3] = len;
	memcpy(&raw[4], data, len);
	for (size_t i = 0; i < 4U + len; i++) {
		sum += raw[i];
	}
	raw[4 + len] = ~sum;

	out[pos++] = 0x7E;
	for (size_t i = 0; i < 5U + len; i++) {
		if (raw[i] == 0x7E || raw[i] == 0x7D || raw[i] == 0x11 || raw[i] == 0x13) {
			out[pos++] = 0x7D;
			out[pos++] = raw[i] ^ 0x20;
		} else {
			out[pos++] = raw[i];
		}
	}
	out[pos++] = 0x7E;
	return pos;
}

static int sps30_feed(struct sps30_parser *p, const uint8_t *bytes, size_t len,
		      struct sps30_frame *f)
{
	int ret = 0;

	for (size_t i = 0; i < len; i++) {
		ret = sps30_parser_push(p, bytes[i], f);
		if (ret != 0) {
			break;
		}
	}
	return ret;
}

ZTEST(sps30, test_requests_match_the_datasheet)
{
	static const uint8_t start[] = {0x7E, 0x00, 0x00, 0x02, 0x01, 0x03, 0xF9, 0x7E};
	static const uint8_t read[] = {0x7E, 0x00, 0x03, 0x00, 0xFC, 0x7E};
	static const uint8_t args[] = {SPS30_START_ARG0, SPS30_START_ARG1};
	uint8_t out[SPS30_MAX_REQUEST];

	zassert_equal(sps30_request(SPS30_CMD_START_MEASUREMENT, args, 2, out, sizeof(out)),
		      sizeof(start));
	zassert_mem_equal(out, start, sizeof(start));

	zassert_equal(sps30_request(SPS30_CMD_READ_VALUES, NULL, 0, out, sizeof(out)),
		      sizeof(read));
	zassert_mem_equal(out, read, sizeof(read));
}

ZTEST(sps30, test_request_is_stuffed_and_bounded)
{
	/* data 0x7E needs two bytes on the wire */
	static const uint8_t data[] = {0x7E};
	uint8_t out[SPS30_MAX_REQUEST];
	size_t len = sps30_request(0x20, data, 1, out, sizeof(out));

	zassert_true(len > 0);
	zassert_equal(out[0], 0x7E);
	zassert_equal(out[len - 1], 0x7E);
	zassert_equal(out[4], 0x7D);
	zassert_equal(out[5], 0x5E);

	zassert_equal(sps30_request(0x20, data, 1, out, 6), 0, "does not fit");
}

ZTEST(sps30, test_parse_empty_answer)
{
	struct sps30_parser p;
	struct sps30_frame f;
	uint8_t a[16];
	size_t n = sps30_answer(a, sizeof(a), SPS30_CMD_START_MEASUREMENT, 0, NULL, 0);

	sps30_parser_init(&p);
	zassert_equal(sps30_feed(&p, a, n, &f), 1);
	zassert_equal(f.command, SPS30_CMD_START_MEASUREMENT);
	zassert_equal(f.state, 0);
	zassert_equal(f.length, 0);
}

ZTEST(sps30, test_state_error_is_reported_in_the_frame)
{
	struct sps30_parser p;
	struct sps30_frame f;
	uint8_t a[16];
	size_t n = sps30_answer(a, sizeof(a), SPS30_CMD_START_MEASUREMENT,
				SPS30_STATE_WRONG_STATE, NULL, 0);

	sps30_parser_init(&p);
	zassert_equal(sps30_feed(&p, a, n, &f), 1);
	zassert_equal(f.state, SPS30_STATE_WRONG_STATE);
}

ZTEST(sps30, test_values_roundtrip)
{
	/* 1, 2, 3, 4, 10, 20, 100, 0.5, 5 and 0.6 as IEEE 754 singles */
	static const uint32_t bits[SPS30_VALUE_COUNT] = {
		0x3F800000, 0x40000000, 0x40400000, 0x40800000, 0x41200000,
		0x41A00000, 0x42C80000, 0x3F000000, 0x40A00000, 0x3F19999A,
	};
	struct sps30_parser p;
	struct sps30_frame f;
	uint8_t data[SPS30_VALUES_LEN];
	uint8_t a[2 * (5 + SPS30_VALUES_LEN) + 2];
	int32_t milli[SPS30_VALUE_COUNT];
	size_t n;

	for (size_t i = 0; i < SPS30_VALUE_COUNT; i++) {
		put_be32(&data[4 * i], bits[i]);
	}
	n = sps30_answer(a, sizeof(a), SPS30_CMD_READ_VALUES, 0, data, sizeof(data));

	sps30_parser_init(&p);
	zassert_equal(sps30_feed(&p, a, n, &f), 1);
	zassert_equal(f.length, SPS30_VALUES_LEN);
	zassert_mem_equal(f.data, data, sizeof(data));
	zassert_equal(sps30_parse_values(f.data, f.length, milli), 0);
	zassert_equal(milli[SPS30_PM2_5], 2000);
	zassert_equal(milli[SPS30_PM10], 4000);
	zassert_equal(milli[SPS30_NC1_0], 20000);
	zassert_equal(milli[SPS30_NC4_0], 500);
	zassert_equal(milli[SPS30_NC10], 5000);
	zassert_equal(milli[SPS30_TYPICAL_SIZE], 600); /* 0.6 truncated from 0.60000002 */
}

ZTEST(sps30, test_stuffed_bytes_are_decoded)
{
	struct sps30_parser p;
	struct sps30_frame f;
	static const uint8_t data[] = {0x7E, 0x7D, 0x11, 0x13};
	uint8_t a[32];
	size_t n = sps30_answer(a, sizeof(a), 0x20, 0, data, sizeof(data));

	sps30_parser_init(&p);
	zassert_equal(sps30_feed(&p, a, n, &f), 1);
	zassert_equal(f.length, sizeof(data));
	zassert_mem_equal(f.data, data, sizeof(data));
}

ZTEST(sps30, test_noise_and_bad_checksum)
{
	struct sps30_parser p;
	struct sps30_frame f;
	uint8_t a[16];
	size_t n = sps30_answer(a, sizeof(a), SPS30_CMD_STOP_MEASUREMENT, 0, NULL, 0);

	sps30_parser_init(&p);
	zassert_equal(sps30_feed(&p, (const uint8_t[]){0x55, 0xAA}, 2, &f), 0);

	a[n - 2] ^= 0x01;
	zassert_equal(sps30_feed(&p, a, n, &f), -EBADMSG);

	n = sps30_answer(a, sizeof(a), SPS30_CMD_STOP_MEASUREMENT, 0, NULL, 0);
	zassert_equal(sps30_feed(&p, a, n, &f), 1);
}

ZTEST(sps30, test_length_mismatch_is_rejected)
{
	struct sps30_parser p;
	struct sps30_frame f;
	uint8_t a[16];
	size_t n = sps30_answer(a, sizeof(a), 0x20, 0, (const uint8_t[]){1, 2}, 2);

	sps30_parser_init(&p);
	/* drop a data byte: the length field no longer matches */
	memmove(&a[5], &a[6], n - 6);
	zassert_equal(sps30_feed(&p, a, n - 1, &f), -EBADMSG);
}

ZTEST(sps30, test_oversized_frame)
{
	struct sps30_parser p;
	struct sps30_frame f;
	int ret = 0;

	sps30_parser_init(&p);
	sps30_parser_push(&p, 0x7E, &f);
	for (size_t i = 0; i < sizeof(p.buf) + 1U && ret == 0; i++) {
		ret = sps30_parser_push(&p, 0x01, &f);
	}
	zassert_equal(ret, -EMSGSIZE);
}

ZTEST(sps30, test_float_conversion)
{
	uint8_t b[4];
	int32_t m;

	put_be32(b, 0x3F800000); /* 1.0 */
	zassert_equal(sps30_f32_to_milli(b, &m), 0);
	zassert_equal(m, 1000);

	put_be32(b, 0x41C80000); /* 25.0 */
	zassert_equal(sps30_f32_to_milli(b, &m), 0);
	zassert_equal(m, 25000);

	put_be32(b, 0x3DCCCCCD); /* 0.1 */
	zassert_equal(sps30_f32_to_milli(b, &m), 0);
	zassert_equal(m, 100);

	put_be32(b, 0xC1200000); /* -10.0 */
	zassert_equal(sps30_f32_to_milli(b, &m), 0);
	zassert_equal(m, -10000);

	put_be32(b, 0x00000000);
	zassert_equal(sps30_f32_to_milli(b, &m), 0);
	zassert_equal(m, 0);

	put_be32(b, 0x358637BD); /* 1e-6 */
	zassert_equal(sps30_f32_to_milli(b, &m), 0);
	zassert_equal(m, 0);

	put_be32(b, 0x49F42400); /* 2e6 */
	zassert_equal(sps30_f32_to_milli(b, &m), 0);
	zassert_equal(m, 2000000000);
}

ZTEST(sps30, test_float_rejects_nan_inf_and_overflow)
{
	uint8_t b[4];
	int32_t m;

	put_be32(b, 0x7FC00000);
	zassert_equal(sps30_f32_to_milli(b, &m), -EINVAL);
	put_be32(b, 0x7F800000);
	zassert_equal(sps30_f32_to_milli(b, &m), -EINVAL);
	put_be32(b, 0x4A742400); /* 4e6: 4e9 thousandths */
	zassert_equal(sps30_f32_to_milli(b, &m), -ERANGE);
	put_be32(b, 0x7E967699); /* 1e38 */
	zassert_equal(sps30_f32_to_milli(b, &m), -ERANGE);
}

ZTEST(sps30, test_values_need_forty_bytes)
{
	uint8_t data[SPS30_VALUES_LEN] = {0};
	int32_t milli[SPS30_VALUE_COUNT];

	zassert_equal(sps30_parse_values(data, SPS30_VALUES_LEN - 4U, milli), -EBADMSG);
	zassert_equal(sps30_parse_values(data, SPS30_VALUES_LEN, milli), 0);
}

ZTEST_SUITE(senseair_s8, NULL, NULL, NULL, NULL, NULL);
ZTEST_SUITE(sps30, NULL, NULL, NULL, NULL, NULL);
