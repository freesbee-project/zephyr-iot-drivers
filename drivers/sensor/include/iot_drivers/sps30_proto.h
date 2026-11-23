/* SPDX-License-Identifier: Apache-2.0 */

/*
 * Sensirion SPS30 SHDLC frames (UART, 115200 baud, 8N1). No Zephyr
 * dependencies. The caller writes the request bytes and feeds the received
 * bytes into the stream parser.
 *
 *   frame   0x7E ADR CMD LEN DATA... CHK 0x7E            (request)
 *           0x7E ADR CMD STATE LEN DATA... CHK 0x7E      (answer)
 *   CHK     the least significant byte of the sum of the bytes between the
 *           delimiters, inverted
 *   stuffing  0x7E, 0x7D, 0x11 and 0x13 inside a frame go as 0x7D followed by
 *           0x5E, 0x5D, 0x31 and 0x33
 */

#ifndef IOTDRV_SPS30_PROTO_H_
#define IOTDRV_SPS30_PROTO_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SPS30_ADDRESS 0x00U

#define SPS30_CMD_START_MEASUREMENT 0x00U
#define SPS30_CMD_STOP_MEASUREMENT  0x01U
#define SPS30_CMD_READ_VALUES       0x03U
#define SPS30_CMD_RESET             0xD3U

/* Arguments of Start Measurement: sub-command 1, big-endian IEEE 754 floats in the answers */
#define SPS30_START_ARG0 0x01U
#define SPS30_START_ARG1 0x03U

/* State byte of an answer: 0 is success */
#define SPS30_STATE_OK            0x00U
#define SPS30_STATE_WRONG_STATE   0x43U /* command not allowed now, e.g. already measuring */

#define SPS30_MAX_DATA    48U
#define SPS30_MAX_REQUEST 16U

/* Order of the ten values of Read Measured Values */
enum sps30_value {
	SPS30_PM1_0,   /* mass concentration, ug/m3 */
	SPS30_PM2_5,
	SPS30_PM4_0,
	SPS30_PM10,
	SPS30_NC0_5,   /* number concentration, 1/cm3 */
	SPS30_NC1_0,
	SPS30_NC2_5,
	SPS30_NC4_0,
	SPS30_NC10,
	SPS30_TYPICAL_SIZE, /* um */
	SPS30_VALUE_COUNT,
};

#define SPS30_VALUES_LEN (4U * SPS30_VALUE_COUNT)

/* Whole frame with delimiters and stuffing; the length, or 0 if it does not fit in out_size */
size_t sps30_request(uint8_t cmd, const uint8_t *data, uint8_t len, uint8_t *out,
		     size_t out_size);

struct sps30_frame {
	uint8_t address;
	uint8_t command;
	uint8_t state;
	uint8_t length;
	uint8_t data[SPS30_MAX_DATA];
};

struct sps30_parser {
	bool in_frame;
	bool escape;
	uint8_t len;
	uint8_t buf[4U + SPS30_MAX_DATA + 1U];
};

void sps30_parser_init(struct sps30_parser *p);

/*
 * Returns 1 when a valid answer was completed (stored in *out), 0 while more
 * bytes are needed, or a negative error with the parser waiting for the next
 * delimiter: -EBADMSG bad stuffing, length or checksum, -EMSGSIZE too much
 * data. A non-zero state byte is not an error here: the caller checks it.
 */
int sps30_parser_push(struct sps30_parser *p, uint8_t byte, struct sps30_frame *out);

/*
 * Big-endian IEEE 754 single as thousandths, truncated toward zero.
 * -EINVAL for NaN and infinity, -ERANGE when it does not fit in 32 bits.
 */
int sps30_f32_to_milli(const uint8_t be[4], int32_t *milli);

/* The 40 bytes of Read Measured Values as thousandths, in enum sps30_value order */
int sps30_parse_values(const uint8_t *data, size_t len, int32_t milli[SPS30_VALUE_COUNT]);

#endif /* IOTDRV_SPS30_PROTO_H_ */
