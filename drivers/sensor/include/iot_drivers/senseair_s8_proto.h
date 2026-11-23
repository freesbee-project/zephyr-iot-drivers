/* SPDX-License-Identifier: Apache-2.0 */

/*
 * Senseair S8 Modbus RTU frames (9600 baud, 8N1). No Zephyr dependencies.
 * The caller writes the request bytes and feeds the received bytes into the
 * stream parser.
 *
 * The driver reads input registers IR1..IR4 in one request:
 *   IR1  meter status (S8_STATUS_* bits)
 *   IR2  alarm status
 *   IR3  output status
 *   IR4  CO2, ppm
 */

#ifndef IOTDRV_SENSEAIR_S8_PROTO_H_
#define IOTDRV_SENSEAIR_S8_PROTO_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define S8_ADDRESS_ANY   0xFEU /* the sensor answers to it whatever its own address */
#define S8_FN_READ_INPUT 0x04U
#define S8_FN_ERROR_FLAG 0x80U

#define S8_REQUEST_LEN 8U
#define S8_MAX_REGS    4U
#define S8_MAX_FRAME   (5U + 2U * S8_MAX_REGS)

/* Input register numbers on the wire (IR1 is 0) */
#define S8_REG_STATUS 0U
#define S8_REG_CO2    3U

/* Meter status bits (IR1) */
#define S8_STATUS_FATAL_ERROR       0x0001U
#define S8_STATUS_OFFSET_ERROR      0x0002U
#define S8_STATUS_ALGORITHM_ERROR   0x0004U
#define S8_STATUS_OUTPUT_ERROR      0x0008U
#define S8_STATUS_DIAGNOSTIC_ERROR  0x0010U
#define S8_STATUS_OUT_OF_RANGE      0x0020U
#define S8_STATUS_MEMORY_ERROR      0x0040U
/* Everything but "out of range", which still comes with a reading */
#define S8_STATUS_ERROR_MASK        0x005FU

uint16_t s8_crc16(const uint8_t *bytes, size_t len);

/* "Read count input registers from first"; returns S8_REQUEST_LEN, or 0 for a bad count */
size_t s8_read_input_request(uint8_t address, uint16_t first, uint8_t count,
			     uint8_t out[S8_REQUEST_LEN]);

struct s8_parser {
	uint8_t address; /* S8_ADDRESS_ANY accepts any */
	uint8_t count;
	uint8_t len;
	uint8_t expect;
	uint8_t exception; /* code of the last exception answer */
	uint8_t buf[S8_MAX_FRAME];
};

void s8_parser_init(struct s8_parser *p, uint8_t address, uint8_t count);

/*
 * Returns 1 when an answer was completed (count registers stored in regs),
 * 0 while more bytes are needed, or a negative error after which the parser
 * has already resynchronized: -EBADMSG bad CRC, -EPROTO unexpected header,
 * -EIO exception answer (code in p->exception).
 */
int s8_parser_push(struct s8_parser *p, uint8_t byte, uint16_t *regs);

#endif /* IOTDRV_SENSEAIR_S8_PROTO_H_ */
