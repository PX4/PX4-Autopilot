
#pragma once

#include <stdint.h>

#include "crsf.h"
#include "dsm.h"
#include "ghst.hpp"
#include "sbus.h"
#include "st24.h"
#include "sumd.h"

#pragma pack(push, 1)
typedef  struct rc_decode_buf_ {
	union {
		crsf_frame_t crsf_frame;
		ghst_frame_t ghst_frame;
		dsm_decode_t dsm;
		sbus_frame_t sbus_frame;
		ReceiverFcPacket _strxpacket;
		ReceiverFcPacketHoTT _hottrxpacket;
	};
} rc_decode_buf_t;
#pragma pack(pop)

extern rc_decode_buf_t rc_decode_buf;

/**
 * Extract a value from a message whose values follow each other without gaps, lowest bits first.
 * The compiler decides about the layout of bit-fields, so they can't describe such a message.
 *
 * @param first_bit	position of the lowest bit of the value in the message
 * @param width		number of bits of the value, at most 16
 */
static inline unsigned rc_get_bits(const uint8_t *message, unsigned first_bit, unsigned width)
{
	unsigned value = 0;

	for (unsigned byte = first_bit / 8; byte <= (first_bit + width - 1) / 8; byte++) {
		value |= (unsigned)message[byte] << (8 * (byte - first_bit / 8));
	}

	return (value >> (first_bit % 8)) & ((1u << width) - 1);
}

uint8_t crc8_dvb_s2(uint8_t crc, uint8_t a);
uint8_t crc8_dvb_s2_buf(uint8_t *buf, int len);
