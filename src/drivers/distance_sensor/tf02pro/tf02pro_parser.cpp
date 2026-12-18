/****************************************************************************
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/

/**
 * @file tf02pro_parser.cpp
 *
 * Frame parser for the Benewake TF02-Pro UART output.
 */

#include "tf02pro_parser.h"

#include <string.h>

namespace tf02pro
{

Parser::Result Parser::parse(uint8_t byte, Measurement &out)
{
	// Hunt for the two header bytes.
	if (_index < 2 && byte != FRAME_HEADER) {
		_index = 0;
		return Result::Incomplete;
	}

	_buf[_index++] = byte;

	if (_index < FRAME_SIZE) {
		return Result::Incomplete;
	}

	uint8_t checksum = 0;

	for (unsigned i = 0; i < FRAME_SIZE - 1; i++) {
		checksum += _buf[i];
	}

	if (checksum != _buf[FRAME_SIZE - 1]) {
		// Keep the longest tail that could still be the start of a frame.
		unsigned start = 1;

		while (start < FRAME_SIZE) {
			const bool header_1 = _buf[start] == FRAME_HEADER;
			const bool header_2 = (start + 1 == FRAME_SIZE) || (_buf[start + 1] == FRAME_HEADER);

			if (header_1 && header_2) {
				break;
			}

			start++;
		}

		_index = FRAME_SIZE - start;
		memmove(_buf, &_buf[start], _index);
		return Result::BadChecksum;
	}

	_index = 0;

	const uint16_t distance_cm = static_cast<uint16_t>(_buf[3] << 8 | _buf[2]);
	const uint16_t strength = static_cast<uint16_t>(_buf[5] << 8 | _buf[4]);

	if (strength < MIN_STRENGTH || strength == SATURATED_STRENGTH) {
		return Result::Rejected;
	}

	out.distance_m = distance_cm * 1e-2f;
	out.strength = strength;
	return Result::Measurement;
}

unsigned make_command(uint8_t id, const uint8_t *payload, uint8_t payload_len, uint8_t *frame)
{
	const uint8_t length = static_cast<uint8_t>(payload_len + 4);
	frame[0] = 0x5A;
	frame[1] = length;
	frame[2] = id;
	memcpy(&frame[3], payload, payload_len);

	uint8_t checksum = 0;

	for (unsigned i = 0; i < length - 1u; i++) {
		checksum += frame[i];
	}

	frame[length - 1] = checksum;
	return length;
}

} // namespace tf02pro
