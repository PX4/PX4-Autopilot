/****************************************************************************
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/

/**
 * @file benewake_parser.cpp
 *
 * Frame parser for the serial output of Benewake rangefinders.
 */

#include "benewake_parser.h"

#include <string.h>

namespace benewake
{

Parser::Result Parser::parse(uint8_t byte, float &distance_m)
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

	if (_limits.min_strength > 0 && (strength < _limits.min_strength || strength == SATURATED_STRENGTH)) {
		return Result::Rejected;
	}

	if (distance_cm >= _limits.invalid_distance_cm) {
		return Result::Rejected;
	}

	distance_m = distance_cm * 1e-2f;
	return Result::Measurement;
}

} // namespace benewake
