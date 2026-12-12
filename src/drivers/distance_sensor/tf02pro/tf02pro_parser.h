/****************************************************************************
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/

/**
 * @file tf02pro_parser.h
 *
 * Frame parser for the Benewake TF02-Pro UART output.
 *
 * Frame (9 bytes, little-endian fields):
 *   0x59 0x59 DIST_L DIST_H STRENGTH_L STRENGTH_H TEMP_L TEMP_H CHECKSUM
 * CHECKSUM is the low 8 bits of the sum of bytes 0..7. Distance is in cm.
 */

#pragma once

#include <stdint.h>

namespace tf02pro
{

static constexpr uint8_t FRAME_HEADER = 0x59;
static constexpr unsigned FRAME_SIZE = 9;

/** Frames weaker than this are rejected, same as the I2C driver. */
static constexpr uint16_t MIN_STRENGTH = 60;
/** The sensor reports 0xFFFF when the receiver is saturated. */
static constexpr uint16_t SATURATED_STRENGTH = 0xFFFF;

struct Measurement {
	float distance_m{0.f};
	uint16_t strength{0};
};

class Parser
{
public:
	enum class Result {
		Incomplete,   ///< need more bytes
		Measurement,  ///< valid frame, out parameter filled
		Rejected,     ///< valid frame, but strength out of range
		BadChecksum,  ///< corrupt frame, parser re-synchronised
	};

	/** Feed one byte. @p out is only written when Result::Measurement is returned. */
	Result parse(uint8_t byte, Measurement &out);

	void reset() { _index = 0; }

private:
	uint8_t _buf[FRAME_SIZE] {};
	unsigned _index{0};
};

/** Build a 0x5A command frame: 0x5A, length, id, payload..., checksum. */
unsigned make_command(uint8_t id, const uint8_t *payload, uint8_t payload_len, uint8_t *frame);

} // namespace tf02pro
