/****************************************************************************
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/

/**
 * @file benewake_parser.h
 *
 * Frame parser for the 9-byte serial output shared by Benewake rangefinders
 * (TFmini, TFmini-S, TFmini Plus, TF02-Pro) and the ISTRA24 radar.
 *
 * Frame (little-endian fields):
 *   0x59 0x59 DIST_L DIST_H STRENGTH_L STRENGTH_H B6 B7 CHECKSUM
 * CHECKSUM is the low 8 bits of the sum of bytes 0..7. Distance is in cm,
 * the sensors' default output unit.
 */

#pragma once

#include <stdint.h>

namespace benewake
{

static constexpr uint8_t FRAME_HEADER = 0x59;
static constexpr unsigned FRAME_SIZE = 9;

/** Strength the sensors report when the receiver is saturated. */
static constexpr uint16_t SATURATED_STRENGTH = 0xFFFF;

/** Per-model limits for rejecting frames the sensor itself marks as unreliable. */
struct Limits {
	/** Frames weaker than this, or saturated, are rejected. 0 disables the strength check. */
	uint16_t min_strength;
	/** Distances at or above this are rejected (the sensor's no-target value). */
	uint16_t invalid_distance_cm;
};

/** TF02-Pro: strength below 60 or saturated is unreliable, 4500 cm means no target. */
static constexpr Limits TF02PRO_LIMITS{60, 4500};
/** TFmini-S and TFmini Plus: strength below 100 or saturated is unreliable. */
static constexpr Limits TFMINI_LIMITS{100, 0xFFFF};
/**
 * No strength check, only 0xFFFF distances are dropped (the previous tfmini behaviour). Used for the
 * original TFmini, and for the ISTRA24 radar whose strength field has another meaning.
 */
static constexpr Limits UNFILTERED_LIMITS{0, 0xFFFF};

/** TF02-Pro range as limited by PX4, and field of view. */
static constexpr float TF02PRO_MIN_DISTANCE_M = 0.10f;
static constexpr float TF02PRO_MAX_DISTANCE_M = 35.00f;
static constexpr float TF02PRO_FOV_DEG = 3.0f;

class Parser
{
public:
	enum class Result {
		Incomplete,   ///< need more bytes
		Measurement,  ///< valid frame, distance written
		Rejected,     ///< valid frame, but the sensor marks it unreliable
		BadChecksum,  ///< corrupt frame, parser re-synchronised
	};

	explicit Parser(const Limits &limits) : _limits(limits) {}

	/** Feed one byte. @p distance_m is only written when Result::Measurement is returned. */
	Result parse(uint8_t byte, float &distance_m);

	void set_limits(const Limits &limits) { _limits = limits; }
	void reset() { _index = 0; }

private:
	Limits _limits;
	uint8_t _buf[FRAME_SIZE] {};
	unsigned _index{0};
};

} // namespace benewake
