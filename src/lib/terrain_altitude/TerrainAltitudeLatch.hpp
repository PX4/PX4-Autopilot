/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/


/**
 * @file TerrainAltitudeLatch.hpp
 *
 * Terrain altitude below the vehicle, and the AMSL altitude of terrain-relative position setpoints
 * (alt_ref ALT_REF_TERRAIN) it gives.
 *
 * - A terrain altitude lost while following the terrain is kept at its last valid value.
 * - A terrain altitude lost while flying an AMSL altitude is dropped, so it is not used again somewhere else.
 * - Without a terrain altitude, a terrain-relative setpoint holds the vehicle altitude from when it started
 *   until the terrain altitude is valid.
 */

#pragma once

#include <lib/mathlib/mathlib.h>
#include <lib/position_setpoint/PositionSetpointAltitude.hpp>
#include <uORB/topics/position_setpoint_triplet.h>
#include <uORB/topics/vehicle_local_position.h>

class TerrainAltitudeLatch
{
public:
	/**
	 * What changed in the last convertTriplet() that the vehicle operator should know about
	 */
	enum class Report {
		kNone,
		kTerrainLost, ///< following the terrain, the terrain altitude was lost: the last valid one is kept
		kHoldingAltitude, ///< a terrain-relative setpoint started without terrain altitude: the vehicle altitude is held
		kTerrainRegained, ///< after kTerrainLost or kHoldingAltitude, the terrain altitude is valid again and followed
	};

	/**
	 * Update with the latest local position, latch the terrain altitude if its estimate is valid
	 */
	void update(const vehicle_local_position_s &local_pos)
	{
		const bool altitude_valid = local_pos.z_global && PX4_ISFINITE(local_pos.ref_alt) && PX4_ISFINITE(local_pos.z);

		_vehicle_alt = altitude_valid ? local_pos.ref_alt - local_pos.z : NAN;
		_valid = altitude_valid && local_pos.dist_bottom_valid && PX4_ISFINITE(local_pos.dist_bottom);

		if (_valid) {
			_terrain_alt = _vehicle_alt - local_pos.dist_bottom;
			_hold_alt = NAN;
		}
	}

	/**
	 * Record the terrain-relative setpoints of a new triplet, call it whenever the triplet is replaced
	 */
	void setTriplet(const position_setpoint_triplet_s &triplet)
	{
		_alt_above_terrain[kPrevious] = altitudeAboveTerrain(triplet.previous);
		_alt_above_terrain[kCurrent] = altitudeAboveTerrain(triplet.current);
		_alt_above_terrain[kNext] = altitudeAboveTerrain(triplet.next);
	}

	/**
	 * Set the AMSL altitude of the terrain-relative setpoints recorded with setTriplet()
	 *
	 * Call it on every update, after update(): whether the current setpoint is terrain-relative decides if a lost
	 * terrain altitude is kept, and when the vehicle altitude starts being held.
	 */
	void convertTriplet(position_setpoint_triplet_s &triplet)
	{
		if (!PX4_ISFINITE(_alt_above_terrain[kCurrent])) {
			if (!_valid) {
				_terrain_alt = NAN;
			}

			_hold_alt = NAN;
			_warning_reported = false;

		} else if (_valid) {
			if (_warning_reported) {
				_warning_reported = false;
				_report = Report::kTerrainRegained;
			}

		} else if (!PX4_ISFINITE(_terrain_alt)) {
			if (!PX4_ISFINITE(_hold_alt) && PX4_ISFINITE(_vehicle_alt)) {
				_hold_alt = _vehicle_alt;
				_warning_reported = true;
				_report = Report::kHoldingAltitude;
			}

		} else if (!_warning_reported) {
			_warning_reported = true;
			_report = Report::kTerrainLost;
		}

		convert(triplet.previous, _alt_above_terrain[kPrevious]);
		convert(triplet.current, _alt_above_terrain[kCurrent]);
		convert(triplet.next, _alt_above_terrain[kNext]);
	}

	/**
	 * @return [m AMSL] Terrain altitude below the vehicle, the last valid one if currently invalid, NAN if unknown
	 */
	float get() const { return _terrain_alt; }

	/**
	 * @return true if the last update had a valid terrain estimate
	 */
	bool isValid() const { return _valid; }

	/**
	 * @return true if the terrain altitude is a latched one: there was a valid estimate, but not anymore
	 */
	bool isLatched() const { return !_valid && PX4_ISFINITE(_terrain_alt); }

	/**
	 * @return [m] Altitude above the terrain of the current setpoint, NAN if it is not terrain-relative
	 */
	float currentAltitudeAboveTerrain() const { return _alt_above_terrain[kCurrent]; }

	/**
	 * @return the last report, once: the next call returns kNone until there is a new one
	 */
	Report takeReport()
	{
		const Report report = _report;
		_report = Report::kNone;
		return report;
	}

	/**
	 * @return [m AMSL] Vehicle altitude held by terrain-relative setpoints without terrain altitude, NAN if none
	 */
	float holdAltitude() const { return _hold_alt; }

private:
	enum Index { kPrevious, kCurrent, kNext, kCount };

	static float altitudeAboveTerrain(const position_setpoint_s &setpoint)
	{
		return (setpoint.valid && setpoint_altitude_is_terrain(setpoint)) ? setpoint.alt : NAN;
	}

	/**
	 * [m AMSL] The terrain altitude plus the altitude above it, else the held altitude, else the vehicle altitude
	 */
	void convert(position_setpoint_s &setpoint, float alt_above_terrain) const
	{
		if (!PX4_ISFINITE(alt_above_terrain)) {
			return;
		}

		if (PX4_ISFINITE(_terrain_alt)) {
			set_setpoint_altitude_amsl(setpoint, _terrain_alt + alt_above_terrain);

		} else if (PX4_ISFINITE(_hold_alt)) {
			set_setpoint_altitude_amsl(setpoint, _hold_alt);

		} else {
			set_setpoint_altitude_amsl(setpoint, _vehicle_alt);
		}
	}

	float _alt_above_terrain[kCount] {NAN, NAN, NAN}; ///< [m] of the setpoints of the triplet, NAN if not terrain-relative
	float _terrain_alt{NAN};
	float _vehicle_alt{NAN};
	float _hold_alt{NAN};
	bool _valid{false};
	bool _warning_reported{false}; ///< kTerrainLost or kHoldingAltitude reported, kTerrainRegained not yet
	Report _report{Report::kNone};
};
