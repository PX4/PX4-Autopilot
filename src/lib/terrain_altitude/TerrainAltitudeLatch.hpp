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
 * Without a valid terrain altitude, at the start of a terrain-relative leg or after a loss during it, the
 * terrain-relative setpoints hold the vehicle altitude from that moment until the terrain altitude is valid again.
 * A terrain altitude that is no longer valid is never used: the terrain below the vehicle is unknown then.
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
	 * What changed in the last toAmsl() that the vehicle operator should know about
	 */
	enum class Report {
		kNone,
		kHoldingAltitude, ///< no terrain altitude for a terrain-relative setpoint: the vehicle altitude is held
		kTerrainRegained, ///< after kHoldingAltitude, the terrain altitude is valid again and followed
	};

	/**
	 * Update with the latest local position and the terrain altitude, if its estimate is valid
	 */
	void update(const vehicle_local_position_s &local_pos)
	{
		const bool altitude_valid = local_pos.z_global && PX4_ISFINITE(local_pos.ref_alt) && PX4_ISFINITE(local_pos.z);

		_vehicle_alt = altitude_valid ? local_pos.ref_alt - local_pos.z : NAN;
		_valid = altitude_valid && local_pos.dist_bottom_valid && PX4_ISFINITE(local_pos.dist_bottom);

		if (_valid) {
			_terrain_alt = _vehicle_alt - local_pos.dist_bottom;
			_hold_alt = NAN;

		} else {
			_terrain_alt = NAN;
		}
	}

	/**
	 * AMSL copy of a triplet: its terrain-relative setpoints get the terrain altitude plus their altitude above it,
	 * or the held vehicle altitude without a valid terrain altitude. The triplet itself is not changed.
	 *
	 * Call it on every update, after update(): whether the current setpoint is terrain-relative decides when the vehicle
	 * altitude starts being held.
	 */
	position_setpoint_triplet_s toAmsl(const position_setpoint_triplet_s &triplet)
	{
		_current_alt_above_terrain = altitudeAboveTerrain(triplet.current);

		if (!PX4_ISFINITE(_current_alt_above_terrain)) {
			_hold_alt = NAN;
			_warning_reported = false;

		} else if (_valid) {
			if (_warning_reported) {
				_warning_reported = false;
				_report = Report::kTerrainRegained;
			}

		} else if (!PX4_ISFINITE(_hold_alt) && PX4_ISFINITE(_vehicle_alt)) {
			_hold_alt = _vehicle_alt;
			_warning_reported = true;
			_report = Report::kHoldingAltitude;
		}

		position_setpoint_triplet_s converted = triplet;
		convert(converted.previous);
		convert(converted.current);
		convert(converted.next);
		return converted;
	}

	/**
	 * @return true if the current setpoint of the last toAmsl() is terrain-relative and the terrain altitude is valid
	 */
	bool isFollowingTerrain() const { return PX4_ISFINITE(_current_alt_above_terrain) && _valid; }

	/**
	 * @return [m AMSL] Terrain altitude below the vehicle, NAN if its estimate is not valid
	 */
	float get() const { return _terrain_alt; }

	/**
	 * @return true if the last update had a valid terrain estimate
	 */
	bool isValid() const { return _valid; }

	/**
	 * @return [m] Altitude above the terrain of the current setpoint, NAN if it is not terrain-relative
	 */
	float currentAltitudeAboveTerrain() const { return _current_alt_above_terrain; }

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
	static float altitudeAboveTerrain(const position_setpoint_s &setpoint)
	{
		return (setpoint.valid && setpoint_altitude_is_terrain(setpoint)) ? setpoint.alt : NAN;
	}

	/**
	 * [m AMSL] The terrain altitude plus the altitude above it, else the held altitude, else the vehicle altitude
	 */
	void convert(position_setpoint_s &setpoint) const
	{
		const float alt_above_terrain = altitudeAboveTerrain(setpoint);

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

	float _current_alt_above_terrain{NAN}; ///< [m] of the current setpoint of the last toAmsl(), NAN if not terrain-relative
	float _terrain_alt{NAN};
	float _vehicle_alt{NAN};
	float _hold_alt{NAN};
	bool _valid{false};
	bool _warning_reported{false}; ///< kHoldingAltitude reported, kTerrainRegained not yet
	Report _report{Report::kNone};
};
