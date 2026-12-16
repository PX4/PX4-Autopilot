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
 * @file TerrainRelativeSetpoints.hpp
 *
 * Turns terrain-relative position setpoints (alt_ref ALT_REF_TERRAIN) into AMSL setpoints.
 *
 * A terrain-relative setpoint gives a height above the terrain below the vehicle:
 * - With a valid terrain altitude, its AMSL altitude is the terrain altitude plus that height.
 * - Without one, the altitude the vehicle had at that moment is held until the terrain altitude is valid again.
 *   A terrain altitude from before the loss is never used: the terrain below the vehicle is unknown then.
 *
 * Usage, on every update:
 *   triplet_amsl = toAmsl(triplet, local_position);
 */

#pragma once

#include <lib/mathlib/mathlib.h>
#include <lib/position_setpoint/PositionSetpointAltitude.hpp>
#include <uORB/topics/position_setpoint_triplet.h>
#include <uORB/topics/vehicle_local_position.h>

class TerrainRelativeSetpoints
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
	 * @param triplet as received, it is not changed
	 * @param local_pos latest local position, for the vehicle altitude and the terrain altitude below it
	 * @return AMSL copy of the triplet. Setpoints that are not terrain-relative are copied as they are.
	 *
	 * Call it on every update: it also starts and ends the altitude hold.
	 */
	position_setpoint_triplet_s toAmsl(const position_setpoint_triplet_s &triplet,
					   const vehicle_local_position_s &local_pos)
	{
		setLocalPosition(local_pos);
		_current_setpoint_height = isTerrainRelative(triplet.current) ? triplet.current.alt : NAN;
		updateAltitudeHold();

		position_setpoint_triplet_s triplet_amsl = triplet;
		toAmsl(triplet_amsl.previous);
		toAmsl(triplet_amsl.current);
		toAmsl(triplet_amsl.next);
		return triplet_amsl;
	}

	/**
	 * @return true if the current setpoint is terrain-relative and the terrain altitude is valid
	 */
	bool isFollowingTerrain() const { return currentSetpointIsTerrainRelative() && isTerrainAltitudeValid(); }

	/**
	 * @return true if the current setpoint is terrain-relative, and the vehicle altitude is held for lack of a valid
	 * terrain altitude
	 */
	bool isHoldingAltitude() const { return PX4_ISFINITE(_hold_altitude); }

	/**
	 * @return [m AMSL] Altitude that is held, NAN if not isHoldingAltitude()
	 */
	float holdAltitude() const { return _hold_altitude; }

	bool isTerrainAltitudeValid() const { return PX4_ISFINITE(_terrain_altitude); }

	/**
	 * @return [m AMSL] Altitude of the terrain below the vehicle, NAN if not isTerrainAltitudeValid()
	 */
	float terrainAltitude() const { return _terrain_altitude; }

	/**
	 * @return [m] Height above the terrain that the current setpoint asks for, NAN if it is not terrain-relative
	 */
	float currentSetpointHeight() const { return _current_setpoint_height; }

	/**
	 * @return the last report, once: the next call returns kNone until there is a new one
	 */
	Report takeReport()
	{
		const Report report = _report;
		_report = Report::kNone;
		return report;
	}

private:
	/**
	 * Take the vehicle altitude and the terrain altitude below it from the latest local position
	 */
	void setLocalPosition(const vehicle_local_position_s &local_pos)
	{
		const bool vehicle_altitude_valid = local_pos.z_global && PX4_ISFINITE(local_pos.ref_alt)
						    && PX4_ISFINITE(local_pos.z);
		const bool terrain_altitude_valid = vehicle_altitude_valid && local_pos.dist_bottom_valid
						    && PX4_ISFINITE(local_pos.dist_bottom);

		_vehicle_altitude = vehicle_altitude_valid ? local_pos.ref_alt - local_pos.z : NAN;
		_terrain_altitude = terrain_altitude_valid ? _vehicle_altitude - local_pos.dist_bottom : NAN;
	}

	static bool isTerrainRelative(const position_setpoint_s &setpoint)
	{
		return setpoint.valid && setpoint_altitude_is_terrain(setpoint);
	}

	bool currentSetpointIsTerrainRelative() const { return PX4_ISFINITE(_current_setpoint_height); }

	/**
	 * Hold the vehicle altitude while the current setpoint is terrain-relative and there is no valid terrain altitude
	 */
	void updateAltitudeHold()
	{
		const bool should_hold = currentSetpointIsTerrainRelative() && !isTerrainAltitudeValid();

		if (should_hold && !isHoldingAltitude() && PX4_ISFINITE(_vehicle_altitude)) {
			_hold_altitude = _vehicle_altitude;
			_report = Report::kHoldingAltitude;

		} else if (!should_hold && isHoldingAltitude()) {
			_hold_altitude = NAN;

			// nothing to report if the hold ends because the vehicle moved on to a setpoint that is not terrain-relative
			if (isFollowingTerrain()) {
				_report = Report::kTerrainRegained;
			}
		}
	}

	/**
	 * Replace the height above the terrain of a terrain-relative setpoint with its AMSL altitude
	 */
	void toAmsl(position_setpoint_s &setpoint) const
	{
		if (!isTerrainRelative(setpoint)) {
			return;
		}

		const float height_above_terrain = setpoint.alt;

		if (isTerrainAltitudeValid()) {
			set_setpoint_altitude_amsl(setpoint, _terrain_altitude + height_above_terrain);

		} else if (isHoldingAltitude()) {
			set_setpoint_altitude_amsl(setpoint, _hold_altitude);

		} else {
			// Not holding: the current setpoint is not terrain-relative, only the previous or the next one is.
			// Or there is no vehicle altitude to hold, the setpoint then has no valid altitude (NAN).
			set_setpoint_altitude_amsl(setpoint, _vehicle_altitude);
		}
	}

	float _vehicle_altitude{NAN};        ///< [m AMSL]
	float _terrain_altitude{NAN};        ///< [m AMSL] terrain below the vehicle, NAN if its estimate is not valid
	float _hold_altitude{NAN};           ///< [m AMSL] vehicle altitude when the hold started, NAN if not holding
	float _current_setpoint_height{NAN}; ///< [m] above the terrain, NAN if the current setpoint is not terrain-relative
	Report _report{Report::kNone};
};
