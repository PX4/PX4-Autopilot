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
 * @file AltitudeReference.hpp
 *
 * Altitudes of position setpoints in their reference (alt_ref), AMSL or relative to the terrain below the vehicle.
 *
 * - Setpoint helpers: set and check the altitude of a setpoint together with its reference.
 * - AltitudeReference: what is known, the setpoint altitude AMSL, above the vehicle or above the terrain from the
 *   current vehicle and terrain altitude. NAN where it is not known, e.g. without a terrain estimate.
 * - HoldingAltitudeReference: what to fly, the same queries but holding the vehicle altitude when a
 *   terrain-relative setpoint has no terrain estimate, until it is valid again.
 *
 * A terrain-relative altitude is relative to the terrain below the vehicle, not below the setpoint.
 */

#pragma once

#include <math.h>

#include <px4_platform_common/defines.h>
#include <uORB/topics/position_setpoint.h>
#include <uORB/topics/vehicle_global_position.h>

/**
 * Set the AMSL altitude of a setpoint
 */
inline void set_setpoint_altitude_amsl(position_setpoint_s &setpoint, float altitude_amsl)
{
	setpoint.alt = altitude_amsl;
	setpoint.alt_ref = position_setpoint_s::ALT_REF_AMSL;
}

/**
 * Set the altitude of a setpoint above the terrain below the vehicle
 */
inline void set_setpoint_altitude_terrain(position_setpoint_s &setpoint, float altitude_above_terrain)
{
	setpoint.alt = altitude_above_terrain;
	setpoint.alt_ref = position_setpoint_s::ALT_REF_TERRAIN;
}

/**
 * @return true if the setpoint has a valid altitude, in any reference
 */
inline bool setpoint_altitude_is_valid(const position_setpoint_s &setpoint)
{
	return setpoint.alt_ref != position_setpoint_s::ALT_REF_UNSET && PX4_ISFINITE(setpoint.alt);
}

/**
 * @return true if the setpoint has a valid AMSL altitude
 */
inline bool setpoint_altitude_is_amsl(const position_setpoint_s &setpoint)
{
	return setpoint.alt_ref == position_setpoint_s::ALT_REF_AMSL && PX4_ISFINITE(setpoint.alt);
}

/**
 * @return true if the setpoint has a valid altitude above the terrain
 */
inline bool setpoint_altitude_is_terrain(const position_setpoint_s &setpoint)
{
	return setpoint.alt_ref == position_setpoint_s::ALT_REF_TERRAIN && PX4_ISFINITE(setpoint.alt);
}

/**
 * @return true if latitude, longitude and altitude (in any reference) of the setpoint are valid
 */
inline bool setpoint_position_is_finite(const position_setpoint_s &setpoint)
{
	return PX4_ISFINITE(setpoint.lat) && PX4_ISFINITE(setpoint.lon) && setpoint_altitude_is_valid(setpoint);
}

/**
 * Vehicle and terrain altitude to resolve setpoint altitudes with, in the same frame (normally AMSL)
 */
struct AltitudeReference {
	float vehicle_amsl{NAN}; ///< [m AMSL] vehicle altitude, NAN if unknown
	float terrain_amsl{NAN}; ///< [m AMSL] terrain altitude below the vehicle, NAN if its estimate is not valid

	/**
	 * The terrain estimate of the global position, only if valid
	 */
	static AltitudeReference fromGlobalPosition(const vehicle_global_position_s &global_position)
	{
		return AltitudeReference{global_position.alt, global_position.terrain_alt_valid ? global_position.terrain_alt : NAN};
	}

	/**
	 * @param altitude [m] in the reference alt_ref
	 * @param alt_ref position_setpoint_s::ALT_REF_*
	 * @return [m AMSL] NAN if unknown: an unset reference, or terrain-relative without terrain altitude
	 */
	float altitudeAmsl(const float altitude, const uint8_t alt_ref) const
	{
		switch (alt_ref) {
		case position_setpoint_s::ALT_REF_AMSL: return altitude;

		case position_setpoint_s::ALT_REF_TERRAIN: return terrain_amsl + altitude;

		default: return NAN;
		}
	}

	/**
	 * @return [m AMSL] Altitude of the setpoint, NAN if unknown
	 */
	float setpointAmsl(const position_setpoint_s &setpoint) const { return altitudeAmsl(setpoint.alt, setpoint.alt_ref); }

	/**
	 * @return [m] How far the setpoint altitude is above the vehicle, negative if below, NAN if unknown
	 */
	float setpointAboveVehicle(const position_setpoint_s &setpoint) const { return setpointAmsl(setpoint) - vehicle_amsl; }

	/**
	 * @return [m] How far the setpoint altitude is above the terrain, NAN if unknown
	 */
	float setpointAboveTerrain(const position_setpoint_s &setpoint) const
	{
		return setpoint_altitude_is_terrain(setpoint) ? setpoint.alt : setpointAmsl(setpoint) - terrain_amsl;
	}

	/**
	 * @return [m] Height of the vehicle above the terrain, NAN if unknown
	 */
	float vehicleAboveTerrain() const { return vehicle_amsl - terrain_amsl; }
};

/**
 * Setpoint altitudes to fly: without a terrain estimate, at the start of a terrain-relative leg or after a loss during
 * it, terrain-relative setpoints hold the vehicle altitude of that moment until the terrain estimate is valid again.
 *
 * Wraps an AltitudeReference instead of deriving from it: the queries with the same name give a different result
 * without terrain altitude, so it must not be usable as an AltitudeReference.
 *
 * Call update() every cycle before asking for any altitude.
 */
class HoldingAltitudeReference
{
public:
	/**
	 * What changed in the last update() that the vehicle operator should know about
	 */
	enum class Report {
		kNone,
		kHoldingAltitude, ///< no terrain altitude for a terrain-relative setpoint: the vehicle altitude is held
		kTerrainRegained, ///< after kHoldingAltitude, the terrain altitude is valid again and followed
	};

	/**
	 * @param reference latest vehicle and terrain altitude
	 * @param current current position setpoint: the altitude is only held for a terrain-relative one
	 */
	void update(const AltitudeReference &reference, const position_setpoint_s &current)
	{
		_reference = reference;

		const bool holding = PX4_ISFINITE(_hold_alt);

		if (!current.valid || !setpoint_altitude_is_terrain(current)) {
			// nothing to hold, a later terrain-relative setpoint holds the vehicle altitude of that moment
			_hold_alt = NAN;

		} else if (PX4_ISFINITE(_reference.terrain_amsl)) {
			if (holding) {
				_hold_alt = NAN;
				_report = Report::kTerrainRegained;
			}

		} else if (!holding && PX4_ISFINITE(_reference.vehicle_amsl)) {
			_hold_alt = _reference.vehicle_amsl;
			_report = Report::kHoldingAltitude;
		}
	}

	/**
	 * @return [m AMSL] Altitude of the setpoint: a terrain-relative one without terrain altitude holds the altitude,
	 * or the vehicle altitude if there is nothing held
	 */
	float setpointAmsl(const position_setpoint_s &setpoint) const
	{
		const float altitude_amsl = _reference.setpointAmsl(setpoint);

		if (PX4_ISFINITE(altitude_amsl) || !setpoint_altitude_is_terrain(setpoint)) {
			return altitude_amsl;
		}

		return PX4_ISFINITE(_hold_alt) ? _hold_alt : _reference.vehicle_amsl;
	}

	/**
	 * @return [m] How far the setpoint altitude to fly is above the vehicle, negative if below
	 */
	float setpointAboveVehicle(const position_setpoint_s &setpoint) const
	{
		return setpointAmsl(setpoint) - _reference.vehicle_amsl;
	}

	/**
	 * @return true if the setpoint follows the terrain: it is terrain-relative and the terrain altitude is valid
	 */
	bool followsTerrain(const position_setpoint_s &setpoint) const
	{
		return setpoint_altitude_is_terrain(setpoint) && PX4_ISFINITE(_reference.terrain_amsl);
	}

	/**
	 * @return [m AMSL] Terrain altitude the setpoint follows, NAN if it does not follow the terrain
	 */
	float followedTerrainAltitude(const position_setpoint_s &setpoint) const
	{
		return followsTerrain(setpoint) ? _reference.terrain_amsl : NAN;
	}

	/**
	 * Altitude of the setpoint in the reference it is flown in, constant while the setpoint is, e.g. to ramp toward it
	 *
	 * @return [m] above the terrain while the setpoint follows it (see followedTerrainAltitude()), else AMSL
	 */
	float setpointInReference(const position_setpoint_s &setpoint) const
	{
		return followsTerrain(setpoint) ? setpoint.alt : setpointAmsl(setpoint);
	}

	/**
	 * @return [m AMSL] Vehicle altitude held by terrain-relative setpoints without terrain altitude, NAN if none
	 */
	float holdAltitude() const { return _hold_alt; }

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
	AltitudeReference _reference{};
	float _hold_alt{NAN}; ///< [m AMSL] held instead of following the terrain, NAN if not holding
	Report _report{Report::kNone};
};
