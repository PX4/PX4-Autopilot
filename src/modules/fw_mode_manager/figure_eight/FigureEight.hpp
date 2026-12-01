/****************************************************************************
 *
 *   Copyright (c) 2025 PX4 Development Team. All rights reserved.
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
 * @file FigureEight.hpp
 * Fixed-wing figure-eight loiter on a hippopede (lemniscate of Booth).
 *
 * The pattern is the closed curve (x^2 + y^2)^2 = 3x^2 - y^2 scaled to the major radius R.
 * The vehicle follows it by closest-point projection and the directional guidance; there is
 * no segment state machine and the curvature is continuous.
 *
 * Parametrization by an angle phi, kept as the unit vector (cos phi, sin phi):
 *   x = R cos(phi) sqrt(1 - A sin^2(phi)),  y = R sqrt(A) sin(phi) cos(phi),  A = 3/4
 * Tightest turn is at the tips, with radius 3R/7. The branches cross at +-60 deg from the major axis.
 */

#pragma once

#include <px4_platform_common/module_params.h>
#include <px4_platform_common/param.h>
#include <lib/matrix/matrix/math.hpp>

#include "lib/npfg/DirectionalGuidance.hpp"

class FigureEight : public ModuleParams
{
public:
	struct FigureEightPatternParameters {
		matrix::Vector2f center_pos_local;
		float loiter_radius; ///< distance from center to the tips [m]
		float loiter_minor_radius; ///< minimum turn radius [m], only used to validate loiter_radius
		float loiter_orientation; ///< major axis direction from north [rad]
		bool loiter_direction_counter_clockwise; ///< direction of the lobe on the positive major axis

		bool operator!=(const FigureEightPatternParameters &other) const
		{
			return ((fabsf(center_pos_local(0) - other.center_pos_local(0)) > FLT_EPSILON) ||
				(fabsf(center_pos_local(1) - other.center_pos_local(1)) > FLT_EPSILON) ||
				(fabsf(loiter_radius - other.loiter_radius) > FLT_EPSILON) ||
				(fabsf(loiter_minor_radius - other.loiter_minor_radius) > FLT_EPSILON) ||
				(fabsf(loiter_orientation - other.loiter_orientation) > FLT_EPSILON) ||
				(loiter_direction_counter_clockwise != other.loiter_direction_counter_clockwise));
		};
	};

	/**
	 * @param[in] directional_guidance lateral guidance of the parent
	 * @param[in] wind_vel wind velocity estimate of the parent [m/s]
	 */
	FigureEight(DirectionalGuidance &directional_guidance, matrix::Vector2f &wind_vel);

	/**
	 * Restart the closest-point search with a global search on the next update.
	 */
	void resetPattern() { _initialized = false; }

	/**
	 * @param[in] curr_pos_local vehicle position, local NE [m]
	 * @param[in] ground_speed vehicle ground velocity, local NE [m/s]
	 * @param[in] parameters pattern definition
	 * @return course and lateral acceleration setpoints
	 */
	DirectionalGuidanceOutput updateSetpoint(const matrix::Vector2f &curr_pos_local, const matrix::Vector2f &ground_speed,
			const FigureEightPatternParameters &parameters);

	/**
	 * @return closest point on the pattern, local NE [m]
	 */
	matrix::Vector2f getClosestPoint() const { return _closest_point_on_path; }

	/**
	 * Point and derivatives of the unit-size curve (R = 1, positive major axis along x).
	 */
	struct CurvePoint {
		matrix::Vector2f position;
		matrix::Vector2f first_derivative; ///< d/dphi
		matrix::Vector2f second_derivative; ///< d^2/dphi^2

		/// Signed curvature, positive for a right (clockwise) turn
		float curvature() const;
	};

	/**
	 * @param[in] phi (cos phi, sin phi)
	 * @param[in] lateral_sign +1 for the clockwise pattern, -1 mirrors it across the major axis
	 */
	static CurvePoint evaluateCurve(const matrix::Vector2f &phi, float lateral_sign);

	/// Tip radius of curvature over major radius
	static constexpr float TIP_RADIUS_RATIO{3.f / 7.f};

private:
	FigureEightPatternParameters sanitizeParameters(const FigureEightPatternParameters &parameters) const;

	/**
	 * Closest point among a grid over the whole pattern. Also weighs the heading difference to the path
	 * tangent, so that the branch matching the flight direction is chosen near the crossing.
	 *
	 * @param[in] pos vehicle position, pattern frame normalized by the major radius
	 * @param[in] ground_vel vehicle ground velocity in the pattern frame [m/s]
	 */
	matrix::Vector2f globalSearch(const matrix::Vector2f &pos, const matrix::Vector2f &ground_vel) const;

	/**
	 * Newton iterations on the squared distance to the curve.
	 *
	 * @param[in] phi initial guess
	 * @param[in] pos vehicle position, pattern frame normalized by the major radius
	 */
	matrix::Vector2f refine(const matrix::Vector2f &phi, const matrix::Vector2f &pos) const;

	DirectionalGuidance &_directional_guidance;
	const matrix::Vector2f &_wind_vel;

	FigureEightPatternParameters _active_parameters{};
	matrix::Dcm2f _pattern_to_local; ///< rotation by the orientation, cached per pattern
	float _lateral_sign{1.f}; ///< -1 mirrors the pattern for counter-clockwise

	bool _initialized{false};
	matrix::Vector2f _phi{1.f, 0.f}; ///< closest-point parameter (cos phi, sin phi)

	matrix::Vector2f _closest_point_on_path;

	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::NAV_LOITER_RAD>) _param_nav_loiter_rad
	)
};
