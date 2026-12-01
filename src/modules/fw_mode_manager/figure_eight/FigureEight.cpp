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
 * @file FigureEight.cpp
 */

#include "FigureEight.hpp"

using namespace matrix;

static constexpr float SHAPE_A{0.75f}; // 0.5 gives the lemniscate of Bernoulli
static constexpr float SQRT_SHAPE_A{0.8660254f};

static constexpr float DEFAULT_MAJOR_TO_MINOR_RADIUS_RATIO{2.5f};

static constexpr int GLOBAL_SEARCH_SAMPLES{64};
static constexpr float GLOBAL_SEARCH_STEP_COS{0.99518473f}; // cos(2 pi / 64)
static constexpr float GLOBAL_SEARCH_STEP_SIN{0.09801714f}; // sin(2 pi / 64)
static constexpr float HEADING_WEIGHT{60.f}; // [m]
static constexpr float HEADING_FADE_DISTANCE{100.f}; // [m]
static constexpr float RESET_DISTANCE{100.f}; // [m]

static constexpr int NEWTON_ITERATIONS{3};
static constexpr float MAX_NEWTON_STEP{0.2f}; // [rad]

FigureEight::FigureEight(DirectionalGuidance &directional_guidance, matrix::Vector2f &wind_vel) :
	ModuleParams(nullptr),
	_directional_guidance(directional_guidance),
	_wind_vel(wind_vel)
{
}

float FigureEight::CurvePoint::curvature() const
{
	const float speed = first_derivative.norm(); // >= 0.87 on this curve
	return first_derivative.cross(second_derivative) / (speed * speed * speed);
}

FigureEight::CurvePoint FigureEight::evaluateCurve(const Vector2f &phi, float lateral_sign)
{
	const float c = phi(0);
	const float s = phi(1);
	const float cos_2phi = c * c - s * s;
	const float sin_2phi = 2.f * s * c;
	const float k = lateral_sign * SQRT_SHAPE_A;

	const float q = sqrtf(1.f - SHAPE_A * s * s); // >= 0.5
	const float g = s * (1.f + SHAPE_A * cos_2phi);
	const float g_prime = c * (1.f + SHAPE_A * cos_2phi) - 2.f * SHAPE_A * s * sin_2phi;

	CurvePoint point;
	point.position = Vector2f{c * q, k *s * c};
	point.first_derivative = Vector2f{-g / q, k * cos_2phi};
	point.second_derivative = Vector2f{-(g_prime / q + 0.5f * SHAPE_A *g *sin_2phi / (q *q * q)), -2.f *k * sin_2phi};
	return point;
}

FigureEight::FigureEightPatternParameters FigureEight::sanitizeParameters(const FigureEightPatternParameters
		&parameters) const
{
	FigureEightPatternParameters valid_parameters{parameters};

	if (!PX4_ISFINITE(parameters.loiter_minor_radius)) {
		valid_parameters.loiter_minor_radius = fabsf(_param_nav_loiter_rad.get());
	}

	if (!PX4_ISFINITE(parameters.loiter_radius)) {
		valid_parameters.loiter_radius = DEFAULT_MAJOR_TO_MINOR_RADIUS_RATIO * valid_parameters.loiter_minor_radius;
		valid_parameters.loiter_direction_counter_clockwise = _param_nav_loiter_rad.get() < -FLT_EPSILON;
	}

	if (!PX4_ISFINITE(parameters.loiter_orientation)) {
		valid_parameters.loiter_orientation = 0.f;
	}

	// tightest turn of the pattern at least the minor radius
	valid_parameters.loiter_radius = math::max(valid_parameters.loiter_radius,
					 valid_parameters.loiter_minor_radius / TIP_RADIUS_RATIO);

	return valid_parameters;
}

DirectionalGuidanceOutput FigureEight::updateSetpoint(const Vector2f &curr_pos_local, const Vector2f &ground_speed,
		const FigureEightPatternParameters &parameters)
{
	const FigureEightPatternParameters valid_parameters{sanitizeParameters(parameters)};

	if (!_initialized || (valid_parameters != _active_parameters)) {
		_active_parameters = valid_parameters;
		_pattern_to_local = Dcm2f(valid_parameters.loiter_orientation);
		_lateral_sign = valid_parameters.loiter_direction_counter_clockwise ? -1.f : 1.f;
		_initialized = false;
	}

	const float radius = valid_parameters.loiter_radius;
	const Dcm2f local_to_pattern{_pattern_to_local.transpose()};
	const Vector2f pos = local_to_pattern * (curr_pos_local - valid_parameters.center_pos_local) / radius;

	if (!_initialized || (curr_pos_local - _closest_point_on_path).longerThan(RESET_DISTANCE)) {
		_phi = refine(globalSearch(pos, local_to_pattern * ground_speed), pos);
		_initialized = true;

	} else {
		const Vector2f phi = refine(_phi, pos);

		// Only move forward along the pattern. Otherwise a vehicle inside a lobe can drift backwards
		// and orbit the tip indefinitely. This also keeps the branch through the crossing.
		if (_phi.cross(phi) > 0.f) {
			_phi = phi;
		}
	}

	const CurvePoint closest{evaluateCurve(_phi, _lateral_sign)};
	_closest_point_on_path = valid_parameters.center_pos_local + _pattern_to_local * closest.position * radius;
	const Vector2f unit_path_tangent{_pattern_to_local * closest.first_derivative.normalized()};

	return _directional_guidance.guideToPath(curr_pos_local, ground_speed, _wind_vel, unit_path_tangent,
			_closest_point_on_path, closest.curvature() / radius);
}

Vector2f FigureEight::globalSearch(const Vector2f &pos, const Vector2f &ground_vel) const
{
	const float radius = _active_parameters.loiter_radius;
	const bool use_heading = ground_vel.longerThan(1.f);
	const Vector2f vel_dir = use_heading ? ground_vel.normalized() : Vector2f{};

	Vector2f phi{1.f, 0.f};
	Vector2f best_phi{phi};
	float best_cost{INFINITY};

	for (int i = 0; i < GLOBAL_SEARCH_SAMPLES; i++) {
		const CurvePoint point{evaluateCurve(phi, _lateral_sign)};
		const float dist_sq = (point.position - pos).norm_squared() * radius * radius;
		float cost = dist_sq;

		if (use_heading) {
			// faded with distance, otherwise entries from far away are drawn towards the crossing
			const float fade = HEADING_FADE_DISTANCE * HEADING_FADE_DISTANCE
					   / (HEADING_FADE_DISTANCE * HEADING_FADE_DISTANCE + dist_sq);
			cost += HEADING_WEIGHT * HEADING_WEIGHT * (vel_dir - point.first_derivative.normalized()).norm_squared() * fade;
		}

		if (cost < best_cost) {
			best_cost = cost;
			best_phi = phi;
		}

		phi = Vector2f{GLOBAL_SEARCH_STEP_COS * phi(0) - GLOBAL_SEARCH_STEP_SIN * phi(1),
			       GLOBAL_SEARCH_STEP_SIN * phi(0) + GLOBAL_SEARCH_STEP_COS * phi(1)};
	}

	return best_phi.normalized();
}

Vector2f FigureEight::refine(const Vector2f &phi, const Vector2f &pos) const
{
	Vector2f phi_refined{phi};

	for (int i = 0; i < NEWTON_ITERATIONS; i++) {
		const CurvePoint point{evaluateCurve(phi_refined, _lateral_sign)};
		const Vector2f offset{point.position - pos};

		// first and second derivative of the squared distance, both halved
		const float gradient = offset.dot(point.first_derivative);
		const float hessian = point.first_derivative.norm_squared() + offset.dot(point.second_derivative);

		// beyond the center of curvature the distance is not convex, step downhill instead
		const float step = (hessian > FLT_EPSILON) ? -gradient / hessian : -math::signNoZero(gradient) * MAX_NEWTON_STEP;
		const float step_constrained = math::constrain(step, -MAX_NEWTON_STEP, MAX_NEWTON_STEP);

		// rotate by atan(step), close to step for the small steps near convergence
		phi_refined = (phi_refined + step_constrained * Vector2f{-phi_refined(1), phi_refined(0)}).normalized();
	}

	return phi_refined;
}
