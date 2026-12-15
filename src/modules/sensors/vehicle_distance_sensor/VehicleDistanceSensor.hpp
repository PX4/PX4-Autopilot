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

#pragma once

#include <lib/range_finder/RangeFinderSelector.hpp>
#include <px4_platform_common/module_params.h>
#include <uORB/Publication.hpp>
#include <uORB/SubscriptionMultiArray.hpp>

namespace sensors
{

class VehicleDistanceSensor : public ModuleParams
{
public:
	explicit VehicleDistanceSensor(ModuleParams *parent);
	void update(uint64_t now);

private:
	void updateParams() override;

	RangeFinderSelector _selector;
	uORB::SubscriptionMultiArray<distance_sensor_s> _distance_subs{ORB_ID::distance_sensor};
	uORB::SubscriptionMultiArray<sensor_optical_flow_s> _flow_subs{ORB_ID::sensor_optical_flow};
	uORB::Publication<vehicle_distance_sensor_s> _distance_pub{ORB_ID(vehicle_distance_sensor)};

	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::SENS_RNG_DELAY>) _param_sens_rng_delay,
		(ParamFloat<px4::params::SENS_RNG_QLTY_T>) _param_sens_rng_qlty_t,
		(ParamFloat<px4::params::SENS_RNG_PITCH>) _param_sens_rng_pitch,
		(ParamFloat<px4::params::SENS_RNG_POS_X>) _param_sens_rng_pos_x,
		(ParamFloat<px4::params::SENS_RNG_POS_Y>) _param_sens_rng_pos_y,
		(ParamFloat<px4::params::SENS_RNG_POS_Z>) _param_sens_rng_pos_z
	)
};

} // namespace sensors
