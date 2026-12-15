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

#include <uORB/topics/distance_sensor.h>
#include <uORB/topics/sensor_optical_flow.h>
#include <uORB/topics/vehicle_distance_sensor.h>

// Shared by live sensors and replay. Feed dedicated sensors before flow samples in each
// batch. A poor return is still a heartbeat, so it never triggers a source change.
class RangeFinderSelector
{
public:
	void setParameters(float delay_ms, float quality_time_s, float pitch, float x, float y, float z);

	// True means publish, including invalid measurements. now is the publication clock in us.
	bool update(uint64_t now, uint8_t instance, const distance_sensor_s &sample, vehicle_distance_sensor_s &out);
	bool update(uint64_t now, uint8_t instance, const sensor_optical_flow_s &sample, vehicle_distance_sensor_s &out);

private:
	bool select(uint64_t now, uint64_t timestamp, uint8_t source, uint8_t instance, uint32_t device_id);
	void qualify(uint64_t now, uint64_t sample_time, vehicle_distance_sensor_s &out);

	static constexpr uint64_t TimeoutUs = 1000000;

	uint64_t _last_update{0};
	uint64_t _good_since{0};
	uint32_t _device_id{0};
	uint8_t _source{0};
	uint8_t _instance{0};
	uint8_t _selection_count{0};

	uint32_t _delay_us{0};
	uint32_t _quality_time_us{0};
	float _beam_x{0.f};
	float _beam_z{1.f};
	float _position[3] {};
};
