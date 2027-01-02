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

#include "SensorInput.hpp"

#include <lib/drivers/accelerometer/PX4Accelerometer.hpp>
#include <lib/drivers/barometer/PX4Barometer.hpp>
#include <lib/drivers/gyroscope/PX4Gyroscope.hpp>
#include <lib/drivers/magnetometer/PX4Magnetometer.hpp>
#include <lib/drivers/rangefinder/PX4Rangefinder.hpp>
#include <lib/failure_injection/FailureInjection.hpp>
#include <lib/geo/geo.h>
#include <lib/mathlib/mathlib.h>
#include <uORB/PublicationMulti.hpp>
#include <uORB/topics/differential_pressure.h>
#include <uORB/topics/sensor_gnss.h>
#include <uORB/topics/vehicle_odometry.h>

#include <iterator>

namespace
{

template<typename Driver, typename Sample>
class AxesInput : public SensorInput
{
public:
	/** @param range a real sensor gives no more than that, also in a collision. The driver counts what reaches it as clipped */
	explicit AxesInput(float range) : _range(range) {}

	int get_instance() override { return _driver.get_instance(); }

	const char *check(const void *data) const override
	{
		const Sample &sample = *static_cast<const Sample *>(data);
		return !PX4_ISFINITE(sample.x) ? "x is not a number"
		       : !PX4_ISFINITE(sample.y) ? "y is not a number"
		       : !PX4_ISFINITE(sample.z) ? "z is not a number" : nullptr;
	}

	void publish(const void *data) override
	{
		const Sample &sample = *static_cast<const Sample *>(data);
		_driver.set_device_id(sample.device_id);
		_driver.set_temperature(sample.temperature);
		_driver.set_error_count(sample.error_count);
		_driver.update(sample.timestamp_sample, limit(sample.x), limit(sample.y), limit(sample.z));
	}

private:
	float limit(float value) const { return math::constrain(value, -_range, _range); }

	Driver _driver{0};
	const float _range;
};

template<typename Driver, typename Sample>
class FifoInput : public SensorInput
{
public:
	int get_instance() override { return _driver.get_instance(); }

	const char *check(const void *data) const override
	{
		const Sample &sample = *static_cast<const Sample *>(data);

		if (sample.samples < 1 || sample.samples > std::size(sample.x)) {
			return "samples has to be 1 to 32";
		}

		return !(PX4_ISFINITE(sample.dt) && sample.dt > 0.f) ? "dt has to be greater than 0"
		       : !(PX4_ISFINITE(sample.scale) && sample.scale > 0.f) ? "scale has to be greater than 0" : nullptr;
	}

	void publish(const void *data) override
	{
		Sample sample = *static_cast<const Sample *>(data);
		_driver.set_device_id(sample.device_id);
		_driver.set_scale(sample.scale);
		_driver.updateFIFO(sample);
	}

private:
	Driver _driver{0};
};

class BarometerInput : public SensorInput
{
public:
	int get_instance() override { return _driver.get_instance(); }

	void publish(const void *data) override
	{
		const sensor_baro_s &sample = *static_cast<const sensor_baro_s *>(data);
		_driver.set_device_id(sample.device_id);
		_driver.set_temperature(sample.temperature);
		_driver.set_error_count(sample.error_count);
		_driver.update(sample.timestamp_sample, sample.pressure);
	}

private:
	PX4Barometer _driver{0};
};

class RangefinderInput : public SensorInput
{
public:
	int get_instance() override { return _driver.get_instance(); }

	void publish(const void *data) override
	{
		const distance_sensor_s &sample = *static_cast<const distance_sensor_s *>(data);
		_driver.set_device_id(sample.device_id);
		_driver.set_rangefinder_type(sample.type);
		_driver.set_min_distance(sample.min_distance);
		_driver.set_max_distance(sample.max_distance);
		_driver.set_hfov(sample.h_fov);
		_driver.set_vfov(sample.v_fov);
		_driver.set_variance(sample.variance);
		_driver.set_mode(sample.mode);
		_driver.set_orientation(sample.orientation);
		_driver.update(sample.timestamp, sample.current_distance, sample.signal_quality, sample.q);
	}

private:
	PX4Rangefinder _driver{0};
};

/** A sensor without a class for drivers: its failures, then the topic */
template<typename Sample, typename State, bool (*process)(const failure_injection::Config &, uint8_t, Sample &, State &)>
class TopicInput : public SensorInput
{
public:
	explicit TopicInput(const orb_metadata *topic) : _publication(topic) {}

	int get_instance() override { return _publication.get_instance(); }

	void publish(const void *data) override
	{
		Sample sample = *static_cast<const Sample *>(data);
		_failures.update();

		if (process(_failures, _publication.get_instance(), sample, _state)) {
			_publication.publish(sample);
		}
	}

private:
	uORB::PublicationMulti<Sample> _publication;
	failure_injection::Config _failures{};
	State _state{};
};

bool process_odometry(const failure_injection::Config &failures, uint8_t instance, vehicle_odometry_s &sample,
		      failure_injection::Stuck<vehicle_odometry_s> &stuck)
{
	return failure_injection::process(failures, failure_injection_s::FAILURE_UNIT_SENSOR_VIO, instance, sample, stuck);
}

using failure_injection::AirspeedState;
using failure_injection::Stuck;
using GnssInput = TopicInput<sensor_gnss_s, Stuck<sensor_gnss_s>, failure_injection::process_gnss>;
using AirspeedInput = TopicInput<differential_pressure_s, AirspeedState, failure_injection::process_airspeed>;
using OdometryInput = TopicInput<vehicle_odometry_s, Stuck<vehicle_odometry_s>, process_odometry>;

} // namespace

std::unique_ptr<SensorInput> SensorInput::make(const orb_metadata *topic)
{
	SensorInput *input = nullptr;

	switch (static_cast<ORB_ID>(topic->o_id)) {
	// The ranges are those that the drivers start with
	case ORB_ID::sensor_accel: input = new AxesInput<PX4Accelerometer, sensor_accel_s>(16.f * CONSTANTS_ONE_G); break;

	case ORB_ID::sensor_gyro: input = new AxesInput<PX4Gyroscope, sensor_gyro_s>(math::radians(2000.f)); break;

	case ORB_ID::sensor_mag: input = new AxesInput<PX4Magnetometer, sensor_mag_s>(INFINITY); break;

	case ORB_ID::sensor_accel_fifo: input = new FifoInput<PX4Accelerometer, sensor_accel_fifo_s>(); break;

	case ORB_ID::sensor_gyro_fifo: input = new FifoInput<PX4Gyroscope, sensor_gyro_fifo_s>(); break;

	case ORB_ID::sensor_baro: input = new BarometerInput(); break;

	case ORB_ID::distance_sensor: input = new RangefinderInput(); break;

	case ORB_ID::sensor_gnss: input = new GnssInput(topic); break;

	case ORB_ID::differential_pressure: input = new AirspeedInput(topic); break;

	case ORB_ID::vehicle_visual_odometry: input = new OdometryInput(topic); break;

	default: break;
	}

	return std::unique_ptr<SensorInput> {input};
}
