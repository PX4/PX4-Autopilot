/****************************************************************************
 *
 *   Copyright (c) 2020-2022 PX4 Development Team. All rights reserved.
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

#include "VehicleAirData.hpp"

#include <px4_platform_common/log.h>
#include <px4_platform_common/events.h>
#include <lib/geo/geo.h>
#include <lib/atmosphere/atmosphere.h>

namespace sensors
{

using namespace matrix;
using namespace atmosphere;

static constexpr uint32_t SENSOR_TIMEOUT{300_ms};
static constexpr float DEFAULT_TEMPERATURE_CELSIUS = 15.f;
static constexpr float TEMPERATURE_MIN_CELSIUS = -60.f;
static constexpr float TEMPERATURE_MAX_CELSIUS = 60.f;

VehicleAirData::VehicleAirData() :
	ModuleParams(nullptr),
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::nav_and_controllers)
{
	_vehicle_air_data_pub.advertise();

	_voter.set_timeout(SENSOR_TIMEOUT);
}

VehicleAirData::~VehicleAirData()
{
	Stop();
	perf_free(_cycle_perf);
}

bool VehicleAirData::Start()
{
	ScheduleNow();
	return true;
}

void VehicleAirData::Stop()
{
	Deinit();

	// clear all registered callbacks
	for (auto &sub : _sensor_sub) {
		sub.unregisterCallback();
	}
}

float VehicleAirData::AirTemperatureUpdate(const float temperature_baro, TemperatureSource &source,
		const hrt_abstime time_now_us)
{
	// use the temperature from the differential pressure sensor if available
	// otherwise use the temperature from the external barometer
	// Temperature measurements from internal baros are not used as typically not representative for ambient temperature
	float temperature = source == TemperatureSource::EXTERNAL_BARO ? temperature_baro : DEFAULT_TEMPERATURE_CELSIUS;
	differential_pressure_s differential_pressure;

	if (_differential_pressure_sub.copy(&differential_pressure)
	    && time_now_us < differential_pressure.timestamp_sample + 1_s
	    && PX4_ISFINITE(differential_pressure.temperature)) {
		temperature = differential_pressure.temperature;
		source = TemperatureSource::AIRSPEED;
	}

	return math::constrain(temperature, TEMPERATURE_MIN_CELSIUS, TEMPERATURE_MAX_CELSIUS);
}

bool VehicleAirData::ParametersUpdate(bool force)
{
	// Check if parameters have changed
	if (_parameter_update_sub.updated() || force) {
		// clear update
		parameter_update_s param_update;
		_parameter_update_sub.copy(&param_update);

		updateParams();

		// update priority
		for (int instance = 0; instance < MAX_SENSOR_COUNT; instance++) {

			const int32_t priority_old = _calibration[instance].priority();

			_calibration[instance].ParametersUpdate();

			const int32_t priority_new = _calibration[instance].priority();

			if (priority_old != priority_new) {
				if (_priority[instance] == priority_old) {
					_priority[instance] = priority_new;

				} else {
					// change relative priority to incorporate any sensor faults
					int priority_change = priority_new - priority_old;
					_priority[instance] = (priority_new == 0) ? 0 : math::constrain(_priority[instance] + priority_change, 1, 100);
				}
			}
		}

		return true;
	}

	return false;
}

void VehicleAirData::Run()
{
	perf_begin(_cycle_perf);

	const hrt_abstime time_now_us = hrt_absolute_time();

	const bool parameter_update = ParametersUpdate();

	estimator_status_flags_s estimator_status_flags;
	const bool estimator_status_flags_updated = _estimator_status_flags_sub.update(&estimator_status_flags);

	vehicle_status_s vehicle_status;

	if (_vehicle_status_sub.update(&vehicle_status)) {
		_armed = (vehicle_status.arming_state == vehicle_status_s::ARMING_STATE_ARMED);
		_armed_time = _armed ? vehicle_status.armed_time : 0;
	}

	// latched with the takeoff pressure, so a change while armed doesn't step the altitude
	if (!_armed) {
		_outside_air_temperature = (_param_sens_oat_src.get() == 1) ? _param_sens_baro_oat.get() : NAN;
	}

	bool updated[MAX_SENSOR_COUNT] {};

	for (int uorb_index = 0; uorb_index < MAX_SENSOR_COUNT; uorb_index++) {

		const bool was_advertised = _advertised[uorb_index];

		if (!_advertised[uorb_index]) {
			// use data's timestamp to throttle advertisement checks
			if ((_last_publication_timestamp[uorb_index] == 0)
			    || (time_now_us > _last_publication_timestamp[uorb_index] + 1_s)) {

				if (_sensor_sub[uorb_index].advertised()) {
					_advertised[uorb_index] = true;

				} else {
					_last_publication_timestamp[uorb_index] = time_now_us;
				}
			}
		}

		if (_advertised[uorb_index]) {
			int sensor_sub_updates = 0;
			sensor_baro_s report;

			while ((sensor_sub_updates < sensor_baro_s::ORB_QUEUE_LENGTH) && _sensor_sub[uorb_index].update(&report)) {
				sensor_sub_updates++;

				if (_calibration[uorb_index].device_id() != report.device_id) {
					_calibration[uorb_index].set_device_id(report.device_id, report.is_external);
					_priority[uorb_index] = _calibration[uorb_index].priority();
				}

				if (!was_advertised) {
					if (uorb_index > 0) {
						/* the first always exists, but for each further sensor, add a new validator */
						if (!_voter.add_new_validator()) {
							PX4_ERR("failed to add validator for %s %i", _calibration[uorb_index].SensorString(), uorb_index);
						}
					}

					// callbacks are only cleared on a selection change, which never comes while every
					// sensor is disabled, so a disabled one must not drive Run() at its sample rate
					if ((_selected_sensor_sub_index < 0) && (_priority[uorb_index] > 0)) {
						_sensor_sub[uorb_index].registerCallback();
					}

					if (!_calibration[uorb_index].calibrated()) {
						_calibration[uorb_index].ParametersSave(uorb_index);
						param_notify_changes();
					}

					ParametersUpdate(true);
				}

				if (estimator_status_flags_updated && _selected_sensor_sub_index >= 0 && _selected_sensor_sub_index == uorb_index
				    && estimator_status_flags.cs_baro_fault && !_last_status_baro_fault && (_priority[uorb_index] > 0)) {
					_priority[uorb_index] = 1; // 1 is min priority while still being enabled
				}

				// pressure corrected with offset (if available)
				_calibration[uorb_index].SensorCorrectionsUpdate();
				const float pressure_corrected = _calibration[uorb_index].Correct(report.pressure);
				const float pressure_sealevel_pa = _param_sens_baro_qnh.get() * 100.f;

				float data_array[3] {pressure_corrected, report.temperature, getAltitudeFromPressure(pressure_corrected, pressure_sealevel_pa)};

				// a priority of 0 keeps the sensor tracked and logged but excluded from selection
				_voter.put(uorb_index, report.timestamp, data_array, report.error_count, _priority[uorb_index]);

				_timestamp_sample_sum[uorb_index] += report.timestamp_sample;
				_data_sum[uorb_index] += pressure_corrected;
				_temperature_sum[uorb_index] += report.temperature;
				_data_sum_count[uorb_index]++;

				_last_data[uorb_index] = pressure_corrected;

				// samples from before arming only, so pressure disturbed by the armed vehicle doesn't shift the reference
				if ((_armed_time == 0) || (report.timestamp_sample < _armed_time) || (_pressure_takeoff[uorb_index] <= 0.f)) {
					_pressure_takeoff[uorb_index] = pressure_corrected;
				}

				updated[uorb_index] = true;
			}
		}
	}

	if (estimator_status_flags_updated) {
		_last_status_baro_fault = estimator_status_flags.cs_baro_fault;
	}

	// check for the current best sensor
	int best_index = 0;
	_voter.get_best(time_now_us, &best_index);

	// handle selection change (don't process on same iteration as parameter update)
	// best_index is -1 when every barometer is disabled, which has to clear the selection
	if ((_selected_sensor_sub_index != best_index) && !parameter_update) {
		// clear all registered callbacks
		for (auto &sub : _sensor_sub) {
			sub.unregisterCallback();
		}

		if (_selected_sensor_sub_index >= 0) {
			if (best_index >= 0) {
				PX4_INFO("%s switch from #%" PRId8 " -> #%d", _calibration[_selected_sensor_sub_index].SensorString(),
					 _selected_sensor_sub_index, best_index);

			} else {
				PX4_INFO("%s #%" PRId8 " deselected, no barometer available",
					 _calibration[_selected_sensor_sub_index].SensorString(), _selected_sensor_sub_index);
			}
		}

		_selected_sensor_sub_index = best_index;

		if (_selected_sensor_sub_index >= 0) {
			_sensor_sub[_selected_sensor_sub_index].registerCallback();
		}
	}

	estimator_status_flags_s latest_estimator_status_flags;
	const bool landed = _estimator_status_flags_sub.copy(&latest_estimator_status_flags)
			    && !latest_estimator_status_flags.cs_in_air;

	vehicle_command_s vehicle_command;

	while (_vehicle_command_sub.update(&vehicle_command)) {
		// an externally set altitude overrides the GNSS one
		if (vehicle_command.command == vehicle_command_s::VEHICLE_CMD_EXTERNAL_POSITION_ESTIMATE
		    && PX4_ISFINITE(vehicle_command.param7)) {
			_external_altitude_set = true;
			_external_altitude = vehicle_command.param7;
		}
	}

	if (!landed || _armed) {
		_external_altitude = NAN;
	}

	bool baro_gnss_calibration_running = false;

	if (_selected_sensor_sub_index >= 0 && landed) {
		if (!_relative_calibration_done) {
			_relative_calibration_done = UpdateRelativeCalibrations(time_now_us);

		} else if (PX4_ISFINITE(_external_altitude)) {
			if (_data_sum_count[_selected_sensor_sub_index] > 0) {
				if (CalibrateToAltitude(_external_altitude)) {
					PX4_INFO("baro calibrated to external altitude %.1f m", (double)_external_altitude);

				} else {
					PX4_WARN("baro calibration to external altitude %.1f m failed", (double)_external_altitude);
				}

				_external_altitude = NAN;
			}

		} else if (_param_sens_bar_autocal.get() && latest_estimator_status_flags.cs_gps_hgt
			   && (!_armed || !_baro_gnss_calibration_done) && !_external_altitude_set) {
			// first calibration may complete armed, later drift is only tracked while disarmed
			baro_gnss_calibration_running = true;

			if (BaroGNSSAltitudeOffset()) {
				_baro_gnss_calibration_done = true;
			}
		}
	}

	if (!baro_gnss_calibration_running) {
		// the stability window restarts from scratch once the calibration resumes
		_t_first_gnss_sample = 0;
	}

	// Publish
	if (_param_sens_baro_rate.get() > 0) {
		int interval_us = 1e6f / _param_sens_baro_rate.get();

		for (int instance = 0; instance < MAX_SENSOR_COUNT; instance++) {
			if (updated[instance] && (_data_sum_count[instance] > 0)) {

				const hrt_abstime timestamp_sample = _timestamp_sample_sum[instance] / _data_sum_count[instance];

				if (timestamp_sample >= _last_publication_timestamp[instance] + interval_us) {

					bool publish = (time_now_us <= timestamp_sample + 1_s);

					if (publish) {
						publish = (_selected_sensor_sub_index >= 0)
							  && (instance == _selected_sensor_sub_index)
							  && (_voter.get_sensor_state(_selected_sensor_sub_index) == DataValidator::ERROR_FLAG_NO_ERROR);
					}

					if (publish) {
						const float pressure_pa = _data_sum[instance] / _data_sum_count[instance];
						const float temperature_baro = _temperature_sum[instance] / _data_sum_count[instance];
						TemperatureSource temperature_source = _calibration[instance].external() ? TemperatureSource::EXTERNAL_BARO :
										       TemperatureSource::DEFAULT_TEMP;
						float ambient_temperature = AirTemperatureUpdate(temperature_baro, temperature_source, time_now_us);

						const float pressure_sealevel_pa = _param_sens_baro_qnh.get() * 100.f;
						float altitude = getAltitudeFromPressure(pressure_pa, pressure_sealevel_pa);

						// barometric formula referenced to the takeoff pressure and outside air temperature
						if (PX4_ISFINITE(_outside_air_temperature) && (_pressure_takeoff[instance] > 0.f)) {
							const float temperature_takeoff = _outside_air_temperature - kAbsoluteNullCelsius;
							// ratio of measured pressures, the calibration offset would scale it
							const float offset = _calibration[instance].offset();
							const float pressure_ratio = (pressure_pa + offset) / (_pressure_takeoff[instance] + offset);
							const float height_above_takeoff = temperature_takeoff / kTempGradient
											   * (powf(pressure_ratio, -kTempGradient * kAirGasConstant / CONSTANTS_ONE_G) - 1.f);
							altitude = getAltitudeFromPressure(_pressure_takeoff[instance], pressure_sealevel_pa) + height_above_takeoff;

							// the same air column also gives the air density
							ambient_temperature = math::constrain(_outside_air_temperature + kTempGradient * height_above_takeoff,
											      TEMPERATURE_MIN_CELSIUS, TEMPERATURE_MAX_CELSIUS);
							temperature_source = TemperatureSource::OUTSIDE_AIR;
						}

						// calculate air density
						const float air_density = getDensityFromPressureAndTemp(pressure_pa, ambient_temperature);

						// populate vehicle_air_data with and publish
						vehicle_air_data_s out{};
						out.timestamp_sample = timestamp_sample;
						out.baro_device_id = _calibration[instance].device_id();
						out.baro_alt_meter = altitude;
						out.ambient_temperature = ambient_temperature;
						out.temperature_source = static_cast<uint8_t>(temperature_source);
						out.baro_pressure_pa = pressure_pa;
						out.rho = air_density;
						out.calibration_count = _calibration[instance].calibration_count();
						out.timestamp = hrt_absolute_time();

						_vehicle_air_data_pub.publish(out);
					}

					// epoch-advance to prevent aliasing; catch up if more than one interval behind
					_last_publication_timestamp[instance] += interval_us;

					if (timestamp_sample > _last_publication_timestamp[instance] + interval_us) {
						_last_publication_timestamp[instance] = timestamp_sample;
					}

					// reset
					_timestamp_sample_sum[instance] = 0;
					_data_sum[instance] = 0;
					_temperature_sum[instance] = 0;
					_data_sum_count[instance] = 0;
				}
			}
		}
	}

	if (!parameter_update) {
		CheckFailover(time_now_us);
	}

	UpdateStatus();

	// reschedule timeout
	ScheduleDelayed(50_ms);

	perf_end(_cycle_perf);
}

bool VehicleAirData::UpdateRelativeCalibrations(const hrt_abstime time_now_us)
{
	// delay calibration to allow all drivers to start up
	if (_calibration_t_first == 0) {
		_calibration_t_first = time_now_us;
	}

	if ((time_now_us > _calibration_t_first + 1_s) && _data_sum_count[_selected_sensor_sub_index] > 0) {
		const float pressure_primary = _data_sum[_selected_sensor_sub_index] / _data_sum_count[_selected_sensor_sub_index];

		for (int instance = 0; instance < MAX_SENSOR_COUNT; ++instance) {

			if (instance != _selected_sensor_sub_index
			    && _calibration[instance].device_id() != 0
			    && _data_sum_count[instance] > 0) {
				const float pressure_secondary = _data_sum[instance] / _data_sum_count[instance];
				const float new_offset = pressure_secondary - pressure_primary + _calibration[instance].offset();
				_calibration[instance].set_offset(new_offset);
				_calibration[instance].ParametersSave(instance);
				param_notify_changes();
			}
		}

		return true;
	}

	return false;
}

void VehicleAirData::CheckFailover(const hrt_abstime &time_now_us)
{
	// check failover and report (save failover report for a cycle where parameters didn't update)
	if (_last_failover_count != _voter.failover_count()) {
		uint32_t flags = _voter.failover_state();
		int failover_index = _voter.failover_index();

		if (flags != DataValidator::ERROR_FLAG_NO_ERROR) {
			if (failover_index >= 0 && failover_index < MAX_SENSOR_COUNT) {

				if (time_now_us > _last_error_message + 3_s) {
					mavlink_log_emergency(&_mavlink_log_pub, "%s #%i failed: %s%s%s%s%s!\t",
							      _calibration[failover_index].SensorString(),
							      failover_index,
							      ((flags & DataValidator::ERROR_FLAG_NO_DATA) ? " OFF" : ""),
							      ((flags & DataValidator::ERROR_FLAG_STALE_DATA) ? " STALE" : ""),
							      ((flags & DataValidator::ERROR_FLAG_TIMEOUT) ? " TIMEOUT" : ""),
							      ((flags & DataValidator::ERROR_FLAG_HIGH_ERRCOUNT) ? " ERR CNT" : ""),
							      ((flags & DataValidator::ERROR_FLAG_HIGH_ERRDENSITY) ? " ERR DNST" : ""));

					events::px4::enums::sensor_failover_reason_t failover_reason{};

					if (flags & DataValidator::ERROR_FLAG_NO_DATA) { failover_reason = failover_reason | events::px4::enums::sensor_failover_reason_t::no_data; }

					if (flags & DataValidator::ERROR_FLAG_STALE_DATA) { failover_reason = failover_reason | events::px4::enums::sensor_failover_reason_t::stale_data; }

					if (flags & DataValidator::ERROR_FLAG_TIMEOUT) { failover_reason = failover_reason | events::px4::enums::sensor_failover_reason_t::timeout; }

					if (flags & DataValidator::ERROR_FLAG_HIGH_ERRCOUNT) { failover_reason = failover_reason | events::px4::enums::sensor_failover_reason_t::high_error_count; }

					if (flags & DataValidator::ERROR_FLAG_HIGH_ERRDENSITY) { failover_reason = failover_reason | events::px4::enums::sensor_failover_reason_t::high_error_density; }

					/* EVENT
					 * @description
					 * Land immediately and check the system.
					 */
					events::send<uint8_t, events::px4::enums::sensor_failover_reason_t>(
						events::ID("sensor_failover_baro"), events::Log::Emergency, "Baro sensor #{1} failure: {2}", failover_index,
						failover_reason);

					_last_error_message = time_now_us;
				}

				// reduce priority of failed sensor to the minimum, without re-enabling a disabled one
				if (_priority[failover_index] > 0) {
					_priority[failover_index] = 1;
				}
			}
		}

		_last_failover_count = _voter.failover_count();
	}
}

void VehicleAirData::UpdateStatus()
{
	sensors_status_s sensors_status{};
	sensors_status.device_id_primary = (_selected_sensor_sub_index >= 0) ?
					   _calibration[_selected_sensor_sub_index].device_id() : 0;

	float mean{};
	int sensor_count = 0;
	int known_count = 0;

	for (int sensor_index = 0; sensor_index < MAX_SENSOR_COUNT; sensor_index++) {
		if (_calibration[sensor_index].device_id() != 0) {
			known_count++;

			// the mean is the reference the inconsistency is measured against, so only
			// the sensors actually eligible for use contribute to it
			if (_calibration[sensor_index].enabled()) {
				sensor_count++;
				mean += _last_data[sensor_index];
			}
		}
	}

	if (known_count == 0) {
		return;
	}

	if (sensor_count > 0) {
		mean /= sensor_count;
	}

	for (int sensor_index = 0; sensor_index < MAX_SENSOR_COUNT; sensor_index++) {
		if (_calibration[sensor_index].device_id() != 0) {

			if (sensor_count > 0) {
				const float diff = _last_data[sensor_index] - mean;
				// re-seed rather than filter when coming back from having no reference
				_sensor_diff[sensor_index] = PX4_ISFINITE(_sensor_diff[sensor_index]) ?
							     (0.95f * _sensor_diff[sensor_index] + 0.05f * diff) : diff;

			} else {
				// with nothing enabled there is no reference to measure against
				_sensor_diff[sensor_index] = NAN;
			}

			sensors_status.device_ids[sensor_index] = _calibration[sensor_index].device_id();
			sensors_status.inconsistency[sensor_index] = _sensor_diff[sensor_index];
			sensors_status.healthy[sensor_index] = (_voter.get_sensor_state(sensor_index) == DataValidator::ERROR_FLAG_NO_ERROR);
			sensors_status.priority[sensor_index] = _voter.get_sensor_priority(sensor_index);
			sensors_status.enabled[sensor_index] = _calibration[sensor_index].enabled();
			sensors_status.external[sensor_index] = _calibration[sensor_index].external();

		} else {
			sensors_status.inconsistency[sensor_index] = NAN;
		}
	}

	sensors_status.timestamp = hrt_absolute_time();
	_sensors_status_baro_pub.publish(sensors_status);
}

void VehicleAirData::PrintStatus()
{
	if (_selected_sensor_sub_index >= 0) {
		PX4_INFO_RAW("[vehicle_air_data] selected %s: %" PRIu32 " (%" PRId8 ")\n",
			     _calibration[_selected_sensor_sub_index].SensorString(),
			     _calibration[_selected_sensor_sub_index].device_id(), _selected_sensor_sub_index);
	}

	_voter.print();

	for (int i = 0; i < MAX_SENSOR_COUNT; i++) {
		if (_advertised[i]) {
			_calibration[i].PrintStatus();
		}
	}
}

bool VehicleAirData::BaroGNSSAltitudeOffset()
{
	static constexpr float kDeltaOffsetTolerance = 4.f;
	static constexpr uint64_t kLpfWindow = 2_s;
	// time constant of the baro-GNSS offset filter after the first calibration
	static constexpr uint64_t kTrackingTimeConstant = 5_s;
	// wait after a filter reset before evaluating the offset, 3 time constants = 95% settled
	static constexpr uint64_t kTrackingSettleTime = 3 * kTrackingTimeConstant;
	// recalibrate when the filtered baro-GNSS offset exceeds this
	static constexpr float kTrackingThreshold = 0.5f;

	vehicle_gnss_s vehicle_gnss;

	// no baro samples accumulated yet, leave the GNSS sample for the next run
	if ((_data_sum_count[_selected_sensor_sub_index] == 0) || !_vehicle_gnss_sub.update(&vehicle_gnss)) {
		return false;
	}

	const float pressure_sealevel = _param_sens_baro_qnh.get() * 100.0f;
	const float baro_pressure = _data_sum[_selected_sensor_sub_index] / _data_sum_count[_selected_sensor_sub_index];
	const float baro_altitude = getAltitudeFromPressure(baro_pressure, pressure_sealevel);

	const float delta_alt = baro_altitude - static_cast<float>(vehicle_gnss.receiver.altitude_msl);
	bool gnss_baro_offset_stable = false;

	if (vehicle_gnss.failed_strict_checks || _t_first_gnss_sample == 0) {
		_baro_gnss_offset_t1 = NAN;
		_calibration_t_first = 0;
		_t_first_gnss_sample = vehicle_gnss.timestamp;
		return false;
	}

	if (_calibration_t_first == 0) {
		_calibration_t_first = vehicle_gnss.timestamp;
		_delta_baro_gnss_lpf.setParameters(_calibration_t_first - _t_first_gnss_sample,
						   _baro_gnss_calibration_done ? kTrackingTimeConstant : kLpfWindow);
		_delta_baro_gnss_lpf.reset(delta_alt);

	} else {
		_delta_baro_gnss_lpf.update(delta_alt);
	}

	if (_baro_gnss_calibration_done) {
		gnss_baro_offset_stable = (vehicle_gnss.timestamp > _calibration_t_first + kTrackingSettleTime)
					  && (fabsf(_delta_baro_gnss_lpf.getState()) > kTrackingThreshold);

	} else if ((vehicle_gnss.timestamp > _calibration_t_first + kLpfWindow) && !PX4_ISFINITE(_baro_gnss_offset_t1)) {
		_baro_gnss_offset_t1 = _delta_baro_gnss_lpf.getState();

	} else if ((vehicle_gnss.timestamp > _calibration_t_first + 2 * kLpfWindow) && PX4_ISFINITE(_baro_gnss_offset_t1)) {
		if (fabsf(_delta_baro_gnss_lpf.getState() - _baro_gnss_offset_t1) > kDeltaOffsetTolerance) {
			_baro_gnss_offset_t1 = NAN;
			_calibration_t_first = 0;
			_t_first_gnss_sample = 0;

		} else {
			gnss_baro_offset_stable = true;
		}
	}

	if (!gnss_baro_offset_stable) {
		return false;
	}

	// next check starts a new window
	_t_first_gnss_sample = 0;

	return CalibrateToAltitude(baro_altitude - _delta_baro_gnss_lpf.getState());
}

bool VehicleAirData::CalibrateToAltitude(float target_altitude)
{
	const float pressure_sealevel = _param_sens_baro_qnh.get() * 100.0f;
	const float baro_pressure = _data_sum[_selected_sensor_sub_index] / _data_sum_count[_selected_sensor_sub_index];

	// Binary search
	float low = -10000.0f;
	float high = 10000.0f;
	float offset = NAN;
	static constexpr float kTolerance = 0.1f;
	static constexpr int kIterations = 100;

	for (int i = 0; i < kIterations; ++i) {
		float mid = low + (high - low) / 2.0f;
		float calibrated_altitude = getAltitudeFromPressure(baro_pressure - mid, pressure_sealevel);

		if (calibrated_altitude > target_altitude + kTolerance) {
			high = mid;

		} else if (calibrated_altitude < target_altitude - kTolerance) {
			low = mid;

		} else {
			offset = mid;
			break;
		}
	}

	if (!PX4_ISFINITE(offset)) {
		return false;
	}

	// add new offset to existing relative offsets, also of a sensor without a sample since the last publication
	for (int instance = 0; instance < MAX_SENSOR_COUNT; ++instance) {
		if (_calibration[instance].device_id() != 0) {
			_calibration[instance].set_offset(_calibration[instance].offset() + offset);
			_calibration[instance].ParametersSave(instance);
			param_notify_changes();

			// apply to samples accumulated with the old offset
			_data_sum[instance] -= offset * _data_sum_count[instance];
			_last_data[instance] -= offset;
			_pressure_takeoff[instance] -= offset;
		}
	}

	return true;
}

}; // namespace sensors
