/****************************************************************************
 *
 *   Copyright (c) 2019-2026 PX4 Development Team. All rights reserved.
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

#include <containers/Bitset.hpp>
#include <lib/sensor_calibration/Gyroscope.hpp>
#include <lib/mathlib/math/Limits.hpp>
#include <lib/matrix/matrix/math.hpp>
#include <lib/mathlib/math/filter/AlphaFilter.hpp>
#include <lib/mathlib/math/filter/LowPassFilter2p.hpp>
#include <lib/mathlib/math/filter/NotchFilter.hpp>
#include <px4_platform_common/log.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_config.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <uORB/Publication.hpp>
#include <uORB/PublicationMulti.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/SubscriptionMultiArray.hpp>
#include <uORB/topics/esc_status.h>
#include <uORB/topics/estimator_selector_status.h>
#include <uORB/topics/estimator_sensor_bias.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/sensor_gyro.h>
#include <uORB/topics/sensor_gyro_fft.h>
#include <uORB/topics/sensor_gyro_fifo.h>
#include <uORB/topics/sensor_selection.h>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/rpm.h>

using namespace time_literals;

namespace sensors
{

class VehicleAngularVelocity : public ModuleParams, public px4::ScheduledWorkItem
{
public:
	/**
	 * @param imu_instance	-1 to filter the gyro in sensor_selection, otherwise the sensor_gyro instance to always filter,
	 *			publishing vehicle_angular_velocity as the median of all IMUs while that gyro is selected
	 */
	explicit VehicleAngularVelocity(int8_t imu_instance = -1);
	~VehicleAngularVelocity() override;

	void PrintStatus();
	bool Start();
	void Stop();

private:
	void Run() override;

	bool CalibrateAndPublish(const hrt_abstime &timestamp_sample, const matrix::Vector3f &angular_velocity_uncalibrated,
				 const matrix::Vector3f &angular_acceleration_uncalibrated);

	// replace the angular velocity and acceleration by their per-axis median with two other recent IMUs, if there are
	void ApplyImuMedian(vehicle_angular_velocity_s &angular_velocity);

	static float median3(float a, float b, float c) { return math::max(math::min(a, b), math::min(math::max(a, b), c)); }

	inline float FilterAngularVelocity(int axis, float data[], int N = 1);
	inline float FilterAngularAcceleration(int axis, float inverse_dt_s, float data[], int N = 1);

	void DisableDynamicNotchEscRpm();
	void DisableDynamicNotchFFT();
	void DisableDynamicNotchRotorRpm();
	void ParametersUpdate(bool force = false);

	void ResetFilters(const hrt_abstime &time_now_us);
	void SensorBiasUpdate(bool force = false);
	bool SensorSelectionUpdate(const hrt_abstime &time_now_us, bool force = false);
	void UpdateDynamicNotchEscRpm(const hrt_abstime &time_now_us, bool force = false);
	void UpdateDynamicNotchFFT(const hrt_abstime &time_now_us, bool force = false);
	void UpdateDynamicNotchRotorRpm(const hrt_abstime &time_now_us, bool force = false);
	bool UpdateSampleRate();

	// scaled appropriately for current sensor
	matrix::Vector3f GetResetAngularVelocity() const;
	matrix::Vector3f GetResetAngularAcceleration() const;

	static constexpr int MAX_SENSOR_COUNT = 4;

	// an IMU takes part in the median while its latest sample is at most this much older than the selected one,
	// a few sample periods at the slowest IMU publication rate
	static constexpr hrt_abstime IMU_MEDIAN_SAMPLE_TIMEOUT_US = 20'000;

	uORB::Publication<vehicle_angular_velocity_s>     _vehicle_angular_velocity_pub{ORB_ID(vehicle_angular_velocity)};
	uORB::PublicationMulti<vehicle_angular_velocity_s> _vehicle_angular_velocity_imu_pub{ORB_ID(vehicle_angular_velocity_imu)};

	uORB::SubscriptionMultiArray<vehicle_angular_velocity_s, MAX_SENSOR_COUNT> _vehicle_angular_velocity_imu_subs{ORB_ID::vehicle_angular_velocity_imu};

	uORB::Subscription _estimator_selector_status_sub{ORB_ID(estimator_selector_status)};
	uORB::SubscriptionMultiArray<estimator_sensor_bias_s> _estimator_sensor_bias_subs{ORB_ID::estimator_sensor_bias};
#if !defined(CONSTRAINED_FLASH)
	uORB::Subscription _esc_status_sub {ORB_ID(esc_status)};
	uORB::Subscription _sensor_gyro_fft_sub {ORB_ID(sensor_gyro_fft)};
	uORB::SubscriptionMultiArray<rpm_s> _rpm_sub{ORB_ID::rpm};
#endif // !CONSTRAINED_FLASH

	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};

	uORB::SubscriptionCallbackWorkItem _sensor_selection_sub{this, ORB_ID(sensor_selection)};
	uORB::SubscriptionCallbackWorkItem _sensor_sub{this, ORB_ID(sensor_gyro)};
	uORB::SubscriptionCallbackWorkItem _sensor_gyro_fifo_sub{this, ORB_ID(sensor_gyro_fifo)};

	calibration::Gyroscope _calibration{};

	matrix::Vector3f _bias{};

	matrix::Vector3f _angular_velocity{};
	matrix::Vector3f _angular_acceleration{};

	matrix::Vector3f _angular_velocity_raw_prev{};
	hrt_abstime _timestamp_sample_last{0};

	hrt_abstime _publish_interval_min_us{0};
	hrt_abstime _last_publish{0};

	float _filter_sample_rate_hz{NAN};

	// angular velocity filters
	math::LowPassFilter2p<float> _lp_filter_velocity[3] {};

	// static notch filters (IMU_GYRO_NF${i}_*), has to match num_notch_filters in imu_gyro_parameters.yaml
	static constexpr int NUM_NOTCH_FILTERS = 2;

	math::NotchFilter<float> _notch_filter_velocity[NUM_NOTCH_FILTERS][3] {};
	float _notch_filter_freq_param[NUM_NOTCH_FILTERS] {};
	float _notch_filter_bw_param[NUM_NOTCH_FILTERS] {};

#if !defined(CONSTRAINED_FLASH)

	enum DynamicNotch {
		// Power of two for bitwise comparison
		EscRpm = 1,
		FFT    = 2,
		RotorRpm = 4,
	};

	static constexpr hrt_abstime DYNAMIC_NOTCH_FITLER_TIMEOUT = 3_s;

	// ESC RPM
	static constexpr int MAX_NUM_ESCS = sizeof(esc_status_s::esc) / sizeof(esc_status_s::esc[0]);

	using NotchFilterHarmonic = math::NotchFilter<float>[3][MAX_NUM_ESCS];
	NotchFilterHarmonic *_dynamic_notch_filter_esc_rpm{nullptr};

	int _esc_rpm_harmonics{0};
	px4::Bitset<MAX_NUM_ESCS> _esc_available{};
	hrt_abstime _last_esc_rpm_notch_update[MAX_NUM_ESCS] {};

	perf_counter_t _dynamic_notch_filter_esc_rpm_disable_perf{nullptr};
	perf_counter_t _dynamic_notch_filter_esc_rpm_init_perf{nullptr};
	perf_counter_t _dynamic_notch_filter_esc_rpm_update_perf{nullptr};

	// FFT
	static constexpr int MAX_NUM_FFT_PEAKS = sizeof(sensor_gyro_fft_s::peak_frequencies_x)
			/ sizeof(sensor_gyro_fft_s::peak_frequencies_x[0]);

	math::NotchFilter<float> _dynamic_notch_filter_fft[3][MAX_NUM_FFT_PEAKS] {};

	perf_counter_t _dynamic_notch_filter_fft_disable_perf{nullptr};
	perf_counter_t _dynamic_notch_filter_fft_update_perf{nullptr};

	bool _dynamic_notch_fft_available{false};

	// Rotor RPM (dedicated tachometer, eg autorotating gyrocopter main rotor)
	static constexpr int MAX_NUM_ROTOR_RPM_SENSORS = ORB_MULTI_MAX_INSTANCES;

	using NotchFilterRotorRpmHarmonic = math::NotchFilter<float>[3][MAX_NUM_ROTOR_RPM_SENSORS];
	NotchFilterRotorRpmHarmonic *_dynamic_notch_filter_rotor_rpm{nullptr};

	int _rotor_rpm_harmonics{0};
	px4::Bitset<MAX_NUM_ROTOR_RPM_SENSORS> _rotor_rpm_available{};
	hrt_abstime _last_rotor_rpm_notch_update[MAX_NUM_ROTOR_RPM_SENSORS] {};

	perf_counter_t _dynamic_notch_filter_rotor_rpm_disable_perf{nullptr};
	perf_counter_t _dynamic_notch_filter_rotor_rpm_init_perf{nullptr};
	perf_counter_t _dynamic_notch_filter_rotor_rpm_update_perf{nullptr};

#endif // !CONSTRAINED_FLASH

	// angular acceleration filter
	AlphaFilter<float> _lp_filter_acceleration[3] {};

	const int8_t _imu_instance;

	uint32_t _selected_sensor_device_id{0};
	uint32_t _sensor_selection_gyro_device_id{0};

	uint8_t _estimator_primary_instance{0};

	bool _reset_filters{true};
	bool _fifo_available{false};
	bool _update_sample_rate{true};

	perf_counter_t _cycle_perf{perf_alloc(PC_ELAPSED, MODULE_NAME": gyro filter")};
	perf_counter_t _filter_reset_perf{perf_alloc(PC_COUNT, MODULE_NAME": gyro filter reset")};
	perf_counter_t _selection_changed_perf{perf_alloc(PC_COUNT, MODULE_NAME": gyro selection changed")};

	DEFINE_PARAMETERS(
#if !defined(CONSTRAINED_FLASH)
		(ParamInt<px4::params::IMU_GYRO_DNF_EN>) _param_imu_gyro_dnf_en,
		(ParamInt<px4::params::IMU_GYRO_DNF_HMC>) _param_imu_gyro_dnf_hmc,
		(ParamFloat<px4::params::IMU_GYRO_DNF_BW>) _param_imu_gyro_dnf_bw,
		(ParamFloat<px4::params::IMU_GYRO_DNF_MIN>) _param_imu_gyro_dnf_min,
#endif // !CONSTRAINED_FLASH
		(ParamFloat<px4::params::IMU_GYRO_CUTOFF>) _param_imu_gyro_cutoff,
		(ParamInt<px4::params::IMU_GYRO_RATEMAX>) _param_imu_gyro_ratemax,
		(ParamFloat<px4::params::IMU_DGYRO_CUTOFF>) _param_imu_dgyro_cutoff
	)
};

/*
 * Compile time parameter lookup helpers
 *
 * Instanced parameters like IMU_GYRO_NF${i}_FRQ are generated from imu_gyro_parameters.yaml and can't be listed in
 * DEFINE_PARAMETERS() by index. These helpers search the generated px4::parameters list by name at compile time to get
 * the parameter handles and allow static_asserts that the number of instances in the yaml matches NUM_NOTCH_FILTERS.
 * Nothing of this is evaluated at runtime.
 */

// returns the remainder of str after prefix, nullptr if str doesn't start with prefix
constexpr const char *skipPrefix(const char *str, const char *prefix)
{
	while (*prefix != '\0') {
		if (*str++ != *prefix++) {
			return nullptr;
		}
	}

	return str;
}

// compile time lookup of the float parameter <prefix><instance><suffix> (single digit instance), PARAM_INVALID if it doesn't exist
constexpr param_t findFloatParamInstance(const char *prefix, int instance, const char *suffix)
{
	constexpr param_t param_count = sizeof(px4::parameters) / sizeof(px4::parameters[0]);

	for (param_t handle = 0; handle < param_count; handle++) {
		const char *rest = skipPrefix(px4::parameters[handle].name, prefix);

		if ((instance >= 0) && (instance <= 9) && rest && (*rest == '0' + instance)) {
			rest = skipPrefix(rest + 1, suffix);

			if (rest && (*rest == '\0') && (px4::parameters_type[handle] == PARAM_TYPE_FLOAT)) {
				return handle;
			}
		}
	}

	return PARAM_INVALID;
}

// handles of the float parameters <prefix>0<suffix> .. <prefix>N-1<suffix>, looked up at compile time
template<int N>
struct FloatParamInstances {
	constexpr FloatParamInstances(const char *prefix, const char *suffix)
	{
		for (int i = 0; i < N; i++) {
			handle[i] = findFloatParamInstance(prefix, i, suffix);
		}
	}

	constexpr bool allFound() const
	{
		for (int i = 0; i < N; i++) {
			if (handle[i] == PARAM_INVALID) {
				return false;
			}
		}

		return true;
	}

	param_t handle[N] {};
};

} // namespace sensors
