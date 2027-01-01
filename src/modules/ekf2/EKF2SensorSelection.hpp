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

#include <px4_platform_common/px4_config.h>
#include <drivers/drv_hrt.h>
#include <lib/mathlib/mathlib.h>
#include <uORB/topics/sensors_status_imu.h>
#if defined(CONFIG_EKF2_MAGNETOMETER)
#include <uORB/topics/sensors_status.h>
#endif // CONFIG_EKF2_MAGNETOMETER

namespace ekf2
{

using namespace time_literals;

static constexpr hrt_abstime kSensorStatusTimeout = 1_s;
static constexpr hrt_abstime kImuSampleTimeout = 500_ms;
static constexpr hrt_abstime kMagSampleTimeout = 1_s;
static constexpr hrt_abstime kImuStartupWaitTimeout = 500_ms;

inline bool isFresh(hrt_abstime now, hrt_abstime timestamp, hrt_abstime timeout)
{
	return (timestamp != 0) && (now <= timestamp + timeout);
}

template<size_t N>
inline int findDeviceSlot(const uint32_t (&ids)[N], uint32_t device_id)
{
	if (device_id == 0) {
		return -1;
	}

	for (size_t i = 0; i < N; ++i) {
		if (ids[i] == device_id) {
			return static_cast<int>(i);
		}
	}

	return -1;
}

inline uint8_t imuPriority(const sensors_status_imu_s &status, hrt_abstime now,
			   uint32_t accel_device_id, uint32_t gyro_device_id)
{
	if (!isFresh(now, status.timestamp, kSensorStatusTimeout)) {
		return 0;
	}

	const int ai = findDeviceSlot(status.accel_device_ids, accel_device_id);
	const int gi = findDeviceSlot(status.gyro_device_ids, gyro_device_id);

	return ((ai >= 0) && (gi >= 0)) ? math::min(status.accel_priority[ai], status.gyro_priority[gi]) : 0;
}

inline bool imuStatusFaulty(const sensors_status_imu_s &status, hrt_abstime now,
			    uint32_t accel_device_id, uint32_t gyro_device_id)
{
	if (!isFresh(now, status.timestamp, kSensorStatusTimeout)) {
		return false;
	}

	const int ai = findDeviceSlot(status.accel_device_ids, accel_device_id);
	const int gi = findDeviceSlot(status.gyro_device_ids, gyro_device_id);

	return ((ai >= 0) && (status.accel_health[ai] == sensors_status_imu_s::HEALTH_FAULTY))
	       || ((gi >= 0) && (status.gyro_health[gi] == sensors_status_imu_s::HEALTH_FAULTY));
}

inline bool imuSampleUsable(const sensors_status_imu_s &status, hrt_abstime now, hrt_abstime sample_timestamp,
			    uint32_t accel_device_id, uint32_t gyro_device_id, uint8_t &priority)
{
	priority = 0;

	if ((accel_device_id == 0) || (gyro_device_id == 0) || !isFresh(now, sample_timestamp, kImuSampleTimeout)) {
		return false;
	}

	priority = imuPriority(status, now, accel_device_id, gyro_device_id);
	return true;
}

template<size_t MaxImus>
inline bool waitingForImuPriorityStatus(const sensors_status_imu_s &status, hrt_abstime now,
					const uint32_t (&available_accel_ids)[MaxImus],
					hrt_abstime elapsed)
{
	if (elapsed >= kImuStartupWaitTimeout) {
		return false;
	}

	if (!isFresh(now, status.timestamp, kSensorStatusTimeout)) {
		return true;
	}

	bool has_status_imu = false;

	for (uint32_t id : status.accel_device_ids) {
		if (id == 0) {
			continue;
		}

		has_status_imu = true;

		if (findDeviceSlot(available_accel_ids, id) < 0) {
			return true;
		}
	}

	if (!has_status_imu) {
		return true;
	}

	for (uint32_t id : available_accel_ids) {
		if ((id != 0) && (findDeviceSlot(status.accel_device_ids, id) < 0)) {
			return true;
		}
	}

	return false;
}

#if defined(CONFIG_EKF2_MAGNETOMETER)
inline uint8_t magPriority(const sensors_status_s &status, hrt_abstime now, uint32_t device_id)
{
	if (!isFresh(now, status.timestamp, kSensorStatusTimeout)) {
		return 0;
	}

	const int i = findDeviceSlot(status.device_ids, device_id);
	return ((i >= 0) && status.enabled[i]) ? status.priority[i] : 0;
}

inline bool magStatusHealthy(const sensors_status_s &status, hrt_abstime now, uint32_t device_id)
{
	if (!isFresh(now, status.timestamp, kSensorStatusTimeout)) {
		return true;
	}

	const int i = findDeviceSlot(status.device_ids, device_id);
	return (i < 0) || status.healthy[i];
}

inline bool magSampleUsable(const sensors_status_s &status, hrt_abstime now, hrt_abstime sample_timestamp,
			    uint32_t device_id, uint8_t &priority)
{
	priority = 0;

	if ((device_id == 0) || !isFresh(now, sample_timestamp, kMagSampleTimeout)) {
		return false;
	}

	if (!isFresh(now, status.timestamp, kSensorStatusTimeout)) {
		return true;
	}

	const int i = findDeviceSlot(status.device_ids, device_id);

	if (i >= 0) {
		if (!status.enabled[i] || (status.priority[i] == 0)) {
			return false;
		}

		priority = status.priority[i];
	}

	return true;
}

template<size_t MaxMags>
inline bool waitingForMagPriorityStatus(const sensors_status_s &status, hrt_abstime now,
					const uint32_t (&available_mag_ids)[MaxMags],
					bool has_mag_driver, hrt_abstime elapsed)
{
	if (!has_mag_driver || (elapsed >= kImuStartupWaitTimeout)) {
		return false;
	}

	if (!isFresh(now, status.timestamp, kSensorStatusTimeout)) {
		return true;
	}

	for (size_t i = 0; i < sizeof(status.device_ids) / sizeof(status.device_ids[0]); ++i) {
		if ((status.device_ids[i] != 0) && status.enabled[i] && (status.priority[i] > 0)
		    && (findDeviceSlot(available_mag_ids, status.device_ids[i]) < 0)) {
			return true;
		}
	}

	return false;
}
#endif // CONFIG_EKF2_MAGNETOMETER

template<size_t MaxSlots>
inline uint8_t selectTopSlots(unsigned available_mask, unsigned committed_mask,
			      const uint8_t (&priorities)[MaxSlots], uint8_t limit,
			      uint8_t (&selected)[MaxSlots])
{
	uint8_t committed_count = 0;

	for (uint8_t i = 0; i < MaxSlots; ++i) {
		committed_count += ((committed_mask & (1u << i)) != 0) ? 1 : 0;
	}

	uint8_t count = 0;
	unsigned picked = 0;
	const uint8_t new_budget = (limit > committed_count) ? (limit - committed_count) : 0;
	uint8_t new_used = 0;

	while (count < limit) {
		int best = -1;

		for (uint8_t i = 0; i < MaxSlots; ++i) {
			const unsigned bit = 1u << i;

			if (((available_mask & bit) == 0) || ((picked & bit) != 0)) {
				continue;
			}

			if (((committed_mask & bit) == 0) && (new_used >= new_budget)) {
				continue;
			}

			if ((best < 0) || (priorities[i] > priorities[best])) {
				best = i;
			}
		}

		if (best < 0) {
			break;
		}

		const unsigned bit = 1u << best;
		picked |= bit;
		new_used += ((committed_mask & bit) == 0) ? 1 : 0;
		selected[count++] = static_cast<uint8_t>(best);
	}

	return count;
}

struct MultiPair {
	uint8_t imu{0};
	uint8_t mag{0};
};

template<size_t MaxPairs>
struct MultiPairPlan {
	MultiPair pairs[MaxPairs] {};
	uint8_t count{0};
};

template<size_t MaxImus, size_t MaxMags, size_t MaxInstances>
inline MultiPairPlan<MaxInstances> planMultiPairs(
	const bool (&created)[MaxImus][MaxMags],
	unsigned available_imus, unsigned available_mags,
	const uint8_t (&imu_priorities)[MaxImus], const uint8_t (&mag_priorities)[MaxMags],
	int32_t imu_limit, int32_t mag_limit, int max_instances)
{
	MultiPairPlan<MaxInstances> plan{};
	unsigned allocated_count = 0;
	unsigned committed_imus = 0;
	unsigned committed_mags = 0;

	for (uint8_t imu = 0; imu < MaxImus; ++imu) {
		for (uint8_t mag = 0; mag < MaxMags; ++mag) {
			if (created[imu][mag]) {
				++allocated_count;
				committed_imus |= 1u << imu;
				committed_mags |= 1u << mag;
			}
		}
	}

	if ((available_imus == 0) || (imu_limit <= 0) || (mag_limit <= 0)
	    || (max_instances <= 0) || (allocated_count >= static_cast<unsigned>(max_instances))) {
		return plan;
	}

	const uint8_t remaining_cap = static_cast<uint8_t>(
					      math::min(static_cast<unsigned>(max_instances) - allocated_count,
							      static_cast<unsigned>(MaxInstances)));

	uint8_t imus[MaxImus] {};
	const uint8_t imu_count = selectTopSlots(available_imus, committed_imus, imu_priorities,
				  static_cast<uint8_t>(math::min(imu_limit, static_cast<int32_t>(MaxImus))), imus);

	if (imu_count == 0) {
		return plan;
	}

	uint8_t mags[MaxMags] {};
	uint8_t mag_count = 0;

	if (mag_limit <= 1) {
		mags[0] = 0;
		mag_count = 1;

	} else if (available_mags != 0) {
		mag_count = selectTopSlots(available_mags, committed_mags, mag_priorities,
					   static_cast<uint8_t>(math::min(mag_limit, static_cast<int32_t>(MaxMags))), mags);

	} else if ((committed_mags & ~1u) == 0) {
		mags[0] = 0;
		mag_count = 1;
	}

	if (mag_count == 0) {
		return plan;
	}

	bool planned[MaxImus][MaxMags] {};
	const auto add_pair = [&](uint8_t imu, uint8_t mag) {
		if ((plan.count < remaining_cap) && !created[imu][mag] && !planned[imu][mag]) {
			planned[imu][mag] = true;
			plan.pairs[plan.count++] = MultiPair{imu, mag};
		}
	};

	// Cover every selected active IMU once before adding second magnetometers to an already-covered IMU.
	for (uint8_t ii = 0; ii < imu_count; ++ii) {
		if ((committed_imus & (1u << imus[ii])) == 0) {
			add_pair(imus[ii], mags[0]);
		}
	}

	for (uint8_t mi = 0; mi < mag_count; ++mi) {
		for (uint8_t ii = 0; ii < imu_count; ++ii) {
			add_pair(imus[ii], mags[mi]);
		}
	}

	return plan;
}

} // namespace ekf2
