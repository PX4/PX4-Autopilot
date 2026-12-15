/****************************************************************************
 *
 *   Copyright (c) 2022 PX4 Development Team. All rights reserved.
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

#include "../Common.hpp"

#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionMultiArray.hpp>
#include <uORB/topics/battery_status.h>
#include <uORB/topics/rtl_time_estimate.h>

class BatteryChecks : public HealthAndArmingCheckBase
{
public:
	BatteryChecks() = default;
	~BatteryChecks() = default;

	void checkAndReport(const Context &context, Report &reporter) override;

private:
	// a connected battery whose status is older has timed out
	static constexpr hrt_abstime STALE_TIMEOUT{5_s};

	void batteryCountCheck(const Context &context, Report &reporter, int num_reporting_batteries,
			       int num_connected_batteries, uint8_t &worst_warning);
	void rtlEstimateCheck(const Context &context, Report &reporter, float worst_battery_time_s);
	void unknownChargeCheck(Report &reporter, const battery_status_s &battery, int index);

	uORB::SubscriptionMultiArray<battery_status_s, battery_status_s::MAX_INSTANCES> _battery_status_subs{ORB_ID::battery_status};
	uORB::Subscription					_rtl_time_estimate_sub{ORB_ID(rtl_time_estimate)};
	bool _last_armed{false};
	bool _battery_connected_at_arming[battery_status_s::MAX_INSTANCES] {};
	int _num_batteries_at_arming{0};
	bool _num_batteries_disarmed_valid{false}; ///< _num_batteries_at_arming is from a disarmed check

	DEFINE_PARAMETERS_CUSTOM_PARENT(HealthAndArmingCheckBase,
					(ParamFloat<px4::params::COM_ARM_BAT_MIN>) _param_com_arm_bat_min,
					(ParamInt<px4::params::CBRK_SUPPLY_CHK>) _param_cbrk_supply_chk,
					(ParamInt<px4::params::SYS_HAS_NUM_BAT>) _param_sys_has_num_bat
				       )
};
