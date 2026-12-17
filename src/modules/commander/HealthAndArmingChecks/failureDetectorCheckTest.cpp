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

#include <gtest/gtest.h>

#include "checks/failureDetectorCheck.hpp"

#include <drivers/drv_hrt.h>
#include <uORB/Publication.hpp>

// to run: make tests TESTFILTER=failureDetectorCheck

/* EVENT
 * @skip-file
 */

struct FailureDetectorCheckCase {
	const char *name;
	bool failure_detector_status_s::*failure;
	int32_t term_mask_bit;
};

class FailureDetectorCheckTest : public ::testing::TestWithParam<FailureDetectorCheckCase>
{
public:
	void SetUp() override
	{
		param_control_autosave(false);
		param_reset(param_handle(px4::params::FD_TERM_MASK));
	}

	void TearDown() override { param_reset(param_handle(px4::params::FD_TERM_MASK)); }

	static void setTermMask(int32_t term_mask) { param_set(param_handle(px4::params::FD_TERM_MASK), &term_mask); }

	// Report the case's failure with the current FD_TERM_MASK
	failsafe_flags_s runCheck()
	{
		FailureDetectorChecks check; // reads the parameter on construction

		failure_detector_status_s status{};
		status.*(GetParam().failure) = true;
		status.timestamp = hrt_absolute_time();
		_failure_detector_status_pub.publish(status);

		vehicle_status_s vehicle_status{};
		Context context{vehicle_status};
		failsafe_flags_s failsafe_flags{};
		Report reporter{failsafe_flags, 0};
		check.checkAndReport(context, reporter);
		return failsafe_flags;
	}

	uORB::Publication<failure_detector_status_s> _failure_detector_status_pub{ORB_ID(failure_detector_status)};
};

TEST_P(FailureDetectorCheckTest, NotCriticalByDefault)
{
	const failsafe_flags_s flags = runCheck();
	EXPECT_TRUE(flags.fd_failure);
	EXPECT_FALSE(flags.fd_critical_failure);
}

TEST_P(FailureDetectorCheckTest, SelectedCheckIsCritical)
{
	setTermMask(GetParam().term_mask_bit);
	const failsafe_flags_s flags = runCheck();
	EXPECT_TRUE(flags.fd_failure);
	EXPECT_TRUE(flags.fd_critical_failure);
}

TEST_P(FailureDetectorCheckTest, UnselectedCheckIsNotCritical)
{
	setTermMask(~GetParam().term_mask_bit);
	const failsafe_flags_s flags = runCheck();
	EXPECT_TRUE(flags.fd_failure);
	EXPECT_FALSE(flags.fd_critical_failure);
}

INSTANTIATE_TEST_SUITE_P(Checks, FailureDetectorCheckTest, ::testing::Values(
				 FailureDetectorCheckCase{"Tilt", &failure_detector_status_s::fd_tilt, 1 << 0},
				 FailureDetectorCheckCase{"Rate", &failure_detector_status_s::fd_rate, 1 << 1},
				 FailureDetectorCheckCase{"AltitudeLoss", &failure_detector_status_s::fd_alt, 1 << 2},
				 FailureDetectorCheckCase{"ExternalAts", &failure_detector_status_s::fd_ext, 1 << 3}),
[](const ::testing::TestParamInfo<FailureDetectorCheckCase> &test_info) { return std::string(test_info.param.name); });
