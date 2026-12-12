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

#include <cmath>
#include <memory>

#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>

#include "mavlink_main.h"

// Capture the stream's outgoing payload without starting a MAVLink transport.
static mavlink_efi_status_t sent_efi_status{};
static bool efi_status_sent = false;

static void capture_efi_status(const mavlink_efi_status_t *msg)
{
	sent_efi_status = *msg;
	efi_status_sent = true;
}

#define mavlink_msg_efi_status_send_struct(channel, msg) capture_efi_status(msg)
#include "streams/EFI_STATUS.hpp"
#undef mavlink_msg_efi_status_send_struct

// The Kelvin to Celsius offset is not exact in float, so compare within a small tolerance.
static constexpr float kTemperatureToleranceCelsius = 1e-3f;

class MavlinkEfiStatusTemperatureTest : public ::testing::Test
{
protected:
	bool send(float intake_manifold_kelvin, float cylinder_head_kelvin, float exhaust_gas_kelvin)
	{
		internal_combustion_engine_status_s status{};
		status.timestamp = hrt_absolute_time();
		status.intake_manifold_temperature = intake_manifold_kelvin;
		status.cylinder_head_temperature = cylinder_head_kelvin;
		status.exhaust_gas_temperature = exhaust_gas_kelvin;

		efi_status_sent = false;
		return _efi_status_pub.publish(status) && _stream->request_message() && efi_status_sent;
	}

	uORB::Publication<internal_combustion_engine_status_s> _efi_status_pub{ORB_ID(internal_combustion_engine_status)};
	std::unique_ptr<MavlinkStream> _stream{MavlinkStreamEfiStatus::new_instance(nullptr)};
};

TEST_F(MavlinkEfiStatusTemperatureTest, TemperaturesAreSentInCelsius)
{
	// A different temperature per field, rotated, so that a swapped field also fails.
	ASSERT_TRUE(send(273.f, 373.f, 600.f));
	EXPECT_NEAR(sent_efi_status.intake_manifold_temperature, -0.15f, kTemperatureToleranceCelsius);
	EXPECT_NEAR(sent_efi_status.cylinder_head_temperature, 99.85f, kTemperatureToleranceCelsius);
	EXPECT_NEAR(sent_efi_status.exhaust_gas_temperature, 326.85f, kTemperatureToleranceCelsius);

	ASSERT_TRUE(send(600.f, 273.f, 373.f));
	EXPECT_NEAR(sent_efi_status.intake_manifold_temperature, 326.85f, kTemperatureToleranceCelsius);
	EXPECT_NEAR(sent_efi_status.cylinder_head_temperature, -0.15f, kTemperatureToleranceCelsius);
	EXPECT_NEAR(sent_efi_status.exhaust_gas_temperature, 99.85f, kTemperatureToleranceCelsius);

	ASSERT_TRUE(send(373.f, 600.f, 273.f));
	EXPECT_NEAR(sent_efi_status.intake_manifold_temperature, 99.85f, kTemperatureToleranceCelsius);
	EXPECT_NEAR(sent_efi_status.cylinder_head_temperature, 326.85f, kTemperatureToleranceCelsius);
	EXPECT_NEAR(sent_efi_status.exhaust_gas_temperature, -0.15f, kTemperatureToleranceCelsius);
}

TEST_F(MavlinkEfiStatusTemperatureTest, UnknownTemperaturesStayNan)
{
	ASSERT_TRUE(send(NAN, NAN, NAN));
	EXPECT_TRUE(std::isnan(sent_efi_status.intake_manifold_temperature));
	EXPECT_TRUE(std::isnan(sent_efi_status.cylinder_head_temperature));
	EXPECT_TRUE(std::isnan(sent_efi_status.exhaust_gas_temperature));
}
