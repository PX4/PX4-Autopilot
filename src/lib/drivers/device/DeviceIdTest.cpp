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

/**
 * @file DeviceIdTest.cpp
 *
 * Calibration parameters and logs refer to a sensor by its id, so the number must not depend on the compiler.
 */

#include "Device.hpp"

#include <gtest/gtest.h>

using device::Device;

TEST(DeviceIdTest, ReadsAnIdInUse)
{
	// GIVEN: the id of the accelerometer in SihImu.cpp
	Device::DeviceId id;
	id.devid = 1310988;

	// THEN: it has the fields that are written next to it there
	EXPECT_EQ(id.devid_s.bus_type, Device::DeviceBusType_SIMULATION);
	EXPECT_EQ(id.devid_s.bus, 1);
	EXPECT_EQ(id.devid_s.address, 1);
	EXPECT_EQ(id.devid_s.devtype, DRV_IMU_DEVTYPE_SIM);
}

TEST(DeviceIdTest, HasEveryFieldAtItsPlace)
{
	for (uint32_t bus_type = Device::DeviceBusType_UNKNOWN; bus_type <= Device::DeviceBusType_MAVLINK; bus_type++) {
		for (uint32_t bus : {0, 1, 31}) {
			for (uint32_t address : {0, 1, 0x76, 0xff}) {
				for (uint32_t devtype : {0, 1, 0x60, 0xff}) {
					// WHEN: a driver describes its device
					Device::DeviceId id;
					id.devid_s.bus_type = static_cast<Device::DeviceBusType>(bus_type);
					id.devid_s.bus = bus;
					id.devid_s.address = address;
					id.devid_s.devtype = devtype;

					// THEN: the fields follow each other from the lowest bit on, and no value changes its sign
					EXPECT_EQ(id.devid, bus_type | bus << 3 | address << 8 | devtype << 16);
					EXPECT_EQ(id.devid_s.bus_type, bus_type);
				}
			}
		}
	}
}
