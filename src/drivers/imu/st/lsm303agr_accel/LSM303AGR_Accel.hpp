/****************************************************************************
 *
 *   Copyright (c) 2026 Pixon Technologies Corporation. All rights reserved.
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
 * @file LSM303AGR_Accel.hpp
 * Driver for the accelerometer half (CS_XL) of the ST LSM303AGR connected via SPI.
 * The magnetometer half lives in src/drivers/magnetometer/lsm303agr/ and is a
 * separate SPI slave (CS_MAG); this driver mirrors its hand-rolled register I/O.
 */

#pragma once

#include "LSM303AGR_Accel_registers.hpp"

#include <drivers/drv_hrt.h>
#include <drivers/device/spi.h>
#include <lib/perf/perf_counter.h>
#include <px4_platform_common/i2c_spi_buses.h>
#include <lib/drivers/accelerometer/PX4Accelerometer.hpp>

class LSM303AGR_Accel : public device::SPI, public I2CSPIDriver<LSM303AGR_Accel>
{
public:
	LSM303AGR_Accel(const I2CSPIDriverConfig &config);
	~LSM303AGR_Accel() override;

	static void print_usage();

	int init() override;

	void print_status() override;

	void RunImpl();

private:
	int probe() override;

	void configure();
	void check_registers();

	uint8_t read_reg(unsigned reg) override;
	int     write_reg(unsigned reg, uint8_t value) override;

	PX4Accelerometer _px4_accel;

	perf_counter_t _sample_perf;
	perf_counter_t _bad_transfers;
	perf_counter_t _bad_registers;
	perf_counter_t _duplicates;

	uint8_t _checked_next{0};
	uint8_t _register_wait{20}; // checks that must pass before the first sample is published
};
