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

#include "LSM303AGR_Accel.hpp"

#include <px4_platform_common/px4_config.h>
#include <px4_platform_common/defines.h>
#include <lib/geo/geo.h> // CONSTANTS_ONE_G

// Poll a bit faster than the 400 Hz output data rate (2500 us) and drop the duplicates with the
// data ready bit, so a sample is not missed when the sensor clock runs fast or a cycle is late.
static constexpr unsigned LSM303AGR_ACCEL_SAMPLE_INTERVAL_US = 2500;
static constexpr unsigned LSM303AGR_ACCEL_TIMER_REDUCTION_US = 200;

struct register_config_t {
	uint8_t reg;
	uint8_t value;
};

// configure() writes these in order and check_registers() reads them back. CTRL_REG4_A goes
// first: it holds SPI_ENABLE, and after a chip reset nothing reads back until that is set again.
static constexpr register_config_t LSM303AGR_ACCEL_CONFIG[] {
	// Full scale, resolution and 3-wire SPI before the ODR starts, so the first sample is
	// already 12-bit HR.
	{CTRL_REG4_A, CTRL_REG4_A_VALUE},
	// ODR 400 Hz, XYZ enabled, normal/HR mode (LPen = 0) — this starts measurement.
	{CTRL_REG1_A, CTRL_REG1_A_VALUE},
};

LSM303AGR_Accel::LSM303AGR_Accel(const I2CSPIDriverConfig &config) :
	SPI(config),
	I2CSPIDriver(config),
	_px4_accel(get_device_id(), config.rotation, config.external),
	_sample_perf(perf_alloc(PC_ELAPSED, MODULE_NAME": read")),
	_bad_transfers(perf_alloc(PC_COUNT, MODULE_NAME": bad_transfer")),
	_bad_registers(perf_alloc(PC_COUNT, MODULE_NAME": bad_register")),
	_duplicates(perf_alloc(PC_COUNT, MODULE_NAME": duplicate"))
{
	// counts -> m/s^2 : 3.90 mg/LSB at ±8g HR
	const float scale = LSM303AGR_ACCEL_SENS_8G_HR_MG_PER_LSB * 1e-3f * CONSTANTS_ONE_G;
	_px4_accel.set_scale(scale);
	// Range is the 12-bit rail, not the nominal 8 g: 8 g / 3.90 mg is about 2051 counts, which
	// the shifted samples never reach, so a saturated axis would never be counted as clipping.
	_px4_accel.set_range(LSM303AGR_ACCEL_HR_FULL_SCALE_COUNTS * scale);
}

LSM303AGR_Accel::~LSM303AGR_Accel()
{
	perf_free(_sample_perf);
	perf_free(_bad_transfers);
	perf_free(_bad_registers);
	perf_free(_duplicates);
}

int LSM303AGR_Accel::init()
{
	// SPI::init() also runs probe()
	int ret = SPI::init();

	if (ret != OK) {
		DEVICE_DEBUG("SPI init failed (%i)", ret);
		return ret;
	}

	configure();

	ScheduleOnInterval(LSM303AGR_ACCEL_SAMPLE_INTERVAL_US - LSM303AGR_ACCEL_TIMER_REDUCTION_US);

	return PX4_OK;
}

int LSM303AGR_Accel::probe()
{
	// SPI reads are disabled until SPI_ENABLE in CTRL_REG4_A is set (datasheet §6.2.2).
	write_reg(CTRL_REG4_A, CTRL_REG4_A_VALUE);

	// Double read: the first transfer clears the SPI state machine, the second is trusted.
	read_reg(WHO_AM_I_A);
	const uint8_t whoami = read_reg(WHO_AM_I_A);

	if (whoami != WHOAMI_A_EXPECTED) {
		DEVICE_DEBUG("unexpected WHO_AM_I_A 0x%02x", whoami);
		return -EIO;
	}

	return OK;
}

void LSM303AGR_Accel::configure()
{
	for (const auto &cfg : LSM303AGR_ACCEL_CONFIG) {
		write_reg(cfg.reg, cfg.value);
	}
}

void LSM303AGR_Accel::check_registers()
{
	const register_config_t &cfg = LSM303AGR_ACCEL_CONFIG[_checked_next];

	// Neither configured value is 0x00 or 0xFF, so a bus that reads back all zeros or all
	// ones is caught here as well.
	if (read_reg(cfg.reg) != cfg.value) {
		// A chip reset puts CTRL_REG1_A back in power-down and clears SPI_ENABLE, which disables
		// SPI reads. Rewrite the whole configuration (CTRL_REG4_A first) and publish nothing
		// until 20 checks in a row have passed, which also covers the HR turn-on time of 7/ODR
		// (datasheet Table 14).
		perf_count(_bad_registers);
		configure();
		_register_wait = 20;
		_checked_next = 0;
		return;
	}

	_checked_next = (_checked_next + 1) % (sizeof(LSM303AGR_ACCEL_CONFIG) / sizeof(LSM303AGR_ACCEL_CONFIG[0]));
}

uint8_t LSM303AGR_Accel::read_reg(unsigned reg)
{
	uint8_t cmd[2];
	cmd[0] = reg | DIR_READ;
	cmd[1] = 0;

	transfer(cmd, cmd, sizeof(cmd));

	return cmd[1];
}

int LSM303AGR_Accel::write_reg(unsigned reg, uint8_t value)
{
	uint8_t cmd[2];
	cmd[0] = reg | DIR_WRITE;
	cmd[1] = value;

	return transfer(cmd, nullptr, sizeof(cmd));
}

void LSM303AGR_Accel::RunImpl()
{
	perf_begin(_sample_perf);

	check_registers();

	if (_register_wait != 0) {
		_register_wait--;
		perf_end(_sample_perf);
		return;
	}

	// Only sample when the chip reports new XYZ data (mirrors the mag sibling's ZYXDA gate).
	if (!(read_reg(STATUS_REG_A) & STATUS_A_ZYXDA)) {
		perf_count(_duplicates);
		perf_end(_sample_perf);
		return;
	}

	const hrt_abstime timestamp_sample = hrt_absolute_time();

	// Burst read the 6 output bytes via auto-increment: OUT_X_L_A | READ | INC = 0xE8
	uint8_t buf[7] {};
	buf[0] = OUT_X_L_A | DIR_READ | ADDR_INCREMENT;

	if (transfer(buf, buf, sizeof(buf)) != OK) {
		perf_count(_bad_transfers);
		perf_end(_sample_perf);
		return;
	}

	const int16_t x = lsm303agr_accel_counts(lsm303agr_accel_assemble(buf[1], buf[2]));
	const int16_t y = lsm303agr_accel_counts(lsm303agr_accel_assemble(buf[3], buf[4]));
	const int16_t z = lsm303agr_accel_counts(lsm303agr_accel_assemble(buf[5], buf[6]));

	// PX4Accelerometer applies the scale internally; feed it raw counts (no double-scale).
	// The accel triad as printed in the datasheet (Fig. 2) is left-handed: negate Z to
	// publish a right-handed frame, matching the magnetometer sibling's -Z normalization
	// (checked on hardware against an ICM-40609-D on the same board).
	_px4_accel.set_error_count(perf_event_count(_bad_registers) + perf_event_count(_bad_transfers));
	_px4_accel.update(timestamp_sample, x, y, -z);

	perf_end(_sample_perf);
}

void LSM303AGR_Accel::print_status()
{
	I2CSPIDriverBase::print_status();
	perf_print_counter(_sample_perf);
	perf_print_counter(_bad_transfers);
	perf_print_counter(_bad_registers);
	perf_print_counter(_duplicates);
}
