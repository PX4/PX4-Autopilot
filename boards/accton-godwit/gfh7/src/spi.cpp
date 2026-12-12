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

#include <px4_arch/spi_hw_description.h>
#include <drivers/drv_sensor.h>
#include <drivers/imu/st/lsm6dsv/ST_LSM6DSV_Registers.hpp>
#include <nuttx/spi/spi.h>
#include <unistd.h>

constexpr px4_spi_bus_t px4_spi_buses[SPI_BUS_MAX_BUS_ITEMS] = {
	initSPIBus(SPI::Bus::SPI1, {
		initSPIDevice(DRV_OSD_DEVTYPE_ATXXXX, SPI::CS{GPIO::PortA, GPIO::Pin4}),
	}),
	initSPIBus(SPI::Bus::SPI2, {
		initSPIDevice(DRV_IMU_DEVTYPE_ST_LSM6DSV, SPI::CS{GPIO::PortB, GPIO::Pin9},
		SPI::DRDY{GPIO::PortD, GPIO::Pin11}),
	}),
	initSPIBus(SPI::Bus::SPI4, {
		// The ICM-42688-P footprint can hold the pin-compatible LSM6DSK320X instead.
		// Both parts signal data ready on INT1 (pin 4).
		initSPIDevice(DRV_IMU_DEVTYPE_ICM42688P, SPI::CS{GPIO::PortE, GPIO::Pin4},
		SPI::DRDY{GPIO::PortD, GPIO::Pin10}),
		initSPIDevice(DRV_IMU_DEVTYPE_ST_LSM6DSV, SPI::CS{GPIO::PortE, GPIO::Pin4},
		SPI::DRDY{GPIO::PortD, GPIO::Pin10}),
	}),
};

static constexpr bool unused = validateSPIConfig(px4_spi_buses);

/*
 * Returns true if an ST LSM6DSV-family part answers on the SPI4 IMU footprint.
 *
 * The check only reads the ST WHO_AM_I register (0x0F), so it writes nothing to
 * either part. Called from board_app_initialize() after stm32_spiinitialize().
 */
extern "C" __EXPORT bool board_spi4_imu_is_st(void)
{
	struct spi_dev_s *spi = px4_spibus_initialize(4);

	if (spi == nullptr) {
		return false;
	}

	const uint32_t devid = PX4_SPIDEV_ID(PX4_SPI_DEVICE_ID, DRV_IMU_DEVTYPE_ST_LSM6DSV);
	bool is_st = false;

	SPI_LOCK(spi, true);
	SPI_SETFREQUENCY(spi, 1000000);
	SPI_SETMODE(spi, SPIDEV_MODE3);
	SPI_SETBITS(spi, 8);

	// Like the lsm6dsv probe, retry: the first transfer after power-up can return
	// garbage while the ST interface latches onto SPI.
	for (int attempt = 0; attempt < 10 && !is_st; attempt++) {
		uint8_t buf[2] {static_cast<uint8_t>(static_cast<uint8_t>(ST_LSM6DSV::Register::WHO_AM_I) | ST_LSM6DSV::DIR_READ), 0};

		SPI_SELECT(spi, devid, true);
		SPI_EXCHANGE(spi, buf, buf, sizeof(buf));
		SPI_SELECT(spi, devid, false);

		is_st = (buf[1] == ST_LSM6DSV::WHO_AM_I_ID)
			|| (buf[1] == ST_LSM6DSV::WHO_AM_I_DSK320X)
			|| (buf[1] == ST_LSM6DSV::WHO_AM_I_HIGHG);

		if (!is_st) {
			usleep(1000);
		}
	}

	SPI_LOCK(spi, false);

	return is_st;
}
