/****************************************************************************
 *
 *   Copyright (c) 2024 PX4 Development Team. All rights reserved.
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
 * @file spi.cpp
 *
  * BOTWING-H743 SPI bus configuration
 * STM32H743VIT6
 *
 *   SPI1 - IMU1 ICM42688P (PA4 CS)   SCK=PA5  MISO=PA6  MOSI=PA7
 *   SPI2 - OSD AT7456E    (PB12 CS)  SCK=PB13 MISO=PB14 MOSI=PB15
 *   SPI3 - Flash W25N     (PC15 CS)  SCK=PB3  MISO=PB4  MOSI=PB5
 *   SPI4 - IMU2 ICM42605  (PC13 CS)  SCK=PE2  MISO=PE5  MOSI=PE6
 */

#include <px4_arch/spi_hw_description.h>
#include <drivers/drv_sensor.h>
#include <nuttx/spi/spi.h>

constexpr px4_spi_bus_t px4_spi_buses[SPI_BUS_MAX_BUS_ITEMS] = {

    // SPI1 - IMU1
    initSPIBus(SPI::Bus::SPI1, {
        initSPIDevice(DRV_IMU_DEVTYPE_ICM42688P, SPI::CS{GPIO::PortA, GPIO::Pin4}),
    }),

    // SPI2 - OSD
    initSPIBus(SPI::Bus::SPI2, {
        initSPIDevice(DRV_OSD_DEVTYPE_ATXXXX, SPI::CS{GPIO::PortB, GPIO::Pin12}),
    }),

    // SPI3 - Flash W25N (see note)
    initSPIBus(SPI::Bus::SPI3, {
        initSPIDevice(SPIDEV_FLASH(0), SPI::CS{GPIO::PortC, GPIO::Pin15}),
    }),

    // SPI4 - IMU2
    initSPIBus(SPI::Bus::SPI4, {
        initSPIDevice(DRV_IMU_DEVTYPE_ICM42605, SPI::CS{GPIO::PortC, GPIO::Pin13}),
    }),
};

static constexpr bool unused = validateSPIConfig(px4_spi_buses);

#ifdef CONFIG_SPI_CALLBACK
#include <nuttx/spi/spi.h>

int stm32_spi1register(struct spi_dev_s *dev, spi_mediachange_t callback, void *arg)
{
	return OK;
}
int stm32_spi2register(struct spi_dev_s *dev, spi_mediachange_t callback, void *arg)
{
	return OK;
}
int stm32_spi3register(struct spi_dev_s *dev, spi_mediachange_t callback, void *arg)
{
	return OK;
}

int stm32_spi4register(struct spi_dev_s *dev, spi_mediachange_t callback, void *arg)
{
	return OK;
}
#endif
