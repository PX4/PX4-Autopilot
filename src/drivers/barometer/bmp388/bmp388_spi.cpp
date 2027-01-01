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

#include "bmp388.h"

#include <lib/drivers/device/spi.h>

#include <errno.h>
#include <string.h>

namespace Bosch_BMP388
{

class BMP388_SPI : public device::SPI
{
public:
	explicit BMP388_SPI(const I2CSPIDriverConfig &config) :
		SPI(config)
	{
	}

	// unlike I2C, an SPI read clocks out one dummy byte between the address and the data
	int read(unsigned address, void *data, unsigned count) override
	{
		if (count > kMaxReadBytes) {
			return -EINVAL;
		}

		uint8_t buf[kReadHeaderBytes + kMaxReadBytes] {};
		buf[0] = static_cast<uint8_t>(address) | kDirRead;

		const int ret = transfer(buf, buf, kReadHeaderBytes + count);

		if (ret == PX4_OK) {
			memcpy(data, &buf[kReadHeaderBytes], count);
		}

		return ret;
	}

	int write_reg(unsigned reg, uint8_t value) override
	{
		uint8_t buf[2] {static_cast<uint8_t>(reg), value};
		return transfer(buf, buf, sizeof(buf));
	}

private:
	static constexpr uint8_t kDirRead = 0x80;
	static constexpr unsigned kReadHeaderBytes = 2; // address, dummy
	static constexpr unsigned kMaxReadBytes = sizeof(calib_data); // largest burst the driver reads
};

device::Device *BMP388_SPI_interface(const I2CSPIDriverConfig &config)
{
	return new BMP388_SPI(config);
}

} // namespace Bosch_BMP388
