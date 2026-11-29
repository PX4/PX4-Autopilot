/****************************************************************************
 *
 *   Copyright (c) 2023 PX4 Development Team. All rights reserved.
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

#include "TF02PRO.hpp"
#include "TF02PRO_UART.hpp"

#include <px4_platform_common/getopt.h>
#include <px4_platform_common/module.h>

#include <string.h>

namespace tf02pro
{

TF02PRO_UART *g_dev_uart{nullptr};

static bool has_arg(int argc, char *argv[], const char *arg)
{
	for (int i = 1; i < argc; i++) {
		if (!strcmp(argv[i], arg)) {
			return true;
		}
	}

	return false;
}

static int uart_start(const char *port, uint8_t rotation)
{
	if (g_dev_uart != nullptr) {
		PX4_ERR("already started");
		return PX4_ERROR;
	}

	g_dev_uart = new TF02PRO_UART(port, rotation);

	if (g_dev_uart == nullptr) {
		PX4_ERR("alloc failed");
		return PX4_ERROR;
	}

	if (g_dev_uart->init() != PX4_OK) {
		delete g_dev_uart;
		g_dev_uart = nullptr;
		return PX4_ERROR;
	}

	return PX4_OK;
}

static int uart_stop()
{
	if (g_dev_uart == nullptr) {
		PX4_ERR("not running");
		return PX4_ERROR;
	}

	delete g_dev_uart;
	g_dev_uart = nullptr;
	return PX4_OK;
}

static int uart_status()
{
	if (g_dev_uart == nullptr) {
		PX4_ERR("not running");
		return PX4_ERROR;
	}

	g_dev_uart->print_info();
	return PX4_OK;
}

static int uart_main(int argc, char *argv[])
{
	uint8_t rotation = distance_sensor_s::ROTATION_DOWNWARD_FACING;
	const char *device_path = nullptr;
	int myoptind = 1;
	const char *myoptarg = nullptr;
	int ch;

	while ((ch = px4_getopt(argc, argv, "R:d:", &myoptind, &myoptarg)) != EOF) {
		switch (ch) {
		case 'R':
			rotation = (uint8_t)atoi(myoptarg);
			break;

		case 'd':
			device_path = myoptarg;
			break;

		default:
			TF02PRO::print_usage();
			return PX4_ERROR;
		}
	}

	if (myoptind >= argc) {
		TF02PRO::print_usage();
		return PX4_ERROR;
	}

	const char *verb = argv[myoptind];

	if (!strcmp(verb, "start")) {
		if (device_path == nullptr) {
			PX4_ERR("serial device required: -d <device>");
			return PX4_ERROR;
		}

		return uart_start(device_path, rotation);

	} else if (!strcmp(verb, "stop")) {
		return uart_stop();

	} else if (!strcmp(verb, "status")) {
		return uart_status();
	}

	TF02PRO::print_usage();
	return PX4_ERROR;
}

} // namespace tf02pro

void
TF02PRO::print_usage()
{
	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description

Driver for the Benewake TF02 Pro laser rangefinder, on I2C or on a serial port.

I2C is started by the SENS_EN_TF02PRO parameter. The serial port is selected with the SENS_TF02PRO_CFG
parameter; with a serial port the sensor is set to 250 Hz output.

### Examples

Start the driver on an I2C bus
$ tf02pro start -X
Start the driver on a serial device
$ tf02pro start -d /dev/ttyS3
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("tf02pro", "driver");
	PRINT_MODULE_USAGE_SUBCATEGORY("distance_sensor");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_PARAMS_I2C_SPI_DRIVER(true, false);
	PRINT_MODULE_USAGE_PARAMS_I2C_ADDRESS(0x10);
	PRINT_MODULE_USAGE_PARAM_STRING('d', nullptr, "<file:dev>", "Serial device (instead of I2C)", true);
	PRINT_MODULE_USAGE_PARAM_INT('R', 25, 0, 25, "Sensor rotation - downward facing by default", true);
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
}

extern "C" __EXPORT int tf02pro_main(int argc, char *argv[])
{
	// A serial instance is selected by -d, and can be stopped or queried without it.
	if (tf02pro::has_arg(argc, argv, "-d") ||
	    (tf02pro::g_dev_uart != nullptr && (tf02pro::has_arg(argc, argv, "stop") || tf02pro::has_arg(argc, argv, "status")))) {
		return tf02pro::uart_main(argc, argv);
	}

	int ch;
	using ThisDriver = TF02PRO;
	BusCLIArguments cli{true, false};
	cli.rotation = (Rotation)distance_sensor_s::ROTATION_DOWNWARD_FACING;
	cli.default_i2c_frequency = 400000;  // Fast speed (400Khz)
	cli.i2c_address = TF02PRO_BASEADDR;

	while ((ch = cli.getOpt(argc, argv, "R:")) != EOF) {
		switch (ch) {
		case 'R':
			cli.rotation = (Rotation)atoi(cli.optArg());
			break;
		}
	}

	const char *verb = cli.optArg();

	if (!verb) {
		ThisDriver::print_usage();
		return -1;
	}

	BusInstanceIterator iterator(MODULE_NAME, cli, DRV_DIST_DEVTYPE_TF02PRO);

	return ThisDriver::module_main(verb, cli, iterator);
}
