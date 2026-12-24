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
 * @file rgbled_is31fl3193.cpp
 *
 * Driver for the RGB LED controller (IS31FL3193) connected via I2C.
 *
 * Register numbers and bit fields are from the IS31FL3193 datasheet, Rev. D,
 * 03/28/2024. The part is close to but not compatible with the IS31FL3195:
 * different address, different register map, and no read support at all.
 */

#include <drivers/device/i2c.h>
#include <lib/led/led.h>
#include <px4_platform_common/getopt.h>
#include <px4_platform_common/i2c_spi_buses.h>
#include <px4_platform_common/module.h>

// Table 1: address bits A7:A3 are 11010, A2:A1 follow the AD pin and A0 is the
// R/W bit. With AD tied to GND the 7 bit address is 0x68.
#define ADDR				0x68	// I2C address of IS31FL3193

#define SHUTDOWN			0x00	// table 3
#define   SHUTDOWN_SSD_NORMAL		0x00	// D0 = 0, leave software shutdown
#define   SHUTDOWN_SSD_SHUTDOWN		0x01	// D0 = 1, the power on default
#define   SHUTDOWN_EN_ALL		(1 << 5)	// D5 = 1, enable all channels

#define LED_MODE			0x02	// table 5
#define   LED_MODE_PWM_CONTROL		0x00	// D5 = 0, PWM instead of one shot

#define CURRENT_SETTING			0x03	// table 6
#define   CURRENT_SETTING_5MA		(0x2 << 2)	// D4:D2 = 010, the lowest step

#define PWM_OUT1			0x04	// table 7, 0x04..0x06 auto increment

#define DATA_UPDATE			0x07	// latches 0x04..0x06 and 0x1d
#define   DATA_UPDATE_KEY		0x00

#define LED_CONTROL			0x1d	// table 11
#define   LED_CONTROL_OUT_ALL		0x07	// D2:D0 = OUT3:OUT1, all on

#define NUM_OUTPUTS			3

class RGBLED_IS31FL3193: public device::I2C, public I2CSPIDriver<RGBLED_IS31FL3193>
{
public:
	RGBLED_IS31FL3193(const I2CSPIDriverConfig &config);
	virtual ~RGBLED_IS31FL3193() = default;

	static void print_usage();

	int		init() override;
	int		probe() override;

	void			RunImpl();

private:
	int			write_reg(uint8_t reg, uint8_t value);
	int			send_led_enable(bool enable);
	int			send_led_rgb();

	float			_brightness{1.0f};

	uint8_t			_r{0};
	uint8_t			_g{0};
	uint8_t			_b{0};
	bool			_leds_enabled{false};

	LedController		_led_controller;

	// index of the OUTn channel (0 = OUT1) that drives each colour
	uint8_t			_red_output{0};
	uint8_t			_green_output{1};
	uint8_t			_blue_output{2};
};

RGBLED_IS31FL3193::RGBLED_IS31FL3193(const I2CSPIDriverConfig &config) :
	I2C(config),
	I2CSPIDriver(config)
{
	int ordering = config.custom1;
	// ordering is in RGB order, the same as rgbled_is31fl3195
	//
	//    Hundreds is Red,
	//    Tens is green
	//    Ones is Blue
	//
	//  123 drives R from OUT1, G from OUT2 and B from OUT3
	//  231 drives R from OUT2, G from OUT3 and B from OUT1

	// Process ordering in lsd to msd order.(BGR)
	uint8_t *color[] = {&_blue_output, &_green_output, &_red_output };

	unsigned int s = 0;

	for (unsigned int i = 0; i < arraySize(color); i++) {
		s = (ordering % 10) - 1;

		if (s < NUM_OUTPUTS) {
			*color[i] = s;
		}

		ordering /= 10;
	}
}

int RGBLED_IS31FL3193::init()
{
	int ret = I2C::init();

	if (ret != OK) {
		return ret;
	}

	// probe() already put the part in shutdown, clear the PWM registers
	send_led_rgb();

	// kick off work queue
	ScheduleNow();

	return OK;
}

int RGBLED_IS31FL3193::probe()
{
	_retries = 1;

	// The part only supports write operations, so there is no identification
	// register to read back: a read is answered with a NAK. Write the shutdown
	// register instead. A part that is there acknowledges, one that is not turns
	// the transfer into an error. The value is the power on default, so the LED
	// is off until the first colour is set. This cannot tell the part from another
	// device at 0x68, so start the driver only on a bus known to have one.
	return write_reg(SHUTDOWN, SHUTDOWN_SSD_SHUTDOWN);
}

void RGBLED_IS31FL3193::RunImpl()
{
	LedControlData led_control_data;

	if (_led_controller.update(led_control_data) == 1) {
		switch (led_control_data.leds[0].color) {
		case led_control_s::COLOR_RED:
			_r = 255; _g = 0; _b = 0;
			send_led_enable(true);
			break;

		case led_control_s::COLOR_GREEN:
			_r = 0; _g = 255; _b = 0;
			send_led_enable(true);
			break;

		case led_control_s::COLOR_BLUE:
			_r = 0; _g = 0; _b = 255;
			send_led_enable(true);
			break;

		case led_control_s::COLOR_AMBER: //make it the same as yellow
		case led_control_s::COLOR_YELLOW:
			_r = 255; _g = 255; _b = 0;
			send_led_enable(true);
			break;

		case led_control_s::COLOR_PURPLE:
			_r = 255; _g = 0; _b = 255;
			send_led_enable(true);
			break;

		case led_control_s::COLOR_CYAN:
			_r = 0; _g = 255; _b = 255;
			send_led_enable(true);
			break;

		case led_control_s::COLOR_WHITE:
			_r = 255; _g = 255; _b = 255;
			send_led_enable(true);
			break;

		default: // led_control_s::COLOR_OFF
			_r = 0; _g = 0; _b = 0;
			send_led_enable(false);
			break;
		}

		_brightness = (float)led_control_data.leds[0].brightness / 255.f;

		send_led_rgb();
	}

	// re-queue ourselves to run again later
	ScheduleDelayed(_led_controller.maximum_update_interval());
}

int RGBLED_IS31FL3193::write_reg(uint8_t reg, uint8_t value)
{
	const uint8_t cmd[2] = {reg, value};

	return transfer(cmd, sizeof(cmd), nullptr, 0);
}

// Send ENABLE flag to LED driver
int RGBLED_IS31FL3193::send_led_enable(bool enable)
{
	if (_leds_enabled == enable) {
		return OK;
	}

	const uint8_t shutdown = enable ? (SHUTDOWN_EN_ALL | SHUTDOWN_SSD_NORMAL) : SHUTDOWN_SSD_SHUTDOWN;

	// LED_CONTROL only takes effect after the DATA_UPDATE write that ends the list
	const uint8_t init[][2] = {
		{ SHUTDOWN, shutdown },
		{ LED_MODE, LED_MODE_PWM_CONTROL },
		{ CURRENT_SETTING, CURRENT_SETTING_5MA },
		{ LED_CONTROL, LED_CONTROL_OUT_ALL },
		{ DATA_UPDATE, DATA_UPDATE_KEY },
	};

	for (unsigned i = 0; i < arraySize(init); i++) {
		const int ret = write_reg(init[i][0], init[i][1]);

		if (ret < 0) {
			return ret;
		}
	}

	// Only now, so that a failed write is tried again on the next update
	_leds_enabled = enable;

	return OK;
}

// Send RGB PWM settings to LED driver according to current color and brightness
int RGBLED_IS31FL3193::send_led_rgb()
{
	// One auto incrementing write covers OUT1..OUT3, then DATA_UPDATE latches it
	uint8_t pwm[1 + NUM_OUTPUTS] = {PWM_OUT1};
	pwm[1 + _red_output]   = static_cast<uint8_t>(_r * _brightness);
	pwm[1 + _green_output] = static_cast<uint8_t>(_g * _brightness);
	pwm[1 + _blue_output]  = static_cast<uint8_t>(_b * _brightness);

	int ret = transfer(pwm, sizeof(pwm), nullptr, 0);

	if (ret < 0) {
		return ret;
	}

	return write_reg(DATA_UPDATE, DATA_UPDATE_KEY);
}

void RGBLED_IS31FL3193::print_usage()
{
	PRINT_MODULE_USAGE_NAME("rgbled_is31fl3193", "driver");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_PARAMS_I2C_SPI_DRIVER(true, false);
	PRINT_MODULE_USAGE_PARAMS_I2C_ADDRESS(ADDR);
	PRINT_MODULE_USAGE_PARAM_INT('o', 123, 123, 321, "RGB PWM Assignment", true);

	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
}

extern "C" __EXPORT int rgbled_is31fl3193_main(int argc, char *argv[])
{
	int ch;
	using ThisDriver = RGBLED_IS31FL3193;
	BusCLIArguments cli{true, false};
	cli.default_i2c_frequency = 100000;
	cli.i2c_address = ADDR;
	cli.custom1 = 123;

	while ((ch = cli.getOpt(argc, argv, "o:")) != EOF) {
		switch (ch) {
		case 'o':
			cli.custom1 = atoi(cli.optArg());
			break;
		}
	}

	const char *verb = cli.optArg();

	if (!verb) {
		ThisDriver::print_usage();
		return -1;
	}

	BusInstanceIterator iterator(MODULE_NAME, cli, DRV_LED_DEVTYPE_RGBLED_IS31FL3193);

	return ThisDriver::module_main(verb, cli, iterator);
}
