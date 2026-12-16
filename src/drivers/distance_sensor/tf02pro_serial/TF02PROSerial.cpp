/****************************************************************************
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/

/**
 * @file TF02PROSerial.cpp
 *
 * Serial (UART) driver for the Benewake TF02-Pro laser rangefinder.
 */

#include "TF02PROSerial.hpp"

#include <lib/drivers/device/Device.hpp>
#include <px4_platform_common/cli.h>
#include <px4_platform_common/getopt.h>

#include <cerrno>
#include <cinttypes>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

using namespace time_literals;

/** The sensor streams at its default 100 Hz; poll at twice that so no frame waits a full period. */
static constexpr hrt_abstime POLL_INTERVAL = 5_ms;
/** Retry interval while the port cannot be opened. */
static constexpr hrt_abstime RETRY_INTERVAL = 1_s;
/**
 * Reopen the port when no checksum-valid frame arrives for this long (30 frames at 100 Hz). Covers a
 * sensor that is unplugged or power cycled, and a port that stays silent after being opened at boot
 * while the sensor powers up.
 */
static constexpr hrt_abstime NO_FRAME_TIMEOUT = 300_ms;

ModuleBase::Descriptor TF02PROSerial::desc{task_spawn, custom_command, print_usage};

TF02PROSerial::TF02PROSerial(const char *port, uint8_t rotation) :
	ScheduledWorkItem(MODULE_NAME, px4::serial_port_to_wq(port)),
	_rangefinder(0, rotation)
{
	strncpy(_port, port, sizeof(_port) - 1);

	device::Device::DeviceId id{};
	id.devid_s.bus_type = device::Device::DeviceBusType_SERIAL;
	id.devid_s.devtype = DRV_DIST_DEVTYPE_TF02PRO;

	// Use the complete trailing port number (ttyS10 as well as ttyS1).
	size_t suffix = strlen(_port);

	while (suffix > 0 && _port[suffix - 1] >= '0' && _port[suffix - 1] <= '9') {
		--suffix;
	}

	const unsigned long bus = strtoul(&_port[suffix], nullptr, 10);

	if (bus <= 31) { // DeviceId has a five-bit bus field.
		id.devid_s.bus = bus;
	}

	_rangefinder.set_device_id(id.devid);
	_rangefinder.set_rangefinder_type(distance_sensor_s::MAV_DISTANCE_SENSOR_LASER);
	_rangefinder.set_min_distance(benewake::TF02PRO_MIN_DISTANCE_M);
	_rangefinder.set_max_distance(benewake::TF02PRO_MAX_DISTANCE_M);
	_rangefinder.set_fov(math::radians(benewake::TF02PRO_FOV_DEG));
}

TF02PROSerial::~TF02PROSerial()
{
	ScheduleClear();
	close_port();
	perf_free(_sample_perf);
	perf_free(_comms_errors);
	perf_free(_bad_frames);
	perf_free(_rejected);
	perf_free(_reopens);
}

int TF02PROSerial::open_port()
{
	_fd = ::open(_port, O_RDWR | O_NOCTTY | O_NONBLOCK);

	if (_fd < 0) {
		return -errno;
	}

	termios config{};

	if (tcgetattr(_fd, &config) != 0) {
		const int error = errno;
		close_port();
		return -error;
	}

	// Raw binary 115200 baud, 8N1, no software or hardware flow control.
	config.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON | IXOFF | IXANY | INPCK);
	config.c_oflag &= ~OPOST;
	config.c_lflag &= ~(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
	config.c_cflag &= ~(CSIZE | PARENB | PARODD | CSTOPB | CRTSCTS);
	config.c_cflag |= CS8 | CLOCAL | CREAD;
	config.c_cc[VMIN] = 0;
	config.c_cc[VTIME] = 0;

	if (cfsetispeed(&config, B115200) != 0 || cfsetospeed(&config, B115200) != 0
	    || tcsetattr(_fd, TCSANOW, &config) != 0 || tcflush(_fd, TCIFLUSH) != 0) {
		const int error = errno;
		close_port();
		return -error;
	}

	_parser.reset();
	return PX4_OK;
}

void TF02PROSerial::close_port()
{
	if (_fd >= 0) {
		::close(_fd);
		_fd = -1;
	}

	_parser.reset();
}

int TF02PROSerial::init()
{
	_last_open_attempt = hrt_absolute_time();
	const int result = open_port();

	if (result != PX4_OK) {
		PX4_ERR("cannot open %s: %d", _port, result);
		return result;
	}

	_last_frame = hrt_absolute_time();
	ScheduleOnInterval(POLL_INTERVAL);
	return PX4_OK;
}

void TF02PROSerial::collect()
{
	const hrt_abstime timestamp_sample = hrt_absolute_time();
	uint8_t buf[4 * benewake::FRAME_SIZE];
	float distance_m{0.f};
	bool have_measurement = false;

	while (true) {
		const ssize_t n = ::read(_fd, buf, sizeof(buf));

		if (n < 0) {
			if (errno != EAGAIN) { // no data available on the non-blocking port
				perf_count(_comms_errors);
				_parser.reset();
			}

			break;
		}

		if (n == 0) {
			break;
		}

		_rx_bytes += n;

		for (ssize_t i = 0; i < n; i++) {
			float distance{0.f};

			switch (_parser.parse(buf[i], distance)) {
			case benewake::Parser::Result::Measurement:
				distance_m = distance;
				have_measurement = true;
				_last_frame = timestamp_sample;
				break;

			case benewake::Parser::Result::Rejected:
				// A weak or no-target frame still shows the sensor is alive (e.g. pointing at the sky).
				perf_count(_rejected);
				_last_frame = timestamp_sample;
				break;

			case benewake::Parser::Result::BadChecksum:
				perf_count(_bad_frames);
				break;

			case benewake::Parser::Result::Incomplete:
				break;
			}
		}
	}

	if (have_measurement) {
		_rangefinder.update(timestamp_sample, distance_m);
	}
}

void TF02PROSerial::Run()
{
	if (should_exit()) {
		ScheduleClear();
		close_port();
		exit_and_cleanup(desc);
		return;
	}

	perf_begin(_sample_perf);
	const hrt_abstime now = hrt_absolute_time();

	if (_fd < 0 && now - _last_open_attempt >= RETRY_INTERVAL) {
		_last_open_attempt = now;
		const int result = open_port();

		if (result == PX4_OK) {
			_last_frame = now;
			_open_error_reported = false;

		} else {
			perf_count(_comms_errors);

			if (!_open_error_reported) {
				PX4_ERR("cannot open %s: %d, retrying", _port, result);
				_open_error_reported = true;
			}
		}
	}

	if (_fd >= 0) {
		collect();

		if (hrt_elapsed_time(&_last_frame) > NO_FRAME_TIMEOUT) {
			perf_count(_reopens);
			close_port();
			_last_open_attempt = 0; // reopen on the next cycle
		}
	}

	perf_end(_sample_perf);
}

int TF02PROSerial::print_status()
{
	PX4_INFO("port: %s, 115200 baud, 8N1 (%s)", _port, _fd >= 0 ? "open" : "reconnecting");
	PX4_INFO("rx bytes: %" PRIu64, _rx_bytes);
	perf_print_counter(_sample_perf);
	perf_print_counter(_comms_errors);
	perf_print_counter(_bad_frames);
	perf_print_counter(_rejected);
	perf_print_counter(_reopens);
	return PX4_OK;
}

int TF02PROSerial::task_spawn(int argc, char *argv[])
{
	const char *port = nullptr;
	int rotation = distance_sensor_s::ROTATION_DOWNWARD_FACING;
	int option_index = 1;
	const char *option_argument = nullptr;
	int option;

	while ((option = px4_getopt(argc, argv, "d:R:", &option_index, &option_argument)) != EOF) {
		switch (option) {
		case 'd':
			port = option_argument;
			break;

		case 'R':
			if (px4_get_parameter_value(option_argument, rotation) != 0 || rotation < 0 || rotation > 25) {
				PX4_ERR("invalid rotation");
				return PX4_ERROR;
			}

			break;

		default:
			print_usage("invalid argument");
			return PX4_ERROR;
		}
	}

	if (port == nullptr || port[0] == '\0' || strlen(port) >= PORT_NAME_SIZE || option_index != argc) {
		print_usage("specify a serial device with -d");
		return PX4_ERROR;
	}

	TF02PROSerial *instance = new TF02PROSerial(port, rotation);

	if (instance != nullptr) {
		desc.object.store(instance);
		desc.task_id = task_id_is_work_queue;

		if (instance->init() == PX4_OK) {
			return PX4_OK;
		}
	}

	delete instance;
	desc.object.store(nullptr);
	desc.task_id = -1;
	return PX4_ERROR;
}

int TF02PROSerial::custom_command(int argc, char *argv[])
{
	print_usage("unknown command");
	return PX4_ERROR;
}

int TF02PROSerial::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s", reason);
	}

	PRINT_MODULE_DESCRIPTION(R"DESCR_STR(
### Description
Serial driver for the Benewake TF02-Pro laser rangefinder (115200 baud, 8N1).
Set SENS_TF02PRO_CFG to the serial port the sensor is connected to and reboot to start automatically.

The sensor is used with its factory output settings: 100 Hz frames with the distance in cm.
The driver does not configure the sensor, so a sensor that was set to mm output must be set back to cm.
Frames weaker than strength 60, saturated frames and the 45 m no-target value are dropped.
If no valid frame arrives for 300 ms, the port is reopened.

For the I2C version of the sensor use the tf02pro driver.

### Examples
$ tf02pro_serial start -d /dev/ttyS3
$ tf02pro_serial status
$ tf02pro_serial stop
)DESCR_STR");
	PRINT_MODULE_USAGE_NAME("tf02pro_serial", "driver");
	PRINT_MODULE_USAGE_SUBCATEGORY("distance_sensor");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_PARAM_STRING('d', nullptr, "<file:dev>", "Serial device", false);
	PRINT_MODULE_USAGE_PARAM_INT('R', 25, 0, 25, "Sensor rotation - downward facing by default", true);
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
	return PX4_OK;
}

extern "C" __EXPORT int tf02pro_serial_main(int argc, char *argv[])
{
	return ModuleBase::main(TF02PROSerial::desc, argc, argv);
}
