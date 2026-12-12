/****************************************************************************
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/

/**
 * @file TF02PRO_UART.cpp
 *
 * Serial (UART) driver for the Benewake TF02-Pro laser rangefinder.
 */

#include "TF02PRO_UART.hpp"

#include <errno.h>
#include <inttypes.h>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <sys/ioctl.h>

#include <lib/drivers/device/Device.hpp>

static constexpr float TF02PRO_UART_MIN_DISTANCE = 0.10f;
static constexpr float TF02PRO_UART_MAX_DISTANCE = 35.00f;

TF02PRO_UART::TF02PRO_UART(const char *port, uint8_t rotation) :
	ScheduledWorkItem(MODULE_NAME, px4::serial_port_to_wq(port)),
	_px4_rangefinder(0, rotation)
{
	strncpy(_port, port, sizeof(_port) - 1);
	_port[sizeof(_port) - 1] = '\0';

	device::Device::DeviceId device_id{};
	device_id.devid_s.devtype = DRV_DIST_DEVTYPE_TF02PRO;
	device_id.devid_s.bus_type = device::Device::DeviceBusType_SERIAL;

	const uint8_t bus_num = atoi(&_port[strlen(_port) - 1]); // "/dev/ttySx"

	if (bus_num < 10) {
		device_id.devid_s.bus = bus_num;
	}

	_px4_rangefinder.set_device_id(device_id.devid);
	_px4_rangefinder.set_rangefinder_type(distance_sensor_s::MAV_DISTANCE_SENSOR_LASER);
	_px4_rangefinder.set_min_distance(TF02PRO_UART_MIN_DISTANCE);
	_px4_rangefinder.set_max_distance(TF02PRO_UART_MAX_DISTANCE);
	_px4_rangefinder.set_fov(math::radians(3.0f));
}

TF02PRO_UART::~TF02PRO_UART()
{
	ScheduleClear();
	close_port();

	perf_free(_comms_errors);
	perf_free(_bad_frames);
	perf_free(_rejected);
	perf_free(_reopens);
	perf_free(_sample_perf);
}

int TF02PRO_UART::configure_port()
{
	termios uart_config{};

	if (tcgetattr(_fd, &uart_config) < 0) {
		PX4_ERR("tcgetattr failed (%d)", errno);
		return PX4_ERROR;
	}

	// 115200 8N1, raw mode, no flow control
	uart_config.c_cflag |= (CLOCAL | CREAD);
	uart_config.c_cflag &= ~(CSIZE | PARENB | CSTOPB | CRTSCTS);
	uart_config.c_cflag |= CS8;
	uart_config.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON);
	uart_config.c_lflag &= ~(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
	uart_config.c_oflag &= ~(OPOST | ONLCR);
	uart_config.c_cc[VMIN] = 1;
	uart_config.c_cc[VTIME] = 1;

	if (cfsetispeed(&uart_config, B115200) < 0 || cfsetospeed(&uart_config, B115200) < 0) {
		PX4_ERR("setting baud rate failed");
		return PX4_ERROR;
	}

	if (tcsetattr(_fd, TCSANOW, &uart_config) < 0) {
		PX4_ERR("tcsetattr failed (%d)", errno);
		return PX4_ERROR;
	}

	return PX4_OK;
}

int TF02PRO_UART::configure_sensor()
{
	// Output in cm and at the requested frame rate. Neither is saved to the
	// sensor's flash, so the sensor's stored configuration is not worn out and
	// the driver does not depend on how the sensor was configured before.
	uint8_t frame[tf02pro::FRAME_SIZE] {};

	const uint8_t unit_cm[] {0x01};
	unsigned len = tf02pro::make_command(0x05, unit_cm, sizeof(unit_cm), frame);
	int ret = (::write(_fd, frame, len) == static_cast<ssize_t>(len)) ? PX4_OK : PX4_ERROR;

	const uint8_t rate[] {static_cast<uint8_t>(kFrameRateHz & 0xFF), static_cast<uint8_t>(kFrameRateHz >> 8)};
	len = tf02pro::make_command(0x03, rate, sizeof(rate), frame);

	if (::write(_fd, frame, len) != static_cast<ssize_t>(len)) {
		ret = PX4_ERROR;
	}

	tcdrain(_fd);
	return ret;
}

int TF02PRO_UART::open_port()
{
	_fd = ::open(_port, O_RDWR | O_NOCTTY);

	if (_fd < 0) {
		PX4_ERR("open %s failed (%d)", _port, errno);
		return PX4_ERROR;
	}

	if (configure_port() != PX4_OK) {
		close_port();
		return PX4_ERROR;
	}

	if (configure_sensor() != PX4_OK) {
		// The sensor streams at its stored settings (default 100 Hz), so keep going.
		PX4_WARN("could not configure sensor, using its stored settings");
	}

	_parser.reset();
	return PX4_OK;
}

void TF02PRO_UART::close_port()
{
	if (_fd >= 0) {
		::close(_fd);
		_fd = -1;
	}
}

int TF02PRO_UART::init()
{
	if (open_port() != PX4_OK) {
		return PX4_ERROR;
	}

	_last_rx_time = hrt_absolute_time();
	ScheduleOnInterval(kPollInterval);
	return PX4_OK;
}

int TF02PRO_UART::collect()
{
	int bytes_available = 0;
	::ioctl(_fd, FIONREAD, reinterpret_cast<unsigned long>(&bytes_available));

	if (bytes_available <= 0) {
		return -EAGAIN;
	}

	const hrt_abstime timestamp_sample = hrt_absolute_time();
	tf02pro::Measurement latest{};
	bool have_measurement = false;
	uint8_t buf[2 * tf02pro::FRAME_SIZE];

	while (bytes_available > 0) {
		const ssize_t n = ::read(_fd, buf, sizeof(buf));

		if (n < 0) {
			perf_count(_comms_errors);
			tcflush(_fd, TCIFLUSH);
			_parser.reset();
			return -errno;
		}

		if (n > 0) {
			_last_rx_time = hrt_absolute_time();
			_rx_bytes += n;
		}

		for (ssize_t i = 0; i < n; i++) {
			tf02pro::Measurement m;

			switch (_parser.parse(buf[i], m)) {
			case tf02pro::Parser::Result::Measurement:
				latest = m;
				have_measurement = true;
				break;

			case tf02pro::Parser::Result::BadChecksum:
				perf_count(_bad_frames);
				break;

			case tf02pro::Parser::Result::Rejected:
				perf_count(_rejected);
				break;

			default:
				break;
			}
		}

		bytes_available -= n;

		if (n == 0) {
			break;
		}
	}

	if (!have_measurement) {
		return -EAGAIN;
	}

	_px4_rangefinder.update(timestamp_sample, latest.distance_m);
	return PX4_OK;
}

void TF02PRO_UART::Run()
{
	perf_begin(_sample_perf);

	if (_fd >= 0) {
		collect();
	}

	perf_end(_sample_perf);

	if (hrt_elapsed_time(&_last_rx_time) > kNoDataTimeout) {
		perf_count(_reopens);
		close_port();
		open_port();
		_last_rx_time = hrt_absolute_time();
	}
}

void TF02PRO_UART::print_info()
{
	printf("Using port '%s'\n", _port);
	perf_print_counter(_sample_perf);
	perf_print_counter(_comms_errors);
	perf_print_counter(_bad_frames);
	perf_print_counter(_rejected);
	perf_print_counter(_reopens);
	printf("rx bytes: %" PRIu64 "\n", _rx_bytes);
}
