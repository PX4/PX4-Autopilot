/****************************************************************************
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/

/**
 * @file TF02PRO_UART.hpp
 *
 * Serial (UART) driver for the Benewake TF02-Pro laser rangefinder.
 */

#pragma once

#include <drivers/drv_hrt.h>
#include <lib/drivers/rangefinder/PX4Rangefinder.hpp>
#include <lib/perf/perf_counter.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/px4_config.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <uORB/topics/distance_sensor.h>

#include "tf02pro_parser.h"

#define TF02PRO_UART_DEFAULT_PORT "/dev/ttyS3"

using namespace time_literals;

class TF02PRO_UART : public px4::ScheduledWorkItem
{
public:
	TF02PRO_UART(const char *port, uint8_t rotation = distance_sensor_s::ROTATION_DOWNWARD_FACING);
	~TF02PRO_UART() override;

	int init();
	void print_info();

private:
	void Run() override;
	int collect();
	int open_port();
	void close_port();
	int configure_port();
	int configure_sensor();

	PX4Rangefinder _px4_rangefinder;
	tf02pro::Parser _parser;

	char _port[20] {};
	int _fd{-1};
	hrt_abstime _last_rx_time{0};

	uint64_t _rx_bytes{0};

	/** Output rate requested from the sensor. Not stored in sensor flash. */
	static constexpr uint16_t kFrameRateHz{250};
	/** Poll faster than the frame period (4 ms) so no frame waits for the next cycle. */
	static constexpr hrt_abstime kPollInterval{3_ms};
	/**
	 * Reopen the port and resend the configuration when no byte arrives for this long. Covers a
	 * sensor that is still powering up when the port is opened at boot (the UART can stay silent
	 * until reopened) and a sensor that power cycles on its own and reverts to its stored settings.
	 */
	static constexpr hrt_abstime kNoDataTimeout{300_ms};

	perf_counter_t _comms_errors{perf_alloc(PC_COUNT, MODULE_NAME": com_err")};
	perf_counter_t _bad_frames{perf_alloc(PC_COUNT, MODULE_NAME": bad_frame")};
	perf_counter_t _rejected{perf_alloc(PC_COUNT, MODULE_NAME": rejected")};
	perf_counter_t _reopens{perf_alloc(PC_COUNT, MODULE_NAME": reopen")};
	perf_counter_t _sample_perf{perf_alloc(PC_ELAPSED, MODULE_NAME": read")};
};
