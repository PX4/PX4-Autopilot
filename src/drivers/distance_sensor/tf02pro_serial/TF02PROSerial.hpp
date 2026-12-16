/****************************************************************************
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/

/**
 * @file TF02PROSerial.hpp
 *
 * Serial (UART) driver for the Benewake TF02-Pro laser rangefinder.
 */

#pragma once

#include <drivers/drv_hrt.h>
#include <lib/benewake/benewake_parser.h>
#include <lib/drivers/rangefinder/PX4Rangefinder.hpp>
#include <lib/perf/perf_counter.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>

class TF02PROSerial : public ModuleBase, public px4::ScheduledWorkItem
{
public:
	static Descriptor desc;

	TF02PROSerial(const char *port, uint8_t rotation);
	~TF02PROSerial() override;

	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);
	int print_status() override;
	int init();

private:
	static constexpr size_t PORT_NAME_SIZE = 64;

	void Run() override;
	int open_port();
	void close_port();
	void collect();

	PX4Rangefinder _rangefinder;
	benewake::Parser _parser{benewake::TF02PRO_LIMITS};

	char _port[PORT_NAME_SIZE] {};
	int _fd{-1};

	hrt_abstime _last_open_attempt{0};
	hrt_abstime _last_frame{0};    ///< last frame with a valid checksum, accepted or rejected
	bool _open_error_reported{false};
	uint64_t _rx_bytes{0};

	perf_counter_t _sample_perf{perf_alloc(PC_ELAPSED, MODULE_NAME ": read")};
	perf_counter_t _comms_errors{perf_alloc(PC_COUNT, MODULE_NAME ": com_err")};
	perf_counter_t _bad_frames{perf_alloc(PC_COUNT, MODULE_NAME ": bad_frame")};
	perf_counter_t _rejected{perf_alloc(PC_COUNT, MODULE_NAME ": rejected")};
	perf_counter_t _reopens{perf_alloc(PC_COUNT, MODULE_NAME ": reopen")};
};
