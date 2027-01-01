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


#pragma once

#include <pthread.h>

#include <drivers/drv_hrt.h>
#include <lib/perf/perf_counter.h>
#include <px4_platform_common/atomic.h>
#include <px4_platform_common/Serial.hpp>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/topics/rtcm_data.h>

#include "correction_framer.h"

namespace gnss
{

// A protocol's bit in a set of accepted protocols
constexpr uint8_t protocol_bit(CorrectionProtocol protocol) { return 1u << static_cast<uint8_t>(protocol); }

// Writes corrections to a receiver as they are published, from the serial port's work queue. A driver's reader thread
// blocks on the UART between epochs, so injecting from it would hold corrections back by up to one output interval.
//
// The injector attaches to the driver's Serial without changing the receiver's UART configuration.
// It attaches and detaches on the work queue because NuttX descriptors belong to a task group.
// Linux SPI receivers use a separate file descriptor instead.
//
// Chunks are reassembled into frames. Where TX space is available, a frame waits until the buffer can hold all of it.
// Otherwise the write determines whether it can be sent.
// Further chunks wait in the uORB queue while the framer is full.
class CorrectionInjector : public px4::ScheduledWorkItem
{
public:
	enum class Interface : uint8_t {
		UART,
		SPI, // Linux only
	};

	// The one stream a receiver takes. An RTK engine works against one reference station, so a rover offered a fixed
	// base beside its moving base can settle on the fixed base and lose the heading. The fixed-base corrections go to
	// the moving base instead, whose absolute fix the rover inherits (u-blox UBX-19009093 figure 2). A receiver that
	// takes neither, such as a rover wired to its moving base, never starts the injector.
	enum class Stream : uint8_t {
		Corrections,	// Fixed-base corrections, rtcm_corrections: every receiver but a moving-base rover
		MovingBaseline,	// A moving base's stream, rtcm_moving_baseline: its rover, when the baseline comes through PX4
	};

	struct Config {
		uint32_t own_device_id{0};	// Chunks this device published are never written back
		Stream stream{Stream::Corrections};
		// protocol_bit()s the receiver accepts; frames of any other protocol are dropped
		uint8_t protocols{protocol_bit(CorrectionProtocol::Rtcm3)};
		// The port's baudrate, fixed while injecting; paces retries while the TX buffer is full. 0 if unknown.
		uint32_t baudrate{0};
	};

	// name labels the work item; port selects its work queue. The driver's uart must outlive the injector.
	CorrectionInjector(const char *name, const char *port, device::Serial &uart, Interface interface = Interface::UART);
	~CorrectionInjector() override;

	// Injects only between start() and stop(): outside them the owner configures the receiver on the same port.
	// Call stop() from the owner thread before destruction to request port closure on the work queue.
	void start(const Config &config);
	void stop();

	// rtcm_corrections instance in use, -1 for none
	int8_t selected_instance() const { return _selected_instance.load(); }
	// Frames written per second over the last window. Owner thread only.
	float injection_rate_hz();
	void print_status() const;

private:
	void Run() override;
	bool next_chunk(rtcm_data_s &chunk);
	bool select_corrections_instance(rtcm_data_s &chunk);
	void add_chunk(const rtcm_data_s &chunk);
	bool inject_frames();
	bool port_is_open() const;
	bool open_port();
	void close_port();
	ssize_t write_frame(const uint8_t *frame, size_t frame_len);
	ssize_t tx_space_available() const;
	uint32_t drain_time_us(size_t bytes) const;

	char _port[32] {};
	const Interface _interface;
	device::Serial &_uart;

	pthread_mutex_t _mutex = PTHREAD_MUTEX_INITIALIZER;
	// Guarded by _mutex
	bool _active{false};
#if defined(__PX4_LINUX)
	int _spi_fd {-1};
#endif
	bool _write_error_reported {false};
	Config _config{};
	hrt_abstime _last_chunk_time{0};
	CorrectionFramer _framer;

	px4::atomic<int8_t> _selected_instance{-1};

	// Owner thread only
	hrt_abstime _rate_window_start{0};
	uint64_t _rate_window_count{0};
	float _injection_rate_hz{0.f};

	uORB::SubscriptionCallbackWorkItem _moving_baseline_sub{this, ORB_ID(rtcm_moving_baseline)};
	uORB::SubscriptionCallbackWorkItem _corrections_sub[rtcm_data_s::MAX_INSTANCES] {
		{this, ORB_ID(rtcm_corrections), 0},
		{this, ORB_ID(rtcm_corrections), 1},
		{this, ORB_ID(rtcm_corrections), 2},
		{this, ORB_ID(rtcm_corrections), 3},
	};

	perf_counter_t _injected{perf_alloc(PC_COUNT, "gnss_injector: frames")};
	perf_counter_t _tx_buffer_full{perf_alloc(PC_COUNT, "gnss_injector: tx buf full")};
	perf_counter_t _framer_full{perf_alloc(PC_COUNT, "gnss_injector: framer full")};
	uint32_t _chunks_lost{0};	// Run() writes, print_status() reads
	perf_counter_t _unsupported{perf_alloc(PC_COUNT, "gnss_injector: unsupported protocol")};
	perf_counter_t _short_write{perf_alloc(PC_COUNT, "gnss_injector: short write")};
};

} // namespace gnss
