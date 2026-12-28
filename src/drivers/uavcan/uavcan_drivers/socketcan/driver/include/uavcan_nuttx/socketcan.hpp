/****************************************************************************
 *
 *   Copyright (C) 2014 Pavel Kirienko <pavel.kirienko@gmail.com>
 *   NuttX SocketCAN port Copyright (C) 2022 NXP Semiconductors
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

#include <uavcan_nuttx/thread.hpp>
#include <uavcan_nuttx/clock.hpp>
#include <uavcan/driver/can.hpp>

#include <sys/time.h>
#include <sys/socket.h>

#include <nuttx/can.h>

namespace uavcan_socketcan
{

class CanIface : public uavcan::ICanIface
	, uavcan::Noncopyable
{
public:
	/**
	 * Controller fault confinement and error counters, from the NuttX
	 * SIOCGCANERRORS ioctl. `errors` counts bus errors the driver has seen
	 * since the interface came up and only ever grows; `tec`/`rec` are the
	 * live CAN error counters, which fall again as the bus recovers.
	 */
	struct BusErrors {
		uint8_t  state{0};
		uint8_t  tec{0};
		uint8_t  rec{0};
		uint32_t errors{0};
		uint32_t rx_overruns{0};

		static constexpr uint8_t Active  = 0;
		static constexpr uint8_t Warning = 1;
		static constexpr uint8_t Passive = 2;
		static constexpr uint8_t BusOff  = 3;
	};

private:
	// The STM32H7 driver's data-phase sample point, so both chips time CAN FD the same way
	static constexpr uint32_t DataSamplePointPercent = 75;

	// Every node switches to the data phase at its own nominal sample point, so nodes whose nominal sample points
	// differ disagree on where each data bit starts. NuttX's FlexCAN default of 80 % against ARK32's 90 % failed at
	// 4 Mbit/s data. FlexCAN at 1 Mbit/s rounds this request to 85 %, which ran 4 and 5 Mbit/s cleanly; the STM32H7
	// driver uses 87.5 %.
	static constexpr uint32_t CanFdNominalSamplePointPercent = 90;

	int               _fd{-1};
	uint32_t          _index{0};
	bool              _can_fd{false};             ///< the socket takes CAN FD frames (CAN_RAW_FD_FRAMES)
	uint32_t          _requested_data_bitrate{0}; ///< UAVCAN_FD_RATEn, 0 for classic
	uint32_t          _data_bitrate{0};           ///< data rate the controller runs, 0 while the port is classic
	uint32_t          _data_samplep{0};           ///< data-phase sample point the controller applied, percent
	uint32_t          _arbi_samplep{0};           ///< nominal sample point the controller applied, percent
	uint32_t          _fd_rx_frames{0};
	uint32_t          _fd_tx_frames{0};

	mutable BusErrors _bus_errors;
	mutable bool      _bus_errors_valid{false};

	//// Send msg structure
	struct iovec       _send_iov {};
	struct canfd_frame _send_frame {};
	struct msghdr      _send_msg {};
	struct cmsghdr     *_send_cmsg {};
	struct timeval     *_send_tv {};  /* TX deadline timestamp */
	uint8_t            _send_control[sizeof(struct cmsghdr) + sizeof(struct timeval)] {};

	//// Receive msg structure
	struct iovec       _recv_iov {};
	struct canfd_frame _recv_frame {};
	struct msghdr      _recv_msg {};
	struct cmsghdr     *_recv_cmsg {};
	uint8_t            _recv_control[sizeof(struct cmsghdr) + sizeof(struct timeval)] {};

	/* Frames sent with CanIOFlagLoopback are handed back from receive() with
	 * the time they entered a hardware mailbox. NuttX has no TX echo, so this
	 * stands in for the true transmission timestamp; the bias is the
	 * mailbox wait, bounded by one frame time when the frame wins arbitration.
	 */
	struct LoopbackItem {
		uavcan::CanFrame      frame;
		uavcan::MonotonicTime ts_mono;
		uavcan::UtcTime       ts_utc;
	};

	static constexpr unsigned LoopbackDepth = 4;
	LoopbackItem _loopback[LoopbackDepth];
	unsigned     _loopback_head{0};
	unsigned     _loopback_count{0};

	uint32_t     _frames_sent{0};

	void pushLoopback(const uavcan::CanFrame &frame);

public:
	/**
	 * Open and bind the socket for can<index>. A nonzero data_bitrate asks
	 * for CAN FD on this port, which setBitRate() then programs.
	 */
	uavcan::uint32_t socketInit(uint32_t index, uint32_t data_bitrate = 0);
	void socketClose();

	uavcan::int16_t send(const uavcan::CanFrame &frame,
			     uavcan::MonotonicTime tx_deadline,
			     uavcan::CanIOFlags flags) override;

	uavcan::int16_t receive(uavcan::CanFrame &out_frame,
				uavcan::MonotonicTime &out_ts_monotonic,
				uavcan::UtcTime &out_ts_utc,
				uavcan::CanIOFlags &out_flags) override;

	uavcan::int16_t configureFilters(const uavcan::CanFilterConfig *filter_configs,
					 uavcan::uint16_t num_configs) override;

	uavcan::uint64_t getErrorCount() const override;

#if UAVCAN_SUPPORT_CANFD
	bool isCanFd() const override { return _data_bitrate != 0; }
#endif
	uavcan::uint32_t getDataBitRate() const { return _data_bitrate; }
	uavcan::uint32_t getDataSamplePoint() const { return _data_samplep; }
	uavcan::uint32_t getFdRxFrames() const { return _fd_rx_frames; }
	uavcan::uint32_t getFdTxFrames() const { return _fd_tx_frames; }

	/**
	 * The NuttX driver works out the bit timing, and setBitRate() falls back
	 * to classic when it refuses a rate, so only the ordering is checked here.
	 */
	static int checkDataBitRate(uavcan::uint32_t bitrate, uavcan::uint32_t data_bitrate)
	{
		return (data_bitrate >= bitrate) ? 0 : -1;
	}

	uavcan::uint16_t getNumFilters() const override;

	int getFD();

	bool hasLoopbackPending() const { return _loopback_count > 0; }

	/// Frames NuttX has taken into a mailbox
	uint32_t framesSent() const { return _frames_sent; }


	/**
	 * Read the counters from the driver into the cache. NuttX descriptor
	 * tables are per task group, so this must run on the uavcan work queue
	 * that owns the socket; getErrorCount() does that every status period.
	 * Returns 0 on success, -1 if the ioctl is unavailable on this build.
	 */
	int pollErrors() const;

	/**
	 * Last polled counters, readable from any task (`uavcan status` runs in
	 * the nsh task). Returns false until the first successful poll.
	 */
	bool lastErrors(BusErrors &out) const
	{
		out = _bus_errors;
		return _bus_errors_valid;
	}

	static const char *busStateName(uint8_t state);

	/**
	 * Program the controller's nominal bit rate if it differs from what is
	 * running, and on a CAN FD port the data rate too. A data rate the
	 * controller refuses leaves the port classic.
	 * Returns 0 on success or when the ioctl is unavailable,
	 * negative if the controller rejected the rate.
	 */
	int setBitRate(uint32_t bitrate);
};

/**
 * This class implements CAN driver interface for libuavcan.
 * No configuration needed other than CAN baudrate.
 */
class CanDriver
	: public uavcan::ICanDriver
	, uavcan::Noncopyable
{
	BusEvent update_event_;
	CanIface if_[UAVCAN_SOCKETCAN_NUM_IFACES];
	struct pollfd pfds[UAVCAN_SOCKETCAN_NUM_IFACES];

public:
	CanDriver() : update_event_(*this)
	{}

	uavcan::int32_t initIface(uint32_t index, uint32_t data_bitrate = 0)
	{
		if (index > (UAVCAN_SOCKETCAN_NUM_IFACES - 1)) {
			return -1;
		}

		return if_[index].socketInit(index, data_bitrate);
	}

	void closeIfaces()
	{
		for (int i = 0; i < UAVCAN_SOCKETCAN_NUM_IFACES; i++) {
			if_[i].socketClose();
			pfds[i].fd = -1;
		}
	}

	/**
	 * Attempts to detect bit rate of the CAN bus.
	 * This function may block for up to X seconds, where X is the number of bit rates to try.
	 * This function is NOT guaranteed to reset the CAN controller upon return.
	 * @return On success: detected bit rate, in bits per second.
	 *         On failure: zero.
	 */
	static uavcan::uint32_t detectBitRate(void (*idle_callback)() = nullptr);

	/**
	 * Returns negative value if the requested baudrate can't be used.
	 * Returns zero if OK.
	 */
	int init(uavcan::uint32_t bitrate);

	/**
	 * Returns the number of times the RX queue was overrun.
	 */
	uavcan::uint32_t getRxQueueOverflowCount() const;

	/**
	 * Whether the controller is currently in bus off state.
	 * Note that the driver recovers the CAN controller from the bus off state automatically!
	 * Therefore, this method serves only monitoring purposes and is not necessary to use.
	 */
	bool isInBusOffState() const;

	uavcan::int16_t select(uavcan::CanSelectMasks &inout_masks,
			       const uavcan::CanFrame * (&)[uavcan::MaxCanIfaces],
			       uavcan::MonotonicTime blocking_deadline) override;

	uavcan::ICanIface *getIface(uavcan::uint8_t iface_index) override;

	uavcan::uint8_t getNumIfaces() const override;

	BusEvent &updateEvent() { return update_event_; }
};


template <unsigned RxQueueCapacity = 128>
class CanInitHelper
{
	//CanRxItem queue_storage_[UAVCAN_KINETIS_NUM_IFACES][RxQueueCapacity];

public:
	enum { BitRateAutoDetect = 0 };

	CanDriver driver;

	CanInitHelper(uint32_t unused = 0x7) :
		driver()
	{
	}

	/**
	 * This overload simply configures the provided bitrate.
	 * Auto bit rate detection will not be performed.
	 * Bitrate value must be positive.
	 * @return  Negative value on error; non-negative on success. Refer to constants Err*.
	 */
	int init(uavcan::uint32_t bitrate)
	{
		for (int i = 0; i < UAVCAN_SOCKETCAN_NUM_IFACES; i++) {
			driver.initIface(i);
		}

		return driver.init(bitrate);
	}

	/**
	 * Same, with a CAN FD data bit rate per interface; 0 keeps that interface classic.
	 */
	int init(uavcan::uint32_t bitrate, const uavcan::uint32_t (&data_bitrates)[UAVCAN_SOCKETCAN_NUM_IFACES])
	{
		for (int i = 0; i < UAVCAN_SOCKETCAN_NUM_IFACES; i++) {
			driver.initIface(i, data_bitrates[i]);
		}

		return driver.init(bitrate);
	}

	/**
	 * This function can either initialize the driver at a fixed bit rate, or it can perform
	 * automatic bit rate detection. For theory please refer to the CiA application note #801.
	 *
	  * @param bitrate     Fixed bit rate or zero. Zero invokes the bit rate detection process.
	 *                          If auto detection was used, the function will update the argument
	 *                          with established bit rate. In case of an error the value will be undefined.
	 *
	 * @return                  Negative value on error; non-negative on success. Refer to constants Err*.
	 */

	int init(uavcan::uint32_t &bitrate = 1000000)
	{
		if (bitrate > 0) {
			return driver.init(bitrate);
		}

		return -1;
	}

	/**
	 * Use this value for listening delay during automatic bit rate detection.
	 */
	static uavcan::MonotonicDuration getRecommendedListeningDelay()
	{
		return uavcan::MonotonicDuration::fromMSec(1050);
	}
};

}
