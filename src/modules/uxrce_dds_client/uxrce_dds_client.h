/****************************************************************************
 *
 *   Copyright (c) 2022-2023 PX4 Development Team. All rights reserved.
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

#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>

#include <src/modules/uxrce_dds_client/dds_topics.h>

#include <uORB/topics/message_format_request.h>
#include <uORB/topics/message_format_response.h>
#include <uORB/Subscription.hpp>

#include <lib/timesync/Timesync.hpp>

#include <lib/perf/perf_counter.h>
#include <systemlib/system_time_source.h>

// The NuttX UDP MTU is taken from ETH_UDP_MSS(), which NuttX only defines with Ethernet
#if defined(CONFIG_NET_ETHERNET) || defined(__PX4_POSIX)
# define UXRCE_DDS_CLIENT_UDP 1
#endif

// The client library has no serial transport on Windows
#include <uxr/client/config.h>
#if defined(UCLIENT_PROFILE_SERIAL)
# define UXRCE_DDS_CLIENT_SERIAL 1
#endif

#if defined(__PX4_NUTTX) && defined(UXRCE_DDS_CLIENT_UDP)
# include <nuttx/net/ip.h>
# include <nuttx/net/netconfig.h>
#endif

#include "srv_base.h"

#define MAX_NUM_REPLIERS 5
#define STREAM_HISTORY  4
#define INPUT_STREAM_HISTORY  2

// MTU: announced to the agent
// BEST_EFFORT: max size of one best-effort flush
#define DEFAULT_BEST_EFFORT 2048

#if defined(UXRCE_DDS_CLIENT_SERIAL)
# define SERIAL_MTU          UXR_CONFIG_SERIAL_TRANSPORT_MTU
# define SERIAL_BEST_EFFORT  DEFAULT_BEST_EFFORT // a serial frame can have any length
#endif // UXRCE_DDS_CLIENT_SERIAL

#if defined(UXRCE_DDS_CLIENT_UDP)
# define IP_VERSION  UXR_IPv4

# if defined(__PX4_NUTTX)
// one Ethernet frame, PX4 NuttX configs don't fragment IP
#  define UDP_MTU          ETH_UDP_MSS(IPv4_HDRLEN)
#  define UDP_BEST_EFFORT  UDP_MTU
# else
// Linux fragments IP
#  define UDP_MTU          UXR_CONFIG_UDP_TRANSPORT_MTU
#  define UDP_BEST_EFFORT  DEFAULT_BEST_EFFORT
# endif

static_assert(UDP_MTU <= UXR_CONFIG_UDP_TRANSPORT_MTU, "library UDP receive buffer too small");
#endif // UXRCE_DDS_CLIENT_UDP

#if defined(UXRCE_DDS_CLIENT_UDP) && defined(UXRCE_DDS_CLIENT_SERIAL)
// transport is selected at runtime: buffers must fit all
# define MIN_TRANSPORT_MTU  math::min(SERIAL_MTU, UDP_MTU)
# define MAX_TRANSPORT_MTU  math::max(SERIAL_MTU, UDP_MTU)
# define MAX_BEST_EFFORT    math::max(SERIAL_BEST_EFFORT, UDP_BEST_EFFORT)
#elif defined(UXRCE_DDS_CLIENT_UDP)
# define MIN_TRANSPORT_MTU  UDP_MTU
# define MAX_TRANSPORT_MTU  UDP_MTU
# define MAX_BEST_EFFORT    UDP_BEST_EFFORT
#else
# define MIN_TRANSPORT_MTU  SERIAL_MTU
# define MAX_TRANSPORT_MTU  SERIAL_MTU
# define MAX_BEST_EFFORT    SERIAL_BEST_EFFORT
#endif

#define OUTPUT_RELIABLE_BUFFER_SIZE (MIN_TRANSPORT_MTU * STREAM_HISTORY) // a slot is sent as one message
#define INPUT_RELIABLE_BUFFER_SIZE (MAX_TRANSPORT_MTU * INPUT_STREAM_HISTORY) // a slot holds one agent message
#define BEST_EFFORT_BUFFER_SIZE MAX_BEST_EFFORT

class UxrceddsClient : public ModuleBase, public ModuleParams
{
public:
	static Descriptor desc;

	enum class Transport {
		Serial,
		Udp
	};

	UxrceddsClient(Transport transport, const char *device, int baudrate, const char *host, const char *port,
		       const char *client_namespace);

	~UxrceddsClient();

	/** @see ModuleBase */
	static int task_spawn(int argc, char *argv[]);

	/** @see ModuleBase */
	static int run_trampoline(int argc, char *argv[]);

	/** @see ModuleBase */
	static UxrceddsClient *instantiate(int argc, char *argv[]);

	/** @see ModuleBase */
	static int custom_command(int argc, char *argv[]);

	/** @see ModuleBase */
	static int print_usage(const char *reason = nullptr);

	/** @see ModuleBase::run() */
	void run() override;

	/** @see ModuleBase::print_status() */
	int print_status() override;

	/**
	 * @brief Method to add a new replyer to the replier array.
	 * @param replier pointer to the new replier.
	 * @return Returns false iff successful, otherwise false.
	 */
	bool add_replier(SrvBase *replier);

	/**
	 * @brief Method to process new incoming requests and dispatch them to the appropriate server.
	 * @param object_id replier object id
	 * @param sample_id pointer to specific request.
	 * @param time_offset_us time offset between agent and client.
	 * @param ub pointer to the received request data
	 */
	void process_requests(uxrObjectId object_id, SampleIdentity *sample_id, ucdrBuffer *ub, const int64_t time_offset_us);

	/**
	 * @brief Method to process the available replies.
	 * @return Returns false iff successful, otherwise false.
	 */
	void process_replies();

	/**
	 * @brief Method to delete all repliers.
	 * @return Returns false iff successful, otherwise false.
	 */
	void delete_repliers();

private:

	bool init();
	void deinit();

	bool setupSession(uxrSession *session);
	void deleteSession(uxrSession *session);

	bool setBaudrate(int fd, unsigned baud);

	void handleMessageFormatRequest();

	void calculateTxRxRate();
	void checkConnectivity(uxrSession *session);
	void resetConnectivityCounters();

	uORB::Publication<message_format_response_s> _message_format_response_pub{ORB_ID(message_format_response)};
	uORB::Subscription _message_format_request_sub{ORB_ID(message_format_request)};

	/** Synchronizes the system clock if the time is off by more than 5 seconds */
	void syncSystemClock(uxrSession *session);

	Transport _transport{};

#if defined(UXRCE_DDS_CLIENT_SERIAL)
	uxrSerialTransport *_transport_serial {nullptr};
#endif // UXRCE_DDS_CLIENT_SERIAL
	char _device[32] {};
	int _baudrate{};

	const char *_client_namespace;

	enum class ParticipantConfig {
		Default,
		LocalHostOnly,
		Custom,
	} _participant_config{ParticipantConfig::Default};

	bool _synchronize_timestamps;

	// max port characters (5+'\0')
	static const uint8_t PORT_MAX_LENGTH = 6;

	// max agent ip characters (15+'\0')
	static const uint8_t AGENT_IP_MAX_LENGTH = 16;

#if defined(UXRCE_DDS_CLIENT_UDP)
	char _port[PORT_MAX_LENGTH] {};
	char _agent_ip[AGENT_IP_MAX_LENGTH] {};
	uxrUDPTransport *_transport_udp{nullptr};
#endif // UXRCE_DDS_CLIENT_UDP

	SendTopicsSubs *_subs{nullptr};
	RcvTopicsPubs *_pubs{nullptr};

	uxrObjectId _participant_id;

	uint8_t _output_reliable_stream_buffer[OUTPUT_RELIABLE_BUFFER_SIZE] {};
	uint8_t _output_data_stream_buffer[BEST_EFFORT_BUFFER_SIZE] {};
	uint8_t _input_reliable_stream_buffer[INPUT_RELIABLE_BUFFER_SIZE] {};

	uxrStreamId _reliable_out;
	uxrStreamId _best_effort_out;

	SrvBase *_repliers[MAX_NUM_REPLIERS];
	uint8_t _num_of_repliers{0};

	uxrCommunication *_comm{nullptr};
	int _fd{-1};

	hrt_abstime _last_status_update;
	hrt_abstime _last_ping;
	bool _had_ping_reply{false};
	int _num_pings_missed{0};
	int32_t _num_tx_rate_zero{0};
	int32_t _num_rx_rate_zero{0};
	uint32_t _last_num_payload_sent{0};
	uint32_t _last_num_payload_received{0};
	int _last_payload_tx_rate{}; ///< in B/s
	int _last_payload_rx_rate{}; ///< in B/s

	bool _connected{false};
	bool _session_created{false};
	bool _previous_session_found{false}; ///< last setup found our session from before an FMU reboot on the agent
	bool _timesync_converged{false};

	Timesync _timesync{timesync_status_s::SOURCE_PROTOCOL_DDS};

	perf_counter_t _loop_perf{perf_alloc(PC_ELAPSED, MODULE_NAME": cycle")};
	perf_counter_t _loop_interval_perf{perf_alloc(PC_INTERVAL, MODULE_NAME": cycle interval")};

	DEFINE_PARAMETERS(
		(ParamInt<px4::params::UXRCE_DDS_DOM_ID>) _param_uxrce_dds_dom_id,
		(ParamInt<px4::params::UXRCE_DDS_KEY>) _param_uxrce_dds_key,
		(ParamInt<px4::params::UXRCE_DDS_PTCFG>) _param_uxrce_dds_ptcfg,
		(ParamInt<px4::params::UXRCE_DDS_SYNCC>) _param_uxrce_dds_syncc,
		(ParamInt<px4::params::UXRCE_DDS_SYNCT>) _param_uxrce_dds_synct,
		(ParamInt<px4::params::UXRCE_DDS_TX_TO>) _param_uxrce_dds_tx_to,
		(ParamInt<px4::params::UXRCE_DDS_RX_TO>) _param_uxrce_dds_rx_to,
		(ParamInt<px4::params::UXRCE_DDS_FLCTRL>) _param_uxrce_dds_flctrl,
		(ParamInt<px4::params::SYS_TIME_SRC>) _param_sys_time_src
	)
};
