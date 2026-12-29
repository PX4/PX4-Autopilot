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

#ifndef ZENOH_MODULE_H
#define ZENOH_MODULE_H

#include <termios.h>
#include <poll.h>
#include <sys/select.h>
#include <sys/time.h>

#include <px4_platform_common/module_params.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/atomic.h>
#include <perf/perf_counter.h>
#include <uORB/Publication.hpp>
#include <uORB/topics/parameter_update.h>

#include "zenoh_config.hpp"
#include "publishers/uorb_publisher.hpp"
#include "subscribers/uorb_subscriber.hpp"
#include "zenoh_timesync.hpp"


class ZENOH : public ModuleBase, public ModuleParams
{
public:
	static Descriptor desc;

	explicit ZENOH(const char *ros_namespace);

	~ZENOH();


	/**
	 * @see ModuleBase::custom_command
	 */
	static int custom_command(int argc, char *argv[]);

	/**
	 * @see ModuleBase::print_usage
	 */
	static int print_usage(const char *reason = nullptr);

	/**
	 * @see ModuleBase::print_usage
	 */
	int print_status() override;

	/**
	 * @see ModuleBase::task_spawn
	 */
	static int task_spawn(int argc, char *argv[]);

	static int run_trampoline(int argc, char *argv[]);

	static ZENOH *instantiate(int argc, char *argv[]);

	void run() override;

private:
	DEFINE_PARAMETERS(
		(ParamInt<px4::params::ZENOH_DOMAIN_ID>) _param_zenoh_domain_id,
		(ParamInt<px4::params::ZENOH_PUB_CC>) _param_zenoh_pub_cc,
		(ParamInt<px4::params::ZENOH_PUB_REL>) _param_zenoh_pub_rel,
		(ParamInt<px4::params::ZENOH_PUB_EXPR>) _param_zenoh_pub_expr,
		(ParamInt<px4::params::ZENOH_PUB_PRIO>) _param_zenoh_pub_prio,
		(ParamBool<px4::params::ZENOH_SYNCT>) _param_zenoh_synct
	)

	int generate_rmw_zenoh_node_liveliness_keyexpr(const z_id_t *id, char *keyexpr);
	int generate_rmw_zenoh_topic_keyexpr(const char *topic, const uint8_t *rihs_hash, char *type, char *keyexpr);
	int generate_rmw_zenoh_type_keyexpr(const char *topic, const uint8_t *rihs_hash, const char *type_camel_case,
					    char *keyexpr);
	int generate_rmw_zenoh_topic_liveliness_keyexpr(const z_id_t *id, const char *topic, const uint8_t *rihs_hash,
			char *type, char *keyexpr, const char *entity_str);
	int setupSession();
	int setupTopics(px4_pollfd_struct_t *pfds);
	void cleanupSession();

	// Wait up to 5 s for NuttX interface flags; return false on a stop request.
	bool waitForLink(const char *locator);

	// Sleep for timeout_ms, waking up early on a stop request; return false on a stop request.
	bool sleepUnlessStopped(uint32_t timeout_ms);
	int setupTimesync();

	Zenoh_Config _config;

	int _pub_count;
	uORB_Zenoh_Publisher **_zenoh_publishers = nullptr;
	int _sub_count;
	Zenoh_Subscriber **_zenoh_subscribers = nullptr;

	Zenoh_Timesync *_timesync = nullptr;

	z_owned_session_t _s;
	z_owned_liveliness_token_t _node_token;
	// written by the module task, read by print_status() from the shell task
	px4::atomic_bool _connected{false};

	px4_guid_t _px4_guid{};

	// with its leading slash, e.g. "/uav_1", or empty
	char _namespace[ZENOH_NAMESPACE_SIZE] {};

};

#endif //ZENOH_MODULE_H
