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

#include "zenoh.h"
#include "zenoh-pico/api/macros.h"
#include "zenoh-pico/api/primitives.h"
#include <px4_platform_common/log.h>
#include <px4_platform_common/getopt.h>
#include <px4_platform_common/cli.h>
#include <errno.h>
#include <fcntl.h>
#include <systemlib/err.h>
#include <drivers/drv_hrt.h>
#include <ctype.h>
#include <string.h>

#ifdef __PX4_NUTTX
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

#include <zenoh-pico.h>

// CycloneDDS CDR Deserializer
#include <dds/cdr/dds_cdrstream.h>

// Auto-generated header to all uORB <-> CDR conversions
#include <uorb_pubsub_factory.hpp>

ModuleBase::Descriptor ZENOH::desc{task_spawn, custom_command, print_usage};

ZenohTimeOffset zenoh_timestamps::time_offset{0};

#define Z_PUBLISH
#define Z_SUBSCRIBE

extern "C" __EXPORT int zenoh_main(int argc, char *argv[]);

void toCamelCase(char *input)
{
	bool capitalizeNext = true; // Capitalize the first letter
	int j = 0;

	for (int i = 0; input[i] != '\0'; i++) {
		if (input[i] == '_') {
			capitalizeNext = true; // Next letter should be capitalized

		} else {
			if (capitalizeNext && isalpha(input[i])) {
				input[j++] = toupper(input[i]);
				capitalizeNext = false;

			} else {
				input[j++] = input[i];
			}
		}
	}

	input[j] = '\0'; // Null-terminate the input string
}

// rmw_zenoh liveliness tokens carry names with '%' in place of '/'
static void mangleName(char *name)
{
	while (*name) {
		if (*name == '/') {
			*name = '%';
		}

		name++;
	}
}

ZENOH::ZENOH(const char *ros_namespace):
	ModuleParams(nullptr)
{
	z_internal_null(&_s);
	z_internal_liveliness_token_null(&_node_token);

	if (ros_namespace != nullptr) {
		snprintf(_namespace, sizeof(_namespace), "/%s", ros_namespace);
	}
}

ZENOH::~ZENOH()
{

}

int ZENOH::generate_rmw_zenoh_node_liveliness_keyexpr(const z_id_t *id, char *keyexpr)
{
	char namespace_lv[ZENOH_NAMESPACE_SIZE];

	snprintf(namespace_lv, sizeof(namespace_lv), "%s", _namespace[0] ? _namespace : "/");
	mangleName(namespace_lv);

	return snprintf(keyexpr, KEYEXPR_SIZE,
			"@ros2_lv/%" PRId32 "/%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x/0/0/NN/%%/%s/"
			"px4_%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x",
			_param_zenoh_domain_id.get(),
			id->id[0], id->id[1],  id->id[2], id->id[3], id->id[4], id->id[5], id->id[6],
			id->id[7], id->id[8],  id->id[9], id->id[10], id->id[11], id->id[12], id->id[13],
			id->id[14], id->id[15],
			namespace_lv,
			_px4_guid[0], _px4_guid[1], _px4_guid[2], _px4_guid[3],
			_px4_guid[4], _px4_guid[5], _px4_guid[6], _px4_guid[7],
			_px4_guid[8], _px4_guid[9], _px4_guid[10], _px4_guid[11],
			_px4_guid[12], _px4_guid[13], _px4_guid[14], _px4_guid[15]);
}

int ZENOH::generate_rmw_zenoh_topic_keyexpr(const char *topic, const uint8_t *rihs_hash, char *type, char *keyexpr)
{
	const char *type_name = getTypeName(type);

	if (type_name) {
		strncpy(type, type_name, TOPIC_INFO_SIZE);
		toCamelCase(type); // Convert uORB type to camel case
		return generate_rmw_zenoh_type_keyexpr(topic, rihs_hash, type, keyexpr);
	}

	return -1;
}

int ZENOH::generate_rmw_zenoh_type_keyexpr(const char *topic, const uint8_t *rihs_hash, const char *type_camel_case,
		char *keyexpr)
{
#ifdef CONFIG_ZENOH_KEY_TYPE_HASH
	return snprintf(keyexpr, KEYEXPR_SIZE, "%" PRId32 "%s%s/"
			KEYEXPR_MSG_NAME "%s_/RIHS01_"
			"%02x%02x%02x%02x%02x%02x%02x%02x"
			"%02x%02x%02x%02x%02x%02x%02x%02x"
			"%02x%02x%02x%02x%02x%02x%02x%02x"
			"%02x%02x%02x%02x%02x%02x%02x%02x",
			_param_zenoh_domain_id.get(), _namespace, topic, type_camel_case,
			rihs_hash[0], rihs_hash[1], rihs_hash[2], rihs_hash[3],
			rihs_hash[4], rihs_hash[5], rihs_hash[6], rihs_hash[7],
			rihs_hash[8], rihs_hash[9], rihs_hash[10], rihs_hash[11],
			rihs_hash[12], rihs_hash[13], rihs_hash[14], rihs_hash[15],
			rihs_hash[16], rihs_hash[17], rihs_hash[18], rihs_hash[19],
			rihs_hash[20], rihs_hash[21], rihs_hash[22], rihs_hash[23],
			rihs_hash[24], rihs_hash[25], rihs_hash[26], rihs_hash[27],
			rihs_hash[28], rihs_hash[29], rihs_hash[30], rihs_hash[31]
		       );
#else
	return snprintf(keyexpr, KEYEXPR_SIZE, "%" PRId32 "%s%s/"
			KEYEXPR_MSG_NAME "%s_/TypeHashNotSupported",
			_param_zenoh_domain_id.get(), _namespace, topic, type_camel_case);
#endif
}

int ZENOH::generate_rmw_zenoh_topic_liveliness_keyexpr(const z_id_t *id, const char *topic, const uint8_t *rihs_hash,
		char *type_camel_case, char *keyexpr, const char *entity_str)
{
	// NOT REALLY COMPLIANT WITH RMW_ZENOH_CPP but get's the job done
	// TODO build a correct keyexpr

	char namespace_lv[ZENOH_NAMESPACE_SIZE];
	char topic_lv[ZENOH_NAMESPACE_SIZE + TOPIC_INFO_SIZE];

	snprintf(namespace_lv, sizeof(namespace_lv), "%s", _namespace[0] ? _namespace : "/");
	mangleName(namespace_lv);
	snprintf(topic_lv, sizeof(topic_lv), "%s%s", _namespace, topic);
	mangleName(topic_lv);

#ifdef CONFIG_ZENOH_KEY_TYPE_HASH
	return snprintf(keyexpr, KEYEXPR_SIZE,
			"@ros2_lv/%" PRId32 "/"
			"%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x/"
			"0/11/%s/%%/%s/px4_%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x/%s/"
			KEYEXPR_MSG_NAME "%s_/RIHS01_"
			"%02x%02x%02x%02x%02x%02x%02x%02x"
			"%02x%02x%02x%02x%02x%02x%02x%02x"
			"%02x%02x%02x%02x%02x%02x%02x%02x"
			"%02x%02x%02x%02x%02x%02x%02x%02x"
			"/::,7:,:,:,,",
			_param_zenoh_domain_id.get(),
			id->id[0], id->id[1],  id->id[2], id->id[3], id->id[4], id->id[5], id->id[6],
			id->id[7], id->id[8],  id->id[9], id->id[10], id->id[11], id->id[12], id->id[13],
			id->id[14], id->id[15],
			entity_str, namespace_lv,
			_px4_guid[0], _px4_guid[1], _px4_guid[2], _px4_guid[3],
			_px4_guid[4], _px4_guid[5], _px4_guid[6], _px4_guid[7],
			_px4_guid[8], _px4_guid[9], _px4_guid[10], _px4_guid[11],
			_px4_guid[12], _px4_guid[13], _px4_guid[14], _px4_guid[15],
			topic_lv, type_camel_case,
			rihs_hash[0], rihs_hash[1], rihs_hash[2], rihs_hash[3],
			rihs_hash[4], rihs_hash[5], rihs_hash[6], rihs_hash[7],
			rihs_hash[8], rihs_hash[9], rihs_hash[10], rihs_hash[11],
			rihs_hash[12], rihs_hash[13], rihs_hash[14], rihs_hash[15],
			rihs_hash[16], rihs_hash[17], rihs_hash[18], rihs_hash[19],
			rihs_hash[20], rihs_hash[21], rihs_hash[22], rihs_hash[23],
			rihs_hash[24], rihs_hash[25], rihs_hash[26], rihs_hash[27],
			rihs_hash[28], rihs_hash[29], rihs_hash[30], rihs_hash[31]
		       );
#else
	return snprintf(keyexpr, KEYEXPR_SIZE,
			"@ros2_lv/%" PRId32 "/"
			"%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x/"
			"0/11/%s/%%/%s/px4_%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x/%s/"
			KEYEXPR_MSG_NAME "%s_/TypeHashNotSupported"
			"/::,7:,:,:,,",
			_param_zenoh_domain_id.get(),
			id->id[0], id->id[1],  id->id[2], id->id[3], id->id[4], id->id[5], id->id[6],
			id->id[7], id->id[8],  id->id[9], id->id[10], id->id[11], id->id[12], id->id[13],
			id->id[14], id->id[15],
			entity_str, namespace_lv,
			_px4_guid[0], _px4_guid[1], _px4_guid[2], _px4_guid[3],
			_px4_guid[4], _px4_guid[5], _px4_guid[6], _px4_guid[7],
			_px4_guid[8], _px4_guid[9], _px4_guid[10], _px4_guid[11],
			_px4_guid[12], _px4_guid[13], _px4_guid[14], _px4_guid[15],
			topic_lv, type_camel_case
		       );
#endif
}

bool ZENOH::waitForLink(const char *locator)
{
#ifdef __PX4_NUTTX

	// Only IP transports and scouting use the network interface.
	if (locator[0] != '\0' && strncmp(locator, "tcp/", 4) != 0 && strncmp(locator, "udp/", 4) != 0) {
		return !should_exit();
	}

	ifreq req {};
	strncpy(req.ifr_name, "eth0", sizeof(req.ifr_name) - 1);

	// Locator configuration is a semicolon-separated list after '#'.
	for (const char *entry = strchr(locator, '#'); entry; entry = strchr(entry, ';')) {
		entry++;

		if (strncmp(entry, "iface=", 6) == 0) {
			entry += 6;
			const size_t len = strcspn(entry, ";");

			if (len == 0 || len >= sizeof(req.ifr_name)) {
				return !should_exit();
			}

			memcpy(req.ifr_name, entry, len);
			req.ifr_name[len] = '\0';
			break;
		}
	}

	const int fd = socket(AF_INET, SOCK_DGRAM, 0);

	if (fd < 0) {
		PX4_WARN("%s: cannot check the link (%d), opening the session anyway", req.ifr_name, errno);
		return !should_exit();
	}

	constexpr unsigned max_retries = 50;
	constexpr useconds_t retry_interval_us = 100000; // 100 ms, up to 5 s total
	constexpr unsigned link_flags = IFF_UP | IFF_RUNNING;
	bool link_up = false;

	for (unsigned retry = 0; retry < max_retries && !should_exit(); retry++) {
		if (ioctl(fd, SIOCGIFFLAGS, &req) >= 0 && (req.ifr_flags & link_flags) == link_flags) {
			link_up = true;
			break;
		}

		px4_usleep(retry_interval_us);
	}

	close(fd);

	if (!link_up && !should_exit()) {
		// Driver flags do not guarantee router readiness. Still attempt the session on timeout.
		PX4_WARN("%s: link wait timed out, opening the session anyway", req.ifr_name);
	}

#else
	(void)locator;
#endif

	return !should_exit();
}

bool ZENOH::sleepUnlessStopped(uint32_t timeout_ms)
{
	static constexpr uint32_t interval_ms = 100;

	for (uint32_t slept_ms = 0; slept_ms < timeout_ms && !should_exit(); slept_ms += interval_ms) {
		px4_usleep(interval_ms * 1000);
	}

	return !should_exit();
}

int ZENOH::setupSession()
{
	char mode[NET_MODE_SIZE];
	char locator[NET_LOCATOR_SIZE];
	z_owned_config_t config;
	int ret = 0;

	_config.getNetworkConfig(mode, locator);

	if (!waitForLink(locator)) {
		return -EINTR;
	}

	PX4_INFO("Opening session...");

	while (true) {
		z_config_default(&config);
		zp_config_insert(z_loan_mut(config), Z_CONFIG_MODE_KEY, mode);

		if (locator[0] != 0) {
			zp_config_insert(z_loan_mut(config), Z_CONFIG_CONNECT_KEY, locator);

		} else if (strcmp(Z_CONFIG_MODE_PEER, mode) == 0) {
			zp_config_insert(z_loan_mut(config), Z_CONFIG_CONNECT_KEY, Z_CONFIG_MULTICAST_LOCATOR_DEFAULT);
		}

		ret = z_open(&_s, z_move(config), nullptr);

		if (ret >= 0) {
			break;
		}

		if (ret == _Z_ERR_TRANSPORT_OPEN_FAILED) {
			PX4_WARN("Unable to open session, make sure zenohd is running on %s", locator);

		} else if (ret == _Z_ERR_SCOUT_NO_RESULTS) {
			PX4_WARN("Unable to open session, scout no results");

		} else {
			PX4_WARN("Unable to open session, ret: %d", ret);
		}

		// Retry in 5 s, a stop request ends the wait
		if (!sleepUnlessStopped(5000)) {
			return -EINTR;
		}
	}

	// Start read and lease tasks for zenoh-pico
	if (zp_start_read_task(z_loan_mut(_s), nullptr) < 0 || zp_start_lease_task(z_loan_mut(_s), nullptr) < 0) {
		PX4_ERR("Unable to start read and lease tasks");
		ret = -EINVAL;
	}

	return ret;
}

int ZENOH::setupTopics(px4_pollfd_struct_t *pfds)
{
	char keyexpr[KEYEXPR_SIZE];
	int i;
	int ret = 0;

#ifndef BOARD_HAS_NO_UUID
	board_get_px4_guid(_px4_guid);
#else
	// TODO Fill ID with something reasonable
	_px4_guid[0] = 0xAA;
	_px4_guid[1] = 0xBB;
	_px4_guid[2] = 0xCC;
#endif

#ifdef CONFIG_ZENOH_RMW_LIVELINESS
	z_id_t self_id = z_info_zid(z_loan(_s));

	if (generate_rmw_zenoh_node_liveliness_keyexpr(&self_id, keyexpr)) {
		z_view_keyexpr_t ke;

		if (z_view_keyexpr_from_str(&ke, keyexpr) < 0) {
			PX4_ERR("%s is not a valid key expression\n", keyexpr);
			return -1;
		}

		if (z_liveliness_declare_token(z_loan(_s), &_node_token, z_loan(ke), nullptr) < 0) {
			PX4_ERR("Unable to create liveliness token!\n");
			return -1;
		}
	}

#endif

#ifdef Z_SUBSCRIBE
	_zenoh_subscribers = (Zenoh_Subscriber **)calloc(_sub_count, sizeof(Zenoh_Subscriber *));

	if (_sub_count > 0 && !_zenoh_subscribers) {
		PX4_ERR("Failed to allocate subscribers");
		return -1;
	}

	if (_zenoh_subscribers) {
		char topic[TOPIC_INFO_SIZE];
		char type[TOPIC_INFO_SIZE];
		int instance_no;

		for (i = 0; i < _sub_count; i++) {
			if (_config.getSubscriberMapping(topic, type, &instance_no)) {
				_zenoh_subscribers[i] = genSubscriber(type, instance_no);
				const uint8_t *rihs_hash = getRIHS01_Hash(type);

				if (rihs_hash != nullptr && _zenoh_subscribers[i] != nullptr &&
				    generate_rmw_zenoh_topic_keyexpr(topic, rihs_hash, type, keyexpr) > 0) {
					if (_zenoh_subscribers[i]->declare_subscriber(_s, keyexpr) < 0) {
						return -1;
					}

#ifdef CONFIG_ZENOH_RMW_LIVELINESS

					if (generate_rmw_zenoh_topic_liveliness_keyexpr(&self_id, topic, rihs_hash, type, keyexpr, "MS") > 0) {
						z_view_keyexpr_t ke;

						if (z_view_keyexpr_from_str(&ke, keyexpr) < 0) {
							PX4_ERR("%s is not a valid key expression\n", keyexpr);
							return -1;
						}

						if (z_liveliness_declare_token(z_loan(_s), _zenoh_subscribers[i]->liveliness_token(), z_loan(ke),
									       nullptr) < 0) {
							PX4_ERR("Unable to create liveliness token!\n");
							return -1;
						}
					}

#endif

				} else {
					delete _zenoh_subscribers[i];
					_zenoh_subscribers[i] = nullptr;
					PX4_ERR("Could not create a subscriber for type %s", type);
				}

			} else {
				_zenoh_subscribers[i] = nullptr;
				PX4_ERR("Error parsing publisher config at index %i", i);
			}
		}

		if (_config.getSubscriberMapping(topic, type, &instance_no) < 0) {
			PX4_WARN("Subscriber mapping parsing error");
		}

		_config.closePubSubMapping();
	}

#endif

#ifdef Z_PUBLISH
	_zenoh_publishers = (uORB_Zenoh_Publisher **)calloc(_pub_count, sizeof(uORB_Zenoh_Publisher *));

	if (_pub_count > 0 && !_zenoh_publishers) {
		PX4_ERR("Failed to allocate publishers");
		return -1;
	}

	if (_zenoh_publishers) {
		char topic[TOPIC_INFO_SIZE];
		char type[TOPIC_INFO_SIZE];
		int instance;
		float rate_limit;
		z_publisher_options_t global_opts;
		z_publisher_options_default(&global_opts);
		global_opts.congestion_control = (z_congestion_control_t)_param_zenoh_pub_cc.get();
		global_opts.is_express = (bool)_param_zenoh_pub_expr.get();
		global_opts.priority = (z_priority_t)_param_zenoh_pub_prio.get();
#ifdef Z_FEATURE_UNSTABLE_API
		global_opts.reliability = (z_reliability_t)_param_zenoh_pub_rel.get();
#endif

		for (i = 0; i < _pub_count; i++) {

#ifdef CONFIG_ZENOH_PUB_OPTION_OVERRIDE
			z_publisher_options_t pub_opts = global_opts;

			if (_config.getPublisherMapping(topic, type, &instance, &rate_limit, &pub_opts) > 0) {
#else

			if (_config.getPublisherMapping(topic, type, &instance, &rate_limit) > 0) {
#endif
				_zenoh_publishers[i] = genPublisher(type, instance);
				const uint8_t *rihs_hash = getRIHS01_Hash(type);

				if (rihs_hash && _zenoh_publishers[i] != nullptr &&
				    generate_rmw_zenoh_topic_keyexpr(topic, rihs_hash, type, keyexpr) > 0) {
#ifdef CONFIG_ZENOH_PUB_OPTION_OVERRIDE
					z_publisher_options_t *opts = &pub_opts;
#else
					z_publisher_options_t *opts = &global_opts;
#endif

					if (_zenoh_publishers[i]->declare_publisher(_s, keyexpr, (uint8_t *)&_px4_guid, opts) < 0) {
						return -1;
					}

					_zenoh_publishers[i]->setRateLimit(rate_limit);
					_zenoh_publishers[i]->setPollFD(&pfds[i]);
#ifdef CONFIG_ZENOH_RMW_LIVELINESS

					if (generate_rmw_zenoh_topic_liveliness_keyexpr(&self_id, topic, rihs_hash, type, keyexpr, "MP") > 0) {
						z_view_keyexpr_t ke;

						if (z_view_keyexpr_from_str(&ke, keyexpr) < 0) {
							PX4_ERR("%s is not a valid key expression\n", keyexpr);
							return -1;
						}

						if (z_liveliness_declare_token(z_loan(_s), _zenoh_publishers[i]->liveliness_token(), z_loan(ke),
									       nullptr) < 0) {
							PX4_ERR("Unable to create liveliness token!\n");
							return -1;
						}
					}

#endif

				} else {
					delete _zenoh_publishers[i];
					_zenoh_publishers[i] = nullptr;
					PX4_ERR("Could not create a publisher for type %s", type);
				}

			} else {
				_zenoh_publishers[i] = nullptr;
				PX4_ERR("Error parsing publisher config at index %i", i);
			}
		}

		if (_config.getPublisherMapping(topic, type, &instance, &rate_limit) < 0) {
			PX4_WARN("Publisher mapping parsing error");
		}

		_config.closePubSubMapping();
	}

#endif

	return ret;
}

void ZENOH::cleanupSession()
{
	PX4_INFO("Cleaning up Zenoh session...");

	// A topic setup that failed half-way left the mapping file open at that line
	_config.closePubSubMapping();

	delete _timesync;
	_timesync = nullptr;
	zenoh_timestamps::time_offset.store(0); // the estimate is stale if the module is started again

	for (int i = 0; i < _sub_count; i++) {
		if (_zenoh_subscribers && _zenoh_subscribers[i]) {
			delete _zenoh_subscribers[i];
		}
	}

	if (_zenoh_subscribers) {
		free(_zenoh_subscribers);
		_zenoh_subscribers = nullptr;
	}

	for (int i = 0; i < _pub_count; i++) {
		if (_zenoh_publishers && _zenoh_publishers[i]) {
			delete _zenoh_publishers[i];
		}
	}

	if (_zenoh_publishers) {
		free(_zenoh_publishers);
		_zenoh_publishers = nullptr;
	}

	z_liveliness_token_drop(z_liveliness_token_move(&_node_token));

	if (z_internal_check(_s)) {
		zp_stop_read_task(z_session_loan_mut(&_s));
		zp_stop_lease_task(z_session_loan_mut(&_s));

		z_drop(z_session_move(&_s));
	}

	_connected.store(false);
}

int ZENOH::setupTimesync()
{
	char request_keyexpr[KEYEXPR_SIZE];
	char response_keyexpr[KEYEXPR_SIZE];

	// Zenoh-native: the type is not looked up among the uORB topics selected for Zenoh
	if (generate_rmw_zenoh_type_keyexpr(Zenoh_Timesync::kRequestTopic, TimesyncStatus_hash, Zenoh_Timesync::kTypeName,
					    request_keyexpr) <= 0
	    || generate_rmw_zenoh_type_keyexpr(Zenoh_Timesync::kResponseTopic, TimesyncStatus_hash, Zenoh_Timesync::kTypeName,
					       response_keyexpr) <= 0) {
		return -1;
	}

	_timesync = new Zenoh_Timesync(zenoh_timestamps::time_offset);

	if (_timesync == nullptr || _timesync->declare(_s, request_keyexpr, response_keyexpr, (uint8_t *)&_px4_guid) < 0) {
		delete _timesync;
		_timesync = nullptr;
		return -1;
	}

#ifdef CONFIG_ZENOH_RMW_LIVELINESS
	z_id_t self_id = z_info_zid(z_loan(_s));
	const struct {
		const char *topic;
		const char *entity_str;
	} entities[] = {
		{Zenoh_Timesync::kRequestTopic, "MP"},
		{Zenoh_Timesync::kResponseTopic, "MS"},
	};

	for (const auto &entity : entities) {
		char type[TOPIC_INFO_SIZE];
		char keyexpr[KEYEXPR_SIZE];
		z_view_keyexpr_t ke;
		z_owned_liveliness_token_t token;
		strncpy(type, Zenoh_Timesync::kTypeName, sizeof(type));

		if (generate_rmw_zenoh_topic_liveliness_keyexpr(&self_id, entity.topic, TimesyncStatus_hash, type, keyexpr,
				entity.entity_str) <= 0
		    || z_view_keyexpr_from_str(&ke, keyexpr) < 0
		    || z_liveliness_declare_token(z_loan(_s), &token, z_loan(ke), nullptr) < 0) {
			PX4_ERR("Unable to create liveliness token for %s", entity.topic);
		}
	}

#endif

	return 0;
}

void ZENOH::run()
{
	z_result_t ret;
	int i;
	_pub_count =  _config.getPubCount();
	_sub_count =  _config.getSubCount();
	px4_pollfd_struct_t pfds[_pub_count];

	// Publishers that fail to set up never get a poll fd assigned, a negative fd makes poll skip them
	for (i = 0; i < _pub_count; i++) {
		pfds[i] = {};
		pfds[i].fd = -1;
	}

	// A failed setup is retried: the session can be lost right after it opened, e.g. to a router that still holds
	// a previous session from this vehicle
	while (true) {
		const int setup_ret = setupSession();

		if (setup_ret == -EINTR) {
			break;
		}

		if (setup_ret < 0) {
			PX4_ERR("Failed to setup Zenoh session");

		} else {
			_connected.store(true);

			PX4_INFO("Starting reading/writing tasks...");

			if (setupTopics(pfds) == 0) {
				break;
			}

			PX4_ERR("Failed to setup topics");
		}

		cleanupSession();

		for (i = 0; i < _pub_count; i++) {
			pfds[i] = {};
			pfds[i].fd = -1;
		}

		if (!sleepUnlessStopped(5000)) {
			break;
		}
	}

	if (should_exit()) {
		cleanupSession();
		exit_and_cleanup(desc);
		return;
	}

	if (_param_zenoh_synct.get() && setupTimesync() < 0) {
		PX4_ERR("Failed to setup the time synchronization");
	}

	if (_pub_count == 0) {
		// Nothing to publish but we don't want to stop this thread
		while (!should_exit()) {
			if (_timesync) {
				_timesync->update(hrt_absolute_time());
			}

			usleep(1000);
		}
	}

	static constexpr hrt_abstime POLL_ERROR_WARN_INTERVAL = 1000000; // 1 s
	hrt_abstime last_poll_warn = 0;

	// Wake up often enough for the timesync requests
	const int poll_timeout_ms = _timesync ? static_cast<int>(Zenoh_Timesync::kRequestInterval / 2000) : 100;

	while (!should_exit()) {
		int pret = px4_poll(pfds, _pub_count, poll_timeout_ms);

		if (_timesync) {
			_timesync->update(hrt_absolute_time());
		}

		if (pret == 0) {
			//PX4_INFO("Zenoh poll timeout\n");

		} else if (pret < 0) {
			if (hrt_elapsed_time(&last_poll_warn) >= POLL_ERROR_WARN_INTERVAL) {
				last_poll_warn = hrt_absolute_time();
				PX4_ERR("poll error %d", errno);
			}

			// Back off instead of spinning, a failing poll returns immediately
			px4_usleep(10000);

		} else {
			for (i = 0; i < _pub_count; i++) {
				if (_zenoh_publishers[i] && (pfds[i].revents & POLLIN)) {
					ret = _zenoh_publishers[i]->update();

					if (ret < 0) {
						PX4_WARN("%s Publisher error %i", _zenoh_publishers[i]->getName(), ret);

					}
				}
			}
		}
	}

	cleanupSession();
	exit_and_cleanup(desc);
}

int ZENOH::custom_command(int argc, char *argv[])
{
	if (argc > 0 && strcmp("config", argv[0]) == 0) {
		Zenoh_Config z_config;

		if (z_config.cli(argc, argv) == 0) {
			return 0;
		}
	}

	return print_usage("Unrecognized command.");
}

int ZENOH::print_usage(const char *reason)
{
	if (reason) {
		printf("%s\n\n", reason);
	}

	PRINT_MODULE_USAGE_NAME("zenoh", "driver");
	PRINT_MODULE_DESCRIPTION(R"DESC_STR(
### Description

Zenoh demo bridge
	)DESC_STR");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_PARAM_STRING('n', nullptr, nullptr,
					"ROS 2 namespace of all topics, e.g. uav_1. If not provided but ZENOH_NS_IDX is between 0 and 9999 inclusive, then uav_ + ZENOH_NS_IDX will be used",
					true);
	PRINT_MODULE_USAGE_COMMAND("stop");
	PRINT_MODULE_USAGE_COMMAND("status");
	PRINT_MODULE_USAGE_COMMAND("config");

#ifdef CONFIG_ZENOH_PUB_OPTION_OVERRIDE
	PX4_INFO_RAW("     add publisher  <zenoh_topic> <uorb_topic> [uorb_instance] [rate_limit_hz] [options]  Publish uORB topic to Zenoh\n");
	PX4_INFO_RAW("          [options]  key=value pairs: cc=drop|block, express=true|false,\n");
	PX4_INFO_RAW("                                      prio=real_time|interactive_high|interactive_low|data_high|data|data_low|background,\n");
	PX4_INFO_RAW("                                      rel=reliable|best_effort (e.g. \"cc=block,express=true\")\n");
#else
	PX4_INFO_RAW("     add publisher  <zenoh_topic> <uorb_topic> [uorb_instance] [rate_limit_hz]  Publish uORB topic to Zenoh\n");
#endif
	PX4_INFO_RAW("     add subscriber <zenoh_topic> <uorb_topic> <optional uorb_instance>  Publish Zenoh topic to uORB\n");
	PX4_INFO_RAW("     delete publisher  <zenoh_topic>\n");
	PX4_INFO_RAW("     delete subscriber <zenoh_topic>\n");
	PX4_INFO_RAW("     net           <mode> <locator>            Zenoh network mode\n");
	PX4_INFO_RAW("          <mode>    values: client|peer   \n");
	PX4_INFO_RAW("          <locator> client: locator address e.g. tcp/10.41.10.1:7447#iface=eth0\n");
	PX4_INFO_RAW("                    peer: multicast address e.g. udp/224.0.0.224:7446#iface=eth0\n");
	return 0;
}

int ZENOH::print_status()
{
	if (_connected.load()) {
		PX4_INFO("Connected");

	} else {
		PX4_INFO("Connecting");
	}

	PX4_INFO("Namespace: %s", _namespace[0] ? _namespace : "/");

	PX4_INFO("Publishers");

	if (_zenoh_publishers) {
		for (int i = 0; i < _pub_count; i++) {
			if (_zenoh_publishers[i]) {
				_zenoh_publishers[i]->print();
			}
		}
	}

	PX4_INFO("Subscribers");

	if (_zenoh_subscribers) {
		for (int i = 0; i < _sub_count; i++) {
			if (_zenoh_subscribers[i]) {
				_zenoh_subscribers[i]->print();
			}
		}
	}

	if (_timesync) {
		PX4_INFO("Timesync");
		_timesync->print();
	}

	return 0;
}

int ZENOH::run_trampoline(int argc, char *argv[])
{
	return ModuleBase::run_trampoline_impl(desc, [](int ac, char *av[]) -> ModuleBase * {
		return ZENOH::instantiate(ac, av);
	}, argc, argv);
}

int ZENOH::task_spawn(int argc, char *argv[])
{

	int task_id = px4_task_spawn_cmd(
			      "zenoh",
			      SCHED_DEFAULT,
			      SCHED_PRIORITY_DEFAULT,
			      4096,
			      &run_trampoline,
			      argv
		      );

	if (task_id < 0) {
		return -errno;

	} else {
		desc.task_id = task_id;
		return 0;
	}
}

ZENOH *ZENOH::instantiate(int argc, char *argv[])
{
	int myoptind = 1;
	int ch;
	const char *myoptarg = nullptr;
	const char *ros_namespace = nullptr;

	while ((ch = px4_getopt(argc, argv, "n:", &myoptind, &myoptarg)) != EOF) {
		switch (ch) {
		case 'n':
			ros_namespace = myoptarg;
			break;

		default:
			print_usage("unrecognized flag");
			return nullptr;
		}
	}

	char index_namespace[sizeof("uav_") + 4];

	if (ros_namespace == nullptr) {
		int32_t ns_idx = -1;
		param_get(param_find("ZENOH_NS_IDX"), &ns_idx);

		if (ns_idx > -1) {
			if (ns_idx < 10000) {
				snprintf(index_namespace, sizeof(index_namespace), "uav_%u", (uint16_t)ns_idx);
				ros_namespace = index_namespace;

			} else {
				PX4_WARN("namespace index must be between 0 and 9999 inclusive; ignoring index-based namespace");
			}
		}
	}

	return new ZENOH(ros_namespace);
}

int zenoh_main(int argc, char *argv[])
{
	return ModuleBase::main(ZENOH::desc, argc, argv);
}
