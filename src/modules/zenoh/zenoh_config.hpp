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

/**
 * @file zenoh_config.hpp
 *
 * Defines Zenoh configuration backend
 *
 * @author Peter van der Perk <peter.vanderperk@nxp.com>
 */

#pragma once

#include <px4_platform_common/px4_config.h>
#include <px4_platform_common/log.h>

#include <lib/parameters/param.h>
#include <containers/List.hpp>
#include <zenoh-pico.h>

#define ZENOH_MAX_PATH_LENGTH (128 + 40)
#define ZENOH_ROOT_PATH       CONFIG_BOARD_ROOT_PATH"/zenoh"
#define ZENOH_PUB_CONFIG_PATH ZENOH_ROOT_PATH"/pub.csv"
#define ZENOH_SUB_CONFIG_PATH ZENOH_ROOT_PATH"/sub.csv"
#define ZENOH_NET_CONFIG_PATH ZENOH_ROOT_PATH"/net.txt"

#define NET_MODE_SIZE sizeof("client")
#define NET_LOCATOR_SIZE 64
#define NET_CONFIG_LINE_SIZE (NET_MODE_SIZE + NET_LOCATOR_SIZE)
#define KEYEXPR_RIHS01_SIZE sizeof("RIHS01_XXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXX")
#define KEYEXPR_MSG_NAME "px4_msgs::msg::dds_::"
#define KEYEXPR_MSG_NAME_SIZE sizeof(KEYEXPR_MSG_NAME)
#define TOPIC_INFO_SIZE (96)
#define ZENOH_RATE_LIMIT_FIELD_SIZE (16)
#define ZENOH_NAMESPACE_SIZE (32)
#ifdef CONFIG_ZENOH_PUB_OPTION_OVERRIDE
#define ZENOH_PUB_OPTIONS_SIZE (64)
#define MAX_LINE_SIZE (2 * TOPIC_INFO_SIZE + ZENOH_RATE_LIMIT_FIELD_SIZE + ZENOH_PUB_OPTIONS_SIZE + 4)
#else
#define MAX_LINE_SIZE (2 * TOPIC_INFO_SIZE + ZENOH_RATE_LIMIT_FIELD_SIZE)
#endif
#define KEYEXPR_SIZE (2 * TOPIC_INFO_SIZE + 2 * ZENOH_NAMESPACE_SIZE + KEYEXPR_MSG_NAME_SIZE + KEYEXPR_RIHS01_SIZE + 128)

// Minimum interval between two publications of a topic without a rate limit
// 4ms ~= 250Hz, as for the uXRCE-DDS client (UXRCE_DEFAULT_POLL_INTERVAL_MS)
#define ZENOH_DEFAULT_PUBLISH_INTERVAL_MS 4

// Publisher rate limit (Hz) semantics, aligned with the uXRCE-DDS client:
//   < 0 (ZENOH_RATE_LIMIT_DEFAULT): not set, use ZENOH_DEFAULT_PUBLISH_INTERVAL_MS
//   0 (ZENOH_RATE_LIMIT_UNLIMITED): rate limiting disabled
//   > 0: publish at most at this rate
#define ZENOH_RATE_LIMIT_DEFAULT (-1.f)
#define ZENOH_RATE_LIMIT_UNLIMITED (0.f)

class Zenoh_Config
{
public:
	Zenoh_Config();
	~Zenoh_Config();

	int cli(int argc, char *argv[]);

	void getNetworkConfig(char *mode, char *locator);
	int getPubCount()
	{
		return getLineCount(ZENOH_PUB_CONFIG_PATH);
	}
	int getSubCount()
	{
		return getLineCount(ZENOH_SUB_CONFIG_PATH);
	}
	// rate_limit: maximum publication rate in Hz, see ZENOH_RATE_LIMIT_DEFAULT and ZENOH_RATE_LIMIT_UNLIMITED
	int getPublisherMapping(char *topic, char *type, int *instance, float *rate_limit,
				z_publisher_options_t *opts = nullptr)
	{
		(void)opts;
#ifdef CONFIG_ZENOH_PUB_OPTION_OVERRIDE
		char options_str[ZENOH_PUB_OPTIONS_SIZE];
		int ret = getPubSubMapping(topic, type, instance, ZENOH_PUB_CONFIG_PATH, rate_limit, options_str);

		if (ret > 0 && opts != nullptr) {
			parsePublisherOptions(options_str, opts);
		}

		return ret;

#else
		return getPubSubMapping(topic, type, instance, ZENOH_PUB_CONFIG_PATH, rate_limit);
#endif
	}
	// existing_instance will be either 0 (should create a new instance) or nonzero (should reuse the existing 0 instance)
	int getSubscriberMapping(char *topic, char *type, int *existing_instance)
	{
		return getPubSubMapping(topic, type, existing_instance, ZENOH_SUB_CONFIG_PATH);
	}
	int closePubSubMapping();


private:
#ifdef CONFIG_ZENOH_PUB_OPTION_OVERRIDE
	bool parsePublisherOptions(const char *options_str, z_publisher_options_t *opts);
#endif
	// Config lines are "topic;type[;instance][;rate_limit][;options]": a numeric 4th field is
	// the rate limit (0 for unlimited), anything else is the options string. Without a rate limit
	// field, rate_limit is ZENOH_RATE_LIMIT_DEFAULT.
	int getPubSubMapping(char *topic, char *type, int *new_instance, const char *filename, float *rate_limit = nullptr,
			     char *options_str = nullptr);
	int AddPubSub(char *topic, char *datatype, int new_instance, const char *filename,
		      float rate_limit = ZENOH_RATE_LIMIT_DEFAULT,
		      const char *options_str = nullptr);
	int DeletePubSub(char *topic, const char *filename);
	int SetNetworkConfig(char *mode, char *locator);
	int getLineCount(const char *filename);

	int parse_csv_line(char *line, const char **fields, int max_fields);
	void generate_clean_config();
	void dump_config();

	FILE *fp_mapping;


};
