/****************************************************************************
 *
 *   Copyright (c) 2016-2021 PX4 Development Team. All rights reserved.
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

#include <px4_platform_common/px4_config.h>
#include <px4_platform_common/console_buffer.h>
#include "logged_topics.h"
#include "logger.h"
#include "messages.h"

#include <dirent.h>
#include <inttypes.h>
#include <sys/stat.h>
#include <errno.h>
#include <string.h>
#include <stdlib.h>
#include <time.h>
#include <math.h>

#include <uORB/uORBMessageFields.hpp>
#include <uORB/Publication.hpp>
#include <uORB/topics/uORBTopics.hpp>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/vehicle_command_ack.h>
#include <uORB/topics/battery_status.h>
#include <uORB/topics/sensor_accel_fifo.h>
#include <uORB/topics/sensor_gyro_fifo.h>
#include <uORB/topics/sensor_selection.h>

#include <containers/Bitset.hpp>
#include <drivers/drv_hrt.h>
#include <mathlib/math/Limits.hpp>
#include <px4_platform/cpuload.h>
#include <px4_platform_common/getopt.h>
#include <px4_platform_common/events.h>
#include <px4_platform_common/log.h>
#include <px4_platform_common/posix.h>
#include <px4_platform_common/sem.h>
#include <px4_platform_common/shutdown.h>
#include <px4_platform_common/tasks.h>
#include <systemlib/mavlink_log.h>
#include <replay/definitions.hpp>
#include <version/version.h>
#include <component_information/checksums.h>

//#define DBGPRINT //write status output every few seconds

static_assert(uORB::orb_untokenized_fields_max_length < sizeof(ulog_message_format_s::format) -
	      HEATSHRINK_DECODER_INPUT_BUFFER_SIZE(_),
	      "msg definition too long / buffer too short");

#if defined(DBGPRINT)
// needed for mallinfo
#if defined(__PX4_POSIX) && !defined(__PX4_DARWIN)
#include <malloc.h>
#endif /* __PX4_POSIX */

// struct mallinfo not available on OSX?
#if defined(__PX4_DARWIN)
#undef DBGPRINT
#endif /* defined(__PX4_DARWIN) */
#endif /* defined(DBGPRINT) */

using namespace px4::logger;
using namespace time_literals;


/* This is used to schedule work for the logger (periodic scan for updated topics) */
static void timer_callback(void *arg)
{
	/* Note: we are in IRQ context here (on NuttX) */

	Logger::timer_callback_data_s *data = (Logger::timer_callback_data_s *)arg;

	int semaphore_value = 0;

	px4_sem_getvalue(&data->semaphore, &semaphore_value);

	/* check the value of the semaphore: if the logger cannot keep up with running it's main loop as fast
	 * as the timer_callback here increases the semaphore count, the counter would increase unbounded,
	 * leading to an overflow at some point. This case we want to avoid here, so we check the current
	 * value against a (somewhat arbitrary) threshold, and avoid calling sem_post() if it's exceeded.
	 * (it's not a problem if the threshold is a bit too large, it just means the logger will do
	 * multiple iterations at once, the next time it's scheduled).
	 * As the watchdog also uses the counter we use a conservatively high value */
	bool semaphore_value_saturated = semaphore_value > 100;

	if (watchdog_update(data->watchdog_data, semaphore_value_saturated)) {
		data->watchdog_triggered.store(true);
	}

	if (semaphore_value_saturated) {
		return;
	}

	px4_sem_post(&data->semaphore);

}


int logger_main(int argc, char *argv[])
{
	// logger currently assumes little endian
	int num = 1;

	if (*(char *)&num != 1) {
		PX4_ERR("Logger only works on little endian!\n");
		return 1;
	}

	return ModuleBase::main(Logger::desc, argc, argv);
}

namespace px4
{
namespace logger
{

ModuleBase::Descriptor Logger::desc{task_spawn, custom_command, print_usage};

constexpr const char *Logger::LOG_ROOT[(int)LogType::Count];

int Logger::custom_command(int argc, char *argv[])
{
	if (!is_running(desc)) {
		print_usage("logger not running");
		return 1;
	}

#ifdef __PX4_NUTTX

	if (!strcmp(argv[0], "trigger_watchdog")) {
		get_instance<Logger>(desc)->trigger_watchdog_now();
		return 0;
	}

#endif

	if (!strcmp(argv[0], "on")) {
		get_instance<Logger>(desc)->set_manual_logging(true);
		return 0;
	}

	if (!strcmp(argv[0], "off")) {
		get_instance<Logger>(desc)->set_manual_logging(false);
		return 0;
	}

	return print_usage("unknown command");
}

int Logger::run_trampoline(int argc, char *argv[])
{
	return ModuleBase::run_trampoline_impl(desc, [](int ac, char *av[]) -> ModuleBase * {
		return Logger::instantiate(ac, av);
	}, argc, argv);
}

int Logger::task_spawn(int argc, char *argv[])
{
	desc.task_id = px4_task_spawn_cmd("logger",
					  SCHED_DEFAULT,
					  SCHED_PRIORITY_LOG_CAPTURE,
					  PX4_STACK_ADJUSTED(CONFIG_LOGGER_STACK_SIZE),
					  (px4_main_t)&run_trampoline,
					  (char *const *)argv);

	if (desc.task_id < 0) {
		desc.task_id = -1;
		return -errno;
	}

	return 0;
}

int Logger::print_status()
{
	PX4_INFO("Running in mode: %s", configured_backend_mode());
	PX4_INFO("Number of subscriptions: %i (%i bytes)", _num_subscriptions,
		 (int)(_num_subscriptions * sizeof(LoggerSubscription)));

	bool is_logging = false;

	if (_writer.is_started(LogType::Full, LogWriter::BackendFile)) {
		PX4_INFO("Full File Logging Running:");
		print_statistics(LogType::Full);
		is_logging = true;
	}

	if (_writer.is_started(LogType::Mission, LogWriter::BackendFile)) {
		PX4_INFO("Mission File Logging Running:");
		print_statistics(LogType::Mission);
		is_logging = true;
	}

	if (_writer.is_started(LogType::Full, LogWriter::BackendMavlink)) {
		PX4_INFO("Mavlink Logging Running (Full log)");
		is_logging = true;
	}

	if (!is_logging) {
		PX4_INFO("Not logging");
	}

	return 0;
}

void Logger::print_statistics(LogType type)
{
	if (!_writer.is_started(type, LogWriter::BackendFile)) { //currently only statistics for file logging
		return;
	}

	Statistics &stats = _statistics[(int)type];

	/* this is only for the file backend */
	float kibibytes = _writer.get_total_written_file(type) / 1024.0f;
	float mebibytes = kibibytes / 1024.0f;
	float seconds = ((float)(hrt_absolute_time() - stats.start_time_file)) / 1000000.0f;

	PX4_INFO("Log file: %s/%s/%s", LOG_ROOT[(int)type], _file_name[(int)type].log_dir, _file_name[(int)type].log_file_name);

	if (mebibytes < 0.1f) {
		PX4_INFO("Wrote %4.2f KiB (avg %5.2f KiB/s)", (double)kibibytes, (double)(kibibytes / seconds));

	} else {
		PX4_INFO("Wrote %4.2f MiB (avg %5.2f KiB/s)", (double)mebibytes, (double)(kibibytes / seconds));
	}

	PX4_INFO("Since last status: dropouts: %zu (max len: %.3f s), max used buffer: %zu / %zu B",
		 stats.write_dropouts, (double)stats.max_dropout_duration, stats.high_water, _writer.get_buffer_size_file(type));
	stats.high_water = 0;
	stats.write_dropouts = 0;
	stats.max_dropout_duration = 0.f;
}

Logger *Logger::instantiate(int argc, char *argv[])
{
	uint32_t log_interval = 3500;
	float rate_factor = 1.0f;
	int log_buffer_size = 12 * 1024;
	Logger::LogMode log_mode = Logger::LogMode::while_armed;
	bool error_flag = false;
	bool log_name_timestamp = false;
	LogWriter::Backend backend = LogWriter::BackendAll;
	const char *poll_topic = nullptr;

	int myoptind = 1;
	int ch;
	const char *myoptarg = nullptr;

	while ((ch = px4_getopt(argc, argv, "r:b:aetfm:p:xc:", &myoptind, &myoptarg)) != EOF) {
		switch (ch) {
		case 'r': {
				unsigned long r = strtoul(myoptarg, nullptr, 10);

				if (r <= 0) {
					r = 1e6;
				}

				log_interval = 1e6 / r;
			}
			break;

		case 'c':
			rate_factor = strtof(myoptarg, nullptr);
			break;

		case 'x':
			log_mode = Logger::LogMode::rc_aux1;
			break;

		case 'e':
			if (log_mode != Logger::LogMode::boot_until_shutdown) {
				//setting boot_until_shutdown can't lower mode to boot_until_disarm
				log_mode = Logger::LogMode::boot_until_disarm;

			}

			break;

		case 'f':
			log_mode = Logger::LogMode::boot_until_shutdown;
			break;

		case 'a':
			log_mode = Logger::LogMode::arm_until_shutdown;
			break;

		case 'b': {
				unsigned long s = strtoul(myoptarg, nullptr, 10);

				if (s < 1) {
					s = 1;
				}

				log_buffer_size = 1024 * s;
			}
			break;

		case 't':
			log_name_timestamp = true;
			break;


		case 'm':
			if (!strcmp(myoptarg, "file")) {
				backend = LogWriter::BackendFile;

			} else if (!strcmp(myoptarg, "mavlink")) {
				backend = LogWriter::BackendMavlink;

			} else if (!strcmp(myoptarg, "all")) {
				backend = LogWriter::BackendAll;

			} else {
				PX4_ERR("unknown mode: %s", myoptarg);
				error_flag = true;
			}

			break;

		case 'p':
			poll_topic = myoptarg;
			break;

		case '?':
			error_flag = true;
			break;

		default:
			PX4_WARN("unrecognized flag");
			error_flag = true;
			break;
		}
	}

	if (error_flag) {
		return nullptr;
	}

	Logger *logger = new Logger(backend, log_buffer_size, log_interval, poll_topic, log_mode, log_name_timestamp,
				    rate_factor);

#if defined(DBGPRINT) && defined(__PX4_NUTTX)
	struct mallinfo alloc_info = mallinfo();
	PX4_INFO("largest free chunk: %d bytes", alloc_info.mxordblk);
	PX4_INFO("remaining free heap: %d bytes", alloc_info.fordblks);
#endif /* DBGPRINT */

	if (logger == nullptr) {
		PX4_ERR("alloc failed");

	} else {
#ifndef __PX4_NUTTX
		//check for replay mode
		const char *logfile = getenv(px4::replay::ENV_FILENAME);

		if (logfile) {
			logger->setReplayFile(logfile);
		}

#endif /* __PX4_NUTTX */

	}

	return logger;
}

Logger::Logger(LogWriter::Backend backend, size_t buffer_size, uint32_t log_interval, const char *poll_topic_name,
	       LogMode log_mode, bool log_name_timestamp, float rate_factor) :
	ModuleParams(nullptr),
	_log_mode(log_mode),
	_log_name_timestamp(log_name_timestamp),
	_event_subscription(ORB_ID::event),
	_writer(backend, buffer_size),
	_log_interval(log_interval),
	_rate_factor(rate_factor)
{
	if (poll_topic_name) {
		const orb_metadata *const *topics = orb_get_topics();

		for (size_t i = 0; i < orb_topics_count(); i++) {
			if (strcmp(poll_topic_name, topics[i]->o_name) == 0) {
				_polling_topic_meta = topics[i];
				break;
			}
		}

		if (!_polling_topic_meta) {
			PX4_ERR("Failed to find topic %s", poll_topic_name);
		}
	}
}

Logger::~Logger()
{
	if (_replay_file_name) {
		free(_replay_file_name);
	}

	delete[](_msg_buffer);
	delete[](_subscriptions);
}

void Logger::update_params()
{
	// check for parameter updates
	if (_parameter_update_sub.updated()) {
		// clear update
		parameter_update_s pupdate;
		_parameter_update_sub.copy(&pupdate);

		// update parameters from storage
		ModuleParams::updateParams();
	}
}

bool Logger::request_stop_static()
{
	if (is_running(desc)) {
		get_instance<Logger>(desc)->request_stop();
		return false;
	}

	return true;
}

bool Logger::copy_if_updated(int sub_idx, void *buffer, bool try_to_subscribe)
{
	LoggerSubscription &sub = _subscriptions[sub_idx];

	if (!sub.enabled) {
		return false;
	}

	bool updated = false;

	if (sub.valid()) {
		if (sub.get_interval_us() == 0) {
			// record gaps in full rate (no interval) messages
			const unsigned last_generation = sub.get_last_generation();
			updated = sub.update(buffer);

			if (updated && (sub.get_last_generation() != last_generation + 1)) {
				// error, missed a message
				_message_gaps++;
			}

		} else {
			updated = sub.update(buffer);
		}

	} else if (try_to_subscribe) {
		if (sub.subscribe()) {
			write_add_logged_msg(LogType::Full, sub);

			if (sub_idx < _num_mission_subs) {
				write_add_logged_msg(LogType::Mission, sub);
			}

			// copy first data
			updated = sub.copy(buffer);
		}
	}

	return updated;
}

const char *Logger::configured_backend_mode() const
{
	switch (_writer.backend()) {
	case LogWriter::BackendFile: return "file";

	case LogWriter::BackendMavlink: return "mavlink";

	case LogWriter::BackendAll: return "all";

	default: return "several";
	}
}

bool Logger::initialize_topics()
{
	// get the logging profile
	SDLogProfileMask sdlog_profile = (SDLogProfileMask)_param_sdlog_profile.get();

	LoggedTopics logged_topics;
	logged_topics.set_rate_factor(_rate_factor);

	// initialize mission topics
	logged_topics.initialize_mission_topics((MissionLogType)_param_sdlog_mission.get());
	_num_mission_subs = logged_topics.numMissionSubscriptions();

	if (_num_mission_subs > 0) {
		if (_num_mission_subs >= MAX_MISSION_TOPICS_NUM) {
			PX4_ERR("Max num mission topics exceeded (%i)", _num_mission_subs);
			_num_mission_subs = MAX_MISSION_TOPICS_NUM;
		}

		for (int i = 0; i < _num_mission_subs; ++i) {
			_mission_subscriptions[i].min_delta_ms = logged_topics.subscriptions().sub[i].interval_ms;
			_mission_subscriptions[i].next_write_time = 0;
		}

		int mkdir_ret = mkdir(LOG_ROOT[(int)LogType::Mission], S_IRWXU | S_IRWXG | S_IRWXO);

		if (mkdir_ret != 0 && errno != EEXIST) {
			PX4_ERR("failed creating log root dir: %s (%i)", LOG_ROOT[(int)LogType::Mission], errno);
		}
	}

	if (!logged_topics.initialize_logged_topics(sdlog_profile)) {
		return false;
	}

	if ((sdlog_profile & SDLogProfileMask::RAW_IMU_ACCEL_FIFO) || (sdlog_profile & SDLogProfileMask::RAW_IMU_GYRO_FIFO)) {
		// if we are logging high-rate FIFO, reduce the logging interval & increase process priority to avoid missing samples
		PX4_INFO("Logging FIFO data: increasing task prio and logging rate");
		_log_interval = 800;
		sched_param param{};
		param.sched_priority = SCHED_PRIORITY_ATTITUDE_CONTROL;
		int ret = pthread_setschedparam(pthread_self(), SCHED_DEFAULT, &param);

		if (ret != 0) {
			PX4_ERR("pthread_setschedparam failed (%i)", ret);
		}
	}

	_num_excluded_optional_topic_ids = logged_topics.subscriptions().num_excluded_optional_topic_ids;
	memcpy(_excluded_optional_topic_ids, logged_topics.subscriptions().excluded_optional_topic_ids,
	       sizeof(_excluded_optional_topic_ids));

	delete[](_subscriptions);
	_subscriptions = nullptr;
	_gyro_fifo_sub_idx = -1;
	_accel_fifo_sub_idx = -1;

	if (logged_topics.subscriptions().count > 0) {
		_subscriptions = new LoggerSubscription[logged_topics.subscriptions().count];

		if (!_subscriptions) {
			PX4_ERR("alloc failed");
			return false;
		}

		for (int i = 0; i < logged_topics.subscriptions().count; ++i) {
			const LoggedTopics::RequestedSubscription &sub = logged_topics.subscriptions().sub[i];
			_subscriptions[i] = LoggerSubscription(sub.id, sub.interval_ms, sub.instance);
			_subscriptions[i].subscribe();

			if (sub.use_selected_imu_instance) {
				if (sub.id == ORB_ID::sensor_gyro_fifo) {
					_gyro_fifo_sub_idx = i;

				} else if (sub.id == ORB_ID::sensor_accel_fifo) {
					_accel_fifo_sub_idx = i;
				}
			}
		}
	}

	_num_subscriptions = logged_topics.subscriptions().count;
	return true;
}

void Logger::run()
{
	PX4_INFO("logger started (mode=%s)", configured_backend_mode());

	if (_writer.backend() & LogWriter::BackendFile) {
		int mkdir_ret = mkdir(LOG_ROOT[(int)LogType::Full], S_IRWXU | S_IRWXG | S_IRWXO);

		if (mkdir_ret == 0) {
			PX4_INFO("log root dir created: %s", LOG_ROOT[(int)LogType::Full]);

		} else if (errno != EEXIST) {
			PX4_ERR("failed creating log root dir: %s (%i)", LOG_ROOT[(int)LogType::Full], errno);

			if ((_writer.backend() & ~LogWriter::BackendFile) == 0) {
				return;
			}
		}

		// Get the next session directory index
		util::LogDirInfo dir_info;

		if (util::scan_log_directories(LOG_ROOT[(int)LogType::Full], dir_info)) {
			_file_name[(int)LogType::Full].sess_dir_index = dir_info.sess_idx_max + 1;

		} else {
			_file_name[(int)LogType::Full].sess_dir_index = 0;
		}
	}

	uORB::Subscription parameter_update_sub(ORB_ID(parameter_update));

	if (!initialize_topics()) {
		return;
	}

	//all topics added. Get required message buffer size
	int max_msg_size = 0;

	for (int sub = 0; sub < _num_subscriptions; ++sub) {
		//use o_size, because that's what orb_copy will use
		if (_subscriptions[sub].get_topic()->o_size > max_msg_size) {
			max_msg_size = _subscriptions[sub].get_topic()->o_size;
		}
	}

	if (_event_subscription.get_topic()->o_size > max_msg_size) {
		max_msg_size = _event_subscription.get_topic()->o_size;
	}

	max_msg_size += sizeof(ulog_message_data_s);

	if (sizeof(ulog_message_logging_s) > (size_t)max_msg_size) {
		max_msg_size = sizeof(ulog_message_logging_s);
	}

	if (_polling_topic_meta && _polling_topic_meta->o_size > max_msg_size) {
		max_msg_size = _polling_topic_meta->o_size;
	}

	if (max_msg_size > _msg_buffer_len) {
		if (_msg_buffer) {
			delete[](_msg_buffer);
		}

		_msg_buffer_len = max_msg_size;
		_msg_buffer = new uint8_t[_msg_buffer_len];

		if (!_msg_buffer) {
			PX4_ERR("failed to alloc message buffer");
			return;
		}
	}


	if (!_writer.init()) {
		PX4_ERR("writer init failed");
		return;
	}

	/* debug stats */
	hrt_abstime	timer_start = 0;
	uint32_t	total_bytes = 0;

	px4_register_shutdown_hook(&Logger::request_stop_static);

	const bool disable_boot_logging = get_disable_boot_logging();

	if ((_log_mode == LogMode::boot_until_disarm || _log_mode == LogMode::boot_until_shutdown) && !disable_boot_logging) {
		start_log_file(LogType::Full);
	}

	/* init the update timer */
	struct hrt_call timer_call {};
	px4_sem_init(&_timer_callback_data.semaphore, 0, 0);
	/* timer_semaphore use case is a signal */
	px4_sem_setprotocol(&_timer_callback_data.semaphore, SEM_PRIO_NONE);

	orb_sub_t polling_topic_sub = ORB_SUB_INVALID;

	if (_polling_topic_meta) {
		polling_topic_sub = orb_subscribe(_polling_topic_meta);

		if (!orb_sub_valid(polling_topic_sub)) {
			PX4_ERR("Failed to subscribe (%i)", errno);
		}

	} else {

		if (_writer.backend() & LogWriter::BackendFile) {

			const pid_t pid_self = getpid();
			const pthread_t writer_thread = _writer.thread_id_file();

			// sched_note_start is already called from pthread_create and task_create,
			// which means we can expect to find the tasks in system_load.tasks, as required in watchdog_initialize
			watchdog_initialize(pid_self, writer_thread, _timer_callback_data.watchdog_data);
		}

		hrt_call_every(&timer_call, _log_interval, _log_interval, timer_callback, &_timer_callback_data);
	}

	// check for new subscription data
	hrt_abstime next_subscribe_check = 0;
	int next_subscribe_topic_index = -1; // this is used to distribute the checks over time

	if (orb_sub_valid(polling_topic_sub)) {
		_lockstep_component = px4_lockstep_register_component();
	}

	bool was_started = false;

	while (!should_exit()) {
		// Start/stop logging (depending on logging mode, by default when arming/disarming)
		const bool logging_started = start_stop_logging();

		if (logging_started) {
#ifdef DBGPRINT
			timer_start = hrt_absolute_time();
			total_bytes = 0;
#endif /* DBGPRINT */
		}

		/* check for logging command from MAVLink (start/stop streaming) */
		handle_vehicle_command_update();

		if (_timer_callback_data.watchdog_triggered.load()) {
			_timer_callback_data.watchdog_triggered.store(false);
			initialize_load_output(PrintLoadReason::Watchdog);
		}


		const hrt_abstime loop_time = hrt_absolute_time();

		if (_writer.is_started(LogType::Full)) { // mission log only runs when full log is also started

			if (!was_started) {
				adjust_subscription_updates();
			}

			/* check if we need to output the process load */
			if (_next_load_print != 0 && loop_time >= _next_load_print) {
				_next_load_print = 0;
				write_load_output();

				if (_should_stop_file_log) {
					_should_stop_file_log = false;
					stop_log_file(LogType::Full);
					continue; // skip to next loop iteration
				}
			}

			/* Check if parameters have changed */
			if (!_should_stop_file_log) { // do not record param changes after disarming
				if (parameter_update_sub.updated()) {
					// clear update
					parameter_update_s pupdate;
					parameter_update_sub.copy(&pupdate);

					write_changed_parameters(LogType::Full);
				}
			}

			/* wait for lock on log buffer */
			_writer.lock();

			for (int sub_idx = 0; sub_idx < _num_subscriptions; ++sub_idx) {
				LoggerSubscription &sub = _subscriptions[sub_idx];
				/* if this topic has been updated, copy the new data into the message buffer
				 * and write a message to the log
				 */
				const bool try_to_subscribe = (sub_idx == next_subscribe_topic_index);

				// A topic logged at full rate keeps every message of its queue. A few go per loop, so a backlog (at
				// log start or after a stall) can't fill the write buffer at once.
				const unsigned max_messages = (sub.get_interval_us() == 0)
							      ? math::min<unsigned>(sub.get_topic()->o_queue, MAX_QUEUED_MESSAGES_PER_LOOP) : 1;

				for (unsigned n = 0; (n < max_messages)
				     && copy_if_updated(sub_idx, _msg_buffer + sizeof(ulog_message_data_s), try_to_subscribe); n++) {

					if (sub.get_topic() == ORB_ID(dronecan_node_parameter)) {
						// Parameters of DroneCAN nodes are logged like the ones of the autopilot, not as topic data
						dronecan_node_parameter_s node_param{};
						memcpy(&node_param, _msg_buffer + sizeof(ulog_message_data_s), sub.get_topic()->o_size_no_padding);

						if (write_node_parameter(node_param)) { // not acknowledged when the log buffer was full
							dronecan_node_parameter_ack_s ack{};
							ack.timestamp = hrt_absolute_time();
							ack.sequence = node_param.sequence;
							_node_param_ack_pub.publish(ack);
						}

						continue;
					}

					// each message consists of a header followed by an orb data object
					const size_t msg_size = sizeof(ulog_message_data_s) + sub.get_topic()->o_size_no_padding;
					const uint16_t write_msg_size = static_cast<uint16_t>(msg_size - ULOG_MSG_HEADER_LEN);
					const uint16_t write_msg_id = sub.msg_id;

					//write one byte after another (necessary because of alignment)
					_msg_buffer[0] = (uint8_t)write_msg_size;
					_msg_buffer[1] = (uint8_t)(write_msg_size >> 8);
					_msg_buffer[2] = static_cast<uint8_t>(ULogMessageType::DATA);
					_msg_buffer[3] = (uint8_t)write_msg_id;
					_msg_buffer[4] = (uint8_t)(write_msg_id >> 8);

					// PX4_INFO("topic: %s, size = %zu, out_size = %zu", sub.get_topic()->o_name, sub.get_topic()->o_size, msg_size);

					// full log
					const bool written = write_message(LogType::Full, _msg_buffer, msg_size);

#ifdef DBGPRINT

					if (written) {
						total_bytes += msg_size;
					}

#endif /* DBGPRINT */

					// mission log
					if (sub_idx < _num_mission_subs) {
						if (_writer.is_started(LogType::Mission)) {
							if (_mission_subscriptions[sub_idx].next_write_time < (loop_time / 100000)) {
								unsigned delta_time = _mission_subscriptions[sub_idx].min_delta_ms;

								if (delta_time > 0) {
									_mission_subscriptions[sub_idx].next_write_time = (loop_time / 100000) + delta_time / 100;
								}

								write_message(LogType::Mission, _msg_buffer, msg_size);
							}
						}
					}

					// The write buffer is full: the rest of the queue waits for the next loop instead of being
					// copied out and lost
					if (!written) {
						break;
					}
				}
			}

			// check for new events
			handle_event_updates(total_bytes);

			// check for new logging message(s)
			log_message_s log_message;

			if (_log_message_sub.update(&log_message)) {
				const char *message = (const char *)log_message.text;
				int message_len = strnlen(message, sizeof(log_message.text));

				if (message_len > 0) {
					uint16_t write_msg_size = sizeof(ulog_message_logging_s) - sizeof(ulog_message_logging_s::message)
								  - ULOG_MSG_HEADER_LEN + message_len;
					_msg_buffer[0] = (uint8_t)write_msg_size;
					_msg_buffer[1] = (uint8_t)(write_msg_size >> 8);
					_msg_buffer[2] = static_cast<uint8_t>(ULogMessageType::LOGGING);
					_msg_buffer[3] = log_message.severity + '0';
					memcpy(_msg_buffer + 4, &log_message.timestamp, sizeof(ulog_message_logging_s::timestamp));
					strncpy((char *)(_msg_buffer + 12), message, sizeof(ulog_message_logging_s::message));

					write_message(LogType::Full, _msg_buffer, write_msg_size + ULOG_MSG_HEADER_LEN);
				}
			}

			// Add sync magic
			if (loop_time > _last_sync_time + 500_ms) {
				uint16_t write_msg_size = static_cast<uint16_t>(sizeof(ulog_message_sync_s) - ULOG_MSG_HEADER_LEN);
				_msg_buffer[0] = (uint8_t)write_msg_size;
				_msg_buffer[1] = (uint8_t)(write_msg_size >> 8);
				_msg_buffer[2] = static_cast<uint8_t>(ULogMessageType::SYNC);

				// sync byte sequence
				_msg_buffer[3] = 0x2F;
				_msg_buffer[4] = 0x73;
				_msg_buffer[5] = 0x13;
				_msg_buffer[6] = 0x20;
				_msg_buffer[7] = 0x25;
				_msg_buffer[8] = 0x0C;
				_msg_buffer[9] = 0xBB;
				_msg_buffer[10] = 0x12;

				write_message(LogType::Full, _msg_buffer, write_msg_size + ULOG_MSG_HEADER_LEN);
				_last_sync_time = loop_time;
			}

			// update buffer statistics
			for (int i = 0; i < (int)LogType::Count; ++i) {
				if (!_statistics[i].dropout_start && (_writer.get_buffer_fill_count_file((LogType)i) > _statistics[i].high_water)) {
					_statistics[i].high_water = _writer.get_buffer_fill_count_file((LogType)i);
				}
			}

			publish_logger_status();

			/* release the log buffer */
			_writer.unlock();

			/* notify the writer thread */
			_writer.notify();

			/* subscription update */
			if (next_subscribe_topic_index != -1) {
				if (++next_subscribe_topic_index >= _num_subscriptions) {
					next_subscribe_topic_index = -1;
					next_subscribe_check = loop_time + TRY_SUBSCRIBE_INTERVAL;
				}

			} else if (loop_time > next_subscribe_check) {
				next_subscribe_topic_index = 0;
			}

			debug_print_buffer(total_bytes, timer_start);

			// Rotate log file when it exceeds max size (if SDLOG_MAX_SIZE > 0)
			if (_max_log_file_size > 0 &&
			    _writer.get_total_written_file(LogType::Full) > _max_log_file_size) {
				PX4_INFO("Log file size limit reached, rotating");
				stop_log_file(LogType::Full);
				start_log_file(LogType::Full);
			}

			was_started = true;

		} else { // not logging

			// try to subscribe to new topics, even if we don't log, so that:
			// - we avoid subscribing to many topics at once, when logging starts
			// - we'll get the data immediately once we start logging (no need to wait for the next subscribe timeout)
			if (next_subscribe_topic_index != -1) {
				if (!_subscriptions[next_subscribe_topic_index].valid()) {
					_subscriptions[next_subscribe_topic_index].subscribe();
				}

				if (++next_subscribe_topic_index >= _num_subscriptions) {
					next_subscribe_topic_index = -1;
					next_subscribe_check = loop_time + TRY_SUBSCRIBE_INTERVAL;
				}

			} else if (loop_time > next_subscribe_check) {
				next_subscribe_topic_index = 0;
			}

			was_started = false;
		}

		handle_file_write_error();

		update_params();

		// wait for next loop iteration...
		if (orb_sub_valid(polling_topic_sub)) {
			px4_lockstep_progress(_lockstep_component);

			px4_pollfd_struct_t fds[1];
			fds[0].fd = polling_topic_sub;
			fds[0].events = POLLIN;
			int pret = px4_poll(fds, 1, 20);

			if (pret < 0) {
				PX4_ERR("poll failed (%i)", pret);

			} else if (pret != 0) {
				if (fds[0].revents & POLLIN) {
					// need to to an orb_copy so that the next poll will not return immediately
					orb_copy(_polling_topic_meta, polling_topic_sub, _msg_buffer);
				}
			}

		} else {
			/*
			 * We wait on the semaphore, which periodically gets updated by a high-resolution timer.
			 * The simpler alternative would be:
			 *   usleep(max(300, _log_interval - elapsed_time_since_loop_start));
			 * And on linux this is quite accurate as well, but under NuttX it is not accurate,
			 * because usleep() has only a granularity of CONFIG_MSEC_PER_TICK (=1ms).
			 */
			while (px4_sem_wait(&_timer_callback_data.semaphore) != 0) {}
		}
	}

	px4_lockstep_unregister_component(_lockstep_component);

	stop_log_file(LogType::Full);
	stop_log_file(LogType::Mission);

	hrt_cancel(&timer_call);
	px4_sem_destroy(&_timer_callback_data.semaphore);

	// stop the writer thread
	_writer.thread_stop();

	if (orb_sub_valid(polling_topic_sub)) {
		orb_unsubscribe(polling_topic_sub);
	}

	if (_mavlink_log_pub) {
		orb_unadvertise(_mavlink_log_pub);
		_mavlink_log_pub = nullptr;
	}

	px4_unregister_shutdown_hook(&Logger::request_stop_static);
}

void Logger::debug_print_buffer(uint32_t &total_bytes, hrt_abstime &timer_start)
{
#ifdef DBGPRINT
	double deltat = (double)(hrt_absolute_time() - timer_start)  * 1e-6;

	if (deltat > 4.0) {
		struct mallinfo alloc_info = mallinfo();
		double throughput = total_bytes / deltat;
		PX4_INFO("%8.1f kB/s, %zu highWater,  %d dropouts, %5.3f sec max, free heap: %d",
			 throughput / 1.e3, _statistics[0].high_water, _statistics[0].write_dropouts,
			 (double)_statistics[0].max_dropout_duration, alloc_info.fordblks);

		_statistics[0].high_water = 0;
		_statistics[0].max_dropout_duration = 0.f;
		total_bytes = 0;
		timer_start = hrt_absolute_time();
	}

#endif /* DBGPRINT */
}

bool Logger::handle_event_updates(uint32_t &total_bytes)
{
	bool data_written = false;

	while (_event_subscription.updated()) {
		// Copy into an aligned struct first: the message data in _msg_buffer is
		// not necessarily aligned for event_s.
		event_s orb_event;
		_event_subscription.copy(&orb_event);
		uint8_t *const msg_data = _msg_buffer + sizeof(ulog_message_data_s);

		if (events::internalLogLevel(orb_event.log_levels) == events::LogLevelInternal::Disabled) {
			++_event_sequence_offset; // skip this event

		} else {
			// adjust sequence number
			orb_event.event_sequence -= _event_sequence_offset;
			memcpy(msg_data, &orb_event, sizeof(orb_event));

			size_t msg_size = sizeof(ulog_message_data_s) + _event_subscription.get_topic()->o_size_no_padding;
			uint16_t write_msg_size = static_cast<uint16_t>(msg_size - ULOG_MSG_HEADER_LEN);
			uint16_t write_msg_id = _event_subscription.msg_id;
			//write one byte after another (because of alignment)
			_msg_buffer[0] = (uint8_t)write_msg_size;
			_msg_buffer[1] = (uint8_t)(write_msg_size >> 8);
			_msg_buffer[2] = static_cast<uint8_t>(ULogMessageType::DATA);
			_msg_buffer[3] = (uint8_t)write_msg_id;
			_msg_buffer[4] = (uint8_t)(write_msg_id >> 8);

			// full log
			if (write_message(LogType::Full, _msg_buffer, msg_size)) {

#ifdef DBGPRINT
				total_bytes += msg_size;
#endif /* DBGPRINT */

				data_written = true;
			}

			// mission log: only warnings or higher
			if (events::internalLogLevel(orb_event.log_levels) <= events::LogLevelInternal::Warning) {
				if (_writer.is_started(LogType::Mission)) {
					orb_event.event_sequence -= _event_sequence_offset_mission;
					memcpy(msg_data, &orb_event, sizeof(orb_event));

					if (write_message(LogType::Mission, _msg_buffer, msg_size)) {
						data_written = true;
					}
				}

			} else {
				++_event_sequence_offset_mission; // skip this event
			}
		}
	}

	return data_written;
}

void Logger::publish_logger_status()
{
	if (hrt_elapsed_time(&_logger_status_last) >= 1_s) {
		for (int i = 0; i < (int)LogType::Count; ++i) {

			logger_status_s status = {};
			status.type = i;
			status.backend = _writer.backend();
			status.num_messages = _num_subscriptions;
			status.timestamp = hrt_absolute_time();

			const LogType log_type = static_cast<LogType>(i);

			if (_writer.is_started(log_type)) {

				const size_t buffer_fill_count_file = _writer.get_buffer_fill_count_file(log_type);

				const float kb_written = _writer.get_total_written_file(log_type) / 1024.0f;
				const float seconds = hrt_elapsed_time(&_statistics[i].start_time_file) * 1e-6f;

				status.is_logging = true;
				status.file_start_time = _statistics[i].start_time_file;
				status.total_written_kb = kb_written;
				status.write_rate_kb_s = (seconds > FLT_EPSILON) ? kb_written / seconds : 0.f;
				status.dropouts = _statistics[i].write_dropouts;
				status.message_gaps = _message_gaps;
				status.buffer_used_bytes = buffer_fill_count_file;
				status.buffer_size_bytes = _writer.get_buffer_size_file(log_type);
			}

			_logger_status_pub[i].publish(status);
		}

		_logger_status_last = hrt_absolute_time();
	}
}

void Logger::adjust_subscription_updates()
{
	// we want subscriptions to update evenly distributed over time to avoid
	// data bursts. This is particularly important for low-rate topics
	hrt_abstime now = hrt_absolute_time();
	int j = 0;

	for (int i = 0; i < _num_subscriptions; ++i) {
		if (_subscriptions[i].get_interval_us() >= 500_ms) {
			hrt_abstime adjustment = (_log_interval * j) % 500_ms;

			if (adjustment < now) {
				_subscriptions[i].set_last_update(now - adjustment);
			}

			++j;
		}
	}
}

bool Logger::get_disable_boot_logging()
{
	if (_param_sdlog_boot_bat.get()) {
		battery_status_s battery_status;
		uORB::Subscription battery_status_sub{ORB_ID(battery_status)};

		if (battery_status_sub.copy(&battery_status)) {
			if (!battery_status.connected) {
				return true;
			}

		} else {
			PX4_WARN("battery_status not published. Logging anyway");
		}
	}

	return false;
}

bool Logger::start_stop_logging()
{
	bool updated = false;
	bool desired_state = false;
	int command = _manual_logging_command.load();
	const bool manual_command_received = command != (int)ManualLoggingCommand::None
					     && _manual_logging_command.compare_exchange(&command, (int)ManualLoggingCommand::None);

	if (manual_command_received) {
		_manual_start_override = command == (int)ManualLoggingCommand::Start;
		_manual_stop_active = command == (int)ManualLoggingCommand::Stop
				      && (_manual_stop_active || _writer.is_started(LogType::Full, LogWriter::BackendFile));

		// Suspend boot-to-shutdown logging when its current log is stopped, otherwise it would restart
		// immediately. Resume continuous logging with the next log.
		// arm_until_shutdown needs no special handling: it resumes on its own on the next arming.
		if (_manual_stop_active && _log_mode == LogMode::boot_until_shutdown && !_continuous_log_stopped) {
			_continuous_log_stopped = true;
			PX4_INFO("continuous log stopped, logging will resume on the next arming");
		}
	}

	if (_log_mode == LogMode::rc_aux1) {
		// aux1-based logging
		manual_control_setpoint_s manual_control_setpoint;

		if (_manual_control_setpoint_sub.update(&manual_control_setpoint)) {

			desired_state = (manual_control_setpoint.aux1 > 0.3f);
			updated = true;
		}

	} else {
		// arming-based logging
		vehicle_status_s vehicle_status;

		if (_vehicle_status_sub.update(&vehicle_status)) {
			const bool armed = vehicle_status.arming_state == vehicle_status_s::ARMING_STATE_ARMED;
			const bool full_log_continues =
				(_log_mode == LogMode::boot_until_shutdown && !_continuous_log_stopped) ||
				(_log_mode == LogMode::arm_until_shutdown && _prev_file_log_start_state);

			if (full_log_continues) {
				if ((MissionLogType)_param_sdlog_mission.get() != MissionLogType::Disabled) {
					if (armed || _manual_start_override) {
						if (_writer.is_started(LogType::Full, LogWriter::BackendFile)) {
							start_log_file(LogType::Mission);
						}

					} else {
						stop_log_file(LogType::Mission);
					}
				}

				if (_log_mode == LogMode::boot_until_shutdown) {
					return false;
				}
			}

			desired_state = armed ||
					(_prev_file_log_start_state && _log_mode == LogMode::arm_until_shutdown);
			updated = true;
		}
	}

	if (manual_command_received) {
		updated = true;
	}

	// Suppress automatic restarts until the current arming or AUX logging condition ends.
	if (updated && !manual_command_received && !desired_state && _manual_stop_active) {
		_manual_stop_active = false;
	}

	desired_state = (desired_state || _manual_start_override) && !_manual_stop_active;
	const bool state_changed = _prev_file_log_start_state != desired_state;
	const bool stop_requested = manual_command_received && _manual_stop_active;

	// only start/stop if this is a state transition
	if (updated && (state_changed || stop_requested)) {
		_prev_file_log_start_state = desired_state;

		if (desired_state) {
			if (_should_stop_file_log) { // happens on quick stop/start toggling
				_should_stop_file_log = false;
				stop_log_file(LogType::Full);
			}

			_continuous_log_stopped = false;
			start_log_file(LogType::Full);

			if ((MissionLogType)_param_sdlog_mission.get() != MissionLogType::Disabled) {
				start_log_file(LogType::Mission);
			}

			return true;

		} else {
			// delayed stop: we measure the process loads and then stop
			initialize_load_output(PrintLoadReason::Postflight);
			_should_stop_file_log = true;

			if ((MissionLogType)_param_sdlog_mission.get() != MissionLogType::Disabled) {
				stop_log_file(LogType::Mission);
			}
		}
	}

	return false;
}

void Logger::handle_vehicle_command_update()
{
	vehicle_command_s command;

	if (_vehicle_command_sub.update(&command)) {

		if (command.command == vehicle_command_s::VEHICLE_CMD_LOGGING_START) {

			if (static_cast<int>(lroundf(command.param1)) != 0) {
				ack_vehicle_command(&command, vehicle_command_ack_s::VEHICLE_CMD_RESULT_UNSUPPORTED);

			} else if (can_start_mavlink_log()) {
				ack_vehicle_command(&command, vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED);
				start_log_mavlink();

			} else {
				ack_vehicle_command(&command, vehicle_command_ack_s::VEHICLE_CMD_RESULT_TEMPORARILY_REJECTED);
			}

		} else if (command.command == vehicle_command_s::VEHICLE_CMD_LOGGING_STOP) {
			if (_writer.is_started(LogType::Full, LogWriter::BackendMavlink)) {
				ack_vehicle_command(&command, vehicle_command_ack_s::VEHICLE_CMD_RESULT_IN_PROGRESS);
				stop_log_mavlink();
			}

			ack_vehicle_command(&command, vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED);
		}
	}
}

bool Logger::write_message(LogType type, void *ptr, size_t size)
{
	Statistics &stats = _statistics[(int)type];

	if (_writer.write_message(type, ptr, size, stats.dropout_start) != -1) {

		if (stats.dropout_start) {
			float dropout_duration = (float)(hrt_elapsed_time(&stats.dropout_start) / 1000) / 1.e3f;

			if (dropout_duration > stats.max_dropout_duration) {
				stats.max_dropout_duration = dropout_duration;
			}

			stats.dropout_start = 0;
		}

		return true;
	}

	if (!stats.dropout_start) {
		stats.dropout_start = hrt_absolute_time();
		++stats.write_dropouts;
		stats.high_water = 0;
	}

	return false;
}

int Logger::create_log_dir(LogType type, tm *tt, char *log_dir, int log_dir_len)
{
	LogFileName &file_name = _file_name[(int)type];

	/* create dir on sdcard if needed */
	int n = snprintf(log_dir, log_dir_len, "%s/", LOG_ROOT[(int)type]);

	if (n >= log_dir_len) {
		PX4_ERR("log path too long");
		return -1;
	}

	if (tt) {
		strftime(file_name.log_dir, sizeof(LogFileName::log_dir), "%Y-%m-%d", tt);
		strncpy(log_dir + n, file_name.log_dir, log_dir_len - n - 1);
		log_dir[log_dir_len - 1] = '\0';
		int mkdir_ret = mkdir(log_dir, S_IRWXU | S_IRWXG | S_IRWXO);

		if (mkdir_ret != OK && errno != EEXIST) {
			PX4_ERR("failed creating new dir: %s", log_dir);
			return -1;
		}

	} else {
		uint16_t dir_number = file_name.sess_dir_index;

		if (file_name.has_log_dir) {
			strncpy(log_dir + n, file_name.log_dir, log_dir_len - n - 1);
			log_dir[log_dir_len - 1] = '\0';
		}

		/* look for the next dir that does not exist */
		while (!file_name.has_log_dir) {
			/* format log dir: e.g. /fs/microsd/log/sess001 */
			int n2 = snprintf(file_name.log_dir, sizeof(LogFileName::log_dir), "sess%03" PRIu16, dir_number);

			if (n2 >= (int)sizeof(LogFileName::log_dir)) {
				PX4_ERR("log path too long (%i)", n);
				return -1;
			}

			strncpy(log_dir + n, file_name.log_dir, log_dir_len - n - 1);
			log_dir[log_dir_len - 1] = '\0';
			int mkdir_ret = mkdir(log_dir, S_IRWXU | S_IRWXG | S_IRWXO);

			if (mkdir_ret == 0) {
				PX4_DEBUG("log dir created: %s", log_dir);
				file_name.has_log_dir = true;

			} else if (errno != EEXIST) {
				PX4_ERR("failed creating new dir: %s (%i)", log_dir, errno);
				return -1;
			}

			/* dir exists already */
			dir_number++;
		}

		file_name.has_log_dir = true;
	}

	return strlen(log_dir);
}

int Logger::get_log_file_name(LogType type, char *file_name, size_t file_name_size, bool notify)
{
	tm tt = {};
	bool time_ok = false;

	if (_log_name_timestamp) {
		/* use RTC time for log file naming, e.g. /fs/microsd/log/2014-01-19/19_37_52.ulg */
		time_ok = util::get_log_time(&tt, _param_sdlog_utc_offset.get() * 60, false);
	}

	const char *replay_suffix = "";

	if (_replay_file_name) {
		replay_suffix = "_replayed";
	}

	const char *crypto_suffix = "";
#if defined(PX4_CRYPTO)

	if (_param_sdlog_algorithm.get() != 0) {
		crypto_suffix = "e";
	}

#endif // PX4_CRYPTO

	char *log_file_name = _file_name[(int)type].log_file_name;

	if (time_ok) {
		int n = create_log_dir(type, &tt, file_name, file_name_size);

		if (n < 0) {
			return -1;
		}

		char log_file_name_time[16] = "";
		strftime(log_file_name_time, sizeof(log_file_name_time), "%H_%M_%S", &tt);
		snprintf(log_file_name, sizeof(LogFileName::log_file_name), "%s%s.ulg%s", log_file_name_time, replay_suffix,
			 crypto_suffix);
		snprintf(file_name + n, file_name_size - n, "/%s", log_file_name);

		if (notify) {
			mavlink_log_info(&_mavlink_log_pub, "[logger] %s\t", file_name);
			uint16_t year = 0;
			uint8_t month = 0;
			uint8_t day = 0;
			sscanf(_file_name[(int)type].log_dir, "%hd-%hhd-%hhd", &year, &month, &day);
			uint8_t hour = 0;
			uint8_t minute = 0;
			uint8_t second = 0;
			sscanf(log_file_name_time, "%hhd_%hhd_%hhd", &hour, &minute, &second);
			events::send<uint16_t, uint8_t, uint8_t, uint8_t, uint8_t, uint8_t>(events::ID("logger_open_file_time"),
					events::Log::Info,
					"logging: opening log file {1}-{2}-{3}/{4}_{5}_{6}.ulg", year, month, day, hour, minute, second);
		}

	} else {
		int n = create_log_dir(type, nullptr, file_name, file_name_size);

		if (n < 0) {
			return -1;
		}

		// Find the highest existing log file number and use next
		uint16_t file_number = 100; // start with file log100
		uint16_t max_existing = 99;

		DIR *dp = opendir(file_name);

		if (dp != nullptr) {
			struct dirent *entry;

			while ((entry = readdir(dp)) != nullptr) {
				uint16_t num;

				if (sscanf(entry->d_name, "log%hu", &num) == 1) {
					if (num > max_existing) {
						max_existing = num;
					}
				}
			}

			closedir(dp);
			file_number = max_existing + 1;
		}

		if (file_number > MAX_NO_LOGFILE) {
			/* we should not end up here, either we have more than MAX_NO_LOGFILE on the SD card, or another problem */
			return -1;
		}

		/* format log file path: e.g. /fs/microsd/log/sess001/log001.ulg */
		snprintf(log_file_name, sizeof(LogFileName::log_file_name), "log%03" PRIu16 "%s.ulg%s", file_number, replay_suffix,
			 crypto_suffix);
		snprintf(file_name + n, file_name_size - n, "/%s", log_file_name);

		if (notify) {
			mavlink_log_info(&_mavlink_log_pub, "[logger] %s\t", file_name);
			uint16_t sess = 0;
			sscanf(_file_name[(int)type].log_dir, "sess%hd", &sess);
			uint16_t index = 0;
			sscanf(log_file_name, "log%hd", &index);
			events::send<uint16_t, uint16_t>(events::ID("logger_open_file_sess"), events::Log::Info,
							 "logging: opening log file sess{1}/log{2}.ulg", sess, index);
		}
	}

	return 0;
}

void Logger::setReplayFile(const char *file_name)
{
	if (_replay_file_name) {
		free(_replay_file_name);
	}

	_replay_file_name = strdup(file_name);
}

void Logger::select_imu_fifo_instances()
{
	if (_writer.is_started(LogType::Full) || _writer.is_started(LogType::Mission)) {
		// keep the instance for the duration of a log
		return;
	}

	sensor_selection_s sensor_selection{};
	uORB::Subscription{ORB_ID(sensor_selection)}.copy(&sensor_selection);

	select_fifo_instance<sensor_gyro_fifo_s>(_gyro_fifo_sub_idx, sensor_selection.gyro_device_id);
	select_fifo_instance<sensor_accel_fifo_s>(_accel_fifo_sub_idx, sensor_selection.accel_device_id);
}

template<typename T>
void Logger::select_fifo_instance(int sub_idx, uint32_t device_id)
{
	if (sub_idx < 0) {
		// not enabled in the logging profile
		return;
	}

	LoggerSubscription &fifo_sub = _subscriptions[sub_idx];
	const orb_metadata *topic = fifo_sub.get_topic();

	bool found = false;

	// without a selection (device_id 0) there is nothing to match
	for (uint8_t instance = 0; (device_id != 0) && (instance < ORB_MULTI_MAX_INSTANCES); ++instance) {
		T fifo;

		if (uORB::Subscription{topic, instance}.copy(&fifo) && (fifo.device_id == device_id)) {
			found = fifo_sub.ChangeInstance(instance);
			break;
		}
	}

	if (!found) {
		// log nothing if no IMU is selected yet or it does not publish FIFO data
		fifo_sub.enabled = false;
		return;
	}

	// do not log an instance twice if it is also requested through logger_topics.txt
	fifo_sub.enabled = true;

	for (int i = 0; i < _num_subscriptions; ++i) {
		if (i != sub_idx && _subscriptions[i].get_topic() == topic
		    && _subscriptions[i].get_instance() == fifo_sub.get_instance()) {
			fifo_sub.enabled = false;
		}
	}
}

void Logger::start_log_file(LogType type)
{
	if (_writer.is_started(type, LogWriter::BackendFile) || (_writer.backend() & LogWriter::BackendFile) == 0) {
		return;
	}

	select_imu_fifo_instances();

	if (type == LogType::Full) {
		int32_t max_size_mib = _param_sdlog_max_size.get();

		if (max_size_mib > 0) {
			_max_log_file_size = (size_t)max_size_mib * 1024ULL * 1024ULL;
			PX4_INFO("Max log file size: %" PRId32 " MiB", max_size_mib);

		} else {
			_max_log_file_size = 0; // unlimited
		}

		// Cleanup old logs if needed.
		// SDLOG_ROTATE is the max disk-usage percentage; cleanup ensures at least
		// (100 - rotate)% is free even during writing. SDLOG_MAX_SIZE is passed so
		// there's always room for the next log file on top of the free-space target.
		// SDLOG_DIRS_MAX, if > 0, additionally caps the number of log directories.
		hrt_abstime cleanup_start = hrt_absolute_time();

		if (util::cleanup_old_logs(LOG_ROOT[(int)LogType::Full], _mavlink_log_pub,
					   (uint32_t)_param_sdlog_rotate.get(), max_size_mib > 0 ? (uint32_t)max_size_mib : 0U,
					   _param_sdlog_dirs_max.get()) == 1) {
			return;  // Not enough space even after cleanup
		}

		const uint64_t cleanup_ms = hrt_elapsed_time(&cleanup_start) / 1000;

		if (cleanup_ms > 100) {
			PX4_INFO("Log cleanup took %" PRIu64 " ms", cleanup_ms);
		}

		// initialize cpu load as early as possible to get more data
		initialize_load_output(PrintLoadReason::Preflight);
	}

	PX4_INFO("Start file log (type: %s)", log_type_str(type));
	_statistics[(int) type].start_time_file = 0;

	char file_name[LOG_DIR_LEN] = "";

	if (get_log_file_name(type, file_name, sizeof(file_name), type == LogType::Full)) {
		PX4_ERR("failed to get log file name");
		return;
	}

#if defined(PX4_CRYPTO)
	_writer.set_encryption_parameters(
		(px4_crypto_algorithm_t)_param_sdlog_algorithm.get(),
		_param_sdlog_key.get(),
		_param_sdlog_exch_key.get());
#endif // PX4_CRYPTO

	if (_writer.start_log_file(type, file_name)) {
		_writer.select_write_backend(LogWriter::BackendFile);
		_writer.set_need_reliable_transfer(true);

		write_header(type);
		write_version(type);
		write_formats(type);

		if (type == LogType::Full) {
			write_parameters(type);
			write_parameter_defaults(type);
			write_perf_data(PrintLoadReason::Preflight);
			write_console_output();
			write_events_file(LogType::Full);
			write_excluded_optional_topics(type);
		}

		write_all_add_logged_msg(type);
		_writer.set_need_reliable_transfer(false);
		_writer.unselect_write_backend();
		_writer.notify();

		if (type == LogType::Full) {
			/* reset performance counters to get in-flight min and max values in post flight log */
			perf_reset_all();
		}

		_statistics[(int) type].start_time_file = hrt_absolute_time();
	}

}

void Logger::stop_log_file(LogType type)
{
	if (!_writer.is_started(type, LogWriter::BackendFile)) {
		return;
	}

	if (type == LogType::Full) {
		_writer.set_need_reliable_transfer(true);
		write_perf_data(PrintLoadReason::Postflight);
		_writer.set_need_reliable_transfer(false);
	}

	_writer.stop_log_file(type);
}

void Logger::start_log_mavlink()
{
	if (!can_start_mavlink_log()) {
		return;
	}

	select_imu_fifo_instances();

	// mavlink log does not work in combination with lockstep, it leads to dead-locks
	px4_lockstep_unregister_component(_lockstep_component);
	_lockstep_component = -1;

	// initialize cpu load as early as possible to get more data
	initialize_load_output(PrintLoadReason::Preflight);

	PX4_INFO("Start mavlink log");

	_writer.start_log_mavlink();
	_writer.select_write_backend(LogWriter::BackendMavlink);
	_writer.set_need_reliable_transfer(true);
	write_header(LogType::Full);
	write_version(LogType::Full);
	write_formats(LogType::Full);
	write_parameters(LogType::Full);
	write_parameter_defaults(LogType::Full);
	write_perf_data(PrintLoadReason::Preflight);
	write_console_output();
	write_events_file(LogType::Full);
	write_excluded_optional_topics(LogType::Full);
	write_all_add_logged_msg(LogType::Full);
	_writer.set_need_reliable_transfer(false);
	_writer.unselect_write_backend();
	_writer.notify();

	adjust_subscription_updates(); // redistribute updates as sending the header can take some time
}

void Logger::stop_log_mavlink()
{
	// don't write perf data since a client does not expect more data after a stop command
	PX4_INFO("Stop mavlink log");

	if (_writer.is_started(LogType::Full, LogWriter::BackendMavlink)) {
		_writer.select_write_backend(LogWriter::BackendMavlink);
		_writer.set_need_reliable_transfer(true);
		write_perf_data(PrintLoadReason::Postflight);
		_writer.set_need_reliable_transfer(false);
		_writer.unselect_write_backend();
		_writer.notify();
		_writer.stop_log_mavlink();
	}
}

struct perf_callback_data_t {
	Logger *logger;
	int counter;
	Logger::PrintLoadReason reason;
	char *buffer;
};

void Logger::handle_file_write_error()
{
	// Check for write errors, but do not immediately retry
	if (_writer.had_file_write_error() && !_writer.is_started(LogType::Full, LogWriter::BackendFile)
	    && _prev_file_log_start_state) {
		if (_statistics[(int)LogType::Full].start_time_file != 0
		    && hrt_absolute_time() > _statistics[(int)LogType::Full].start_time_file + 10_s) {
			PX4_DEBUG("Restarting due to write failure");
			start_log_file(LogType::Full);
		}
	}
}

void Logger::perf_iterate_callback(const char *counter_line, void *user)
{
	perf_callback_data_t *callback_data = (perf_callback_data_t *)user;
	const char *perf_name;

	switch (callback_data->reason) {
	case PrintLoadReason::Preflight:
	default:
		perf_name = "perf_counter_preflight";
		break;

	case PrintLoadReason::Postflight:
		perf_name = "perf_counter_postflight";
		break;

	case PrintLoadReason::Watchdog:
		perf_name = "perf_counter_watchdog";
		break;
	}

	callback_data->logger->write_info_multiple(LogType::Full, perf_name, counter_line, callback_data->counter != 0);
	++callback_data->counter;
}

void Logger::write_perf_data(PrintLoadReason reason)
{
	perf_callback_data_t callback_data = {};
	callback_data.logger = this;
	callback_data.counter = 0;
	callback_data.reason = reason;

	// write the perf counters
	perf_iterate_all(perf_iterate_callback, &callback_data);
}


void Logger::print_load_callback(void *user)
{
	perf_callback_data_t *callback_data = (perf_callback_data_t *)user;
	const char *perf_name;

	if (!callback_data->buffer) {
		return;
	}

	switch (callback_data->logger->_print_load_reason) {
	case PrintLoadReason::Preflight:
		perf_name = "perf_top_preflight";
		break;

	case PrintLoadReason::Postflight:
		perf_name = "perf_top_postflight";
		break;

	case PrintLoadReason::Watchdog:
		perf_name = "perf_top_watchdog";
		break;

	default:
		perf_name = "perf_top";
		break;
	}

	callback_data->logger->write_info_multiple(LogType::Full, perf_name, callback_data->buffer,
			callback_data->counter != 0);
	++callback_data->counter;
}

void Logger::initialize_load_output(PrintLoadReason reason)
{
	// If already in progress, don't try to start again
	if (_next_load_print != 0) {
		// To never miss watchdog triggers due to load measuring in progress, overwrite the measurement reason
		if (reason == PrintLoadReason::Watchdog) {
			_print_load_reason = reason;
		}

		return;
	}

	init_print_load(&_load);

	if (reason == PrintLoadReason::Watchdog) {
		_next_load_print = hrt_absolute_time() + 300_ms;

	} else {
		_next_load_print = hrt_absolute_time() + 1_s;
	}

	_print_load_reason = reason;
}

void Logger::write_load_output()
{
	_writer.set_need_reliable_transfer(true, _print_load_reason != PrintLoadReason::Watchdog);

	if (_print_load_reason == PrintLoadReason::Watchdog) {
		// This is just that we see it easily in the log
		PX4_ERR("Writing watchdog data...");
#ifdef __PX4_NUTTX
		bool cycle_trigger = _timer_callback_data.watchdog_data.triggered_by_cycle_delay;
		bool ready_trigger = _timer_callback_data.watchdog_data.triggered_by_ready_delay;
		PX4_ERR("Watchdog triggers - cycle trigger: %d, ready trigger: %d", cycle_trigger, ready_trigger);
#endif
		write_perf_data(PrintLoadReason::Watchdog);
	}

	perf_callback_data_t callback_data = {};
	char buffer[140];
	callback_data.logger = this;
	callback_data.counter = 0;
	callback_data.buffer = buffer;
	// TODO: maybe we should restrict the output to a selected backend (eg. when file logging is running
	// and mavlink log is started, this will be added to the file as well)
	print_load_buffer(buffer, sizeof(buffer), print_load_callback, &callback_data, &_load);
	cpuload_monitor_stop();
	_writer.set_need_reliable_transfer(false);
}

void Logger::write_console_output()
{
	const int buffer_length = 220;
	char buffer[buffer_length];
	int size = px4_console_buffer_size();
	int offset = -1;
	bool first = true;

	while (size > 0) {
		int read_size = px4_console_buffer_read(buffer, buffer_length - 1, &offset);

		if (read_size <= 0) { break; }

		buffer[math::min(read_size, size)] = '\0';
		write_info_multiple(LogType::Full, "boot_console_output", buffer, !first);

		size -= read_size;
		first = false;
	}

}

void Logger::write_formats(LogType type)
{
	_writer.lock();

	// This is large and thus we need to be careful in terms of stack size requirements
	ulog_message_format_s msg;

	// Write all subscribed formats
	int sub_count = _num_subscriptions;

	if (type == LogType::Mission) {
		sub_count = _num_mission_subs;
	}

	// Keep a bitset of all required formats (nested definitions are added later on to the bitset)
	px4::Bitset<ORB_TOPICS_COUNT> formats_to_write;

	for (int i = 0; i < sub_count; ++i) {
		const LoggerSubscription &sub = _subscriptions[i];

		if (sub.get_topic()->o_id < formats_to_write.size()) {
			formats_to_write.set(sub.get_topic()->o_id);

		} else {
			PX4_ERR("logic error");
		}
	}

	formats_to_write.set(_event_subscription.get_topic()->o_id);

	// Due to leftover_length we need to add 150 bytes of margin, measured empirically
	static_assert(sizeof(msg.format) > (uORB::orb_untokenized_fields_max_length + 150u), "uORB message definition too long");
	uORB::MessageFormatReader format_reader(msg.format, sizeof(msg.format));
	bool done = false;

	while (!done) {
		switch (format_reader.readMore()) {
		case uORB::MessageFormatReader::State::FormatComplete: {
				unsigned format_length = format_reader.formatLength();
				// Move the left-over (the part after the format if any) to the end of the buffer
				const unsigned leftover_length = format_reader.moveLeftoverToBufferEnd();

				bool needs_expansion = true;
				int last_name_length = 0;
				bool format_error = false;

				for (const orb_id_size_t orb_id : format_reader.orbIDs()) {
					if (orb_id >= formats_to_write.size() || !formats_to_write[orb_id]) {
						continue;
					}

					// Make sure to write dependencies too
					for (const orb_id_size_t orb_id_dep : format_reader.orbIDsDependencies()) {
						formats_to_write.set(orb_id_dep);
					}

					formats_to_write.set(orb_id, false);
					const orb_metadata &meta = *get_orb_meta((ORB_ID) orb_id);

					PX4_DEBUG("writing format for %s", meta.o_name);

					// Expand if needed (first time only)
					if (needs_expansion) {
						const int ret = uORB::MessageFormatReader::expandMessageFormat(msg.format, format_length,
								sizeof(msg.format) - leftover_length);

						if (ret < 0) {
							PX4_ERR("Format %s error (too long?)", meta.o_name);
							format_error = true;

						} else {
							format_length = ret;
						}

						needs_expansion = false;
					}

					// Prepend format name and ':'
					const int name_length = strlen(meta.o_name) + 1; // + 1 for ':'

					if (format_length + name_length - last_name_length + 1 > sizeof(msg.format) - leftover_length) {
						PX4_ERR("Format %s too long", meta.o_name);
						format_error = true;
					}

					if (format_error) {
						break;
					}

					if (last_name_length != name_length) {
						memmove(msg.format + name_length, msg.format + last_name_length,
							format_length + 1 - last_name_length);
						msg.format[name_length - 1] = ':';
						format_length += name_length - last_name_length;
						last_name_length = name_length;
					}

					memcpy(msg.format, meta.o_name, name_length - 1);

					size_t msg_size = sizeof(msg) - sizeof(msg.format) + format_length;
					msg.msg_size = msg_size - ULOG_MSG_HEADER_LEN;
					write_message(type, &msg, msg_size);
				}

				// Move left-over back
				format_reader.clearFormatAndRestoreLeftover();
				break;
			}
			break;

		case uORB::MessageFormatReader::State::Failure:
			PX4_ERR("Failed to read formats");
			done = true;
			break;

		case uORB::MessageFormatReader::State::Complete:
			done = true;
			break;

		default:
			break;
		}
	}

	if (formats_to_write.count() > 0) {
		// Getting here is a bug. Maybe the ordering of nested formats is not as expected?
		PX4_ERR("Not all formats written");
	}

	_writer.unlock();
}

void Logger::write_all_add_logged_msg(LogType type)
{
	_writer.lock();

	int sub_count = _num_subscriptions;

	if (type == LogType::Mission) {
		sub_count = _num_mission_subs;
	}

	bool added_subscriptions = false;

	for (int i = 0; i < sub_count; ++i) {
		LoggerSubscription &sub = _subscriptions[i];

		if (sub.valid() && sub.enabled) {
			write_add_logged_msg(type, sub);
			added_subscriptions = true;
		}
	}

	write_add_logged_msg(type, _event_subscription); // always add, even if not valid

	_writer.unlock();

	if (!added_subscriptions) {
		PX4_ERR("No subscriptions added"); // this results in invalid log files
	}
}

void Logger::write_add_logged_msg(LogType type, LoggerSubscription &subscription)
{
	ulog_message_add_logged_s msg;

	if (subscription.msg_id == MSG_ID_INVALID) {
		if (_next_topic_id == MSG_ID_INVALID) {
			// if we land here an uint8 is too small -> switch to uint16
			PX4_ERR("limit for _next_topic_id reached");
			return;
		}

		subscription.msg_id = _next_topic_id++;
	}

	msg.msg_id = subscription.msg_id;
	msg.multi_id = subscription.get_instance();

	int message_name_len = strlen(subscription.get_topic()->o_name);

	memcpy(msg.message_name, subscription.get_topic()->o_name, message_name_len);

	size_t msg_size = sizeof(msg) - sizeof(msg.message_name) + message_name_len;
	msg.msg_size = msg_size - ULOG_MSG_HEADER_LEN;

	bool prev_reliable = _writer.need_reliable_transfer();
	_writer.set_need_reliable_transfer(true);
	write_message(type, &msg, msg_size);
	_writer.set_need_reliable_transfer(prev_reliable);
}

void Logger::write_info(LogType type, const char *name, const char *value)
{
	_writer.lock();
	ulog_message_info_s msg = {};
	uint8_t *buffer = reinterpret_cast<uint8_t *>(&msg);
	msg.msg_type = static_cast<uint8_t>(ULogMessageType::INFO);

	/* construct format key (type and name) */
	size_t vlen = strlen(value);
	msg.key_len = snprintf(msg.key_value_str, sizeof(msg.key_value_str), "char[%zu] %s", vlen, name);
	size_t msg_size = sizeof(msg) - sizeof(msg.key_value_str) + msg.key_len;

	/* copy string value directly to buffer */
	if (vlen < (sizeof(msg) - msg_size)) {
		memcpy(&buffer[msg_size], value, vlen + 1);
		msg_size += vlen;

		msg.msg_size = msg_size - ULOG_MSG_HEADER_LEN;

		write_message(type, buffer, msg_size);
	}

	_writer.unlock();
}

void Logger::write_info_multiple(LogType type, const char *name, const char *value, bool is_continued)
{
	_writer.lock();
	ulog_message_info_multiple_s msg;
	uint8_t *buffer = reinterpret_cast<uint8_t *>(&msg);
	msg.msg_type = static_cast<uint8_t>(ULogMessageType::INFO_MULTIPLE);
	msg.is_continued = is_continued;

	/* construct format key (type and name) */
	size_t vlen = strlen(value);
	msg.key_len = snprintf(msg.key_value_str, sizeof(msg.key_value_str), "char[%zu] %s", vlen, name);
	size_t msg_size = sizeof(msg) - sizeof(msg.key_value_str) + msg.key_len;

	/* copy string value directly to buffer */
	if (vlen < (sizeof(msg) - msg_size)) {
		memcpy(&buffer[msg_size], value, vlen + 1);
		msg_size += vlen;

		msg.msg_size = msg_size - ULOG_MSG_HEADER_LEN;

		write_message(type, buffer, msg_size);

	} else {
		PX4_ERR("info_multiple str too long (%" PRIu8 "), key=%s", msg.key_len, msg.key_value_str);
	}

	_writer.unlock();
}

void Logger::write_info_multiple(LogType type, const char *name, int fd)
{
	// Get the file length
	struct stat stat_data;

	if (fstat(fd, &stat_data) == -1) {
		PX4_ERR("fstat failed (%i)", errno);
		return;
	}

	const off_t file_size = stat_data.st_size;

	ulog_message_info_multiple_s msg;
	uint8_t *buffer = reinterpret_cast<uint8_t *>(&msg);
	msg.msg_type = static_cast<uint8_t>(ULogMessageType::INFO_MULTIPLE);
	msg.is_continued = false;
	const int name_len = strlen(name);

	int file_offset = 0;

	while (file_offset < file_size) {
		_writer.lock();

		const int max_format_length = 16; // accounts for "uint8_t[x] "
		int read_length = math::min(file_size - file_offset, (off_t)sizeof(msg.key_value_str) - name_len - max_format_length);

		/* construct format key (type and name) */
		msg.key_len = snprintf(msg.key_value_str, sizeof(msg.key_value_str), "uint8_t[%i] %s", read_length, name);
		size_t msg_size = sizeof(msg) - sizeof(msg.key_value_str) + msg.key_len;

		int ret = read(fd, &buffer[msg_size], read_length);

		if (ret == read_length) {
			msg_size += read_length;
			msg.msg_size = msg_size - ULOG_MSG_HEADER_LEN;

			write_message(type, buffer, msg_size);
			file_offset += ret;

		} else {
			PX4_ERR("read failed (%i %i)", ret, errno);
			file_offset = file_size;
		}

		msg.is_continued = true;
		_writer.unlock();
		_writer.notify();
	}
}

void Logger::write_info(LogType type, const char *name, int32_t value)
{
	write_info_template<int32_t>(type, name, value, "int32_t");
}

void Logger::write_info(LogType type, const char *name, uint32_t value)
{
	write_info_template<uint32_t>(type, name, value, "uint32_t");
}

void Logger::write_info(LogType type, const char *name, uint64_t value)
{
	write_info_template<uint64_t>(type, name, value, "uint64_t");
}


template<typename T>
void Logger::write_info_template(LogType type, const char *name, T value, const char *type_str)
{
	_writer.lock();
	ulog_message_info_s msg = {};
	uint8_t *buffer = reinterpret_cast<uint8_t *>(&msg);
	msg.msg_type = static_cast<uint8_t>(ULogMessageType::INFO);

	/* construct format key (type and name) */
	msg.key_len = snprintf(msg.key_value_str, sizeof(msg.key_value_str), "%s %s", type_str, name);
	size_t msg_size = sizeof(msg) - sizeof(msg.key_value_str) + msg.key_len;

	/* copy string value directly to buffer */
	memcpy(&buffer[msg_size], &value, sizeof(T));
	msg_size += sizeof(T);

	msg.msg_size = msg_size - ULOG_MSG_HEADER_LEN;

	write_message(type, buffer, msg_size);

	_writer.unlock();
}

void Logger::write_excluded_optional_topics(LogType type)
{
	for (int i = 0; i < _num_excluded_optional_topic_ids; ++i) {
		orb_id_t meta = get_orb_meta((ORB_ID)_excluded_optional_topic_ids[i]);

		if (meta) {
			write_info_multiple(type, "excluded_optional_topics", meta->o_name, false);
		}
	}
}

void Logger::write_header(LogType type)
{
	ulog_file_header_s header = {};
	header.magic[0] = 'U';
	header.magic[1] = 'L';
	header.magic[2] = 'o';
	header.magic[3] = 'g';
	header.magic[4] = 0x01;
	header.magic[5] = 0x12;
	header.magic[6] = 0x35;
	header.magic[7] = 0x01; //file version 1
	header.timestamp = hrt_absolute_time();
	_writer.lock();
	write_message(type, &header, sizeof(header));

	// write the Flags message: this MUST be written right after the ulog header
	ulog_message_flag_bits_s flag_bits{};

	flag_bits.compat_flags[0] = ULOG_COMPAT_FLAG0_DEFAULT_PARAMETERS_MASK;

	flag_bits.msg_size = sizeof(flag_bits) - ULOG_MSG_HEADER_LEN;
	flag_bits.msg_type = static_cast<uint8_t>(ULogMessageType::FLAG_BITS);

	write_message(type, &flag_bits, sizeof(flag_bits));

	_writer.unlock();
}

void Logger::write_version(LogType type)
{
	write_info(type, "ver_sw", px4_firmware_version_string());
	write_info(type, "ver_sw_release", px4_firmware_version());
	uint32_t vendor_version = px4_firmware_vendor_version();

	if (vendor_version > 0) {
		write_info(type, "ver_vendor_sw_release", vendor_version);
	}

	write_info(type, "ver_hw", px4_board_name());
	const char *board_sub_type = px4_board_sub_type();

	if (board_sub_type && board_sub_type[0]) {
		write_info(type, "ver_hw_subtype", board_sub_type);
	}

	write_info(type, "sys_name", "PX4");
	write_info(type, "sys_os_name", px4_os_name());
	const char *os_version = px4_os_version_string();

	const char *git_branch = px4_firmware_git_branch();

	if (git_branch && git_branch[0]) {
		write_info(type, "ver_sw_branch", git_branch);
	}

	if (os_version) {
		write_info(type, "sys_os_ver", os_version);
	}

	const char *oem_version = px4_firmware_oem_version_string();

	if (oem_version && oem_version[0]) {
		write_info(type, "ver_oem", oem_version);
	}


	write_info(type, "sys_os_ver_release", px4_os_version());
	write_info(type, "sys_toolchain", px4_toolchain_name());
	write_info(type, "sys_toolchain_ver", px4_toolchain_version());

	char revision = 'U';
	const char *chip_name = nullptr;

	if (board_mcu_version(&revision, &chip_name, nullptr) >= 0) {
		char mcu_ver[64];
		snprintf(mcu_ver, sizeof(mcu_ver), "%s, rev. %c", chip_name, revision);
		write_info(type, "sys_mcu", mcu_ver);
	}

	// data versioning: increase this on every larger data change (format/semantic)
	// 1: switch to FIFO drivers (disabled on-chip DLPF)
	// 2: changed lat/lon/alt* to double to accommodate RTK GPS centimeter level precision
	write_info(type, "ver_data_format", static_cast<uint32_t>(2));

#ifndef BOARD_HAS_NO_UUID

	/* write the UUID if enabled */
	if (_param_sdlog_uuid.get() == 1) {
		char px4_uuid_string[PX4_GUID_FORMAT_SIZE];
		board_get_px4_guid_formated(px4_uuid_string, sizeof(px4_uuid_string));
		write_info(type, "sys_uuid", px4_uuid_string);
	}

#endif /* BOARD_HAS_NO_UUID */

	write_info(type, "time_ref_utc", _param_sdlog_utc_offset.get() * 60);

	uint64_t boot_time_utc_us;

	if (util::get_log_time(boot_time_utc_us, _param_sdlog_utc_offset.get() * 60, true)) {
		write_info(type, "boot_time_utc_us", boot_time_utc_us);
	}

	if (_replay_file_name) {
		write_info(type, "replay", _replay_file_name);
	}

	if (type == LogType::Mission) {
		write_info(type, "log_type", "mission");
	}
}

void Logger::write_parameter_defaults(LogType type)
{
	_writer.lock();
	ulog_message_parameter_default_s msg = {};
	uint8_t *buffer = reinterpret_cast<uint8_t *>(&msg);

	msg.msg_type = static_cast<uint8_t>(ULogMessageType::PARAMETER_DEFAULT);
	int param_idx = 0;
	param_t param = 0;

	do {
		// skip over all parameters which are not used
		do {
			param = param_for_index(param_idx);
			++param_idx;
		} while (param != PARAM_INVALID && !param_used(param));

		// save parameters which are valid AND used AND not volatile
		if (param != PARAM_INVALID) {

			if (param_is_volatile(param)) {
				continue;
			}

			// get parameter type and size
			const char *type_str;
			param_type_t ptype = param_type(param);
			size_t value_size = 0;

			uint8_t default_value[math::max(sizeof(float), sizeof(int32_t))];
			uint8_t system_default_value[sizeof(default_value)];
			uint8_t value[sizeof(default_value)];

			switch (ptype) {
			case PARAM_TYPE_INT32:
				type_str = "int32_t";
				value_size = sizeof(int32_t);
				param_get(param, (int32_t *)&value);
				break;

			case PARAM_TYPE_FLOAT:
				type_str = "float";
				value_size = sizeof(float);
				param_get(param, (float *)&value);
				break;

			default:
				continue;
			}

			// format parameter key (type and name)
			msg.key_len = snprintf(msg.key_value_str, sizeof(msg.key_value_str), "%s %s", type_str, param_name(param));
			size_t msg_size = sizeof(msg) - sizeof(msg.key_value_str) + msg.key_len;

			if (param_get_default_value(param, &default_value) != 0) {
				continue;
			}

			if (param_get_system_default_value(param, &system_default_value) != 0) {
				continue;
			}

			msg_size += value_size;
			msg.msg_size = msg_size - ULOG_MSG_HEADER_LEN;

			// write the system/airframe default if different from the current value
			if (memcmp(&system_default_value, &default_value, value_size) == 0) {
				// if the system and airframe defaults are equal, we can combine them
				if (memcmp(&value, &default_value, value_size) != 0) {
					memcpy(&buffer[msg_size - value_size], default_value, value_size);
					msg.default_types = ulog_parameter_default_type_t::current_setup | ulog_parameter_default_type_t::system;
					write_message(type, buffer, msg_size);
				}

			} else {
				if (memcmp(&value, &default_value, value_size) != 0) {
					memcpy(&buffer[msg_size - value_size], default_value, value_size);
					msg.default_types = ulog_parameter_default_type_t::current_setup;
					write_message(type, buffer, msg_size);
				}

				if (memcmp(&value, &system_default_value, value_size) != 0) {
					memcpy(&buffer[msg_size - value_size], system_default_value, value_size);
					msg.default_types = ulog_parameter_default_type_t::system;
					write_message(type, buffer, msg_size);
				}
			}
		}
	} while ((param != PARAM_INVALID) && (param_idx < (int) param_count()));

	_writer.unlock();
	_writer.notify();
}

bool Logger::write_parameter_message(LogType type, const char *type_str, const char *name, const void *value,
				      size_t value_size)
{
	ulog_message_parameter_s msg = {};
	uint8_t *buffer = reinterpret_cast<uint8_t *>(&msg);

	msg.msg_type = static_cast<uint8_t>(ULogMessageType::PARAMETER);

	// format parameter key (type and name)
	const int key_len = snprintf(msg.key_value_str, sizeof(msg.key_value_str), "%s %s", type_str, name);

	if (key_len <= 0 || (size_t)key_len + value_size > sizeof(msg.key_value_str)) {
		return true; // name too long, nothing to write
	}

	msg.key_len = key_len;
	size_t msg_size = sizeof(msg) - sizeof(msg.key_value_str) + msg.key_len;

	memcpy(&buffer[msg_size], value, value_size);
	msg_size += value_size;

	// msg_size is now 1 (msg_type) + 2 (msg_size) + 1 (key_len) + key_len + value_size
	msg.msg_size = msg_size - ULOG_MSG_HEADER_LEN;

	return write_message(type, buffer, msg_size);
}

bool Logger::write_parameter(LogType type, param_t param)
{
	switch (param_type(param)) {
	case PARAM_TYPE_INT32: {
			int32_t value;
			param_get(param, &value);
			return write_parameter_message(type, "int32_t", param_name(param), &value, sizeof(value));
		}

	case PARAM_TYPE_FLOAT: {
			float value;
			param_get(param, &value);
			return write_parameter_message(type, "float", param_name(param), &value, sizeof(value));
		}

	default:
		return true; // no ULog parameter type
	}
}

void Logger::write_parameters(LogType type)
{
	_writer.lock();
	int param_idx = 0;
	param_t param = 0;

	do {
		// skip over all parameters which are not used
		do {
			param = param_for_index(param_idx);
			++param_idx;
		} while (param != PARAM_INVALID && !param_used(param));

		// save parameters which are valid AND used
		if (param != PARAM_INVALID) {
			write_parameter(type, param);
		}
	} while ((param != PARAM_INVALID) && (param_idx < (int) param_count()));

	_writer.unlock();
	_writer.notify();
}

bool Logger::write_node_parameter(const dronecan_node_parameter_s &param)
{
	// prefixed with the node ID to keep the names apart from the autopilot parameters
	char name[sizeof(param.name) + 8];
	snprintf(name, sizeof(name), "CAN%u_%s", param.node_id, param.name);

	switch (param.value_type) {
	case dronecan_node_parameter_s::VALUE_TYPE_INTEGER:
	case dronecan_node_parameter_s::VALUE_TYPE_BOOLEAN: {
			const int32_t value = (int32_t)param.int_value;
			return write_parameter_message(LogType::Full, "int32_t", name, &value, sizeof(value));
		}

	case dronecan_node_parameter_s::VALUE_TYPE_REAL:
		return write_parameter_message(LogType::Full, "float", name, &param.real_value, sizeof(param.real_value));

	default:
		return true; // string and empty values have no ULog parameter type
	}
}

void Logger::write_changed_parameters(LogType type)
{
	_writer.lock();
	int param_idx = 0;
	param_t param = 0;

	do {
		// skip over all parameters which are not used
		do {
			param = param_for_index(param_idx);
			++param_idx;
		} while (param != PARAM_INVALID && !param_used(param));

		// log parameters which are valid AND used AND unsaved
		if ((param != PARAM_INVALID) && param_value_unsaved(param)) {
			write_parameter(type, param);
		}
	} while ((param != PARAM_INVALID) && (param_idx < (int) param_count()));

	_writer.unlock();
	_writer.notify();
}

void Logger::write_events_file(LogType type)
{
	int fd = open(PX4_ROOTFSDIR "/etc/extras/all_events.json.xz", O_RDONLY);

	if (fd == -1) {
		if (errno != ENOENT) {
			PX4_ERR("open failed (%i)", errno);
		}

		return;
	}

	write_info_multiple(type, "metadata_events", fd);

	close(fd);

	write_info(type, "metadata_events_sha256", component_information::all_events_sha256);
}

void Logger::ack_vehicle_command(vehicle_command_s *cmd, uint32_t result)
{
	vehicle_command_ack_s vehicle_command_ack = {};
	vehicle_command_ack.timestamp = hrt_absolute_time();
	vehicle_command_ack.command = cmd->command;
	vehicle_command_ack.result = (uint8_t)result;
	vehicle_command_ack.target_system = cmd->source_system;
	vehicle_command_ack.target_component = cmd->source_component;

	uORB::Publication<vehicle_command_ack_s> cmd_ack_pub{ORB_ID(vehicle_command_ack)};
	cmd_ack_pub.publish(vehicle_command_ack);
}

int Logger::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
System logger which logs a configurable set of uORB topics and system printf messages
(`PX4_WARN` and `PX4_ERR`) to ULog files. These can be used for system and flight performance evaluation,
tuning, replay and crash analysis.

It supports 2 backends:
- Files: write ULog files to the file system (SD card)
- MAVLink: stream ULog data via MAVLink to a client (the client must support this)

Both backends can be enabled and used at the same time.

The file backend supports 2 types of log files: full (the normal log) and a mission
log. The mission log is a reduced ulog file and can be used for example for geotagging or
vehicle management. It can be enabled and configured via SDLOG_MISSION parameter.
The normal log is always a superset of the mission log.

### Implementation
The implementation uses two threads:
- The main thread, running at a fixed rate (or polling on a topic if started with -p) and checking for
  data updates
- The writer thread, writing data to the file

In between there is a write buffer with configurable size (and another fixed-size buffer for
the mission log). It should be large to avoid dropouts.

### Examples
Typical usage to start logging immediately:
$ logger start -e -t

Or if already running:
$ logger on
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("logger", "system");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_PARAM_STRING('m', "all", "file|mavlink|all", "Backend mode", true);
	PRINT_MODULE_USAGE_PARAM_FLAG('x', "Enable/disable logging via Aux1 RC channel", true);
	PRINT_MODULE_USAGE_PARAM_FLAG('a', "Log 1st armed until shutdown", true);
	PRINT_MODULE_USAGE_PARAM_FLAG('e', "Enable logging right after start until disarm (otherwise only when armed)", true);
	PRINT_MODULE_USAGE_PARAM_FLAG('f', "Log until shutdown (implies -e)", true);
	PRINT_MODULE_USAGE_PARAM_FLAG('t', "Use date/time for naming log directories and files", true);
	PRINT_MODULE_USAGE_PARAM_INT('r', 280, 0, 8000, "Log rate in Hz, 0 means unlimited rate", true);
	PRINT_MODULE_USAGE_PARAM_INT('b', 12, 4, 10000, "Log buffer size in KiB", true);
	PRINT_MODULE_USAGE_PARAM_STRING('p', nullptr, "<topic_name>",
					 "Poll on a topic instead of running with fixed rate (Log rate and topic intervals are ignored if this is set)", true);
	PRINT_MODULE_USAGE_PARAM_FLOAT('c', 1.0, 0.2, 2.0, "Log rate factor (higher is faster)", true);
	PRINT_MODULE_USAGE_COMMAND_DESCR("on", "start logging now, override arming (logger must be running)");
	PRINT_MODULE_USAGE_COMMAND_DESCR("off", "stop logging now, override arming (logger must be running)");
#ifdef __PX4_NUTTX
	PRINT_MODULE_USAGE_COMMAND_DESCR("trigger_watchdog", "manually trigger the watchdog now");
#endif
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

} // namespace logger
} // namespace px4
