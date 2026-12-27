/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file px4_library.cpp
 *
 * PX4 is written as a program that owns its process. In here it is a guest in the process of another program. What this
 * changes is in this file. The functions of the system below, from getenv() to __cxa_atexit(), are for PX4's code in this
 * library. The linker hides them from everybody else, see platforms/posix/CMakeLists.txt.
 */

#include "px4_library.h"

#include <board_config.h>
#include <drivers/drv_hrt.h>
#include <LinkSession.hpp>
#include <px4_platform_common/log.h>
#include <px4_platform_common/shutdown.h>
#include <px4_platform_common/time.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstring>
#include <dlfcn.h>
#include <fcntl.h>
#include <fenv.h>
#include <locale.h>
#include <memory>
#include <mutex>
#include <pthread.h>
#include <signal.h>
#include <stdlib.h>
#include <string>
#include <sys/socket.h>
#include <unistd.h>
#include <vector>

int px4_main(int argc, char **argv); // main() of px4

namespace
{

enum class State { NotStarted, Running, Ended };
std::atomic<State> state{State::NotStarted};
std::atomic<int> exit_code{0};
pthread_t first_thread;

std::mutex sockets_mutex;
std::vector<int> sockets; ///< of PX4 in the network
bool has_network{true};

/** Numbers as in a program of PX4's own. The program can have a decimal comma, or stop at the first NaN */
void prepare_thread()
{
	static const locale_t c_locale = newlocale(LC_ALL_MASK, "C", nullptr);
	uselocale(c_locale);
	fesetenv(FE_DFL_ENV);
}

struct Thread {
	void *(*function)(void *);
	void *argument;
};

void *run_thread(void *pointer)
{
	prepare_thread();
	const Thread thread = *static_cast<Thread *>(pointer);
	delete static_cast<Thread *>(pointer);
	return thread.function(thread.argument);
}

struct Arguments {
	int count;
	char **values;
};

/** The first thread of PX4. It comes back from main() when the startup script has failed */
void *run_px4(void *pointer)
{
	const Arguments arguments = *static_cast<Arguments *>(pointer);
	exit_code = px4_main(arguments.count, arguments.values) & 0xff;
	exit(exit_code);
}

/** @return the function of the system, where PX4 has one of its own in this file */
template<typename Function>
Function *of_system(Function *, const char *name) { return reinterpret_cast<Function *>(dlsym(RTLD_DEFAULT, name)); }

/** Who writes where nobody reads any more gets SIGPIPE. On macOS that is the whole program, which ends, and not the thread of PX4 */
void prevent_sigpipe(int descriptor)
{
#ifdef F_SETNOSIGPIPE
	fcntl(descriptor, F_SETNOSIGPIPE, 1);
#endif
}

/** Nobody in the network reaches PX4 after this, whatever its modules do. They go on with sockets on which nothing comes */
void close_network()
{
	const std::lock_guard<std::mutex> lock{sockets_mutex};

	for (const int descriptor : sockets) {
		// A pair for each socket, because a module can shut down its own. The other end stays open, or poll() would never wait
		int quiet[] {-1, -1};
		socketpair(AF_UNIX, SOCK_DGRAM, 0, quiet);
		shutdown(descriptor, SHUT_RDWR); // ends a recv() that waits there, as in Zenoh

		// If the program has no descriptor left for a pair, PX4's threads turn without a pause. Better than an open port
		of_system(close, "close")(dup2(quiet[0], descriptor) < 0 ? descriptor : quiet[0]);
	}

	sockets.clear();
	has_network = false;
}

char *no_variable{nullptr};

} // namespace

/** PX4 has variables of its own. Those of the program stay as they are, because its other threads may be reading them */
char **environ{&no_variable};

/** The last one of a name counts, as for the startup script */
char *getenv(const char *name)
{
	const size_t length = strlen(name);
	char *value = nullptr;

	for (char **variable = environ; *variable != nullptr; variable++) {
		if (strncmp(*variable, name, length) == 0 && (*variable)[length] == '=') { value = *variable + length + 1; }
	}

	return value;
}

/** In a new list. The old one stays, because other threads of PX4 may be reading it */
int setenv(const char *name, const char *value, int)
{
	std::vector<char *> &variables = *std::make_unique<std::vector<char *>>().release();

	for (char **variable = environ; *variable != nullptr; variable++) { variables.push_back(strdup(*variable)); }

	variables.push_back(strdup((std::string{name} + '=' + value).c_str()));
	variables.push_back(nullptr);
	environ = variables.data();
	return 0;
}

static void set_environment(char **variables)
{
	environ = variables;

	if (getenv("PATH") == nullptr) { setenv("PATH", "", 1); } // PX4 adds the folder of px4-alias.sh, and an app can have none
}

/** Every thread of PX4 begins here, without the signals of the program, and with its priority where the system can do that */
int pthread_create(pthread_t *id, const pthread_attr_t *attributes, void *(*function)(void *), void *argument)
{
	static const auto system_create = of_system(pthread_create, "pthread_create");

	if (attributes != nullptr) {
		pthread_attr_setinheritsched(const_cast<pthread_attr_t *>(attributes), PTHREAD_INHERIT_SCHED);
	}

	// PX4 wakes its threads with SIGCONT, a profiler asks them with SIGPROF, and a crash has to stay one
	sigset_t signals, signals_of_creator;
	sigfillset(&signals);

	for (int number : {SIGCONT, SIGPROF, SIGABRT, SIGBUS, SIGFPE, SIGILL, SIGSEGV, SIGSYS, SIGTRAP}) { sigdelset(&signals, number); }

	Thread *const thread = std::make_unique<Thread>(Thread{function, argument}).release();
	pthread_sigmask(SIG_SETMASK, &signals, &signals_of_creator); // the thread inherits it
	const int result = system_create(id, attributes, run_thread, thread);
	pthread_sigmask(SIG_SETMASK, &signals_of_creator, nullptr);

	if (result != 0) { delete thread; }

	return result;
}

int socket(int domain, int type, int protocol)
{
	static const auto system_socket = of_system(socket, "socket");
	const std::lock_guard<std::mutex> lock{sockets_mutex};
	const int descriptor = has_network ? system_socket(domain, type, protocol) : -1;

	if (descriptor >= 0 && domain != AF_UNIX) {
		prevent_sigpipe(descriptor);
		sockets.push_back(descriptor);
	}

	return descriptor;
}

#ifdef F_SETNOSIGPIPE
/** For pipelines of the startup script, and for the console of a ground station */
int pipe(int descriptors[2])
{
	static const auto system_pipe = of_system(pipe, "pipe");
	const int result = system_pipe(descriptors);

	if (result == 0) { prevent_sigpipe(descriptors[1]); }

	return result;
}
#endif

/** The next one who gets this number can be the program */
int close(int descriptor)
{
	static const auto system_close = of_system(close, "close");
	const std::lock_guard<std::mutex> lock{sockets_mutex};
	sockets.erase(std::remove(sockets.begin(), sockets.end(), descriptor), sockets.end());
	return system_close(descriptor);
}

/** The end of PX4's shutdown, for example when a ground station orders it. Only PX4 ends here, and this thread of it goes on */
int board_power_off(int status)
{
	PX4_INFO_RAW("\n"); // the shutdown leaves its line open, and the next one can be that of the program

	if (state == State::NotStarted) { _exit(status); } // px4_sitl_run()

	state = State::Ended;
	return 0;
}

/** The command `shutdown`, or a startup script that has failed */
void exit(int code)
{
	board_power_off(code);

	if (pthread_equal(pthread_self(), first_thread)) { LinkSession::set_booted(); } // the script does not go on

	px4_lockstep_leave();

	while (true) { pause(); }
}

/** The program ends while PX4's threads run, and they need PX4's objects: these stay until the process is gone */
extern "C" int __cxa_atexit(void (*)(void *), void *, void *) { return 0; }

__EXPORT int px4_sitl_run(int argc, char **argv, char **environment)
{
	prepare_thread(); // it runs the startup script
	set_environment(environment);
	return px4_main(argc, argv);
}

__EXPORT int px4_sitl_start(int argc, char **argv, char **environment)
{
	State expected = State::NotStarted;

	if (!state.compare_exchange_strong(expected, State::Running)) { return 1; }

	set_environment(environment);
	setenv("PX4_SIM_FD", "inside", 1);
	Arguments arguments{argc, argv};
	const int error = pthread_create(&first_thread, nullptr, run_px4, &arguments);

	if (error != 0) {
		state = State::Ended;
		return error;
	}

	while (state == State::Running && !LinkSession::is_waiting()) { system_usleep(500); }

	return exit_code;
}

__EXPORT int px4_sitl_exchange(const uint8_t *turn, size_t size, const uint8_t **answer, size_t *answer_size)
{
	// The second turn waits for the end of the boot
	while (size > 0 && state == State::Running && LinkSession::has_topics_of_program() && !LinkSession::is_booted()) {
		system_usleep(500);
	}

	if (state != State::Running) { return -1; }

	static LinkSession &session = *new LinkSession;
	fenv_t arithmetic; // of the program. PX4 filters the samples of its sensors on this thread
	fegetenv(&arithmetic);
	fesetenv(FE_DFL_ENV);
	px4_lockstep_enter();
	const LinkSession::Bytes &bytes = size > 0 ? session.answer(turn, size) : session.greet();
	px4_lockstep_leave();
	fesetenv(&arithmetic);
	*answer = bytes.data();
	*answer_size = bytes.size();
	return 0;
}

__EXPORT int px4_sitl_stop(int timeout_ms)
{
	if (state == State::NotStarted) { return 0; }

	// Until then a thread can still handle a message that it has read before
	static const hrt_abstime earliest = hrt_absolute_time() + 20000;
	// The logger and the startup script work in the folder of the vehicle
	const auto is_busy = [] { return state != State::Ended || (LinkSession::has_topics_of_program() && !LinkSession::is_booted()); };
	const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
	close_network();
	px4_lockstep_enter();
	px4_shutdown_request();
	px4_lockstep_leave();

	while (is_busy() || hrt_absolute_time() < earliest) {
		timespec next;
		abstime_to_ts(&next, hrt_absolute_time() + 1000);
		px4_lockstep_enter();
		px4_clock_settime(CLOCK_MONOTONIC, &next);
		px4_lockstep_leave();
		system_usleep(1000);

		if (timeout_ms >= 0 && std::chrono::steady_clock::now() >= end) { return -1; }
	}

	return 0;
}
