/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file vehicle.cpp
 *
 * The life of a PX4: from the options to a link, and to the end of both.
 */

#include <px4_sitl/px4_sitl.hpp>

#include "library.hpp"
#include "link.hpp"
#include "process.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>

namespace px4_sitl
{

namespace fs = std::filesystem;
using std::chrono::steady_clock;

namespace
{

constexpr int FIRST_PORT = 18570;  ///< of instance 0 for a ground station, as in px4-rc.mavlink. The others count in the same way
constexpr int LAST_INSTANCE = 249; ///< with open ports. The payload link of 250 sends to port 14280, on which that of 0 listens

// Sensors that PX4 can make itself: the topic, and the name of the module sensor_NAME_sim. And what it needs for that
constexpr const char *SIMULATED_SENSORS[][2] {{"sensor_baro", "baro"}, {"sensor_gnss", "gps"}, {"sensor_mag", "mag"}, {"differential_pressure", "airspeed"}};
constexpr const char *GROUND_TRUTH[] {"vehicle_attitude_groundtruth", "vehicle_local_position_groundtruth", "vehicle_global_position_groundtruth"};

Deadline deadline_in(int timeout_ms) { return (timeout_ms < 0) ? Deadline::max() : steady_clock::now() + std::chrono::milliseconds{timeout_ms}; }

/** With a point, whatever the locale of this program has */
std::string decimal(float number)
{
	const long long thousandths = std::llround(static_cast<double>(number) * 1000.);
	const std::string digits = std::to_string(thousandths % 1000 + 1000);
	return std::to_string(thousandths / 1000) + '.' + digits.substr(1);
}

/** @return whether PX4 or a startup script tells an error in this line */
bool has_error(const std::string &line)
{
	const std::string word = "error";
	return std::search(line.begin(), line.end(), word.begin(), word.end(), [](char letter, char expected) { return (letter | 0x20) == expected; })
	!= line.end();
}

/** @return the end of a sentence: in PX4's own words why it has given up, or at least what it has said last */
std::string last_words_in(const fs::path &log, bool in_boot)
{
	std::ifstream file{log};
	std::string error, last;

	for (std::string line; std::getline(file, line);) {
		line.erase(line.find_last_not_of(" \t\r") + 1);

		if (line.empty() || line.find("Startup script returned") != std::string::npos) { continue; } // the reason comes before it

		last = line;

		if (in_boot && has_error(line)) { error = line; } // in flight, one of the boot explains nothing
	}

	return error.empty() ? (last.empty() ? "" : ". Its last line is: " + last) : ": " + error;
}

/** @return whether one of the variables has the same name as this one */
bool has_name_of(const std::vector<std::string> &variables, const std::string &variable)
{
	const std::string name = variable.substr(0, variable.find('=', 1) + 1);
	return std::any_of(variables.begin(), variables.end(), [&](const std::string & other) { return other.compare(0, name.size(), name) == 0; });
}

/** The options in the words of PX4's startup script */
std::vector<std::string> variables_of(const Options &options, const Topics &topics)
{
	std::vector<std::string> variables{"PX4_SIM_MODEL=" + options.airframe, "PX4_SIM_SPEED_FACTOR=" + decimal(options.speed_factor), "PX4_RUNTIME_DIR=."};

	if (options.sensors_from_ground_truth) {
		std::string sensors;

		for (const auto &[topic, name] : SIMULATED_SENSORS) {
			if (!topics.is_written(topic)) { sensors += (sensors.empty() ? "" : " ") + std::string{name}; }
		}

		variables.push_back("PX4_SIM_SENSORS=" + sensors);
	}

	if (options.ports == Ports::Closed) { variables.insert(variables.end(), {"PX4_SIM_NETWORK=none", "PX4_ROS2_MIDDLEWARE=none"}); }

	if (options.ports == Ports::Localhost) { variables.emplace_back("PX4_SIM_NETWORK=localhost"); }

	if (options.repeatable) { variables.emplace_back("PX4_SIM_REPEAT=1"); }

	return variables;
}

} // namespace

struct Vehicle::Implementation {
	Topics topics{};
	std::unique_ptr<Link> link{};
	std::unique_ptr<Process> process{}; ///< none if something else has started PX4
	fs::path log{};
	int timeout_ms{-1};                 ///< of start(), then of each step
	int stop_timeout_ms{-1};
	uint64_t time_us{0};
	ExitStatus exit_status{};
	std::string version{};
	std::string problem{"PX4 has not been started, start() does that"};
	std::string mistake{};              ///< in a call that has no Result. The next step() tells it
	std::string named_late{};           ///< a topic that PX4 gets to know with the next start(). Until then no step is done

	Result fail(Result result, std::string text) { problem = std::move(text); return result; }

	/** @return what is wrong with the options, empty if nothing is */
	std::string find_mistake(const Options &options) const;

	/** Paths, arguments and variables. @return Refused if one of them cannot be, InUse if another PX4 has it, and then `problem` says which */
	Result prepare(const Options &options, Process::Command &command);

	/** @return nothing if there is no PX4, and then `problem` says why */
	std::unique_ptr<Connection> connect(const Options &options, const Process::Command &command, Deadline deadline);
	Result open(const Options &options);

	/** Of a call to PX4. If this is its end, nothing of it stays. @param end_by a px4 that still closes its log then is killed */
	Result finish(Result result, Deadline end_by);
	void end(Deadline end_by);
	std::string how_it_ended(Deadline end_by) const;

	/** Where to read more, the end of a sentence */
	std::string its_log() const { return log.empty() ? "" : ". Its log is " + to_text(log); }
};

std::string Vehicle::Implementation::find_mistake(const Options &options) const
{
	std::string bad_topic = topics.find_mistake();

	if (!bad_topic.empty()) { return bad_topic; }

	if (options.place == Place::Connection) { return (options.connection < 0) ? "Options::connection has to be a socket that is connected with PX4" : ""; }

	if (options.repeatable && options.ports != Ports::Closed) { return "a flight cannot repeat with open ports, because what comes in there comes when it comes: set Options::ports to Ports::Closed"; }

	// The startup script multiplies time limits by it, and one of them is a whole number of seconds
	if (!(options.speed_factor >= .1f && options.speed_factor <= 1000.f)) { return "Options::speed_factor has to be 0.1 to 1000"; }

	if (options.instance < 0) { return "Options::instance has to be 0 or more"; }

	if (options.instance > LAST_INSTANCE && options.ports != Ports::Closed) { return "Options::instance has to be 0 to 249 with open ports: vehicle 250 has ports that vehicle 0 has too"; }

	for (const char *topic : GROUND_TRUTH) {
		if (options.sensors_from_ground_truth && !topics.is_written(topic)) {
			return std::string{"Options::sensors_from_ground_truth needs a writer() for "} + topic + ", and this program has none";
		}
	}

	for (const std::string &variable : options.environment) {
		if (variable.find('=') == std::string::npos) { return "Options::environment has \"" + variable + "\", which is not NAME=value"; }

		if (has_name_of(variables_of(options, topics), variable)) { return "Options::environment has \"" + variable + "\", and the object sets that itself: use the other options"; }
	}

	if (options.px4.empty() && options.place == Place::OwnProcess) { return "Options::px4 is empty: set it to the program bin/px4 of a build of PX4"; }

	if (options.px4.empty() && options.etc.empty()) { return "Options::etc is empty: set it to the folder etc of a build of PX4"; }

	if (options.folder.empty()) { return "Options::folder is empty: set it to a folder for the parameters and logs of this vehicle"; }

	return (options.place == Place::ThisProcess) ? LibraryConnection::find_mistake() : "";
}

Result Vehicle::Implementation::prepare(const Options &options, Process::Command &command)
{
	const auto refuse = [this](std::string why) { return fail(Result::Refused, std::move(why)); };
	std::error_code error;
	fs::path etc = to_path(options.etc);

	if (!options.px4.empty()) {
		command.program = fs::canonical(to_program(options.px4), error);

		if (error) { return refuse("there is no " + options.px4 + " (Options::px4): " + error.message()); }

		if (etc.empty()) { etc = command.program.parent_path().parent_path() / "etc"; }
	}

	etc = fs::absolute(etc, error);

	if (!fs::exists(etc / "init.d-posix" / "rcS", error)) { return refuse("there is no startup script of PX4 in " + to_text(etc) + ": set Options::etc to the folder etc of a build of PX4"); }

	fs::create_directories(to_path(options.folder), error);
	const fs::path folder = error ? fs::path{} : fs::canonical(to_path(options.folder), error);

	if (error) { return refuse("cannot create the folder " + options.folder + " (Options::folder): " + error.message()); }

	log = folder / "px4.log";

	if (is_taken(log)) { return fail(Result::InUse, to_text(log) + " is taken, probably by another PX4: each vehicle needs an Options::folder of its own"); }

	const int port = FIRST_PORT + options.instance;

	if (options.ports != Ports::Closed && !is_free(static_cast<uint16_t>(port), options.ports == Ports::Network)) {
		return fail(Result::InUse, "UDP port " + std::to_string(port) +
			    " of this Options::instance is taken, probably by another PX4: use the next number");
	}

	std::ofstream note{log};

	if (!note) { return refuse("cannot write " + to_text(log) + ": this program has to be allowed to write in Options::folder"); }

	// PX4 looks for px4-alias.sh next to its program. A library can lie anywhere, on iOS in a framework, so for it that is bin next to etc
	const fs::path name = (options.place == Place::ThisProcess) ? etc.parent_path() / "bin" / "px4" : command.program;
	command.output = log;
	command.arguments = {to_text(name), "-d", "-i", std::to_string(options.instance), "-w", to_text(folder), to_text(etc)};
	command.variables = variables_of(options, topics);
	command.variables.insert(command.variables.end(), options.environment.begin(), options.environment.end());

	for (const std::string &variable : own_variables()) {
		if (has_name_of(options.environment, variable)) { continue; }

		if (variable.compare(0, 4, "PX4_") != 0) {
			command.variables.push_back(variable);

		} else { // from somebody's shell it would change the vehicle without a word
			note << "INFO  [px4_sitl] PX4 does not get " << variable << " from the environment of the program, Options::environment is for that\n";
		}
	}

	return Result::Ok;
}

std::unique_ptr<Connection> Vehicle::Implementation::connect(const Options &options, const Process::Command &command, Deadline deadline)
{
	if (options.place == Place::Connection) { return std::make_unique<SocketConnection>(Socket{options.connection}); }

	if (options.place == Place::ThisProcess) { return LibraryConnection::start(command, deadline, problem); }

	process = std::make_unique<Process>();
	Socket socket = process->start(command, deadline, problem);

	if (socket.is_open()) { return std::make_unique<SocketConnection>(std::move(socket)); }

	if (problem.empty()) { problem = process->status().running ? "px4 has not connected within " + std::to_string(timeout_ms) + " ms" + its_log() : how_it_ended(deadline); }

	return nullptr;
}

Result Vehicle::Implementation::open(const Options &options)
{
	const Deadline deadline = deadline_in(options.start_timeout_ms);
	Process::Command command;
	log.clear();
	problem = find_mistake(options);

	if (!problem.empty()) { return Result::Refused; }

	Result result = (options.place == Place::Connection) ? Result::Ok : prepare(options, command);

	if (result != Result::Ok) { return result; }

	// The flight before is over
	timeout_ms = options.start_timeout_ms;
	stop_timeout_ms = options.stop_timeout_ms;
	time_us = 0;
	exit_status = {};
	version.clear();
	named_late.clear();

	for (Topic &topic : topics) { topic.forget_px4(); }

	std::unique_ptr<Connection> connection = connect(options, command, deadline);
	result = Result::Ended;

	if (connection) {
		link = std::make_unique<Link>(std::move(connection), topics);
		result = finish(link->open(deadline), deadline);
	}

	if (result == Result::Late) { // nothing goes on after a start that has taken too long
		problem += (version.empty() ? ". An older PX4, or one without the module simulator_link, never does" : "") + its_log();
		result = Result::Ended;
	}

	if (result != Result::Ok) {
		end(deadline); // there is no flight in its log

	} else if (process) {
		process->end_boot();
	}

	timeout_ms = options.step_timeout_ms;
	return result;
}

Result Vehicle::Implementation::finish(Result result, Deadline end_by)
{
	version = link->px4_version();
	time_us = link->time_us();

	if (result == Result::Ok) { return result; }

	problem = link->problem();

	if (result == Result::Late) { problem += " within " + std::to_string(timeout_ms) + " ms"; }

	if (result == Result::Ended) {
		if (problem.empty()) { problem = how_it_ended(end_by); }

		end(end_by);
	}

	return result;
}

/** PX4 ends with its connection. A process that does not is made to */
void Vehicle::Implementation::end(Deadline end_by)
{
	if (link) { link->end(end_by, problem); }

	link.reset();

	if (process) {
		process->end(end_by);
		exit_status = process->status();
		process.reset();
	}
}

std::string Vehicle::Implementation::how_it_ended(Deadline end_by) const
{
	if (!process) { return "PX4 has ended"; }

	process->end(end_by); // the connection ends a moment before the process
	const ExitStatus status = process->status();
	const std::string end = (status.signal != 0) ? "crashed with signal " + std::to_string(status.signal) :
				(status.code == -1) ? "ended. This program ignores SIGCHLD or waits for all its children, so nobody can tell how" :
				"ended with exit code " + std::to_string(status.code);
	return "px4 has " + end + last_words_in(log, time_us == 0) + its_log();
}

/*
 * Vehicle: what has to hold for each call
 */

Vehicle::Vehicle() : _implementation(new Implementation) {}
Vehicle::~Vehicle() { stop(); }

Result Vehicle::start(const Options &options, std::size_t size)
{
	Implementation &px4 = *_implementation;

	if (size != sizeof(options)) { // nothing in there is where it seems to be
		return px4.fail(Result::Refused, "this program and px4_sitl have been compiled with different settings. Compile them together");
	}

	if (px4.link) { return px4.fail(Result::Refused, "PX4 is running already, stop() ends it"); }

	return px4.open(options);
}

Result Vehicle::step(uint64_t time_us)
{
	const Result result = begin_step(time_us);
	return (result == Result::Ok) ? finish_step() : result;
}

Result Vehicle::begin_step(uint64_t time_us)
{
	Implementation &px4 = *_implementation;

	if (!px4.link) { return Result::Ended; } // problem() still says why

	const std::string mistake = px4.named_late.empty() ? std::exchange(px4.mistake, {}) :
				    px4.named_late + " has been named after start(), so PX4 does not know it. Name every topic before";

	if (!mistake.empty()) { return px4.fail(Result::Refused, mistake); }

	const Result result = px4.link->begin_step(time_us);
	return (result == Result::Ok) ? result : px4.fail(result, px4.link->problem());
}

Result Vehicle::finish_step()
{
	Implementation &px4 = *_implementation;

	if (!px4.link) { return Result::Ended; }

	const Result result = px4.link->finish_step(deadline_in(px4.timeout_ms));
	return px4.finish(result, deadline_in(px4.stop_timeout_ms));
}

void Vehicle::stop()
{
	Implementation &px4 = *_implementation;

	for (Topic &topic : px4.topics) { topic.drop_kept(); }

	if (px4.link) {
		px4.problem = "PX4 has been stopped";
		px4.end(deadline_in(px4.stop_timeout_ms));
	}
}

uint64_t Vehicle::time_us() const { return _implementation->time_us; }

ExitStatus Vehicle::exit_status() const
{
	const Implementation &px4 = *_implementation;
	return px4.process ? px4.process->status() : (px4.link ? ExitStatus{true, 0, 0} : px4.exit_status);
}

int Vehicle::process_id() const { return _implementation->process ? _implementation->process->id() : -1; }
const char *Vehicle::problem() const { return _implementation->problem.c_str(); }
const char *Vehicle::px4_version() const { return _implementation->version.c_str(); }

int Vehicle::add_topic(const char *topic, Access access, int instance, const char *fields, std::size_t size)
{
	Implementation &px4 = *_implementation;
	const std::size_t known = px4.topics.size();
	const int number = px4.topics.add(topic, access, instance, fields, size);

	if (px4.link && px4.topics.size() > known && px4.named_late.empty()) { px4.named_late = topic; }

	return number;
}

void Vehicle::write(int topic, const void *message)
{
	Implementation &px4 = *_implementation;
	Topic *const known = px4.topics.find(topic);

	if (known == nullptr || known->access == Access::Read) {
		px4.mistake = "write() for topic number " + std::to_string(topic) + ", which this program does not write";

	} else if (!px4.link) {
		known->keep(message);

	} else if (known->is_known_to_px4()) {
		px4.link->write(*known, message);
	}
}

int Vehicle::received(int topic) const { const Topic *const known = _implementation->topics.find(topic); return known ? known->received() : 0; }
const void *Vehicle::samples(int topic) const { const Topic *const known = _implementation->topics.find(topic); return known ? known->samples() : nullptr; }
const void *Vehicle::latest(int topic) const { const Topic *const known = _implementation->topics.find(topic); return known ? known->latest() : nullptr; }
uint64_t Vehicle::lost(int topic) const { const Topic *const known = _implementation->topics.find(topic); return known ? known->lost() : 0; }

} // namespace px4_sitl
