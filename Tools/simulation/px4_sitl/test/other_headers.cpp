/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file other_headers.cpp
 *
 * Uses each name of the interface in a program that opens its window itself. <X11/Xlib.h> for example makes Status, Bool and None
 * macros, windows.h does so with min, small and interface, the headers of macOS with check and verify.
 */

#if !defined(OTHERS_FIRST)
#include <px4_sitl/messages.hpp>
#endif

#if defined(_WIN32)
#include <winsock2.h>
#include <windows.h>
#elif defined(__APPLE__)
#include <Carbon/Carbon.h>
#include <mach/mach.h>
#include <objc/objc.h>
#endif

#if __has_include(<X11/Xlib.h>)
#include <X11/Xlib.h>
#include <X11/Xutil.h>
#include <X11/keysym.h>
#endif

#if defined(OTHERS_FIRST)
#include <px4_sitl/messages.hpp>
#endif

namespace
{

template<typename... Messages>
void write(px4_sitl::Vehicle &vehicle) { (vehicle.writer<Messages>(Messages::topic, 0).write(Messages{}), ...); }

template<typename Message>
int read(px4_sitl::Vehicle &vehicle)
{
	const px4_sitl::Reader<Message> reader = vehicle.reader<Message>(Message::topic, 0);
	int samples = reader.updated() ? 1 : 0;

	for (const Message &message : reader) { samples += (&message != &reader.latest()); }

	return samples + static_cast<int>(reader.lost());
}

} // namespace

int use_the_interface(px4_sitl::Vehicle &vehicle)
{
	using namespace px4_sitl;
	Options options;
	options.place = Place::OwnProcess;
	options.px4 = options.etc = options.folder = options.airframe;
	options.connection = options.instance = options.start_timeout_ms = options.step_timeout_ms = options.stop_timeout_ms;
	options.sensors_from_ground_truth = options.instance > 0;
	options.ports = (options.instance > 249) ? Ports::Closed : (options.instance > 0) ? Ports::Localhost : Ports::Network;
	options.speed_factor = 1.f;
	options.environment = {""};

	write<SensorAccel, SensorGyro, SensorAccelFifo, SensorGyroFifo, SensorMag, SensorBaro, SensorGnss, DifferentialPressure, DistanceSensor, VehicleOdometry,
	      ManualControl, VehicleAttitude, VehicleAngularVelocity, VehicleLocalPosition, VehicleGlobalPosition, VehicleCommand>(vehicle);
	int count = read<ActuatorOutputs>(vehicle) + read<VehicleStatus>(vehicle) + read<VehicleLandDetected>(vehicle) + read<VtolVehicleStatus>
		    (vehicle)
		    + read<LogMessage>(vehicle) + read<VehicleCommandAck>(vehicle);
	count += static_cast<int>(VehicleCommand::TAKE_OFF + VehicleCommand::ARM + VehicleCommand::LAND) + VehicleStatus::ARMED +
		 VehicleStatus::AUTO_LAND;
	count += vehicle.add_topic("sensor_accel", Access::Read, 0, SensorAccel::fields, sizeof(SensorAccel));
	count += (Access::Write == Access::WriteInstance) + (options.place == Place::Connection);
	count += static_cast<int>(IMU_ID[0] + MAGNETOMETER_ID[0] + BAROMETER_ID[0] + GNSS_ID + AIRSPEED_ID + DISTANCE_SENSOR_ID) + (UNKNOWN < 0.f);

	switch (vehicle.start(options)) {
	case Result::Ok: count += vehicle.begin_step(4000) == vehicle.finish_step(); break;

	case Result::Late: count += vehicle.step(4000) == Result::Ok; break;

	case Result::InUse:
	case Result::Refused: count += *vehicle.problem() + *vehicle.px4_version(); break;

	case Result::Ended: count += vehicle.process_id() + static_cast<int>(vehicle.time_us()); break;
	}

	const ExitStatus status = vehicle.exit_status();
	vehicle.stop();
	return status.running ? count : status.code + status.signal;
}
