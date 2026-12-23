/****************************************************************************
 *
 *   Copyright (c) 2021 PX4 Development Team. All rights reserved.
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

#ifndef GPS_RAW_INT_HPP
#define GPS_RAW_INT_HPP

#include <uORB/topics/sensor_gnss.h>
#include <uORB/topics/sensors_status_gnss.h>
#include <uORB/topics/vehicle_gnss_heading.h>

using namespace time_literals;

class MavlinkStreamGPSRawInt : public MavlinkStream
{
public:
	static MavlinkStream *new_instance(Mavlink *mavlink) { return new MavlinkStreamGPSRawInt(mavlink); }

	static constexpr const char *get_name_static() { return "GPS_RAW_INT"; }
	static constexpr uint16_t get_id_static() { return MAVLINK_MSG_ID_GPS_RAW_INT; }

	const char *get_name() const override { return get_name_static(); }
	uint16_t get_id() override { return get_id_static(); }

	unsigned get_size() override
	{
		return _sensor_gnss_sub.advertised() ? (MAVLINK_MSG_ID_GPS_RAW_INT_LEN + MAVLINK_NUM_NON_PAYLOAD_BYTES) : 0;
	}

private:
	explicit MavlinkStreamGPSRawInt(Mavlink *mavlink) : MavlinkStream(mavlink) {}

	uORB::Subscription _sensor_gnss_sub{ORB_ID(sensor_gnss), 0};
	uORB::Subscription _vehicle_gnss_heading_sub{ORB_ID(vehicle_gnss_heading)};
	uORB::Subscription _sensors_status_gnss_sub{ORB_ID(sensors_status_gnss)};
	int8_t _instance{-1}; ///< sensor_gnss instance to report, fixed by the sensors module
	static constexpr int8_t kOrder{0}; ///< position of the reported receiver in sensors_status_gnss.order
	hrt_abstime _last_send_ts {};
	bool _yaw_capable{false}; ///< a heading has been reported at least once
	static constexpr hrt_abstime kNoGpsSendInterval {1_s};
	static constexpr hrt_abstime kHeadingTimeout {1_s};

	bool send() override
	{
		sensors_status_gnss_s status;

		if (_sensors_status_gnss_sub.update(&status)) {
			_instance = -1;

			for (int i = 0; i < sensors_status_gnss_s::MAX_RECEIVERS; i++) {
				if (status.order[i] == kOrder) {
					_instance = i;
				}
			}
		}

		if ((_instance >= 0) && (_instance != _sensor_gnss_sub.get_instance())) {
			_sensor_gnss_sub.ChangeInstance(_instance);
		}

		sensor_gnss_s gnss;
		mavlink_gps_raw_int_t msg{};
		hrt_abstime now{};

		// only report the primary receiver, never another instance's data
		if ((_instance >= 0) && (_sensor_gnss_sub.get_instance() == _instance) && _sensor_gnss_sub.update(&gnss)) {
			if (gnss.time_utc_usec <= 0) {
				msg.time_usec = gnss.timestamp;

			} else {
				msg.time_usec = gnss.time_utc_usec;
			}

			msg.fix_type = gnss.fix_type;
			msg.lat = static_cast<int32_t>(round(gnss.latitude * 1e7));
			msg.lon = static_cast<int32_t>(round(gnss.longitude * 1e7));
			msg.alt = static_cast<int32_t>(round(gnss.altitude_msl * 1e3)); // convert [m] to [mm]
			msg.eph = gnss.hdop * 100; // GPS HDOP horizontal dilution of position (unitless)
			msg.epv = gnss.vdop * 100; // GPS VDOP vertical dilution of position (unitless)

			if (PX4_ISFINITE(gnss.ground_speed) && (fabsf(gnss.ground_speed) >= 0.f)) {
				msg.vel = gnss.ground_speed * 100.f; // cm/s

			} else {
				msg.vel = UINT16_MAX; // If unknown, set to: UINT16_MAX
			}

			msg.cog = math::degrees(matrix::wrap_2pi(gnss.course)) * 1e2f;
			msg.satellites_visible = gnss.satellites_used;
			msg.alt_ellipsoid = PX4_ISFINITE(gnss.altitude_ellipsoid) ? static_cast<int32_t>(round(gnss.altitude_ellipsoid * 1e3)) :
					    0; // convert [m] to [mm], 0 if unknown
			msg.h_acc = gnss.eph * 1e3f;              // position uncertainty in mm
			msg.v_acc = gnss.epv * 1e3f;              // altitude uncertainty in mm
			msg.vel_acc = gnss.speed_accuracy * 1e3f; // speed uncertainty in mm

			// the body-frame heading is only known for the receiver that is the active heading source
			vehicle_gnss_heading_s gnss_heading;
			float heading = NAN;
			float heading_accuracy = NAN;

			if (_vehicle_gnss_heading_sub.copy(&gnss_heading)
			    && (gnss_heading.device_id == gnss.device_id) && (hrt_elapsed_time(&gnss_heading.timestamp) < kHeadingTimeout)) {
				heading = gnss_heading.heading;
				heading_accuracy = gnss_heading.heading_accuracy;
			}

			if (PX4_ISFINITE(heading)) {
				_yaw_capable = true;

				// 0 means the receiver never provides yaw, so headings that round to north are sent as 36000
				const uint16_t yaw = roundf(math::degrees(matrix::wrap_2pi(heading)) * 100.f); // centidegrees
				msg.yaw = (yaw == 0) ? 36000 : yaw;

				if (PX4_ISFINITE(heading_accuracy)) {
					msg.hdg_acc = math::degrees(heading_accuracy) * 1e5f; // Heading / track uncertainty in degE5
				}

			} else if (_yaw_capable) {
				// 0 means the receiver never provides yaw, so a receiver that does has to
				// report the samples it has no heading for as invalid instead
				msg.yaw = UINT16_MAX;
			}

			mavlink_msg_gps_raw_int_send_struct(_mavlink->get_channel(), &msg);
			_last_send_ts = gnss.timestamp;

			return true;

		} else if (_last_send_ts != 0 && (now = hrt_absolute_time()) > _last_send_ts + kNoGpsSendInterval) {
			msg.fix_type = GPS_FIX_TYPE_NO_GPS;
			msg.eph = UINT16_MAX;
			msg.epv = UINT16_MAX;
			msg.vel = UINT16_MAX;
			msg.cog = UINT16_MAX;
			msg.satellites_visible = UINT8_MAX;

			if (_yaw_capable) {
				msg.yaw = UINT16_MAX;
			}

			mavlink_msg_gps_raw_int_send_struct(_mavlink->get_channel(), &msg);
			_last_send_ts = now;

			return true;
		}

		return false;
	}
};

#endif // GPS_RAW_INT_HPP
