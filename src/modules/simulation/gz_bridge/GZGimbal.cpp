// #define DEBUG_BUILD
#include "GZGimbal.hpp"

bool GZGimbal::init(const std::string &world_name, const std::string &model_name)
{
	// Gazebo communication
	const std::string gimbal_roll_topic = "/model/" + model_name + "/command/gimbal_roll";
	_gimbal_roll_cmd_publisher = _node.Advertise<gz::msgs::Double>(gimbal_roll_topic);

	if (!_gimbal_roll_cmd_publisher.Valid()) {
		PX4_ERR("failed to advertise %s", gimbal_roll_topic.c_str());
		return false;
	}

	const std::string gimbal_pitch_topic = "/model/" + model_name + "/command/gimbal_pitch";
	_gimbal_pitch_cmd_publisher = _node.Advertise<gz::msgs::Double>(gimbal_pitch_topic);

	if (!_gimbal_pitch_cmd_publisher.Valid()) {
		PX4_ERR("failed to advertise %s", gimbal_pitch_topic.c_str());
		return false;
	}

	const std::string gimbal_yaw_topic = "/model/" + model_name + "/command/gimbal_yaw";
	_gimbal_yaw_cmd_publisher = _node.Advertise<gz::msgs::Double>(gimbal_yaw_topic);

	if (!_gimbal_yaw_cmd_publisher.Valid()) {
		PX4_ERR("failed to advertise %s", gimbal_yaw_topic.c_str());
		return false;
	}

	const std::string gimbal_imu_topic = "/world/" + world_name + "/model/" + model_name +
					     "/link/camera_link/sensor/camera_imu/imu";

	if (!_node.Subscribe(gimbal_imu_topic, &GZGimbal::gimbalIMUCallback, this)) {
		PX4_ERR("failed to subscribe to %s", gimbal_imu_topic.c_str());
		return false;
	}

	// Report the gimbal attitude from the true gz camera pose rather than the
	// gimbal IMU (which is unreliable here — it reports the wrong absolute
	// orientation, so a GCS draws the camera footprint off the target).
	_gz_model_name = model_name;
	const std::string pose_info_topic = "/world/" + world_name + "/pose/info";

	if (!_node.Subscribe(pose_info_topic, &GZGimbal::dynamicPoseInfoCallback, this)) {
		PX4_ERR("failed to subscribe to %s", pose_info_topic.c_str());
		return false;
	}

	// Mount parameters
	_mnt_range_roll_handle = param_find("MNT_RANGE_ROLL");
	_mnt_max_pitch_handle = param_find("MNT_MAX_PITCH");
	_mnt_min_pitch_handle = param_find("MNT_MIN_PITCH");
	_mnt_range_yaw_handle = param_find("MNT_RANGE_YAW");
	_mnt_mode_out_handle = param_find("MNT_MODE_OUT");

	if (_mnt_range_roll_handle == PARAM_INVALID ||
	    _mnt_max_pitch_handle == PARAM_INVALID ||
	    _mnt_min_pitch_handle == PARAM_INVALID ||
	    _mnt_range_yaw_handle == PARAM_INVALID ||
	    _mnt_mode_out_handle == PARAM_INVALID) {
		return false;
	}

	pthread_mutex_init(&_node_mutex, nullptr);

	updateParameters();

	ScheduleOnInterval(200_ms); // @5Hz

	// Schedule on vehicle command messages
	if (!_vehicle_command_sub.registerCallback()) {
		return false;
	}

	return true;
}

void GZGimbal::Run()
{
	pthread_mutex_lock(&_node_mutex);

	const hrt_abstime now = hrt_absolute_time();
	const float dt = (now - _last_time_update) / 1e6f;
	_last_time_update = now;

	updateParameters();

	if (pollSetpoint()) {
		//TODO handle device flags
		publishJointCommand(_gimbal_roll_cmd_publisher, _roll_stp, _roll_rate_stp, _last_roll_stp, _roll_min, _roll_max, dt);
		publishJointCommand(_gimbal_pitch_cmd_publisher, _pitch_stp, _pitch_rate_stp, _last_pitch_stp, _mnt_min_pitch,
				    _mnt_max_pitch,
				    dt);
		publishJointCommand(_gimbal_yaw_cmd_publisher, _yaw_stp, _yaw_rate_stp, _last_yaw_stp, _yaw_min, _yaw_max, dt);
	}

	if (_mnt_mode_out == 2 && _gimbal_present) {
		// We have a Mavlink gimbal capable of sending messages. Only present it if the
		// model actually has a gimbal (_gimbal_present), otherwise PX4 would advertise a
		// phantom gimbal device and could not manage an external MAVLink gimbal.
		publishDeviceInfo();
		publishDeviceAttitude();
	}

	pthread_mutex_unlock(&_node_mutex);
}

void GZGimbal::stop()
{
	ScheduleClear();
}

void GZGimbal::gimbalIMUCallback(const gz::msgs::IMU &IMU_data)
{
	pthread_mutex_lock(&_node_mutex);

	// Receiving gimbal IMU data means the model actually has a gimbal.
	_gimbal_present = true;

	static const matrix::Quatf q_FLU_to_FRD = matrix::Quatf(0.0f, 1.0f, 0.0f, 0.0f);

	// NOTE: _q_gimbal (the reported attitude) is set from the true gz camera
	// pose in dynamicPoseInfoCallback, not from this IMU — the gz gimbal IMU
	// reports the wrong absolute orientation here. We use the IMU only for the
	// angular rates below.
	matrix::Vector3f rate = q_FLU_to_FRD.rotateVector(matrix::Vector3f(IMU_data.angular_velocity().x(),
				IMU_data.angular_velocity().y(),
				IMU_data.angular_velocity().z()));

	_gimbal_rate[0] = rate(0);
	_gimbal_rate[1] = rate(1);
	_gimbal_rate[2] = rate(2);

	pthread_mutex_unlock(&_node_mutex);
}

void GZGimbal::dynamicPoseInfoCallback(const gz::msgs::Pose_V &pose_v)
{
	// Compute the gimbal/camera attitude in the world frame from the ground-truth
	// gz poses: q_world_to_cam = q_world_to_vehicle * q_vehicle_to_cam. The link
	// poses in pose/info are given relative to the model (base) frame, so the
	// camera_link pose is the full gimbal-chain rotation relative to the vehicle.
	// Gazebo reference frame is ENU and the camera body frame is FLU; convert the
	// resulting attitude to PX4's NED/FRD (same transform the IMU callback uses).
	static const matrix::Quatf q_FLU_to_FRD = matrix::Quatf(0.0f, 1.0f, 0.0f, 0.0f);
	static const matrix::Quatf q_ENU_to_NED = matrix::Quatf(0.0f, cosf(M_PI_4_F), cosf(M_PI_4_F), 0.0f);

	matrix::Quatf q_world_to_vehicle_enu;
	matrix::Quatf q_vehicle_to_cam_flu;
	bool have_base = false;
	bool have_cam = false;

	for (int i = 0; i < pose_v.pose_size(); ++i) {
		const auto &pose = pose_v.pose(i);

		if (pose.name() == _gz_model_name) {
			const auto &q_msg = pose.orientation();
			q_world_to_vehicle_enu = matrix::Quatf(q_msg.w(), q_msg.x(), q_msg.y(), q_msg.z());
			have_base = true;

		} else if (pose.name() == "camera_link") {
			const auto &q_msg = pose.orientation();
			q_vehicle_to_cam_flu = matrix::Quatf(q_msg.w(), q_msg.x(), q_msg.y(), q_msg.z());
			have_cam = true;
		}

		if (have_base && have_cam) {
			const matrix::Quatf q_world_to_cam_enu = q_world_to_vehicle_enu * q_vehicle_to_cam_flu;
			pthread_mutex_lock(&_node_mutex);
			_q_gimbal = q_ENU_to_NED * q_world_to_cam_enu * q_FLU_to_FRD.inversed();
			pthread_mutex_unlock(&_node_mutex);
			return;
		}
	}
}

void GZGimbal::updateParameters()
{

	param_get(_mnt_range_roll_handle, &_mnt_range_roll);
	param_get(_mnt_max_pitch_handle, &_mnt_max_pitch);
	param_get(_mnt_min_pitch_handle, &_mnt_min_pitch);
	param_get(_mnt_range_yaw_handle, &_mnt_range_yaw);
	param_get(_mnt_mode_out_handle, &_mnt_mode_out);
}

bool GZGimbal::pollSetpoint()
{
	if (_gimbal_device_set_attitude_sub.updated()) {
		gimbal_device_set_attitude_s msg;

		if (_gimbal_device_set_attitude_sub.copy(&msg)) {
			matrix::Quatf attitude_setpoint(msg.q);
			const bool yaw_in_vehicle_frame = msg.flags
							  & gimbal_device_set_attitude_s::GIMBAL_DEVICE_FLAGS_YAW_IN_VEHICLE_FRAME;
			const bool yaw_in_earth_frame = msg.flags
							& gimbal_device_set_attitude_s::GIMBAL_DEVICE_FLAGS_YAW_IN_EARTH_FRAME;
			const bool legacy_yaw_lock = !yaw_in_vehicle_frame && !yaw_in_earth_frame
						     && (msg.flags & gimbal_device_set_attitude_s::GIMBAL_DEVICE_FLAGS_YAW_LOCK);

			if ((yaw_in_earth_frame && !yaw_in_vehicle_frame) || legacy_yaw_lock) {
				vehicle_attitude_s vehicle_attitude{};

				if (_vehicle_attitude_sub.copy(&vehicle_attitude)) {
					attitude_setpoint = matrix::Quatf(vehicle_attitude.q).inversed() * attitude_setpoint;
				}
			}

			const matrix::Eulerf gimbal_att_stp(attitude_setpoint);
			_roll_stp = gimbal_att_stp.phi();
			_pitch_stp = gimbal_att_stp.theta();
			_yaw_stp = gimbal_att_stp.psi();
			_roll_rate_stp = msg.angular_velocity_x;
			_pitch_rate_stp = msg.angular_velocity_y;
			_yaw_rate_stp = msg.angular_velocity_z;
			_gimbal_device_flags = msg.flags;

			return true;
		}

	} else if (_gimbal_controls_sub.updated()) {
		gimbal_controls_s msg;

		if (_gimbal_controls_sub.copy(&msg)) {
			// map control inputs from [-1;1] to [min_angle; max_angle]
			_roll_stp = math::constrain(math::radians(msg.control[msg.INDEX_ROLL] * _mnt_range_roll / 2), _roll_min, _roll_max);
			_pitch_stp = math::radians(math::constrain(_mnt_min_pitch + 0.5f * (msg.control[msg.INDEX_PITCH] + 1.f) *
						   (_mnt_max_pitch - _mnt_min_pitch),
						   _mnt_min_pitch,
						   _mnt_max_pitch));
			_yaw_stp = math::constrain(math::radians(msg.control[msg.INDEX_YAW] * _mnt_range_yaw / 2), _yaw_min, _yaw_max);

			return true;
		}
	}

	return false;
}

void GZGimbal::publishDeviceInfo()
{
	if (_vehicle_command_sub.updated()) {
		vehicle_command_s cmd;
		_vehicle_command_sub.copy(&cmd);

		if (cmd.command == vehicle_command_s::VEHICLE_CMD_REQUEST_MESSAGE &&
		    (uint16_t)cmd.param1 == vehicle_command_s::VEHICLE_CMD_GIMBAL_DEVICE_INFORMATION) {
			// Acknowledge the command
			vehicle_command_ack_s command_ack{};

			command_ack.command = cmd.command;
			command_ack.result = (uint8_t)vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED;
			command_ack.target_system = cmd.source_system;
			command_ack.target_component = cmd.source_component;
			command_ack.timestamp = hrt_absolute_time();

			_vehicle_command_ack_pub.publish(command_ack);

			// Send the requested message
			gimbal_device_information_s device_info{};

			memcpy(device_info.vendor_name, _vendor_name, sizeof(_vendor_name));
			memcpy(device_info.model_name, _model_name, sizeof(_model_name));
			memcpy(device_info.custom_name, _custom_name, sizeof(_custom_name));
			device_info.firmware_version = _firmware_version;
			device_info.hardware_version = _hardware_version;
			device_info.uid = _uid;
			device_info.cap_flags = _cap_flags;
			device_info.custom_cap_flags = _custom_cap_flags;
			device_info.roll_min = _roll_min;
			device_info.roll_max = _roll_max;
			device_info.pitch_min = _mnt_min_pitch;
			device_info.pitch_max = _mnt_max_pitch;
			device_info.yaw_min = _yaw_min;
			device_info.yaw_max = _yaw_max;
			device_info.gimbal_device_id = _gimbal_device_id;
			device_info.timestamp = hrt_absolute_time();

			_gimbal_device_information_pub.publish(device_info);
		}
	}
}

void GZGimbal::publishDeviceAttitude()
{
	gimbal_device_attitude_status_s gimbal_att{};

	gimbal_att.target_system = 0; // Broadcast
	gimbal_att.target_component = 0; // Broadcast
	// Must match the id reported in GIMBAL_DEVICE_INFORMATION /
	// GIMBAL_MANAGER_INFORMATION/STATUS. If left 0 here, GIMBAL_DEVICE_ATTITUDE_STATUS
	// goes out with device_id=0 while the manager advertises id 1 — the GCS then
	// never marks the gimbal "complete" and the on-screen joystick stays inert.
	gimbal_att.gimbal_device_id = _gimbal_device_id;
	// _q_gimbal is the gimbal attitude in the NED world frame. Flag all axes as
	// earth-locked so a GCS interprets the quaternion as absolute (world) rather
	// than vehicle-relative — otherwise the camera cone is drawn in the wrong
	// orientation.
	gimbal_att.device_flags = gimbal_device_attitude_status_s::DEVICE_FLAGS_ROLL_LOCK |
				  gimbal_device_attitude_status_s::DEVICE_FLAGS_PITCH_LOCK |
				  gimbal_device_attitude_status_s::DEVICE_FLAGS_YAW_LOCK;
	_q_gimbal.copyTo(gimbal_att.q);
	gimbal_att.angular_velocity_x = _gimbal_rate[0];
	gimbal_att.angular_velocity_y = _gimbal_rate[1];
	gimbal_att.angular_velocity_z = _gimbal_rate[2];
	gimbal_att.failure_flags = 0;
	gimbal_att.timestamp = hrt_absolute_time();

	_gimbal_device_attitude_status_pub.publish(gimbal_att);
}

void GZGimbal::publishJointCommand(gz::transport::Node::Publisher &publisher, const float att_stp, const float rate_stp,
				   float &last_stp, const float min_stp, const float max_stp, const float dt)
{
	gz::msgs::Double msg;

	float new_stp = computeJointSetpoint(att_stp, rate_stp, last_stp, dt);
	new_stp = math::constrain(new_stp, min_stp, max_stp);
	last_stp = new_stp;
	msg.set_data((double)new_stp);

	publisher.Publish(msg);
}

float GZGimbal::computeJointSetpoint(const float att_stp, const float rate_stp, const float last_stp, const float dt)
{

	if (PX4_ISFINITE(rate_stp)) {
		if (math::abs_t(rate_stp) < FLT_EPSILON) {
			// Handle zero velocity by sending the last target angle
			return last_stp;
		}

		const float rate_diff = dt * rate_stp;
		const float stp_from_rate = last_stp + rate_diff;

		if (PX4_ISFINITE(att_stp)) {
			// We use the attitude rate setpoint but we constrain it by the desired angle
			return rate_diff > 0 ? math::min(att_stp, stp_from_rate) : math::max(att_stp, stp_from_rate);

		} else {
			// The rate setpoint is valid while the angle one is not
			return stp_from_rate;
		}

	} else if (PX4_ISFINITE(att_stp)) {
		// Only the angle setpoint is valid
		return att_stp;

	} else {
		// Neither setpoint is valid so we steer the gimbal to the default position (roll = pitch = yaw = 0)
		return 0.0f;
	}
}
