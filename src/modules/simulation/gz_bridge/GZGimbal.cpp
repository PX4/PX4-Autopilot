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

	ScheduleOnInterval(50_ms); // @20Hz — faster update for gimbal disturbance rejection during maneuvers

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
		// Seamless control handover: when a rate command begins (a new controller
		// taking over and starting to slew), integrate from the gimbal's ACTUAL
		// joint angles instead of the last COMMANDED value. The last commanded value
		// can be stale after a handover (e.g. GCS -> onboard tracker), which otherwise
		// steps the gimbal on the first command.
		const bool rate_active =
			(PX4_ISFINITE(_roll_rate_stp) && fabsf(_roll_rate_stp) >= FLT_EPSILON) ||
			(PX4_ISFINITE(_pitch_rate_stp) && fabsf(_pitch_rate_stp) >= FLT_EPSILON) ||
			(PX4_ISFINITE(_yaw_rate_stp) && fabsf(_yaw_rate_stp) >= FLT_EPSILON);

		if (rate_active != _prev_rate_active) {
			if (rate_active && _have_actual) {
				_last_roll_stp = _actual_roll;
				_last_pitch_stp = _actual_pitch;
				_last_yaw_stp = _actual_yaw;
			}
		}

		_prev_rate_active = rate_active;

		// World-lock stabilization feed-forward. Read the vehicle body angular rate and
		// express it in the gimbal (joint) frame using the current joint angles, so each
		// EARTH-LOCKED axis counters the aircraft's rotation and holds its earth attitude
		// during maneuvers (e.g. a fixed-wing roll-out) instead of only reacting to the
		// target drifting in-frame (which lagged and lost the track). Applied per-axis only
		// when that axis' *_LOCK flag is set.
		vehicle_angular_velocity_s ang_vel;
		if (_vehicle_angular_velocity_sub.update(&ang_vel)) {
			_vehicle_rate[0] = ang_vel.xyz[0];
			_vehicle_rate[1] = ang_vel.xyz[1];
			_vehicle_rate[2] = ang_vel.xyz[2];
		}
		const matrix::Quatf q_joint(matrix::Eulerf(_last_roll_stp, _last_pitch_stp, _last_yaw_stp));
		const matrix::Vector3f w_gimbal =
			q_joint.rotateVectorInverse(matrix::Vector3f(_vehicle_rate[0], _vehicle_rate[1], _vehicle_rate[2]));
		const float roll_stab  = (_gimbal_device_flags & gimbal_device_set_attitude_s::GIMBAL_DEVICE_FLAGS_ROLL_LOCK)  ? w_gimbal(0) : 0.0f;
		const float pitch_stab = (_gimbal_device_flags & gimbal_device_set_attitude_s::GIMBAL_DEVICE_FLAGS_PITCH_LOCK) ? w_gimbal(1) : 0.0f;
		const float yaw_stab   = (_gimbal_device_flags & gimbal_device_set_attitude_s::GIMBAL_DEVICE_FLAGS_YAW_LOCK)   ? w_gimbal(2) : 0.0f;

		publishJointCommand(_gimbal_roll_cmd_publisher, _roll_stp, _roll_rate_stp, _last_roll_stp, _roll_min, _roll_max, roll_stab, dt);
		// Pitch joint limits clamp the (rate-integrated) joint setpoint, which is in
		// RADIANS — but MNT_*_PITCH params are DEGREES. Convert, else the clamp is
		// ~57x too wide: a rate command integrates unbounded, winds up far past the
		// joint's physical limit, and saturates the gimbal so it stops responding.
		publishJointCommand(_gimbal_pitch_cmd_publisher, _pitch_stp, _pitch_rate_stp, _last_pitch_stp,
				    math::radians(_mnt_min_pitch),
				    math::radians(_mnt_max_pitch),
				    pitch_stab, dt);
		publishJointCommand(_gimbal_yaw_cmd_publisher, _yaw_stp, _yaw_rate_stp, _last_yaw_stp, _yaw_min, _yaw_max, yaw_stab, dt);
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
			// Actual gimbal joint angles: the camera attitude relative to the vehicle
			// body, converted FLU->FRD to match the command/joint convention used in
			// pollSetpoint (Eulerf of the FRD setpoint quaternion).
			const matrix::Quatf q_body_frd = q_FLU_to_FRD * q_vehicle_to_cam_flu * q_FLU_to_FRD.inversed();
			const matrix::Eulerf e_body(q_body_frd);
			pthread_mutex_lock(&_node_mutex);
			_q_gimbal = q_ENU_to_NED * q_world_to_cam_enu * q_FLU_to_FRD.inversed();
			_actual_roll = e_body.phi();
			_actual_pitch = e_body.theta();
			_actual_yaw = e_body.psi();
			_have_actual = true;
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
			matrix::Quatf q_stp(msg.q);

			// The gz gimbal joints are body-relative and do not stabilize on their own, so do
			// what a stabilized gimbal device does with the setpoint: with ROLL/PITCH_LOCK it
			// is referenced to the horizon, with YAW_LOCK/YAW_IN_EARTH_FRAME its yaw is in the
			// earth frame (else relative to the vehicle heading). Rotate it into the body
			// frame with the vehicle attitude. No lock flags (e.g. neutral) = already
			// body-relative; q = NaN (rate command) is left to the rate path.
			// Note: any lock flag makes all axes earth-referenced, split per axis if a
			// partial lock (e.g. yaw lock with body-relative pitch) ever matters.
			const bool horizon_locked = msg.flags & (gimbal_device_set_attitude_s::GIMBAL_DEVICE_FLAGS_ROLL_LOCK |
						    gimbal_device_set_attitude_s::GIMBAL_DEVICE_FLAGS_PITCH_LOCK);
			// YAW_IN_VEHICLE_FRAME takes precedence over the legacy YAW_LOCK flag.
			const bool yaw_in_vehicle_frame = msg.flags & gimbal_device_set_attitude_s::GIMBAL_DEVICE_FLAGS_YAW_IN_VEHICLE_FRAME;
			const bool yaw_earth = !yaw_in_vehicle_frame
					       && (msg.flags & (gimbal_device_set_attitude_s::GIMBAL_DEVICE_FLAGS_YAW_LOCK |
							       gimbal_device_set_attitude_s::GIMBAL_DEVICE_FLAGS_YAW_IN_EARTH_FRAME));
			vehicle_attitude_s vehicle_attitude;

			if (q_stp.isAllFinite() && (horizon_locked || yaw_earth) && _vehicle_attitude_sub.copy(&vehicle_attitude)) {
				const matrix::Quatf q_vehicle(vehicle_attitude.q);

				if (!yaw_earth) {
					matrix::Eulerf euler_earth(q_stp);
					euler_earth.psi() += matrix::Eulerf(q_vehicle).psi();
					q_stp = matrix::Quatf(euler_earth);
				}

				q_stp = q_vehicle.inversed() * q_stp;
			}

			const matrix::Eulerf gimbal_att_stp(q_stp);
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
			// GIMBAL_DEVICE_INFORMATION angular ranges are radians; MNT_*_PITCH
			// params are degrees, so convert (roll/yaw are already radians).
			device_info.pitch_min = math::radians(_mnt_min_pitch);
			device_info.pitch_max = math::radians(_mnt_max_pitch);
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
				   float &last_stp, const float min_stp, const float max_stp, const float stab_rate, const float dt)
{
	gz::msgs::Double msg;

	float new_stp = computeJointSetpoint(att_stp, rate_stp, last_stp, stab_rate, dt);
	new_stp = math::constrain(new_stp, min_stp, max_stp);
	last_stp = new_stp;
	msg.set_data((double)new_stp);

	publisher.Publish(msg);
}

float GZGimbal::computeJointSetpoint(const float att_stp, const float rate_stp, const float last_stp,
				     const float stab_rate, const float dt)
{
	// Rate / world-lock / hold path: the SET_ATTITUDE tracking command sends q=NaN, so
	// att_stp is non-finite. Here we (a) counter the vehicle body rate on this axis
	// (stab_rate — world-lock stabilization feed-forward, 0 when the axis isn't
	// earth-locked or on the ground) and (b) add the commanded (world) tracking rate on
	// top. This runs every tick — even when the commanded rate is zero — so the gimbal
	// holds its earth attitude through vehicle maneuvers instead of drifting.
	if (!PX4_ISFINITE(att_stp)) {
		const float cmd_rate = PX4_ISFINITE(rate_stp) ? rate_stp : 0.0f;
		return last_stp + (cmd_rate - stab_rate) * dt;
	}

	// Absolute-angle command (GCS joystick / POI / `gimbal test`): go to the commanded
	// angle, optionally rate-limited toward it. No body-rate feed-forward on this path.
	if (PX4_ISFINITE(rate_stp) && math::abs_t(rate_stp) >= FLT_EPSILON) {
		const float rate_diff = dt * rate_stp;
		const float stp_from_rate = last_stp + rate_diff;
		return rate_diff > 0 ? math::min(att_stp, stp_from_rate) : math::max(att_stp, stp_from_rate);
	}

	return att_stp;
}
