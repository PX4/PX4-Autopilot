/****************************************************************************
 *
 *   Copyright (c) 2020-2022 PX4 Development Team. All rights reserved.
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

#include "param_translation.h"


#include <inttypes.h>
#include <px4_platform_common/log.h>
#include <px4_platform_common/px4_config.h>
#include <lib/drivers/device/Device.hpp>
#include <drivers/drv_sensor.h>
#include <lib/parameters/param.h>
#include <lib/mathlib/mathlib.h>
#include <uORB/topics/vtx.h>

param_modify_on_import_ret param_modify_on_import(bson_node_t node)
{
	// 2023-12-06: translate and invert FW_ARSP_MODE-> FW_USE_AIRSPD
	{
		if (strcmp("FW_ARSP_MODE", node->name) == 0) {
			if (node->i32 == 0) {
				node->i32 = 1;

			} else {
				node->i32 = 0;
			}

			strcpy(node->name, "FW_USE_AIRSPD");
			PX4_INFO("copying and inverting %s -> %s", "FW_ARSP_MODE", "FW_USE_AIRSPD");
			return param_modify_on_import_ret::PARAM_MODIFIED;
		}
	}

	// 2023-12-06: translate CBRK_AIRSPD_CHK-> SYS_HAS_NUM_ASPD
	{
		if (strcmp("CBRK_AIRSPD_CHK", node->name) == 0) {
			if (node->i32 == 162128) {
				node->i32 = 0;

				strcpy(node->name, "SYS_HAS_NUM_ASPD");
				PX4_INFO("copying %s -> %s", "CBRK_AIRSPD_CHK", "SYS_HAS_NUM_ASPD");

			}

			return param_modify_on_import_ret::PARAM_MODIFIED;
		}
	}

	// 2024-04-15 SYS_MC_EST_GROUP removed
	if ((node->type == bson_type_t::BSON_INT32) && (strcmp("SYS_MC_EST_GROUP", node->name) == 0)) {

		int32_t value = node->i32;

		// value 1 local_position_estimator, attitude_estimator_q (unsupported)
		if (value == 1) {
			// enable local_position_estimator
			int32_t lpe_en_val = 1;
			int lpe_en_ret = param_set(param_find("LPE_EN"), &lpe_en_val);

			// enable attitude_estimator_q
			int32_t att_en_val = 1;
			int att_en_ret = param_set(param_find("ATT_EN"), &att_en_val);

			// disable ekf2 (only if enabling lpe and att_w was successful)
			if (lpe_en_ret == PX4_OK && att_en_ret == PX4_OK) {
				int32_t ekf2_en_val = 0;
				param_set(param_find("EKF2_EN"), &ekf2_en_val);

			} else {
				int32_t ekf2_en_val = 1;
				param_set(param_find("EKF2_EN"), &ekf2_en_val);
			}

			return param_modify_on_import_ret::PARAM_MODIFIED;
		}

		// value 2 ekf2 (recommended)
		if (value == 2) {
			// disable local_position_estimator
			int32_t lpe_en_val = 0;
			param_set(param_find("LPE_EN"), &lpe_en_val);

			// disable attitude_estimator_q
			int32_t att_en_val = 0;
			param_set(param_find("ATT_EN"), &att_en_val);

			// enable ekf2
			int32_t ekf2_en_val = 1;
			param_set(param_find("EKF2_EN"), &ekf2_en_val);

			return param_modify_on_import_ret::PARAM_MODIFIED;
		}

		// value 3 Q attitude estimator (no position)
		if (value == 3) {
			// disable local_position_estimator
			int32_t lpe_en_val = 0;
			param_set(param_find("LPE_EN"), &lpe_en_val);

			// enable attitude_estimator_q
			int32_t att_en_val = 1;
			int att_en_ret = param_set(param_find("ATT_EN"), &att_en_val);

			// disable ekf2 (only if enabling att_w was successful)
			if (att_en_ret == PX4_OK) {
				int32_t ekf2_en_val = 0;
				param_set(param_find("EKF2_EN"), &ekf2_en_val);

			} else {
				int32_t ekf2_en_val = 1;
				param_set(param_find("EKF2_EN"), &ekf2_en_val);
			}

			return param_modify_on_import_ret::PARAM_MODIFIED;
		}
	}

	// 2025-03-19: translate ASPD_FALLBACK_GW to ASPD_FALLBACK
	{
		if (strcmp("ASPD_FALLBACK_GW", node->name) == 0) {
			strcpy(node->name, "ASPD_FALLBACK");
			PX4_INFO("copying %s -> %s", "ASPD_FALLBACK_GW", "ASPD_FALLBACK");
		}
	}

	// 2025-08-22: translate SDLOG_MODE (disabled) to SDLOG_BACKEND (no logging backend)
	{
		if (strcmp("SDLOG_MODE", node->name) == 0) {
			if (node->i32 == -1) {
				node->i32 = 0;

				int32_t sdlog_backend_val = 0;
				param_set(param_find("SDLOG_BACKEND"), &sdlog_backend_val);
				PX4_INFO("migrating %s -> %s", "SDLOG_MODE", "SDLOG_BACKEND");
			}
		}
	}

	// 2025-11-17: translate MNT_RANGE_PITCH to MNT_MAX_PITCH, MNT_MIN_PITCH
	{
		if (strcmp("MNT_RANGE_PITCH", node->name) == 0) {
			if (node->d > DBL_EPSILON) {
				float mnt_max_pitch = static_cast<float>(node->d) * 0.5f;
				float mnt_min_pitch = static_cast<float>(-node->d) * 0.5f;
				param_set(param_find("MNT_MAX_PITCH"), &mnt_max_pitch);
				param_set(param_find("MNT_MIN_PITCH"), &mnt_min_pitch);
				PX4_INFO("migrating %s -> %s, %s", "MNT_RANGE_PITCH", "MNT_MAX_PITCH", "MNT_MIN_PITCH");
			}

		}
	}

	// 2026-03-11: translate EKF2_GPS_POS_X/Y/Z -> SENS_GNSS0_OFFX/OFFY/OFFZ
	{
		if (strcmp("EKF2_GPS_POS_X", node->name) == 0) {
			strcpy(node->name, "SENS_GNSS0_OFFX");
			PX4_INFO("migrating %s -> %s", "EKF2_GPS_POS_X", "SENS_GNSS0_OFFX");
			return param_modify_on_import_ret::PARAM_MODIFIED;
		}

		if (strcmp("EKF2_GPS_POS_Y", node->name) == 0) {
			strcpy(node->name, "SENS_GNSS0_OFFY");
			PX4_INFO("migrating %s -> %s", "EKF2_GPS_POS_Y", "SENS_GNSS0_OFFY");
			return param_modify_on_import_ret::PARAM_MODIFIED;
		}

		if (strcmp("EKF2_GPS_POS_Z", node->name) == 0) {
			strcpy(node->name, "SENS_GNSS0_OFFZ");
			PX4_INFO("migrating %s -> %s", "EKF2_GPS_POS_Z", "SENS_GNSS0_OFFZ");
			return param_modify_on_import_ret::PARAM_MODIFIED;
		}
	}

	// 2026-03-11: translate EKF2_GPS_DELAY to SENS_GNSS0_DELAY and SENS_GNSS1_DELAY
	{
		if (strcmp("EKF2_GPS_DELAY", node->name) == 0) {
			int32_t delay_ms = static_cast<int32_t>(node->d);
			param_set(param_find("SENS_GNSS0_DELAY"), &delay_ms);
			param_set(param_find("SENS_GNSS1_DELAY"), &delay_ms);
			PX4_INFO("migrating %s -> %s, %s", "EKF2_GPS_DELAY", "SENS_GNSS0_DELAY", "SENS_GNSS1_DELAY");
		}
	}

	// 2026-08-19: translate the single-sensor optical flow params to sensor slot 0
	{
		static constexpr const char *renames[][2] = {
			{"EKF2_OF_CTRL", "EKF2_OF0_CTRL"},
			{"EKF2_OF_GYR_SRC", "EKF2_OF0_GYR_SRC"},
			{"EKF2_OF_N_MIN", "EKF2_OF0_N_MIN"},
			{"EKF2_OF_N_MAX", "EKF2_OF0_N_MAX"},
			{"EKF2_OF_QMIN", "EKF2_OF0_QMIN"},
			{"EKF2_OF_QMIN_GND", "EKF2_OF0_QMINGND"},
			{"EKF2_OF_GATE", "EKF2_OF0_GATE"},
			{"EKF2_OF_DELAY", "SENS_FLOW0_DELAY"},
			{"EKF2_OF_POS_X", "SENS_FLOW0_POS_X"},
			{"EKF2_OF_POS_Y", "SENS_FLOW0_POS_Y"},
			{"EKF2_OF_POS_Z", "SENS_FLOW0_POS_Z"},
			{"SENS_FLOW_MINHGT", "SENS_FLOW0_HMIN"},
			{"SENS_FLOW_MAXHGT", "SENS_FLOW0_HMAX"},
			{"SENS_FLOW_MAXR", "SENS_FLOW0_MAXR"},
			{"SENS_FLOW_ROT", "SENS_FLOW0_ROT"},
			{"SENS_FLOW_RATE", "SENS_FLOW0_RATE"},
			{"SENS_FLOW_SCALE", "SENS_FLOW0_SCALE"},
		};

		for (const auto &rename : renames) {
			if (strcmp(rename[0], node->name) == 0) {
				strcpy(node->name, rename[1]);
				PX4_INFO("migrating %s -> %s", rename[0], rename[1]);
				return param_modify_on_import_ret::PARAM_MODIFIED;
			}
		}
	}

	// 2026-03-11: translate MOT_POLE_COUNT to per-motor DSHOT_MOT_POL1-12
	{
		if ((node->type == bson_type_t::BSON_INT32) && (strcmp("MOT_POLE_COUNT", node->name) == 0)) {
			for (int i = 1; i <= 12; i++) {
				char name[20];
				snprintf(name, sizeof(name), "DSHOT_MOT_POL%d", i);
				param_set(param_find(name), &node->i32);
			}

			PX4_INFO("migrating %s -> DSHOT_MOT_POL1-12 (value=%" PRId32 ")", "MOT_POLE_COUNT", node->i32);
			return param_modify_on_import_ret::PARAM_SKIP_IMPORT;
		}
	}

	// 2026-03-19: translate EKF2_ENGINE_WRM to EKF2_POS_LOCK
	{
		if (strcmp("EKF2_ENGINE_WRM", node->name) == 0) {
			strcpy(node->name, "EKF2_POS_LOCK");
			PX4_INFO("migrating %s -> %s", "EKF2_ENGINE_WRM", "EKF2_POS_LOCK");
			return param_modify_on_import_ret::PARAM_MODIFIED;
		}
	}

	// 2026-03-19: translate RC*_REV from float to int32
	{
		if ((node->type == bson_type_t::BSON_DOUBLE) && (strncmp("RC", node->name, 2) == 0)
		    && strstr(node->name, "_REV") != nullptr) {
			node->i32 = (node->d < 0.0) ? -1 : 1;
			node->type = bson_type_t::BSON_INT32;
			PX4_INFO("migrating %s from float to int32", node->name);
			return param_modify_on_import_ret::PARAM_MODIFIED;
		}
	}

	// 2026-06-12: merge COM_RC_OVERRIDE + COM_RC_STICK_OV into MAN_OVERRIDE_SPD
	{
		if ((node->type == bson_type_t::BSON_INT32) && (strcmp("COM_RC_OVERRIDE", node->name) == 0) && (node->i32 == 0)) {
			node->d = -1.0;
			node->type = bson_type_t::BSON_DOUBLE;
			strcpy(node->name, "MAN_OVERRIDE_SPD");
			PX4_INFO("migrating %s -> %s (disabled)", "COM_RC_OVERRIDE", "MAN_OVERRIDE_SPD");
			return param_modify_on_import_ret::PARAM_MODIFIED;
		}
	}

	// 2026-06-22: translate HEATER*_IMU_ID to HEATER*_SENS_ID
	//	HEATER_MAX_INSTANCES == 3 (in heater.h)
	{
		if ((node->type == bson_type_t::BSON_INT32) && (strncmp("HEATER", node->name, 6) == 0)
		    && strstr(node->name, "_IMU_ID") != nullptr) {
			char old_name[BSON_MAXNAME];
			strncpy(old_name, node->name, sizeof(old_name));
			char new_name[16];
			snprintf(new_name, sizeof(new_name), "HEATER%c_SENS_ID", node->name[6]);
			strcpy(node->name, new_name);
			PX4_INFO("migrating %s -> %s", old_name, new_name);
			return param_modify_on_import_ret::PARAM_MODIFIED;
		}
	}

	// 2026-10-20: the single heater's SENS_* parameters became those of heater instance 1
	{
		static constexpr const char *kRenames[][2] {
			{"SENS_IMU_TEMP", "HEATER1_TEMP"},
			{"SENS_IMU_TEMP_FF", "HEATER1_TEMP_FF"},
			{"SENS_IMU_TEMP_I", "HEATER1_TEMP_I"},
			{"SENS_IMU_TEMP_P", "HEATER1_TEMP_P"},
		};

		for (const auto &rename : kRenames) {
			if (strcmp(rename[0], node->name) == 0) {
				strcpy(node->name, rename[1]);
				PX4_INFO("migrating %s -> %s", rename[0], rename[1]);
				return param_modify_on_import_ret::PARAM_MODIFIED;
			}
		}

		// SENS_TEMP_ID 0 kept the heater from starting, while HEATER1_SENS_ID 0 selects a sensor and -1 disables it
		if ((node->type == bson_type_t::BSON_INT32) && (strcmp("SENS_TEMP_ID", node->name) == 0)) {
			if (node->i32 == 0) {
				node->i32 = -1;
			}

			strcpy(node->name, "HEATER1_SENS_ID");
			PX4_INFO("migrating %s -> %s", "SENS_TEMP_ID", "HEATER1_SENS_ID");
			return param_modify_on_import_ret::PARAM_MODIFIED;
		}
	}

	// 2026-06-29: MPC_LAND_RC_HELP replaced by the MPC_AUTO_NUDGING bitmask (landing nudging = bit 1).
	// The old in-Hold yaw nudge is not migrated; it now lives in bit 0 (yaw nudging in all auto modes).
	{
		if ((node->type == bson_type_t::BSON_INT32) && (strcmp("MPC_LAND_RC_HELP", node->name) == 0)) {
			if (node->i32 != 0) {
				int32_t nudging = 0;
				param_get(param_find("MPC_AUTO_NUDGING"), &nudging);
				nudging |= (1 << 1);
				param_set(param_find("MPC_AUTO_NUDGING"), &nudging);
			}

			PX4_INFO("migrating MPC_LAND_RC_HELP -> MPC_AUTO_NUDGING bit 1 (value=%" PRId32 ")", node->i32);
			return param_modify_on_import_ret::PARAM_SKIP_IMPORT;
		}
	}

	// 2026-07-13: translate COM_ARM_TRAFF (arming check only) to COM_TRAFF_AVOID (arming check + failsafe action)
	{
		if ((node->type == bson_type_t::BSON_INT32) && (strcmp("COM_ARM_TRAFF", node->name) == 0)) {
			// old: 0 Disabled, 1 Warning only (arming allowed), 2 Enforce all modes, 3 Enforce mission only
			// new: 0 Disabled, 1 Warning (arming allowed), 2 Error (arming blocked)
			// Old value 3 (mission-only enforcement) is intentionally mapped to 2 (all modes): mode-scoped
			// arming enforcement is no longer supported, so we err on the restrictive side.
			// COM_ARM_TRAFF never triggered an in-flight failsafe action, so the new failsafe
			// action defaults to Warning either way; only the arming behavior is preserved.
			if (node->i32 == 1) {
				node->i32 = 1;

			} else if (node->i32 >= 2) {
				node->i32 = 2;
			}

			strcpy(node->name, "COM_TRAFF_AVOID");
			PX4_INFO("migrating %s -> %s", "COM_ARM_TRAFF", "COM_TRAFF_AVOID");
			return param_modify_on_import_ret::PARAM_MODIFIED;
		}
	}

	// 2026-08-05: the protocol selection moved out of VTX_DEVICE into VTX_PROTOCOL. VTX_DEVICE keeps
	// the old layout that holds the device in its high byte, so only the protocol has to be derived:
	// the Peak THOR speaks SmartAudio. The Rush MAX SOLO entry was removed and falls back to a generic
	// device on Tramp, the only protocol it speaks. A value that is not listed stays untouched and acts
	// as a generic device on SmartAudio, which is what both parameters default to, so the old value 0
	// needs nothing.
	{
		static constexpr int32_t PROTOCOL_SMART_AUDIO = 0; // VTX_PROTOCOL value, not in msg/Vtx.msg

		if ((node->type == bson_type_t::BSON_INT32) && (strcmp("VTX_DEVICE", node->name) == 0)) {
			int32_t device = -1;
			int32_t protocol = PROTOCOL_SMART_AUDIO;

			switch (node->i32) {
			case 100: // generic device, Tramp
				device = vtx_s::DEVICE_UNKNOWN << 8;
				protocol = vtx_s::PROTOCOL_TRAMP;
				break;

			case 5120: // Peak THOR (T35, T67, T78, T89), SmartAudio only
				device = vtx_s::DEVICE_PEAK_THOR << 8;
				protocol = PROTOCOL_SMART_AUDIO;
				break;

			case 10240: // Rush MAX SOLO -> generic device, Tramp
				device = vtx_s::DEVICE_UNKNOWN << 8;
				protocol = vtx_s::PROTOCOL_TRAMP;
				break;
			}

			if (device >= 0) {
				node->i32 = device;
				param_set(param_find("VTX_PROTOCOL"), &protocol);
				PX4_INFO("migrating VTX_DEVICE -> VTX_DEVICE %" PRId32 " + VTX_PROTOCOL %" PRId32,
					 device, protocol);
				return param_modify_on_import_ret::PARAM_MODIFIED;
			}
		}
	}

	// 2026-08-18: UAVCAN_ECU_MAXF replaced by per-tank (idx 1 based)
	{
		if ((node->type == bson_type_t::BSON_DOUBLE) && (strcmp("UAVCAN_ECU_MAXF", node->name) == 0)) {
			strcpy(node->name, "UAVCAN_ECU_MAXF1");
			PX4_INFO("copying %s -> %s", "UAVCAN_ECU_MAXF", "UAVCAN_ECU_MAXF1");
			return param_modify_on_import_ret::PARAM_MODIFIED;
		}
	}

	// 2026-09-28: translate SENS_GPS* to SENS_GNSS*
	{
		static constexpr const char *kRenames[][2] {
			{"SENS_GPS_PRIME", "SENS_GNSS_PRIME"},
			{"SENS_GPS0_ID", "SENS_GNSS0_ID"},
			{"SENS_GPS0_OFFX", "SENS_GNSS0_OFFX"},
			{"SENS_GPS0_OFFY", "SENS_GNSS0_OFFY"},
			{"SENS_GPS0_OFFZ", "SENS_GNSS0_OFFZ"},
			{"SENS_GPS0_DELAY", "SENS_GNSS0_DELAY"},
			{"SENS_GPS1_ID", "SENS_GNSS1_ID"},
			{"SENS_GPS1_OFFX", "SENS_GNSS1_OFFX"},
			{"SENS_GPS1_OFFY", "SENS_GNSS1_OFFY"},
			{"SENS_GPS1_OFFZ", "SENS_GNSS1_OFFZ"},
			{"SENS_GPS1_DELAY", "SENS_GNSS1_DELAY"},
		};

		for (const auto &rename : kRenames) {
			if (strcmp(rename[0], node->name) == 0) {
				strcpy(node->name, rename[1]);
				PX4_INFO("migrating %s -> %s", rename[0], rename[1]);
				return param_modify_on_import_ret::PARAM_MODIFIED;
			}
		}
	}

	// 2026-09-29: the GNSS checks move from EKF2 to the sensors module
	{
		static constexpr const char *kRenames[][2] {
			{"EKF2_GPS_CHECK", "GNSS_CHECK"},
			{"EKF2_REQ_EPH", "GNSS_REQ_EPH"},
			{"EKF2_REQ_EPV", "GNSS_REQ_EPV"},
			{"EKF2_REQ_NSATS", "GNSS_REQ_NSATS"},
			{"EKF2_REQ_PDOP", "GNSS_REQ_PDOP"},
			{"EKF2_REQ_HDRIFT", "GNSS_REQ_HDRIFT"},
			{"EKF2_REQ_VDRIFT", "GNSS_REQ_VDRIFT"},
			{"EKF2_REQ_FIX", "GNSS_REQ_FIX"},
			{"EKF2_REQ_SACC", "GNSS_REQ_SACC"},
			{"EKF2_REQ_GPS_H", "GNSS_REQ_TIME"},
		};

		for (const auto &rename : kRenames) {
			if (strcmp(rename[0], node->name) == 0) {
				strcpy(node->name, rename[1]);
				PX4_INFO("migrating %s -> %s", rename[0], rename[1]);
				return param_modify_on_import_ret::PARAM_MODIFIED;
			}
		}
	}

	// 2026-10-06: translate CBRK_IO_SAFETY -> COM_SAFETY_MODE. Any value but the breaker key had safety enabled, with
	// both the switch and the MAVLink command able to turn it off.
	{
		if ((node->type == bson_type_t::BSON_INT32) && (strcmp("CBRK_IO_SAFETY", node->name) == 0)) {
			node->i32 = (node->i32 == 22027) ? 0 : 1;
			strcpy(node->name, "COM_SAFETY_MODE");
			PX4_INFO("migrating %s -> %s", "CBRK_IO_SAFETY", "COM_SAFETY_MODE");
			return param_modify_on_import_ret::PARAM_MODIFIED;
		}
	}

	// 2026-10-20: the auxiliary global position parameters became per-source EKF2_AGP<n>_* parameters, so the single
	// source configured before goes to the first slot. That slot is only used once EKF2_AGP0_ID is set to the source's id.
	// v1.17 messages had none, but a v1.17 source now arrives with id 1 either way: the message translation node assigns
	// it, and it is GlobalPositionMeasurementInterface's default.
	{
		if ((node->type == bson_type_t::BSON_INT32) && (strcmp("EKF2_AGP_CTRL", node->name) == 0) && (node->i32 != 0)) {
			const int32_t agp_id = 1;
			param_set(param_find("EKF2_AGP0_ID"), &agp_id);
			PX4_INFO("setting EKF2_AGP0_ID to %" PRId32, agp_id);
		}

		static constexpr const char *kRenames[][2] {
			{"EKF2_AGP_CTRL", "EKF2_AGP0_CTRL"},
			{"EKF2_AGP_MODE", "EKF2_AGP0_MODE"},
			{"EKF2_AGP_DELAY", "EKF2_AGP0_DELAY"},
			{"EKF2_AGP_NOISE", "EKF2_AGP0_NOISE"},
			{"EKF2_AGP_GATE", "EKF2_AGP0_GATE"},
		};

		for (const auto &rename : kRenames) {
			if (strcmp(rename[0], node->name) == 0) {
				strcpy(node->name, rename[1]);
				PX4_INFO("migrating %s -> %s", rename[0], rename[1]);
				return param_modify_on_import_ret::PARAM_MODIFIED;
			}
		}
	}

	// 2026-11-17: the failure detector checks the tilt error from the attitude setpoint instead of absolute roll and pitch.
	// The old limits and trigger times mean something else now and are not taken over, only a check disabled for both
	// roll and pitch stays disabled. The other old parameter may still follow in the import, so both are tracked.
	{
		static bool roll_disabled = false, pitch_disabled = false; // FD_FAIL_R and FD_FAIL_P default to 60°

		const bool is_roll = (node->type == bson_type_t::BSON_INT32) && (strcmp("FD_FAIL_R", node->name) == 0);
		const bool is_pitch = (node->type == bson_type_t::BSON_INT32) && (strcmp("FD_FAIL_P", node->name) == 0);

		if (is_roll || is_pitch) {
			(is_roll ? roll_disabled : pitch_disabled) = (node->i32 == 0);

			if (roll_disabled && pitch_disabled) {
				float max_tilt_error_deg = -1.f;
				param_set(param_find("FD_TILT_ERROR"), &max_tilt_error_deg);
				PX4_INFO("migrating FD_FAIL_R and FD_FAIL_P -> FD_TILT_ERROR (disabled)");
			}

			return param_modify_on_import_ret::PARAM_SKIP_IMPORT;
		}
	}

#if defined(CONFIG_SENSORS_IMU_INCONSISTENCY_CHECK)
	// 2026-12-03: the IMU inconsistency check moves from the EKF2 selector to the sensors module
	{
		static constexpr const char *kRenames[][2] {
			{"EKF2_SEL_IMU_RAT", "SENS_IMU_INC_RAT"},
			{"EKF2_SEL_IMU_ANG", "SENS_IMU_INC_ANG"},
			{"EKF2_SEL_IMU_ACC", "SENS_IMU_INC_ACC"},
			{"EKF2_SEL_IMU_VEL", "SENS_IMU_INC_VEL"},
		};

		for (const auto &rename : kRenames) {
			if (strcmp(rename[0], node->name) == 0) {
				strcpy(node->name, rename[1]);
				PX4_INFO("migrating %s -> %s", rename[0], rename[1]);
				return param_modify_on_import_ret::PARAM_MODIFIED;
			}
		}
	}
#endif // CONFIG_SENSORS_IMU_INCONSISTENCY_CHECK

	// 2026-12-17: CBRK_FLIGHTTERM is removed. Any value but the breaker key enabled flight termination by the failure
	// detector and by the IO coprocessor on FMU loss, which now have a parameter each.
	{
		if ((node->type == bson_type_t::BSON_INT32) && (strcmp("CBRK_FLIGHTTERM", node->name) == 0)) {
			if (node->i32 != 121212) {
				const int32_t all_checks = 0b1111; // tilt, rate tracking, altitude loss and external ATS
				param_set(param_find("FD_TERM_MASK"), &all_checks);

				const param_t io_term_fmu_loss = param_find("IO_TERM_FMU_LOSS"); // only on boards with an IO coprocessor

				if (io_term_fmu_loss != PARAM_INVALID) {
					const int32_t enabled = 1;
					param_set(io_term_fmu_loss, &enabled);
				}

				PX4_INFO("migrating CBRK_FLIGHTTERM -> FD_TERM_MASK, IO_TERM_FMU_LOSS");
			}

			return param_modify_on_import_ret::PARAM_SKIP_IMPORT;
		}
	}

	return param_modify_on_import_ret::PARAM_NOT_MODIFIED;
}
