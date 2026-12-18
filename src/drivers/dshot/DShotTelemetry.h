/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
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

#pragma once

#include <px4_platform_common/Serial.hpp>
#include <uORB/Publication.hpp>
#include "DShotCommon.h"
#include "esc/AM32Settings.h"

class DShotTelemetry
{
public:

	~DShotTelemetry();

	int init(const char *uart_device, bool swap_rxtx);
	void printStatus() const;

	void startTelemetryRequest();
	bool telemetryResponseFinished();

	TelemetryStatus parseTelemetryPacket(EscData *esc_data);

	void parseCommandResponse();
	bool commandResponseFinished();
	bool commandResponseStarted();

	void setExpectCommandResponse(int esc_index, uint16_t command);
	void resetCommandResponse();
	void setMotorIndex(int esc_index, int motor_index);
	void initSettingsHandlers(ESCType esc_type, uint16_t esc_mask);
	void publishSettings();
	int getSettingsRequest(uint16_t esc_mask);
	void requestSettings(uint16_t esc_mask);
	void invalidateSettings(uint16_t esc_mask);

private:
	static constexpr int COMMAND_RESPONSE_MAX_SIZE = 49;
	static constexpr int TELEMETRY_FRAME_SIZE = 10;
	TelemetryStatus decodeTelemetryResponse(uint8_t *buffer, int length, EscData *esc_data);
	void settingsReadFailed();

	device::Serial _uart{};

	// Command response
	int _command_response_esc_index{-1};
	uint16_t _command_response_command{0};
	uint8_t _command_response_buffer[COMMAND_RESPONSE_MAX_SIZE];
	int _command_response_position{0};
	hrt_abstime _command_response_start{0};

	// Telemetry packet
	uint8_t _frame_buffer[TELEMETRY_FRAME_SIZE];
	int _frame_position{0};
	hrt_abstime _telemetry_request_start{0};

	// statistics
	int _num_timeouts{0};
	int _num_successful_responses{0};
	int _num_checksum_errors{0};

	// Settings
	ESCSettingsInterface *_settings_handlers[DSHOT_MAX_ESCS] = {nullptr};
	uint8_t _motor_index[DSHOT_MAX_ESCS] {}; // motor each ESC drives (Motor1=0), the number it is reported with
	ESCType _esc_type{ESCType::Unknown};
	bool _settings_initialized{false};
	uint16_t _settings_request_mask{0};
	int _next_settings_esc{0};
	uint8_t _settings_attempts[DSHOT_MAX_ESCS] {};
	hrt_abstime _settings_retry_after{0};
	hrt_abstime _settings_last_publish{0};
};
