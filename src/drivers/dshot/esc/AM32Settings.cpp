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

#include "AM32Settings.h"
#include "../DShotCommon.h"
#include <px4_platform_common/log.h>

static constexpr int RESPONSE_SIZE = EEPROM_SIZE + 1; // 48B data + 1B CRC

// Each periodic publication queues every ESC's dump at once.
static_assert(DSHOT_MAX_ESCS <= esc_eeprom_read_s::ORB_QUEUE_LENGTH, "esc_eeprom_read must queue one dump per ESC");

uORB::Publication<esc_eeprom_read_s> AM32Settings::_esc_eeprom_read_pub{ORB_ID(esc_eeprom_read)};

AM32Settings::AM32Settings(int index)
	: _esc_index(index)
{
	// A subscriber that joins after the first publish only sees the newest queued entry, so the
	// topic has to exist before the ESCs answer for the logger to capture every ESC
	_esc_eeprom_read_pub.advertise();
}

int AM32Settings::getExpectedResponseSize()
{
	return RESPONSE_SIZE;
}

void AM32Settings::publish_latest()
{
	if (_timestamp_sample == 0) {
		return;
	}

	esc_eeprom_read_s data = {};
	data.timestamp = hrt_absolute_time();
	data.timestamp_sample = _timestamp_sample;
	data.firmware = 1; // ESC_FIRMWARE_AM32
	data.index = _esc_index;
	memcpy(data.data, &_eeprom_data, sizeof(_eeprom_data));
	data.length = sizeof(_eeprom_data);
	_esc_eeprom_read_pub.publish(data);
}

void AM32Settings::invalidate()
{
	_timestamp_sample = 0;
}

bool AM32Settings::decodeInfoResponse(const uint8_t *buf, int size)
{
	if (size != RESPONSE_SIZE) {
		return false;
	}

	uint8_t checksum = crc8(buf, EEPROM_SIZE);
	uint8_t checksum_data = buf[EEPROM_SIZE];

	if (checksum != checksum_data) {
		PX4_WARN("Command Response checksum failed!");
		return false;
	}

	PX4_DEBUG("Successfully received AM32 settings from Motor %d", _esc_index + 1);

	memcpy(&_eeprom_data, buf, EEPROM_SIZE);
	_timestamp_sample = hrt_absolute_time();

	publish_latest();

	return true;
}
