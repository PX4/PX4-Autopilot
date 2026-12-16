/****************************************************************************
 *
 *   Copyright (c) 2018 PX4 Development Team. All rights reserved.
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

/**
 * @file atxxxx.cpp
 * @author Daniele Pettenuzzo
 * @author Beat Küng <beat-kueng@gmx.net>
 *
 * Driver for the ATXXXX chip (e.g. MAX7456) on the omnibus f4 fcu connected via SPI.
 */

#include "atxxxx.h"
#include "symbols.h"

#if defined(CONFIG_OSD_ATXXXX_VTX_MENU)
#include <mathlib/mathlib.h>

#include "../../vtxtable/VtxTable.hpp"
#endif

using namespace time_literals;

static constexpr uint32_t OSD_UPDATE_RATE{50_ms};	// 20 Hz

#if defined(CONFIG_OSD_ATXXXX_VTX_MENU)
static_assert(static_cast<uint8_t>(osd::VtxMenu::FrequencyState::UNKNOWN) == vtx_s::FREQUENCY_STATE_UNKNOWN, "");
static_assert(static_cast<uint8_t>(osd::VtxMenu::FrequencyState::PENDING) == vtx_s::FREQUENCY_STATE_PENDING, "");
static_assert(static_cast<uint8_t>(osd::VtxMenu::FrequencyState::CONFIRMED) == vtx_s::FREQUENCY_STATE_CONFIRMED, "");
static_assert(static_cast<uint8_t>(osd::VtxMenu::FrequencyState::FAILED) == vtx_s::FREQUENCY_STATE_FAILED, "");
static_assert(osd::VtxMenu::LINE_WIDTH + 1 <= OSD_CHARS_PER_ROW, "menu lines are drawn from column 1");

// Sticks older than this are no live link. Matches the default RC loss timeout (COM_RC_LOSS_T).
static constexpr hrt_abstime VTX_MENU_STICK_TIMEOUT{500_ms};

// The commander publishes vehicle_status at least every 500 ms. An arming state older than this
// is no longer known.
static constexpr hrt_abstime VTX_MENU_STATUS_TIMEOUT{1_s};

// The VTX driver reads the settings back about once a second, a little slower while it also
// sends commands. A readback older than this does not tell what the VTX does now.
static constexpr hrt_abstime VTX_MENU_READBACK_TIMEOUT{3_s};

param_t
VtxParamStore::handle(osd::VtxChannelWriter::Param param)
{
	switch (param) {
	case osd::VtxChannelWriter::Param::BAND: return param_find("VTX_BAND");

	case osd::VtxChannelWriter::Param::CHANNEL: return param_find("VTX_CHANNEL");

	case osd::VtxChannelWriter::Param::FREQUENCY: return param_find("VTX_FREQUENCY");
	}

	return PARAM_INVALID;
}

bool
VtxParamStore::get(osd::VtxChannelWriter::Param param, int32_t *value)
{
	const param_t h = handle(param);
	return (h != PARAM_INVALID) && (param_get(h, value) == PX4_OK);
}

bool
VtxParamStore::set(osd::VtxChannelWriter::Param param, int32_t value)
{
	const param_t h = handle(param);
	return (h != PARAM_INVALID) && (param_set(h, &value) == PX4_OK);
}
#endif // CONFIG_OSD_ATXXXX_VTX_MENU

OSDatxxxx::OSDatxxxx(const I2CSPIDriverConfig &config) :
	SPI(config),
	ModuleParams(nullptr),
	I2CSPIDriver(config)
{
}

int
OSDatxxxx::init()
{
	/* do SPI init (and probe) first */
	int ret = SPI::init();

	if (ret != PX4_OK) {
		return ret;
	}

	ret = reset();

	if (ret != PX4_OK) {
		return ret;
	}

	ret = init_osd();

	if (ret != PX4_OK) {
		return ret;
	}

	clear_screen();

	if (ret == PX4_OK) {
		start();
	}

	return ret;
}

int
OSDatxxxx::start()
{
	ScheduleOnInterval(OSD_UPDATE_RATE, 10000);

	return PX4_OK;
}

int
OSDatxxxx::probe()
{
	uint8_t data = 0;
	int ret = PX4_OK;

	ret |= writeRegister(0x00, 0x01); //disable video output
	ret |= readRegister(0x00, &data, 1);

	if (ret != PX4_OK || data != 1) {
		DEVICE_DEBUG("probe failed (%i %i)", ret, data);
		return PX4_ERROR;
	}

	return PX4_OK;
}

int
OSDatxxxx::init_osd()
{
	int ret = PX4_OK;
	const bool pal = (_param_osd_atxxxx_cfg.get() == 2);
	const uint8_t data = pal ? OSD_PAL_TX_MODE : OSD_ZERO_BYTE;
	_num_rows = pal ? OSD_NUM_ROWS_PAL : OSD_NUM_ROWS_NTSC;

	ret |= writeRegister(0x00, data);
	ret |= writeRegister(0x04, OSD_ZERO_BYTE);

	enable_screen();

	return ret;
}

int
OSDatxxxx::readRegister(unsigned reg, uint8_t *data, unsigned count)
{
	uint8_t cmd[5] {}; // read up to 4 bytes

	cmd[0] = DIR_READ(reg);

	int ret = transfer(&cmd[0], &cmd[0], count + 1);

	if (ret != PX4_OK) {
		DEVICE_LOG("spi::transfer returned %d", ret);
		return ret;
	}

	memcpy(&data[0], &cmd[1], count);

	return ret;
}

int
OSDatxxxx::writeRegister(unsigned reg, uint8_t data)
{
	uint8_t cmd[2] {}; // write 1 byte

	cmd[0] = DIR_WRITE(reg);
	cmd[1] = data;

	int ret = transfer(&cmd[0], nullptr, 2);

	if (OK != ret) {
		DEVICE_LOG("spi::transfer returned %d", ret);
		return ret;
	}

	return ret;
}

int
OSDatxxxx::add_character_to_screen(char c, uint8_t pos_x, uint8_t pos_y)
{
	uint16_t position = (OSD_CHARS_PER_ROW * pos_y) + pos_x;

	int ret = writeRegister(0x05, position > 0xFF ? 0x01 : 0x00); //DMAH

	if (ret != 0) {
		return ret;
	}

	ret = writeRegister(0x06, static_cast<uint8_t>(position)); //DMAL

	if (ret != 0) {
		return ret;
	}

	ret = writeRegister(0x07, c);

	return ret;
}

void
OSDatxxxx::add_string_to_screen_centered(const char *str, uint8_t pos_y, int max_length)
{
	int len = strlen(str);

	if (len > max_length) {
		len = max_length;
	}

	int pos = (OSD_CHARS_PER_ROW - max_length) / 2;
	int before = (max_length - len) / 2;

	for (int i = 0; i < before; ++i) {
		add_character_to_screen(' ', pos++, pos_y);
	}

	for (int i = 0; i < len; ++i) {
		add_character_to_screen(str[i], pos++, pos_y);
	}

	while (pos < (OSD_CHARS_PER_ROW + max_length) / 2) {
		add_character_to_screen(' ', pos++, pos_y);
	}
}

void
OSDatxxxx::clear_line(uint8_t pos_x, uint8_t pos_y, int length)
{
	for (int i = 0; i < length; ++i) {
		add_character_to_screen(' ', pos_x + i, pos_y);
	}
}

void
OSDatxxxx::clear_screen()
{
	for (int i = 0; i < OSD_CHARS_PER_ROW; i++) {
		for (int j = 0; j < _num_rows; j++) {
			add_character_to_screen(' ', i, j);
		}
	}
}

int
OSDatxxxx::add_battery_info(uint8_t pos_x, uint8_t pos_y)
{
	char buf[10];
	int ret = PX4_OK;

	char batt_symbol = OSD_SYMBOL_BATT_EMPTY;

	if (_battery_remaining >= 0.875f) {
		batt_symbol = OSD_SYMBOL_BATT_FULL;

	} else if (_battery_remaining >= 0.625f) {
		batt_symbol = OSD_SYMBOL_BATT_5;

	} else if (_battery_remaining >= 0.375f) {
		batt_symbol = OSD_SYMBOL_BATT_4;

	} else if (_battery_remaining >= 0.25f) {
		batt_symbol = OSD_SYMBOL_BATT_3;

	} else if (_battery_remaining >= 0.125f) {
		batt_symbol = OSD_SYMBOL_BATT_2;

	} else if (_battery_remaining >= 0.f) {
		batt_symbol = OSD_SYMBOL_BATT_1;
	}

	snprintf(buf, sizeof(buf), "%c%5.2f", batt_symbol, (double)_battery_voltage_v);
	buf[sizeof(buf) - 1] = '\0';

	for (int i = 0; buf[i] != '\0'; i++) {
		ret |= add_character_to_screen(buf[i], pos_x + i, pos_y);
	}

	ret |= add_character_to_screen('V', pos_x + 5, pos_y);

	pos_y++;
	pos_x++;

	snprintf(buf, sizeof(buf), "%5d", (int)_battery_discharge_mah);
	buf[sizeof(buf) - 1] = '\0';

	for (int i = 0; buf[i] != '\0'; i++) {
		ret |= add_character_to_screen(buf[i], pos_x + i, pos_y);
	}

	ret |= add_character_to_screen(OSD_SYMBOL_MAH, pos_x + 5, pos_y);

	return ret;
}

int
OSDatxxxx::add_altitude(uint8_t pos_x, uint8_t pos_y)
{
	char buf[16];
	int ret = PX4_OK;

	snprintf(buf, sizeof(buf), "%c%5.2f%c", OSD_SYMBOL_ARROW_NORTH, (double)_local_position_z, OSD_SYMBOL_M);
	buf[sizeof(buf) - 1] = '\0';

	for (int i = 0; buf[i] != '\0'; i++) {
		ret |= add_character_to_screen(buf[i], pos_x + i, pos_y);
	}

	return ret;
}

int
OSDatxxxx::add_flighttime(float flight_time, uint8_t pos_x, uint8_t pos_y)
{
	char buf[10];
	int ret = PX4_OK;

	snprintf(buf, sizeof(buf), "%c%5.1f", OSD_SYMBOL_FLIGHT_TIME, (double)flight_time);
	buf[sizeof(buf) - 1] = '\0';

	for (int i = 0; buf[i] != '\0'; i++) {
		ret |= add_character_to_screen(buf[i], pos_x + i, pos_y);
	}

	return ret;
}

int
OSDatxxxx::enable_screen()
{
	uint8_t data = 0;
	int ret = PX4_OK;

	ret |= readRegister(0x00, &data, 1);
	ret |= writeRegister(0x00, data | 0x08);

	return ret;
}

int
OSDatxxxx::disable_screen()
{
	uint8_t data = 0;
	int ret = PX4_OK;

	ret |= readRegister(0x00, &data, 1);
	ret |= writeRegister(0x00, data & 0xF7);

	return ret;
}

int
OSDatxxxx::update_topics()
{
	/* update battery subscription */
	if (_battery_sub.updated()) {
		battery_status_s battery{};
		_battery_sub.copy(&battery);

		if (battery.connected) {
			_battery_voltage_v = battery.voltage_v;
			_battery_discharge_mah = battery.discharged_mah;
			_battery_remaining = battery.remaining;
			_battery_valid = true;

		} else {
			_battery_valid = false;
		}
	}

	/* update vehicle local position subscription */
	if (_local_position_sub.updated()) {
		vehicle_local_position_s local_position{};
		_local_position_sub.copy(&local_position);

		_local_position_valid = local_position.z_valid;

		if (_local_position_valid) {
			_local_position_z = -local_position.z;
		}
	}

	/* update vehicle status subscription */
	if (_vehicle_status_sub.updated()) {
		vehicle_status_s vehicle_status{};
		_vehicle_status_sub.copy(&vehicle_status);

		if (vehicle_status.arming_state == vehicle_status_s::ARMING_STATE_ARMED &&
		    _arming_state != vehicle_status_s::ARMING_STATE_ARMED) {
			// arming
			_arming_timestamp = hrt_absolute_time();

		} else if (vehicle_status.arming_state != vehicle_status_s::ARMING_STATE_ARMED &&
			   _arming_state == vehicle_status_s::ARMING_STATE_ARMED) {
			// disarming
		}

		_arming_state = vehicle_status.arming_state;
		_nav_state = vehicle_status.nav_state;

#if defined(CONFIG_OSD_ATXXXX_VTX_MENU)
		_vehicle_status_valid = true;
		_vehicle_status_timestamp = vehicle_status.timestamp;
#endif
	}

#if defined(CONFIG_OSD_ATXXXX_VTX_MENU)
	_manual_control_setpoint_sub.update(&_manual_control);

	if (_vtx_sub.update(&_vtx)) {
		_vtx_valid = true;
	}

#endif

	return PX4_OK;
}

const char *
OSDatxxxx::get_flight_mode(uint8_t nav_state)
{
	const char *flight_mode = "UNKNOWN";

	switch (nav_state) {
	case vehicle_status_s::NAVIGATION_STATE_MANUAL:
		flight_mode = "MANUAL";
		break;

	case vehicle_status_s::NAVIGATION_STATE_ALTCTL:
		flight_mode = "ALTITUDE";
		break;

	case vehicle_status_s::NAVIGATION_STATE_ALTITUDE_CRUISE:
		flight_mode = "CRUISE";
		break;

	case vehicle_status_s::NAVIGATION_STATE_MANUAL_PARKING:
		flight_mode = "MANUAL PARKING";
		break;

	case vehicle_status_s::NAVIGATION_STATE_POSCTL:
		flight_mode = "POSITION";
		break;

	case vehicle_status_s::NAVIGATION_STATE_AUTO_RTL:
		flight_mode = "RETURN";
		break;

	case vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION:
		flight_mode = "MISSION";
		break;

	case vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER:
	case vehicle_status_s::NAVIGATION_STATE_DESCEND:
	case vehicle_status_s::NAVIGATION_STATE_AUTO_TAKEOFF:
	case vehicle_status_s::NAVIGATION_STATE_AUTO_LAND:
	case vehicle_status_s::NAVIGATION_STATE_AUTO_FOLLOW_TARGET:
	case vehicle_status_s::NAVIGATION_STATE_AUTO_PRECLAND:
		flight_mode = "AUTO";
		break;

	case vehicle_status_s::NAVIGATION_STATE_ACRO:
		flight_mode = "ACRO";
		break;

	case vehicle_status_s::NAVIGATION_STATE_TERMINATION:
		flight_mode = "TERMINATE";
		break;

	case vehicle_status_s::NAVIGATION_STATE_OFFBOARD:
		flight_mode = "OFFBOARD";
		break;

	case vehicle_status_s::NAVIGATION_STATE_STAB:
		flight_mode = "STABILIZED";
		break;
	}

	return flight_mode;
}

int
OSDatxxxx::update_screen()
{
#if defined(CONFIG_OSD_ATXXXX_VTX_MENU)

	if (_vtx_menu.is_open()) {
		draw_vtx_menu();
		return PX4_OK;
	}

#endif

	int ret = PX4_OK;

	if (_battery_valid) {
		ret |= add_battery_info(1, 1);

	} else {
		clear_line(1, 1, 10);
		clear_line(1, 2, 10);
	}

	if (_local_position_valid) {
		ret |= add_altitude(1, 3);

	} else {
		clear_line(1, 3, 10);
	}

	// Placed relative to the bottom row, since NTSC shows 13 rows and PAL 16.
	const uint8_t flight_mode_row = _num_rows - 4;
	const uint8_t flight_time_row = _num_rows - 2;

	const char *flight_mode = "";

	if (_arming_state == vehicle_status_s::ARMING_STATE_ARMED) {
		float flight_time_sec = static_cast<float>((hrt_absolute_time() - _arming_timestamp) / (1e6f));
		ret |= add_flighttime(flight_time_sec, 1, flight_time_row);

	} else {
		flight_mode = get_flight_mode(_nav_state);
	}

	add_string_to_screen_centered(flight_mode, flight_mode_row, 10);

	return ret;
}

int
OSDatxxxx::reset()
{
	int ret = writeRegister(0x00, 0x02);
	usleep(100);

	return ret;
}

void
OSDatxxxx::RunImpl()
{
	if (should_exit()) {
		exit_and_cleanup();
		return;
	}

	update_topics();

#if defined(CONFIG_OSD_ATXXXX_VTX_MENU)
	update_vtx_menu();
#endif

	update_screen();
}

#if defined(CONFIG_OSD_ATXXXX_VTX_MENU)
osd::VtxMenu::VtxReport
OSDatxxxx::vtx_report() const
{
	osd::VtxMenu::VtxReport report{};
	report.valid = _vtx_valid;

	if (_vtx_valid) {
		// Without a link to the VTX the driver publishes the frequency it asked for, not a
		// readback. The topic is only published on change, so a driver that stopped leaves its
		// last report behind: the readback time tells whether it is still current.
		report.readback = (_vtx.protocol != vtx_s::PROTOCOL_NONE)
				  && (_vtx.readback_timestamp != 0)
				  && (hrt_elapsed_time(&_vtx.readback_timestamp) < VTX_MENU_READBACK_TIMEOUT);
		report.readback_time = _vtx.readback_timestamp;
		report.band = _vtx.band;
		report.channel = _vtx.channel;
		report.frequency = _vtx.frequency;
		report.frequency_state = static_cast<osd::VtxMenu::FrequencyState>(_vtx.frequency_state);
	}

	return report;
}

void
OSDatxxxx::update_vtx_menu()
{
	const hrt_abstime now = hrt_absolute_time();

	osd::VtxMenu::Sticks sticks{};
	sticks.roll = _manual_control.roll;
	sticks.pitch = _manual_control.pitch;
	sticks.yaw = _manual_control.yaw;
	sticks.throttle = _manual_control.throttle;
	sticks.valid = _manual_control.valid
		       && (_manual_control.timestamp != 0)
		       && (hrt_elapsed_time(&_manual_control.timestamp) < VTX_MENU_STICK_TIMEOUT)
		       && PX4_ISFINITE(sticks.roll) && PX4_ISFINITE(sticks.pitch)
		       && PX4_ISFINITE(sticks.yaw) && PX4_ISFINITE(sticks.throttle);

	// Unknown counts as armed: the menu must never open, or stay open, on a vehicle that might
	// be armed. A vehicle_status that stopped coming is unknown.
	const bool disarmed = _vehicle_status_valid
			      && (_vehicle_status_timestamp != 0)
			      && (hrt_elapsed_time(&_vehicle_status_timestamp) < VTX_MENU_STATUS_TIMEOUT)
			      && (_arming_state != vehicle_status_s::ARMING_STATE_ARMED);

	// An unfinished write is completed even after the menu closed
	switch (_vtx_writer.update(now, disarmed)) {
	case osd::VtxChannelWriter::Event::DONE:
		_vtx_menu.written(now);
		break;

	case osd::VtxChannelWriter::Event::FAILED:
		// the menu may be closed by now, so say it on the console as well
		PX4_WARN("VTX band/channel not written: %s", _vtx_writer.error());
		_vtx_menu.refuse(_vtx_writer.error());
		break;

	case osd::VtxChannelWriter::Event::NONE:
		break;
	}

	const bool was_open = _vtx_menu.is_open();

	switch (_vtx_menu.update(now, sticks, disarmed, vtx_report())) {
	case osd::VtxMenu::Event::OPEN:
		open_vtx_menu();
		break;

	case osd::VtxMenu::Event::APPLY:
		apply_vtx_menu();
		break;

	case osd::VtxMenu::Event::CLOSED:
	case osd::VtxMenu::Event::NONE:
		break;
	}

	// The menu and the flight screen share the display, each starts from a blank one
	if (!was_open && _vtx_menu.is_open()) {
		clear_screen();
		memset(_vtx_menu_shown, ' ', sizeof(_vtx_menu_shown));

	} else if (was_open && !_vtx_menu.is_open()) {
		// This happens on arming as well, so only what the menu drew is erased
		const uint8_t top = vtx_menu_top();

		for (uint8_t line = 0; line < osd::VtxMenu::LINE_COUNT; line++) {
			for (uint8_t i = 0; i < osd::VtxMenu::LINE_WIDTH; i++) {
				if (_vtx_menu_shown[line][i] != ' ') {
					add_character_to_screen(' ', 1 + i, top + line);
					_vtx_menu_shown[line][i] = ' ';
				}
			}
		}
	}
}

uint8_t
OSDatxxxx::vtx_menu_top() const
{
	// centred vertically, which also keeps every line on the shorter NTSC frame
	return (_num_rows > osd::VtxMenu::LINE_COUNT) ? (_num_rows - osd::VtxMenu::LINE_COUNT) / 2 : 0;
}

void
OSDatxxxx::open_vtx_menu()
{
	// Work on a copy, so the choices cannot change under the pilot while the menu is open
	osd::VtxMenu::Table &table = _vtx_menu.table();
	const vtx::Config &config = vtxtable();

	table.bands = static_cast<uint8_t>(math::min(config.bands(), static_cast<size_t>(osd::VtxMenu::MAX_BANDS)));
	table.channels = static_cast<uint8_t>(math::min(config.channels(), static_cast<size_t>(osd::VtxMenu::MAX_CHANNELS)));

	for (uint8_t band = 0; band < osd::VtxMenu::MAX_BANDS; band++) {
		table.letter[band] = config.band_letter(band);
		strncpy(table.name[band], config.band_name(band), osd::VtxMenu::BAND_NAME_LENGTH);
		table.name[band][osd::VtxMenu::BAND_NAME_LENGTH] = '\0';

		for (uint8_t channel = 0; channel < osd::VtxMenu::MAX_CHANNELS; channel++) {
			table.frequency[band][channel] = config.frequency(band, channel);
		}
	}

	int32_t band = -1;
	int32_t channel = -1;
	param_get(param_find("VTX_BAND"), &band);
	param_get(param_find("VTX_CHANNEL"), &channel);

	_vtx_menu.open(hrt_absolute_time(), band, channel);
}

void
OSDatxxxx::apply_vtx_menu()
{
	const param_t map_config_param = param_find("VTX_MAP_CONFIG");
	int32_t map_config = 0;

	if (map_config_param == PARAM_INVALID || param_get(map_config_param, &map_config) != PX4_OK) {
		_vtx_menu.refuse("NO VTX PARAMS");
		return;
	}

	// The AUX switch would override the selection, so it would not be what the VTX gets
	if (map_config > 2) {
		_vtx_menu.refuse("AUX SETS CHANNEL");
		return;
	}

	const uint8_t band = _vtx_menu.selected_band();
	const uint8_t channel = _vtx_menu.selected_channel();

	// the table could have been edited since the menu opened
	const uint16_t table_frequency = vtxtable().frequency(band, channel);

	if (table_frequency == 0 || table_frequency != _vtx_menu.selected_frequency()) {
		_vtx_menu.refuse("TABLE CHANGED");
		return;
	}

	const char *const reason = _vtx_writer.start(hrt_absolute_time(), band, channel, table_frequency);

	if (reason) {
		_vtx_menu.refuse(reason);
	}

	// otherwise update_vtx_menu() reports the outcome of the write to the menu
}

void
OSDatxxxx::draw_vtx_menu()
{
	const osd::VtxMenu::VtxReport report = vtx_report();
	char buf[osd::VtxMenu::LINE_WIDTH + 1];

	const uint8_t top = vtx_menu_top();

	for (uint8_t line = 0; line < osd::VtxMenu::LINE_COUNT; line++) {
		_vtx_menu.format_line(line, report, buf, sizeof(buf));

		// Most of the menu stays the same from one update to the next. Sending all of it again
		// each time would keep the SPI bus busy for most of the update period.
		for (uint8_t i = 0; i < osd::VtxMenu::LINE_WIDTH; i++) {
			if (buf[i] != _vtx_menu_shown[line][i]
			    && add_character_to_screen(buf[i], 1 + i, top + line) == PX4_OK) {
				_vtx_menu_shown[line][i] = buf[i];
			}
		}
	}
}
#endif // CONFIG_OSD_ATXXXX_VTX_MENU

void
OSDatxxxx::print_usage()
{
	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
OSD driver for the ATXXXX chip that is mounted on the OmnibusF4SD board for example.

It can be enabled with the OSD_ATXXXX_CFG parameter.
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("atxxxx", "driver");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_PARAMS_I2C_SPI_DRIVER(false, true);
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
}

int
atxxxx_main(int argc, char *argv[])
{
	using ThisDriver = OSDatxxxx;
	BusCLIArguments cli{false, true};
	cli.spi_mode = SPIDEV_MODE0;
	cli.default_spi_frequency = OSD_SPI_BUS_SPEED;

	const char *verb = cli.parseDefaultArguments(argc, argv);

	if (!verb) {
		ThisDriver::print_usage();
		return -1;
	}

	BusInstanceIterator iterator(MODULE_NAME, cli, DRV_OSD_DEVTYPE_ATXXXX);

	return ThisDriver::module_main(verb, cli, iterator);
}
