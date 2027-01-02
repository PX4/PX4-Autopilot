/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file calendar.cpp
 *
 * Dates: gmtime(), localtime(), mktime(), strftime() and the time zone.
 *
 * The functions of the runtimes differ from each other and from POSIX: gmtime() fails before 1970 and
 * after 3000, TZ is read with the rules of the United States only, and msvcrt.dll knows half of the
 * conversions of strftime(). These read TZ as POSIX describes it. Without TZ they use the zone of
 * Windows, with the rules that Windows has for each year.
 */

#include "thread.h"

#include <errno.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include <algorithm>

static char name_of_utc[] = "UTC";
char *tzname[2] = {name_of_utc, name_of_utc};
long timezone = 0;
int daylight = 0;

using namespace px4_posix;
using namespace px4_posix::threads;

namespace
{

constexpr int64_t DAY = 86400;

int64_t floor_divide(int64_t a, int64_t b) { return a / b - (a % b < 0); }
int64_t floor_modulo(int64_t a, int64_t b) { return a - floor_divide(a, b) * b; }

// The Gregorian calendar repeats after 400 years, which have 146097 days. In a year that begins in March
// the leap day is the last one

/** Days since 1970. The month counts from 0. */
int64_t days_from_date(int64_t year, int month, int64_t day)
{
	year -= month < 2;
	const int64_t era = floor_divide(year, 400);
	const int64_t year_of_era = year - era * 400;
	const int64_t day_of_year = (153 * ((month + 10) % 12) + 2) / 5 + day - 1;
	return era * 146097 + year_of_era * 365 + year_of_era / 4 - year_of_era / 100 + day_of_year - 719468;
}

int64_t year_of(int64_t days)
{
	const int64_t shifted = days + 719468;
	const int64_t era = floor_divide(shifted, 146097);
	const int64_t day_of_era = shifted - era * 146097;
	const int64_t year_of_era = (day_of_era - day_of_era / 1460 + day_of_era / 36524 - day_of_era / 146096) / 365;
	const int64_t year = era * 400 + year_of_era;
	return days < days_from_date(year + 1, 0, 1) ? year : year + 1;
}

/** Date and time for a number of seconds since 1970. Returns false if the year does not fit. */
bool break_down(int64_t seconds, struct tm &result)
{
	const int64_t days = floor_divide(seconds, DAY);
	const int rest = static_cast<int>(floor_modulo(seconds, DAY));
	const int64_t year = year_of(days);
	int month = 11;

	if (year - 1900 > INT_MAX || year - 1900 < INT_MIN) {
		return false;
	}

	while (days < days_from_date(year, month, 1)) {
		month--;
	}

	result = {};
	result.tm_year = static_cast<int>(year - 1900);
	result.tm_mon = month;
	result.tm_mday = static_cast<int>(days - days_from_date(year, month, 1)) + 1;
	result.tm_yday = static_cast<int>(days - days_from_date(year, 0, 1));
	result.tm_wday = static_cast<int>(floor_modulo(days + 4, 7)); // 1 January 1970 was a Thursday
	result.tm_hour = rest / 3600;
	result.tm_min = rest / 60 % 60;
	result.tm_sec = rest % 60;
	result.tm_zone = name_of_utc;
	return true;
}

/** The inverse. The fields may have any value. */
int64_t put_together(const struct tm &time)
{
	const int64_t year = 1900 + static_cast<int64_t>(time.tm_year) + floor_divide(time.tm_mon, 12);
	const int64_t days = days_from_date(year, static_cast<int>(floor_modulo(time.tm_mon, 12)), time.tm_mday);
	return days * DAY + static_cast<int64_t>(time.tm_hour) * 3600 + static_cast<int64_t>(time.tm_min) * 60 + time.tm_sec;
}

// Time zones

/** The day and time at which daylight saving time begins or ends. */
struct Change {
	char kind;       ///< 'M': weekday `day` of week `week` of `month`. 'J': 1 to 365 without 29 February. 'D': 0 to 365
	int month;
	int week;
	int day;
	int64_t seconds; ///< after midnight
};

struct Zone {
	bool of_windows;    ///< with other rules in other years, see zone_at()
	bool has_daylight;
	char names[2][128]; ///< without and with daylight saving time
	int64_t offsets[2]; ///< seconds east of Greenwich, without daylight saving time twice the same
	Change changes[2];  ///< begin and end of daylight saving time
};

/** Local time of a change in seconds since 1970. */
int64_t time_of_change(const Change &change, int64_t year)
{
	const int64_t new_year = days_from_date(year, 0, 1);
	int64_t day = new_year + change.day;

	if (change.kind == 'J') {
		const bool leap = days_from_date(year + 1, 0, 1) - new_year == 366;
		day -= !(leap && change.day >= 60);

	} else if (change.kind == 'M') {
		const int64_t first = days_from_date(year, change.month - 1, 1);
		const int64_t next_month = days_from_date(year + change.month / 12, change.month % 12, 1);
		day = first + floor_modulo(change.day - (first + 4), 7) + (change.week - 1) * 7;
		day -= day >= next_month ? 7 : 0; // week 5 means the last one
	}

	return day * DAY + change.seconds;
}

bool is_daylight_time(const Zone &zone, int64_t utc)
{
	if (!zone.has_daylight) {
		return false;
	}

	// Each change is given in the local time before it. In the south the year begins in summer
	const int64_t year = year_of(floor_divide(utc + zone.offsets[0], DAY));
	const int64_t begin = time_of_change(zone.changes[0], year) - zone.offsets[0];
	const int64_t end = time_of_change(zone.changes[1], year) - zone.offsets[1];
	return begin < end ? utc >= begin && utc < end : utc >= begin || utc < end;
}

/** Reads hours, minutes and seconds, such as -3:30, and moves on behind them. */
bool read_time(const char *&text, int64_t &seconds)
{
	const int64_t sign = *text == '-' ? -1 : 1;
	text += *text == '-' || *text == '+';
	seconds = 0;

	for (int unit = 3600; unit > 0; unit /= 60) {
		int number = 0;
		int length = 0;

		if (sscanf(text, "%3d%n", &number, &length) != 1 || number < 0) {
			return false;
		}

		text += length;
		seconds += sign * number * unit;

		if (*text != ':') {
			return true;
		}

		text++;
	}

	return false;
}

bool read_name(const char *&text, char *name, size_t size)
{
	const bool quoted = *text == '<';
	text += quoted;
	const size_t length = quoted ? strcspn(text, ">") : strcspn(text, "0123456789+-,");

	if (length < 3 || length >= size || (quoted && !text[length])) {
		return false;
	}

	memcpy(name, text, length);
	name[length] = 0;
	text += length + quoted;
	return true;
}

bool read_change(const char *&text, Change &change)
{
	int length = 0;
	change = {'M', 0, 0, 0, 2 * 3600};

	if (sscanf(text, ",M%2d.%1d.%1d%n", &change.month, &change.week, &change.day, &length) != 3) {
		change.kind = text[0] == ',' && text[1] == 'J' ? 'J' : 'D';

		if (sscanf(text, change.kind == 'J' ? ",J%3d%n" : ",%3d%n", &change.day, &length) != 1) {
			return false;
		}
	}

	if (change.day < 0 || change.day > (change.kind == 'M' ? 6 : 365)
	    || (change.kind == 'M' && (change.month < 1 || change.month > 12 || change.week < 1 || change.week > 5))) {
		return false;
	}

	text += length;
	return *text != '/' || read_time(++text, change.seconds);
}

/** Reads a value of TZ, such as CET-1CEST,M3.5.0,M10.5.0/3. */
bool read_zone(const char *text, Zone &zone)
{
	zone = {};
	int64_t west;

	if (!read_name(text, zone.names[0], sizeof(zone.names[0])) || !read_time(text, west)) {
		return false;
	}

	zone.offsets[0] = -west;
	zone.offsets[1] = -west;

	if (!*text) {
		strcpy(zone.names[1], zone.names[0]);
		return true;
	}

	zone.has_daylight = true;
	zone.offsets[1] += 3600;

	if (!read_name(text, zone.names[1], sizeof(zone.names[1]))) {
		return false;
	}

	if (*text && *text != ',') {
		if (!read_time(text, west)) {
			return false;
		}

		zone.offsets[1] = -west;
	}

	if (!*text) {
		text = ",M3.2.0,M11.1.0"; // POSIX leaves the choice, glibc and Windows take the rules of the United States
	}

	return read_change(text, zone.changes[0]) && read_change(text, zone.changes[1]) && !*text;
}

Change change_of(const SYSTEMTIME &date)
{
	const int64_t seconds = date.wHour * 3600 + date.wMinute * 60 + date.wSecond + (date.wMilliseconds > 0); // 23:59:59.999

	if (date.wYear) { // a fixed day, otherwise wDay is the number of the week
		const int64_t day = days_from_date(date.wYear, date.wMonth - 1, date.wDay) - days_from_date(date.wYear, 0, 1);
		return {'D', 0, 0, static_cast<int>(day), seconds};
	}

	return {'M', date.wMonth, date.wDay, date.wDayOfWeek, seconds};
}

/** `Rules` is TIME_ZONE_INFORMATION or DYNAMIC_TIME_ZONE_INFORMATION. */
template<typename Rules>
void read_rules(const Rules &rules, Zone &zone)
{
	zone.has_daylight = rules.DaylightDate.wMonth != 0 && rules.StandardDate.wMonth != 0;
	zone.offsets[0] = -(rules.Bias + rules.StandardBias) * 60LL;
	zone.offsets[1] = zone.has_daylight ? -(rules.Bias + rules.DaylightBias) * 60LL : zone.offsets[0];

	if (zone.has_daylight) {
		zone.changes[0] = change_of(rules.DaylightDate);
		zone.changes[1] = change_of(rules.StandardDate);
	}
}

void copy_name(const WCHAR *name, char (&copy)[128])
{
	if (!*name || !WideCharToMultiByte(CP_UTF8, 0, name, -1, copy, sizeof(copy), nullptr, nullptr)) {
		strcpy(copy, name_of_utc); // Wine on a computer without a zone
	}
}

void read_zone_of_windows(Zone &zone)
{
	DYNAMIC_TIME_ZONE_INFORMATION information;
	zone = {};
	zone.of_windows = true;

	if (GetDynamicTimeZoneInformation(&information) != TIME_ZONE_ID_INVALID) {
		read_rules(information, zone);
		copy_name(information.StandardName, zone.names[0]);
		copy_name(information.DaylightName, zone.names[1]);
	}
}

/** The zone of TZ or else of Windows. Also sets the variables of <time.h>. */
Zone current_zone()
{
	static SRWLOCK lock = SRWLOCK_INIT;
	static Zone zone;
	static char value[256]; // of TZ when `zone` was read
	static bool is_read = false;
	static char names[2][sizeof(zone.names[0])]; // other threads may read them at any time through tzname and tm_zone

	const char *text = getenv("TZ");
	const LockGuard guard(lock);

	if (!is_read || !text || strncmp(text, value, sizeof(value)) != 0) {
		is_read = text != nullptr; // the zone of Windows can change at any time

		if (!text) {
			read_zone_of_windows(zone);

		} else {
			snprintf(value, sizeof(value), "%s", text);

			if (!read_zone(text + (*text == ':'), zone)) { // empty, or a name of the tz database, which Windows does not have
				zone = {};
				strcpy(zone.names[0], name_of_utc);
				strcpy(zone.names[1], name_of_utc);
			}
		}

		for (int i : {0, 1}) {
			if (strcmp(names[i], zone.names[i]) != 0) {
				strcpy(names[i], zone.names[i]);
			}

			tzname[i] = names[i];
		}

		timezone = static_cast<long>(-zone.offsets[0]);
		daylight = zone.has_daylight;
	}

	return zone;
}

/** The zone with the rules for the year of a time, which may be local or not: the year changes in winter or in summer. */
Zone zone_at(int64_t seconds)
{
	Zone zone = current_zone();
	TIME_ZONE_INFORMATION rules;

	// Windows knows the years from 1601 to 30827. Others get the rules of the nearest one
	const int64_t year = std::min<int64_t>(std::max<int64_t>(year_of(floor_divide(seconds, DAY)), 1601), 30827);

	if (zone.of_windows && GetTimeZoneInformationForYear(static_cast<USHORT>(year), nullptr, &rules)) {
		read_rules(rules, zone);
	}

	return zone;
}

// Text

const char *const DAYS[] {"Sunday", "Monday", "Tuesday", "Wednesday", "Thursday", "Friday", "Saturday"};
const char *const MONTHS[] {"January", "February", "March", "April", "May", "June", "July", "August", "September", "October",
	"November", "December"
};

template<int count>
const char *name_of(const char *const(&names)[count], int index)
{
	return index >= 0 && index < count ? names[index] : "???";
}

/** The year that the week belongs to, and the number of the week in it. Week 1 has the first Thursday. */
int64_t year_of_week(const struct tm &time, int &week)
{
	const int64_t new_year = days_from_date(1900 + static_cast<int64_t>(time.tm_year), 0, 1);
	const int64_t thursday = new_year + time.tm_yday - floor_modulo(time.tm_wday + 6, 7) + 3;
	const int64_t year = year_of(thursday);
	week = static_cast<int>((thursday - days_from_date(year, 0, 1)) / 7) + 1;
	return year;
}

int64_t last_two_digits(int64_t year) { return (year < 0 ? -year : year) % 100; }

/** What strftime() writes. */
class Text
{
public:
	Text(char *buffer, size_t size) : _position(buffer), _left(size) {}

	void add(const char *text, size_t length)
	{
		_fits = _fits && length < _left;

		if (_fits) {
			memcpy(_position, text, length);
			_position += length;
			_left -= length;
		}
	}

	void add(const char *text) { add(text, strlen(text)); }

	void add_number(const char *format, int64_t number)
	{
		char text[32];
		snprintf(text, sizeof(text), format, static_cast<long long>(number));
		add(text);
	}

	/** A year or a century. With the flag '+' it gets a sign if it has more than `usual` characters. */
	void add_year(int64_t number, char flag, int width, int usual)
	{
		char digits[32];
		const int length = snprintf(digits, sizeof(digits), "%lld", static_cast<long long>(number < 0 ? -number : number));
		const char *sign = number < 0 ? "-" : flag == '+' && std::max(length, width) > usual ? "+" : "";
		add(sign);

		for (int i = length + static_cast<int>(strlen(sign)); i < width; i++) {
			add("0");
		}

		add(digits);
	}

	/** Ends the text and returns its length. Returns 0 with ERANGE if it did not fit. */
	size_t end(const char *buffer)
	{
		if (!_fits || _left == 0) {
			errno = ERANGE;
			return 0;
		}

		*_position = 0;
		return static_cast<size_t>(_position - buffer);
	}

private:
	char *_position;
	size_t _left;
	bool _fits{true};
};

void format_time(Text &text, const char *format, const struct tm &time)
{
	const int64_t year = 1900 + static_cast<int64_t>(time.tm_year);

	for (; *format; format++) {
		if (*format != '%') {
			text.add(format, 1);
			continue;
		}

		format++;
		const char flag = *format == '0' || *format == '+' ? *format++ : 0;
		int width = 0;

		while (*format >= '0' && *format <= '9') {
			width = std::min(width * 10 + *format++ - '0', 1000);
		}

		format += *format == 'E' || *format == 'O'; // other forms of the locale, which the POSIX locale does not have
		int week;

		switch (*format) {
		case 'a': text.add(name_of(DAYS, time.tm_wday), 3); break;

		case 'A': text.add(name_of(DAYS, time.tm_wday)); break;

		case 'b':
		case 'h': text.add(name_of(MONTHS, time.tm_mon), 3); break;

		case 'B': text.add(name_of(MONTHS, time.tm_mon)); break;

		case 'c': format_time(text, "%a %b %e %H:%M:%S %Y", time); break;

		case 'C': text.add_year(year / 100, flag, std::max(width, 2), 2); break;

		case 'd': text.add_number("%02lld", time.tm_mday); break;

		case 'D':
		case 'x': format_time(text, "%m/%d/%y", time); break;

		case 'e': text.add_number("%2lld", time.tm_mday); break;

		case 'F':
			text.add_year(year, flag, width - 6, 4);
			format_time(text, "-%m-%d", time);
			break;

		case 'g': text.add_number("%02lld", last_two_digits(year_of_week(time, week))); break;

		case 'G': text.add_year(year_of_week(time, week), flag, width, 4); break;

		case 'H': text.add_number("%02lld", time.tm_hour); break;

		case 'I': text.add_number("%02lld", floor_modulo(time.tm_hour + 11, 12) + 1); break;

		case 'j': text.add_number("%03lld", time.tm_yday + 1); break;

		case 'm': text.add_number("%02lld", time.tm_mon + 1); break;

		case 'M': text.add_number("%02lld", time.tm_min); break;

		case 'n': text.add("\n"); break;

		case 'p': text.add(time.tm_hour < 12 ? "AM" : "PM"); break;

		case 'r': format_time(text, "%I:%M:%S %p", time); break;

		case 'R': format_time(text, "%H:%M", time); break;

		case 's': {
				struct tm copy = time;
				text.add_number("%lld", px4_posix_mktime(&copy));
				break;
			}

		case 'S': text.add_number("%02lld", time.tm_sec); break;

		case 't': text.add("\t"); break;

		case 'T':
		case 'X': format_time(text, "%H:%M:%S", time); break;

		case 'u': text.add_number("%lld", floor_modulo(time.tm_wday + 6, 7) + 1); break;

		case 'U': text.add_number("%02lld", (time.tm_yday + 7 - time.tm_wday) / 7); break;

		case 'V':
			year_of_week(time, week);
			text.add_number("%02lld", week);
			break;

		case 'w': text.add_number("%lld", time.tm_wday); break;

		case 'W': text.add_number("%02lld", (time.tm_yday + 7 - floor_modulo(time.tm_wday + 6, 7)) / 7); break;

		case 'y': text.add_number("%02lld", last_two_digits(year)); break;

		case 'Y': text.add_year(year, flag, width, 4); break;

		case 'z':
			if (time.tm_isdst >= 0) {
				const int64_t minutes = (time.tm_gmtoff < 0 ? -time.tm_gmtoff : time.tm_gmtoff) / 60;
				text.add(time.tm_gmtoff < 0 ? "-" : "+");
				text.add_number("%04lld", minutes / 60 * 100 + minutes % 60);
			}

			break;

		case 'Z':
			if (time.tm_isdst >= 0 && time.tm_zone) {
				text.add(time.tm_zone);
			}

			break;

		case '%': text.add("%"); break;

		case 0: return;

		default: break; // undefined in POSIX: nothing is written
		}
	}
}

} // namespace

// The functions of <time.h>. Those that return a pointer share one result, as POSIX allows

static struct tm shared_result;

struct tm *px4_posix_gmtime_r(const time_t *time, struct tm *result)
{
	if (!break_down(*time, *result)) {
		errno = EOVERFLOW;
		return nullptr;
	}

	return result;
}

struct tm *px4_posix_localtime_r(const time_t *time, struct tm *result)
{
	const Zone zone = zone_at(*time);
	const bool is_daylight = is_daylight_time(zone, *time);

	if (!break_down(*time + zone.offsets[is_daylight], *result)) {
		errno = EOVERFLOW;
		return nullptr;
	}

	result->tm_isdst = is_daylight;
	result->tm_gmtoff = static_cast<long>(zone.offsets[is_daylight]);
	result->tm_zone = tzname[is_daylight];
	return result;
}

struct tm *px4_posix_gmtime(const time_t *time) { return px4_posix_gmtime_r(time, &shared_result); }

struct tm *px4_posix_localtime(const time_t *time) { return px4_posix_localtime_r(time, &shared_result); }

time_t timegm(struct tm *time)
{
	const time_t result = put_together(*time);

	if (!break_down(result, *time)) {
		errno = EOVERFLOW;
		return -1;
	}

	return result;
}

time_t px4_posix_mktime(struct tm *time)
{
	const int64_t local = put_together(*time);
	const Zone zone = zone_at(local);
	int64_t result = local - zone.offsets[time->tm_isdst > 0]; // as the caller says

	if (time->tm_isdst < 0 && is_daylight_time(zone, result)) {
		// In the last hour of daylight saving time both are right, and in the hour that is left out in spring none is
		const int64_t daylight_result = local - zone.offsets[1];
		result = is_daylight_time(zone, daylight_result) ? daylight_result : result;
	}

	return px4_posix_localtime_r(&result, time) ? result : -1;
}

void px4_posix_tzset(void) { current_zone(); }

size_t px4_posix_strftime(char *buffer, size_t size, const char *format, const struct tm *time)
{
	Text text(buffer, size);
	format_time(text, format, *time);
	return text.end(buffer);
}

char *px4_posix_asctime(const struct tm *time)
{
	static char text[64];
	snprintf(text, sizeof(text), "%.3s %.3s%3d %.2d:%.2d:%.2d %d\n", name_of(DAYS, time->tm_wday), name_of(MONTHS, time->tm_mon),
		 time->tm_mday, time->tm_hour, time->tm_min, time->tm_sec, 1900 + time->tm_year);
	return text;
}

char *px4_posix_ctime(const time_t *time)
{
	const struct tm *local = px4_posix_localtime(time);
	return local ? px4_posix_asctime(local) : nullptr;
}
