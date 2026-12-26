/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file scan.cpp
 *
 * The scanf() family. The functions of the C runtime can only read its own streams, and none of them
 * knows the "m" of POSIX, which allocates the memory for a text.
 */

#include "stream.h"
#include "path.h"

#include <ctype.h>
#include <limits.h>
#include <stdlib.h>
#include <string.h>

#include <algorithm>
#include <string>
#include <vector>

namespace px4_posix
{

namespace
{

/** The length modifiers of the standard, by the size of an integer. */
enum class Length { none, one, two, four, eight, long_double, wide };

class Scanner
{
public:
	explicit Scanner(Source &source) : _source(source) {}

	int run(const char *format, va_list arguments);

private:
	struct Conversion {
		size_t argument{0}; ///< counted from 1, if the format numbers its arguments: "%2$d"
		bool is_suppressed{false};
		bool allocates{false};
		size_t width{SIZE_MAX};
		Length length{Length::none};
		char kind{'\0'};
		bool set[UCHAR_MAX + 1] {}; ///< for %[
	};

	/** Reads what follows a "%". Returns the last character of it. */
	const char *parse(const char *format, Conversion &conversion);

	int get()
	{
		const int character = _source.get();
		_consumed += character != EOF;
		return character;
	}

	void unget(int character)
	{
		if (character != EOF) {
			_source.unget(character);
			_consumed--;
		}
	}

	/** The next character, which stays in the source. */
	int peek()
	{
		const int character = get();
		unget(character);
		return character;
	}

	void skip_space()
	{
		int character;

		while (isspace(character = get())) {}

		unget(character);
	}

	/** Moves one character from the source to the text if it is one of those and the width allows it. */
	bool take(const char *characters)
	{
		const int character = _text.size() < _width ? get() : EOF;

		if (character == EOF || character == '\0' || strchr(characters, tolower(character)) == nullptr) {
			unget(character);
			return false;
		}

		_text += static_cast<char>(character);
		return true;
	}

	bool take_all(const char *characters)
	{
		const size_t before = _text.size();

		while (take(characters)) {}

		return _text.size() > before;
	}

	bool take_word(const char *word)
	{
		for (; *word != '\0'; word++) {
			const char character[] {*word, '\0'};

			if (!take(character)) {
				return false;
			}
		}

		return true;
	}

	bool take_integer(int &base);
	bool take_number();
	bool take_text(const Conversion &conversion);

	static void store_integer(void *where, Length length, long long value);
	bool store_text(const Conversion &conversion, void *where);

	Source &_source;
	int _consumed{0};
	size_t _width{0};
	std::string _text; ///< the characters of the present conversion
};

const char *Scanner::parse(const char *format, Conversion &conversion)
{
	char *end;
	conversion.argument = strtoul(format, &end, 10);

	if (*end == '$') {
		format = end + 1;

	} else {
		conversion.argument = 0;
	}

	if (*format == '*') {
		conversion.is_suppressed = true;
		format++;
	}

	if (isdigit(static_cast<unsigned char>(*format))) {
		conversion.width = strtoul(format, &end, 10);
		format = end;
	}

	if (*format == 'm') {
		conversion.allocates = true;
		format++;
	}

	const bool is_double = format[0] != '\0' && format[0] == format[1];

	switch (*format) {
	case 'h': conversion.length = is_double ? Length::one : Length::two; break;

	case 'l': conversion.length = is_double ? Length::eight : Length::wide; break; // 4 bytes for an integer

	case 'j': conversion.length = Length::eight; break;

	case 't':
	case 'z': conversion.length = sizeof(size_t) == 8 ? Length::eight : Length::four; break;

	case 'L': conversion.length = Length::long_double; break;

	default: format--; break;
	}

	format += conversion.length == Length::one || (conversion.length == Length::eight && is_double) ? 2 : 1;
	conversion.kind = *format;

	if (conversion.kind == 'C' || conversion.kind == 'S') { // short for %lc and %ls
		conversion.kind = static_cast<char>(tolower(conversion.kind));
		conversion.length = Length::wide;
	}

	if (conversion.kind != '[') {
		return format;
	}

	const bool is_inverted = *++format == '^';
	format += is_inverted;
	std::fill_n(conversion.set, sizeof(conversion.set), is_inverted);

	for (const char *const first = format; *format != '\0' && (*format != ']' || format == first); format++) {
		const unsigned char from = static_cast<unsigned char>(*format);
		unsigned char to = from;

		if (format[1] == '-' && format[2] != ']' && format[2] != '\0') {
			format += 2;
			to = static_cast<unsigned char>(*format);
		}

		std::fill(conversion.set + from, conversion.set + std::max(from, to) + 1, !is_inverted);
	}

	return format;
}

/** @param base 0 stands for the rules of a constant in C. Becomes the one that the text has */
bool Scanner::take_integer(int &base)
{
	take("+-");
	const bool has_zero = take("0");

	if (has_zero && (base == 0 || base == 16) && take("x")) {
		base = 16;
		return take_all("0123456789abcdef"); // "0x" alone is no number, but it is gone
	}

	if (base == 0) {
		base = has_zero ? 8 : 10;
	}

	return take_all(base == 8 ? "01234567" : base == 10 ? "0123456789" : "0123456789abcdef") || has_zero;
}

bool Scanner::take_number()
{
	take("+-");

	if (take("i")) {
		return take_word("nf") && (!take("i") || take_word("nity"));
	}

	if (take("n")) {
		return take_word("an") && (!take("(") || ((take_all("0123456789abcdefghijklmnopqrstuvwxyz_"), true) && take(")")));
	}

	const bool has_zero = take("0");
	const bool is_hexadecimal = has_zero && take("x");
	const char *const digits = is_hexadecimal ? "0123456789abcdef" : "0123456789";
	bool has_digits = take_all(digits) || (has_zero && !is_hexadecimal);

	if (take(".")) {
		has_digits = take_all(digits) || has_digits;
	}

	if (has_digits && take(is_hexadecimal ? "p" : "e")) {
		take("+-");
		return take_all("0123456789"); // "1e" is no number, and the standard does not give back the "e"
	}

	return has_digits;
}

bool Scanner::take_text(const Conversion &conversion)
{
	if (conversion.kind == 'c' && _width == SIZE_MAX) {
		_width = 1;
	}

	int character = EOF;

	while (_text.size() < _width && (character = get()) != EOF
	       && (conversion.kind == 'c' || (conversion.kind == 's' ? !isspace(character) : conversion.set[character]))) {
		_text += static_cast<char>(character);
		character = EOF;
	}

	unget(character);
	return conversion.kind == 'c' ? _text.size() == _width : !_text.empty();
}

void Scanner::store_integer(void *where, Length length, long long value)
{
	switch (length) {
	case Length::one: *static_cast<signed char *>(where) = static_cast<signed char>(value); break;

	case Length::two: *static_cast<short *>(where) = static_cast<short>(value); break;

	case Length::eight: *static_cast<long long *>(where) = value; break;

	default: *static_cast<int *>(where) = static_cast<int>(value); break; // long is as large on Windows
	}
}

bool Scanner::store_text(const Conversion &conversion, void *where)
{
	const bool has_end = conversion.kind != 'c';
	const void *data = _text.c_str();
	size_t size = _text.size() + has_end;
	std::wstring wide;

	if (conversion.length == Length::wide) {
		if (!to_wide(_text.c_str(), wide)) {
			return false; // with errno EILSEQ
		}

		data = wide.c_str();
		size = (wide.size() + has_end) * sizeof(wchar_t);
	}

	if (conversion.allocates) {
		void *const memory = malloc(size);
		*static_cast<void **>(where) = memory;
		where = memory;
	}

	if (where == nullptr) {
		return false;
	}

	memcpy(where, data, size);
	return true;
}

int Scanner::run(const char *format, va_list arguments)
{
	int stored = 0;
	bool is_first = true;
	std::vector<void *> places; // the arguments, which are all pointers
	size_t unnumbered = 0;
	const auto place_of = [&](const Conversion & conversion) {
		const size_t argument = conversion.argument > 0 ? conversion.argument : ++unnumbered;

		while (places.size() < argument) { places.push_back(va_arg(arguments, void *)); }

		return places[argument - 1];
	};

	for (; *format != '\0'; format++) {
		if (isspace(static_cast<unsigned char>(*format))) {
			skip_space();
			continue;
		}

		Conversion conversion;

		if (*format != '%') {
			conversion.kind = '%'; // a character that has to be there

		} else {
			format = parse(format + 1, conversion);
		}

		if (conversion.kind == 'n') {
			if (!conversion.is_suppressed) {
				store_integer(place_of(conversion), conversion.length, _consumed);
			}

			continue;
		}

		if (strchr("c[", conversion.kind) == nullptr && *format != '\0' && (conversion.kind != '%' || format[0] == '%')) {
			skip_space();
		}

		if (peek() == EOF) {
			return is_first ? EOF : stored;
		}

		_width = std::max<size_t>(conversion.width, 1);
		_text.clear();
		int base = 10;
		bool is_match = false;

		switch (conversion.kind) {
		case '%':
			is_match = peek() == static_cast<unsigned char>(*format);

			if (is_match) {
				get();
			}

			break;

		case 'c':
		case 's':
		case '[':
			is_match = take_text(conversion);
			break;

		case 'a':
		case 'e':
		case 'f':
		case 'g':
		case 'A':
		case 'E':
		case 'F':
		case 'G':
			base = 0;
			is_match = take_number();
			break;

		case 'i':
		case 'o':
		case 'p':
		case 'x':
		case 'X':
			base = conversion.kind == 'i' ? 0 : conversion.kind == 'o' ? 8 : 16;
			is_match = take_integer(base);
			break;

		case 'd':
		case 'u':
			is_match = take_integer(base);
			break;

		default: // no conversion of the standard
			break;
		}

		if (!is_match) {
			return stored;
		}

		if (conversion.kind == '%') {
			continue;
		}

		is_first = false;

		if (conversion.is_suppressed) {
			continue;
		}

		void *const where = place_of(conversion);

		if (strchr("cs[", conversion.kind) != nullptr) {
			if (!store_text(conversion, where)) {
				return stored > 0 ? stored : EOF;
			}

		} else if (strchr("aefg", tolower(conversion.kind)) != nullptr) {
			if (conversion.length == Length::long_double) {
				*static_cast<long double *>(where) = strtold(_text.c_str(), nullptr);

			} else if (conversion.length == Length::wide) {
				*static_cast<double *>(where) = strtod(_text.c_str(), nullptr);

			} else {
				*static_cast<float *>(where) = strtof(_text.c_str(), nullptr);
			}

		} else if (conversion.kind == 'p') {
			*static_cast<void **>(where) = reinterpret_cast<void *>(static_cast<uintptr_t>(strtoull(_text.c_str(), nullptr, base)));

		} else if (conversion.kind == 'd' || conversion.kind == 'i') {
			store_integer(where, conversion.length, strtoll(_text.c_str(), nullptr, base));

		} else {
			store_integer(where, conversion.length, static_cast<long long>(strtoull(_text.c_str(), nullptr, base)));
		}

		stored++;
	}

	return stored;
}

} // namespace

int scan(Source &source, const char *format, va_list arguments) { return Scanner(source).run(format, arguments); }

} // namespace px4_posix

int px4_posix_vsscanf(const char *text, const char *format, va_list arguments)
{
	class TextSource : public px4_posix::Source
	{
	public:
		explicit TextSource(const char *text) : _next(text) {}

		int get() override { return *_next != '\0' ? static_cast<unsigned char>(*_next++) : EOF; }
		void unget(int) override { _next--; }

	private:
		const char *_next;
	};

	TextSource source(text);
	return px4_posix::scan(source, format, arguments);
}
