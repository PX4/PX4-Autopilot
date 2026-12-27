/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file format.cpp
 *
 * The formats of the printf() family.
 *
 * The C runtime does the work. It only does not know arguments with a number, as in "%2$s %1$d". Such
 * a format is taken apart here, and the runtime gets one conversion at a time.
 */

#define PX4_POSIX_RUNTIME_STDIO // for the functions behind vsnprintf(), which other files find under the names of this file

#include <ctype.h>
#include <limits.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <algorithm>
#include <string>
#include <vector>

namespace
{

/** How an argument is passed to a function with dots. */
enum class Type { nothing, integer, long_integer, real, long_real, pointer };

union Value {
	int integer;
	long long long_integer;
	double real;
	long double long_real;
	void *pointer;
};

/** A width or a precision, which is a number or an argument. */
struct Size {
	std::string text;
	size_t argument{0}; ///< counted from 1
};

/** What stands between a "%" and the end of the conversion. */
struct Conversion {
	size_t argument{0};
	std::string flags;
	Size width;
	Size precision; ///< the text begins with the dot
	std::string length;
	char kind{'\0'};

	Type type() const
	{
		if (strchr("cdiouxX", kind) != nullptr) {
			// long is as large as int on Windows
			const bool is_long = length == "ll" || length == "j" || (sizeof(size_t) == 8 && (length == "z" || length == "t"));
			return is_long ? Type::long_integer : Type::integer;
		}

		return strchr("aAeEfFgG", kind) != nullptr ? (length == "L" ? Type::long_real : Type::real) : Type::pointer;
	}
};

/** Takes "12$" from the format. 0 if there is none. */
size_t take_argument(const char *&format)
{
	const size_t digits = strspn(format, "0123456789");

	if (digits == 0 || format[digits] != '$') {
		return 0;
	}

	const size_t argument = strtoul(format, nullptr, 10);
	format += digits + 1;
	return argument;
}

/** Takes a width, or a precision, which begins with the dot. */
Size take_size(const char *&format, bool is_precision)
{
	Size size;

	if (is_precision != (*format == '.')) {
		return size;
	}

	if (is_precision) {
		size.text = *format++;
	}

	if (*format == '*') {
		size.argument = take_argument(++format);

	} else {
		const size_t digits = strspn(format, "0123456789");
		size.text.append(format, digits);
		format += digits;
	}

	return size;
}

/** @param format behind the "%". Moves behind the conversion */
Conversion take_conversion(const char *&format)
{
	Conversion conversion;
	conversion.argument = take_argument(format);
	const size_t flags = strspn(format, "-+ #0'");
	conversion.flags.assign(format, flags);
	format += flags;
	conversion.width = take_size(format, false);
	conversion.precision = take_size(format, true);
	const size_t length = strspn(format, "hljztL");
	conversion.length.assign(format, length);
	format += length;
	conversion.kind = *format;
	format += *format != '\0';
	return conversion;
}

bool has_numbers(const char *format)
{
	while ((format = strchr(format, '%')) != nullptr) {
		format++;

		if (*format != '%') {
			return take_argument(format) != 0; // the standard does not allow to mix the two ways
		}

		format++;
	}

	return false;
}

/** Fetches the arguments in the order in which they have been passed. */
std::vector<Value> fetch(const char *format, va_list arguments)
{
	std::vector<Type> types;
	const auto use = [&](size_t argument, Type type) {
		types.resize(std::max(types.size(), argument), Type::nothing);

		if (argument > 0) {
			types[argument - 1] = type;
		}
	};

	while ((format = strchr(format, '%')) != nullptr) {
		const Conversion conversion = take_conversion(++format);
		use(conversion.width.argument, Type::integer);
		use(conversion.precision.argument, Type::integer);
		use(conversion.argument, conversion.type());
	}

	std::vector<Value> values(types.size());

	for (size_t i = 0; i < types.size(); i++) {
		switch (types[i]) {
		case Type::long_integer: values[i].long_integer = va_arg(arguments, long long); break;

		case Type::real: values[i].real = va_arg(arguments, double); break;

		case Type::long_real: values[i].long_real = va_arg(arguments, long double); break;

		case Type::pointer: values[i].pointer = va_arg(arguments, void *); break;

		default: values[i].integer = va_arg(arguments, int); break;
		}
	}

	return values;
}

/** vsnprintf() of the runtime. Its name cannot be used: that is an inline function which leads to px4_posix_vsnprintf(). */
int runtime_vsnprintf(char *text, size_t size, const char *format, va_list arguments)
{
#ifdef _MSC_VER
	return __stdio_common_vsprintf(_CRT_INTERNAL_LOCAL_PRINTF_OPTIONS | _CRT_INTERNAL_PRINTF_STANDARD_SNPRINTF_BEHAVIOR, text, size, format,
				       nullptr, arguments);
#else
	return __mingw_vsnprintf(text, size, format, arguments);
#endif
}

int print(char *text, size_t size, const char *format, ...)
{
	va_list arguments;
	va_start(arguments, format);
	const int length = runtime_vsnprintf(text, size, format, arguments);
	va_end(arguments);
	return length;
}

/** The text of one conversion. */
std::string convert(const Conversion &conversion, const std::vector<Value> &values)
{
	if (conversion.argument == 0) {
		return ""; // the standard does not allow to mix conversions with and without a number
	}

	const auto size_text = [&](const Size & size) {
		return size.argument > 0 ? size.text + std::to_string(values[size.argument - 1].integer) : size.text;
	};
	const std::string width = size_text(conversion.width);
	std::string precision = size_text(conversion.precision);

	if (precision.compare(0, 2, ".-") == 0) {
		precision.clear(); // a negative one counts as none
	}

	const std::string format = '%' + conversion.flags + width + precision + conversion.length + conversion.kind;
	const Value &value = values[conversion.argument - 1];
	const auto call = [&](char *text, size_t size) {
		switch (conversion.type()) {
		case Type::long_integer: return print(text, size, format.c_str(), value.long_integer);

		case Type::real: return print(text, size, format.c_str(), value.real);

		case Type::long_real: return print(text, size, format.c_str(), value.long_real);

		case Type::pointer: return print(text, size, format.c_str(), value.pointer);

		default: return print(text, size, format.c_str(), value.integer);
		}
	};
	std::string text(static_cast<size_t>(std::max(call(nullptr, 0), 0)) + 1, '\0');
	call(&text[0], text.size());
	text.pop_back();
	return text;
}

/** vsnprintf() for a format that has numbers. */
int print_by_number(char *text, size_t size, const char *format, va_list arguments)
{
	const std::vector<Value> values = fetch(format, arguments);
	std::string result;

	while (*format != '\0') {
		const size_t ordinary = strcspn(format, "%");
		result.append(format, ordinary);
		format += ordinary;

		if (*format == '\0') {
			break;
		}

		const Conversion conversion = take_conversion(++format);

		if (conversion.kind == 'n' && conversion.argument > 0) {
			*static_cast<int *>(values[conversion.argument - 1].pointer) = static_cast<int>(result.size());

		} else {
			result += conversion.kind == '%' ? "%" : convert(conversion, values);
		}
	}

	if (size > 0) {
		const size_t length = std::min(result.size(), size - 1);
		memcpy(text, result.data(), length);
		text[length] = '\0';
	}

	return static_cast<int>(result.size());
}

} // namespace

extern "C" int px4_posix_vsnprintf(char *text, size_t size, const char *format, va_list arguments)
{
	return has_numbers(format) ? print_by_number(text, size, format, arguments) : runtime_vsnprintf(text, size, format, arguments);
}

extern "C" int px4_posix_snprintf(char *text, size_t size, const char *format, ...)
{
	va_list arguments;
	va_start(arguments, format);
	const int length = px4_posix_vsnprintf(text, size, format, arguments);
	va_end(arguments);
	return length;
}

#ifdef _MSC_VER

// What all functions of Microsoft's <stdio.h> call that write to memory
extern "C" int px4_posix_common_vsprintf(unsigned long long options, char *text, size_t size, const char *format, _locale_t locale,
		va_list arguments)
{
	return has_numbers(format) ? print_by_number(text, size, format, arguments)
	       : __stdio_common_vsprintf(options, text, size, format, locale, arguments);
}

// The header declares it as a function of a DLL, and the compiler finds those through a pointer with this name
extern "C" decltype(&px4_posix_common_vsprintf) const __imp_px4_posix_common_vsprintf;
decltype(&px4_posix_common_vsprintf) const __imp_px4_posix_common_vsprintf = px4_posix_common_vsprintf;

#endif
