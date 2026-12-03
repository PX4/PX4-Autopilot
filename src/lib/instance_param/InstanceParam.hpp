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

#include <cstdint>

#include <lib/parameters/param.h>
#include <px4_platform_common/log.h>
#include <px4_platform_common/param.h>

namespace instance_param
{

/** Parameter store type matching the C++ value type. */
template <typename T> constexpr param_type_t paramTypeOf();
template <> constexpr param_type_t paramTypeOf<int32_t>() { return PARAM_TYPE_INT32; }
template <> constexpr param_type_t paramTypeOf<float>() { return PARAM_TYPE_FLOAT; }

/** Instance placeholder, matching the "${i}" convention used in module.yaml. */
static constexpr char PLACEHOLDER[] = "${i}";
static constexpr int PLACEHOLDER_LEN = sizeof(PLACEHOLDER) - 1;

/** Longest parameter name the parameter generator accepts. */
static constexpr int NAME_MAX_LEN = 16;

constexpr bool isPlaceholder(const char *str)
{
	for (int k = 0; k < PLACEHOLDER_LEN; k++) {
		if (str[k] != PLACEHOLDER[k]) {
			return false;
		}
	}

	return true;
}

constexpr bool hasPlaceholder(const char *name_template)
{
	for (; *name_template != '\0'; name_template++) {
		if (isPlaceholder(name_template)) {
			return true;
		}
	}

	return false;
}

/**
 * Write @p name_template with every "${i}" replaced by @p instance into @p name.
 * @return false if @p instance is negative or the result is longer than any parameter name.
 */
constexpr bool instanceName(const char *name_template, int instance, char (&name)[NAME_MAX_LEN + 1])
{
	if (instance < 0) {
		return false;
	}

	char digits[10] {};  // least significant first
	int num_digits = 0;

	do {
		digits[num_digits++] = static_cast<char>('0' + instance % 10);
		instance /= 10;
	} while (instance > 0);

	int len = 0;

	while (*name_template != '\0') {
		if (isPlaceholder(name_template)) {
			for (int k = num_digits - 1; k >= 0; k--) {
				if (len == NAME_MAX_LEN) {
					return false;
				}

				name[len++] = digits[k];
			}

			name_template += PLACEHOLDER_LEN;

		} else {
			if (len == NAME_MAX_LEN) {
				return false;
			}

			name[len++] = *name_template++;
		}
	}

	name[len] = '\0';
	return true;
}

/** strcmp(), usable in constant expressions. */
constexpr int compareNames(const char *a, const char *b)
{
	while (*a != '\0' && *a == *b) {
		a++;
		b++;
	}

	return static_cast<unsigned char>(*a) - static_cast<unsigned char>(*b);
}

/** Lookup of one instance in the generated parameter table, PARAM_INVALID if not declared. */
constexpr param_t findInstance(const char *name_template, int instance)
{
	char name[NAME_MAX_LEN + 1] {};

	if (!instanceName(name_template, instance, name)) {
		return PARAM_INVALID;
	}

	// The generated table is sorted by name; param_find() searches it the same way.
	param_t low = 0;
	param_t high = sizeof(px4::parameters) / sizeof(px4::parameters[0]);

	while (low < high) {
		const param_t middle = low + (high - low) / 2;
		const int cmp = compareNames(px4::parameters[middle].name, name);

		if (cmp == 0) {
			return middle;

		} else if (cmp < 0) {
			low = middle + 1;

		} else {
			high = middle;
		}
	}

	return PARAM_INVALID;
}

// Deliberately not constexpr and never defined: reaching one of these while a Family is evaluated at
// compile time is a compile error, and the function name in that error says what is wrong.
void name_template_has_no_placeholder();
void parameter_instance_not_declared();
void parameter_declared_with_other_type();
void module_yaml_declares_more_instances();
void module_yaml_declares_earlier_instance();

/**
 * @return @p handles[instance - first], marked used like param_find() does, or PARAM_INVALID
 * (with an error) if @p instance is outside the family. Not a template, so all families share one copy.
 */
inline param_t findAt(const param_t *handles, int first, int count, int instance)
{
	const int index = instance - first;

	if (index < 0 || index >= count) {
		// The caller's instance range and the Family size disagree: a programming error, not a
		// configuration error.
		PX4_ERR("instance %d outside parameter family [%d, %d]", instance, first, first + count - 1);
		return PARAM_INVALID;
	}

	// Unused parameters are hidden from the GCS and don't trigger parameter_update.
	param_set_used(handles[index]);
	return handles[index];
}

/**
 * @class Family
 * @brief The instances [first_instance, first_instance + N) of a module.yaml parameter family
 *        such as "HEATER${i}_TEMP", resolved to handles at compile time.
 *
 * Declare it static constexpr. The build then fails if the template has no "${i}", if any instance
 * in the range is not declared (typo, module not built) or has a type other than T, or if module.yaml
 * declares instances outside the range (num_instances and N disagree).
 *
 * @code
 * static constexpr instance_param::Family<float, MAX_INSTANCES> HEATER_TEMP{"HEATER${i}_TEMP", 1};
 * _param_handles.temp = HEATER_TEMP.find(_instance);  // replaces snprintf() + param_find()
 * @endcode
 */
template <typename T, int N>
struct Family {
	static_assert(N > 0, "a parameter family needs at least one instance");

	constexpr explicit Family(const char *name_template, int first_instance = 0)
		: first(first_instance)
	{
		if (!hasPlaceholder(name_template)) {
			name_template_has_no_placeholder();
		}

		for (int i = 0; i < N; i++) {
			const param_t handle = findInstance(name_template, first + i);

			if (handle == PARAM_INVALID) {
				parameter_instance_not_declared();

			} else if (px4::parameters_type[handle] != paramTypeOf<T>()) {
				parameter_declared_with_other_type();
			}

			handles[i] = handle;
		}

		if (findInstance(name_template, first + N) != PARAM_INVALID) {
			module_yaml_declares_more_instances();
		}

		if (findInstance(name_template, first - 1) != PARAM_INVALID) {
			module_yaml_declares_earlier_instance();
		}
	}

	/** Drop-in for param_find() of one instance, see findAt(). */
	param_t find(int instance) const { return findAt(handles, first, N, instance); }

	static constexpr int count = N;
	int first;
	param_t handles[N] {};
};

} // namespace instance_param
