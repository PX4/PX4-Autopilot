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
#include <px4_platform_common/defines.h>
#include <px4_platform_common/log.h>
#include <px4_platform_common/param.h>

namespace instance_param
{

/** Parameter store type matching the C++ value type. */
template <typename T> constexpr param_type_t paramTypeOf();
template <> constexpr param_type_t paramTypeOf<int32_t>() { return PARAM_TYPE_INT32; }
template <> constexpr param_type_t paramTypeOf<float>() { return PARAM_TYPE_FLOAT; }

/** NaN and infinity can be stored in a float parameter; an int32_t is always finite. */
inline bool isFinite(int32_t) { return true; }
inline bool isFinite(float value) { return PX4_ISFINITE(value); }

/** Instance placeholder, matching the "${i}" convention used in module.yaml. */
static constexpr char PLACEHOLDER[] = "${i}";
static constexpr int PLACEHOLDER_LEN = sizeof(PLACEHOLDER) - 1;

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

/** @return true if @p name equals @p name_template with every "${i}" replaced by @p instance. */
constexpr bool matchesInstance(const char *name, const char *name_template, int instance)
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

	while (*name_template != '\0') {
		if (isPlaceholder(name_template)) {
			for (int k = num_digits - 1; k >= 0; k--) {
				if (*name++ != digits[k]) {
					return false;
				}
			}

			name_template += PLACEHOLDER_LEN;

		} else if (*name++ != *name_template++) {
			return false;
		}
	}

	return *name == '\0';
}

/** Compile-time lookup of one instance in the generated parameter table, PARAM_INVALID if not declared. */
constexpr param_t findInstance(const char *name_template, int instance)
{
	constexpr param_t param_count = sizeof(px4::parameters) / sizeof(px4::parameters[0]);

	for (param_t handle = 0; handle < param_count; handle++) {
		if (matchesInstance(px4::parameters[handle].name, name_template, instance)) {
			return handle;
		}
	}

	return PARAM_INVALID;
}

// Deliberately not constexpr: reaching one of these while a Family is evaluated at compile time is a
// compile error, and the function name in that error says what is wrong.
void name_template_has_no_placeholder();
void parameter_instance_not_declared();
void parameter_declared_with_other_type();
void module_yaml_declares_more_instances();
void module_yaml_declares_earlier_instance();

/**
 * @class Family
 * @brief The instances [first_instance, first_instance + N) of a module.yaml parameter family
 *        such as "VC20_THR_CH${i}", resolved to handles at compile time.
 *
 * Declare it static constexpr; InstanceParam only accepts it as a template argument, which forces
 * the evaluation to happen at compile time. The build then fails if the template has no "${i}", if
 * any instance in the range is not declared (typo, module not built) or has a type other than T, or
 * if module.yaml declares instances outside the range (num_instances and N disagree).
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
			}

			if (px4::parameters_type[handle] != paramTypeOf<T>()) {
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

	static constexpr int count = N;
	int first;
	param_t handles[N] {};
};

template <typename T, int N> T valueTypeOf(const Family<T, N> &);  // declaration only, for decltype

/**
 * @return @p handles[instance - first], or PARAM_INVALID (with an error) if @p instance is outside the family.
 * Not a template, so all families share one copy.
 */
inline param_t handleAt(const param_t *handles, int first, int count, int instance)
{
	const int index = instance - first;

	if (index < 0 || index >= count) {
		// The driver's instance range and the Family size disagree: a programming error in the
		// driver, not a configuration error. The value stays at its default (clamped if bounded).
		PX4_ERR("instance %d outside parameter family [%d, %d]", instance, first, first + count - 1);
		return PARAM_INVALID;
	}

	return handles[index];
}

/**
 * The value cache and update logic of InstanceParam. Templated on the value type only, not on the
 * family, so every family of the same type shares one copy of the code.
 */
template <typename T>
class Value
{
public:
	/** Re-read the cached value from the parameter store, clamping it if bounds were given. */
	void update()
	{
		if (_handle != PARAM_INVALID) {
			// The handle comes from the compile-time table, not param_find(), so nothing else marks the
			// parameter used; unused parameters are hidden from the GCS and don't trigger parameter_update.
			param_get_mark_used(_handle, &_value);
		}

		if (_clamped) {
			// NaN fails both comparisons below, so it is caught first
			if (!isFinite(_value)) {
				_value = _min;

			} else if (_value < _min) {
				_value = _min;

			} else if (_value > _max) {
				_value = _max;
			}
		}
	}

	T get() const { return _value; }
	operator T() const { return _value; }

protected:
	Value() = default;
	Value(T min, T max) : _min(min), _max(max), _clamped(true) {}

	void setHandle(param_t handle)
	{
		_handle = handle;
		update();
	}

private:
	param_t _handle{PARAM_INVALID};
	T       _value{};
	T       _min{};
	T       _max{};
	bool    _clamped{false};
};
} // namespace instance_param

/**
 * @class InstanceParam
 * @brief One instance of a parameter family, selected by a runtime instance index.
 *
 * For parameters whose name is built from a runtime instance index and which therefore cannot live
 * in DEFINE_PARAMETERS. The name is checked at compile time through the Family, so there is no
 * runtime lookup that can fail. Call update() whenever a parameter_update is received.
 *
 * @code
 * static constexpr instance_param::Family<int32_t, MAX_INSTANCES> VC20_THR_CH{"VC20_THR_CH${i}"};
 * InstanceParam<VC20_THR_CH> _param_thr_channel{_driver_index, 0, actuator_motors_s::NUM_CONTROLS - 1};
 * @endcode
 */
template <const auto &F>
class InstanceParam : public instance_param::Value<decltype(instance_param::valueTypeOf(F))>
{
	// Reading F in a constant expression only compiles if F is constexpr; otherwise its lookup would
	// run at runtime instead of failing the build.
	static_assert(F.handles[0] != PARAM_INVALID, "declare the instance_param::Family static constexpr");

public:
	using T = decltype(instance_param::valueTypeOf(F));

	/** Unbound: keeps the default value until bind() is called. */
	InstanceParam() = default;

	explicit InstanceParam(int instance)
	{
		bind(instance);
	}

	/**
	 * As above, additionally clamping the value to [min, max] on construction and on every update().
	 * The parameter store does not enforce the min/max declared in module.yaml, so a parameter
	 * indexing a fixed-size array needs this. A non-finite float is replaced by @p min.
	 */
	InstanceParam(int instance, T min, T max)
		: instance_param::Value<T>(min, max)
	{
		bind(instance);
	}

	/** Switch to another instance of the family (e.g. when a sensor moves to a different slot) and re-read it. */
	void bind(int instance)
	{
		this->setHandle(instance_param::handleAt(F.handles, F.first, F.count, instance));
	}
};
