/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file gnu_extensions.h
 *
 * The extensions of GCC that PX4 uses, for cl.exe. The build includes this file in every source file for
 * that compiler only (/FI in windows_msvc_options.cmake), so PX4's own files don't mention cl.exe. GCC and
 * Clang, clang-cl too, have all of this built in.
 *
 * An attribute that is missing here stops the build with its name, because one that is dropped without a
 * message can change what the program does. If it only helps the compiler, give it an empty entry below.
 */

#pragma once

#if !defined(_MSC_VER) || defined(__clang__)
#error "gnu_extensions.h is for cl.exe, the other compilers have these extensions"
#elif _MSVC_TRADITIONAL
#error "gnu_extensions.h needs /Zc:preprocessor"
#endif

/****************************************************************************
 * __attribute__((name)), one name at a time
 ****************************************************************************/

// Takes what the entry PX4_ATTRIBUTE_<name> says, or the message if there is no such entry
#define __attribute__(name) PX4_ATTRIBUTE name
#define PX4_ATTRIBUTE(name) PX4_SELECT(PX4_ATTRIBUTE_ ## name, \
				       ; static_assert(0, "gnu_extensions.h has no entry for the attribute " #name))
#define PX4_SELECT(...) PX4_SECOND(__VA_ARGS__, )
#define PX4_SECOND(first, second, ...) second
#define PX4_ENTRY(...) , __VA_ARGS__

// These help the compiler to find mistakes, which the builds with GCC and Clang do
#define PX4_ATTRIBUTE_deprecated(text) PX4_ENTRY()
#define PX4_ATTRIBUTE_format(kind, text, first) PX4_ENTRY()
#define PX4_ATTRIBUTE_unused PX4_ENTRY(__pragma(warning(suppress : 4100 4189 4505)))

// windows.cmake exports what a module that is loaded at run time can use
#define PX4_ATTRIBUTE_visibility(name) PX4_ENTRY()

// A weak function that no board defines may be declared, but not used: the linker reports it
#define PX4_ATTRIBUTE_weak PX4_ENTRY()

#define PX4_ATTRIBUTE_always_inline PX4_ENTRY(__pragma(warning(suppress : 4141)) __forceinline)
#define PX4_ATTRIBUTE_noinline PX4_ENTRY(__declspec(noinline))

// cl.exe can't pack a struct with an attribute, only with a #pragma. Behind a struct, the attribute checks
// that the #pragma is there: `struct Name { ... } __attribute__((packed));`. In all other places it is a
// syntax error. The build turns the check off for a library where the layout doesn't matter
#ifdef PX4_IGNORE_PACKED
#define PX4_ATTRIBUTE_packed PX4_ENTRY()
#else
#define PX4_ATTRIBUTE_packed PX4_ENTRY(PX4_CHECK_PACKED(__COUNTER__))
#endif
#define PX4_ATTRIBUTE___packed__ PX4_ATTRIBUTE_packed
#define PX4_CHECK_PACKED(number) PX4_CHECK_PACKED_(number)
#define PX4_CHECK_PACKED_(number) \
	; struct px4_packed_ ## number { char a; int b; }; \
	static_assert(sizeof(struct px4_packed_ ## number) == 5, \
		      "cl.exe needs #pragma pack(push, 1) and #pragma pack(pop) around this struct")

#ifdef _WIN64
#define __SIZEOF_POINTER__ 8
#else
#define __SIZEOF_POINTER__ 4
#endif

/****************************************************************************
 * __atomic_*(), sequentially consistent whatever order the caller asks for
 ****************************************************************************/

#define __ATOMIC_RELAXED 0
#define __ATOMIC_CONSUME 1
#define __ATOMIC_ACQUIRE 2
#define __ATOMIC_RELEASE 3
#define __ATOMIC_ACQ_REL 4
#define __ATOMIC_SEQ_CST 5

#if defined(__cplusplus) && _MSVC_LANG >= 202002L

#include <atomic>
#include <bit>
#include <float.h>
#include <string.h>

// A program cannot define a function that the compiler has built in, and new versions have more of them, such as
// __builtin_isfinite() since Visual Studio 2026. So the functions below get names that no compiler has
#define __atomic_always_lock_free px4_atomic_always_lock_free
#define __atomic_compare_exchange px4_atomic_compare_exchange
#define __atomic_fetch_add        px4_atomic_fetch_add
#define __atomic_fetch_and        px4_atomic_fetch_and
#define __atomic_fetch_nand       px4_atomic_fetch_nand
#define __atomic_fetch_or         px4_atomic_fetch_or
#define __atomic_fetch_sub        px4_atomic_fetch_sub
#define __atomic_fetch_xor        px4_atomic_fetch_xor
#define __atomic_load             px4_atomic_load
#define __atomic_load_n           px4_atomic_load_n
#define __atomic_store            px4_atomic_store
#define __atomic_store_n          px4_atomic_store_n
#define __builtin_ctz             px4_ctz
#define __builtin_isfinite        px4_isfinite
#define __builtin_isnan           px4_isnan
#define __builtin_popcount        px4_popcount

constexpr bool __atomic_always_lock_free(size_t size, const volatile void *)
{
	return size == 1 || size == 2 || size == 4 || size == 8;
}

template <typename T>
std::atomic_ref<T> px4_atomic_ref(const T *object)
{
	return std::atomic_ref<T>(const_cast<T &>(*object));
}

template <typename T>
void __atomic_load(const T *object, T *result, int)
{
	*result = px4_atomic_ref(object).load();
}

template <typename T>
T __atomic_load_n(const T *object, int)
{
	return px4_atomic_ref(object).load();
}

template <typename T>
void __atomic_store(T *object, const T *value, int)
{
	px4_atomic_ref(object).store(*value);
}

template <typename T>
void __atomic_store_n(T *object, std::type_identity_t<T> value, int)
{
	px4_atomic_ref(object).store(value);
}

template <typename T>
T __atomic_fetch_add(T *object, std::type_identity_t<T> value, int)
{
	return px4_atomic_ref(object).fetch_add(value);
}

template <typename T>
T __atomic_fetch_sub(T *object, std::type_identity_t<T> value, int)
{
	return px4_atomic_ref(object).fetch_sub(value);
}

template <typename T>
T __atomic_fetch_and(T *object, std::type_identity_t<T> value, int)
{
	return px4_atomic_ref(object).fetch_and(value);
}

template <typename T>
T __atomic_fetch_or(T *object, std::type_identity_t<T> value, int)
{
	return px4_atomic_ref(object).fetch_or(value);
}

template <typename T>
T __atomic_fetch_xor(T *object, std::type_identity_t<T> value, int)
{
	return px4_atomic_ref(object).fetch_xor(value);
}

template <typename T>
bool __atomic_compare_exchange(T *object, T *expected, T *desired, bool, int, int)
{
	return px4_atomic_ref(object).compare_exchange_strong(*expected, *desired);
}

template <typename T>
T __atomic_fetch_nand(T *object, std::type_identity_t<T> value, int)
{
	T old = px4_atomic_ref(object).load();

	while (!px4_atomic_ref(object).compare_exchange_weak(old, static_cast<T>(~(old & value)))) {}

	return old;
}

/****************************************************************************
 * __builtin_*(), usable in constant expressions like those of GCC
 ****************************************************************************/

constexpr bool __builtin_isfinite(float value) { return value >= -FLT_MAX && value <= FLT_MAX; }
constexpr bool __builtin_isfinite(double value) { return value >= -DBL_MAX && value <= DBL_MAX; }

template <typename T>
constexpr bool __builtin_isnan(T value) { return value != value; }

constexpr int __builtin_popcount(unsigned value) { return std::popcount(value); }
constexpr int __builtin_ctz(unsigned value) { return std::countr_zero(value); }

#define __builtin_memcpy memcpy

#elif !defined(__cplusplus)

#include <intrin.h>

#define __atomic_load_n  px4_atomic_load_n // see above
#define __atomic_store_n px4_atomic_store_n

// In C there are the counters of drv_hrt.h only, a pointer to another type is an error
static __inline unsigned __atomic_load_n(const volatile unsigned *object, int order)
{
	(void)order;
	return (unsigned)_InterlockedOr((volatile long *)object, 0);
}

static __inline void __atomic_store_n(volatile unsigned *object, unsigned value, int order)
{
	(void)order;
	_InterlockedExchange((volatile long *)object, (long)value);
}

#endif
