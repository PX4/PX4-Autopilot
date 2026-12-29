/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file vehicle.h
 *
 * px4_sitl::Vehicle for programs in C, and for every language that can call them. It lies behind a library that has been built with
 * another compiler or other settings than the program. This is an example and not a part of px4_sitl: take the functions that you need.
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

#if defined(_WIN32)
#define VEHICLE_API __declspec(dllexport)
#else
#define VEHICLE_API __attribute__((visibility("default")))
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct Vehicle Vehicle;
enum { VEHICLE_OK = 0, VEHICLE_LATE = 1, VEHICLE_REFUSED = 2, VEHICLE_ENDED = 3, VEHICLE_IN_USE = 4 };

VEHICLE_API Vehicle *vehicle_create(void);
VEHICLE_API void vehicle_destroy(Vehicle *vehicle);

/** @param access 'r', 'w' or 'i' as in px4_sitl::Access. @param fields as in messages.hpp. @return the number of the topic */
VEHICLE_API int vehicle_add_topic(Vehicle *vehicle, const char *topic, char access, const char *fields, size_t size);

VEHICLE_API int vehicle_start(Vehicle *vehicle, const char *px4, const char *folder);
VEHICLE_API int vehicle_step(Vehicle *vehicle, uint64_t time_us);
VEHICLE_API void vehicle_write(Vehicle *vehicle, int topic, const void *message);
VEHICLE_API const void *vehicle_latest(const Vehicle *vehicle, int topic);
VEHICLE_API const char *vehicle_problem(const Vehicle *vehicle);

#ifdef __cplusplus
}
#endif
