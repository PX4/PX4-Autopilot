/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file threads.h
 *
 * Threads and locks for tests. The threads come from pthread_create(), because std::thread does not use it with
 * every compiler.
 */

#pragma once

#include "conformance.h"

#include <pthread.h>

#include <functional>
#include <memory>
#include <thread>

namespace conformance
{

/** A thread that runs a function and is joined at the end of the scope. */
class Thread
{
public:
	explicit Thread(std::function<void()> function) : _function(new std::function<void()>(std::move(function)))
	{
		const int error = pthread_create(&_id, nullptr, run, _function.get());
		EXPECT_EQ(error, 0);
		_joinable = error == 0;
	}

	Thread(Thread &&other) noexcept : _function(std::move(other._function)), _id(other._id), _joinable(other._joinable)
	{
		other._joinable = false;
	}

	~Thread() { join(); }

	pthread_t id() const { return _id; }

	void *join()
	{
		void *result = nullptr;

		if (_joinable) {
			_joinable = false;
			EXPECT_EQ(pthread_join(_id, &result), 0);
		}

		return result;
	}

private:
	static void *run(void *function)
	{
		(*static_cast<std::function<void()> *>(function))();
		return nullptr;
	}

	std::unique_ptr<std::function<void()>> _function;
	pthread_t _id{};
	bool _joinable{false};
};

} // namespace conformance
