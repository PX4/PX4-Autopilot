/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file pipe_end.cpp
 */

#include "pipe_end.h"

#include <limits.h>
#include <time.h>

#include <algorithm>

#include <bcrypt.h>
#include <winternl.h>

// It is in ntdll.lib, but the headers of the Windows SDK leave it to the driver kit
extern "C" NTSTATUS NTAPI NtQueryInformationFile(HANDLE, PIO_STATUS_BLOCK, PVOID, ULONG, FILE_INFORMATION_CLASS);

namespace px4_posix
{

namespace
{

// <ntifs.h> of the driver kit has these names
constexpr int FILE_PIPE_LOCAL_INFORMATION_CLASS = 24;
constexpr ULONG LISTENING_STATE = 2;
constexpr ULONG CONNECTED_STATE = 3;

struct PipeLocalInformation {
	ULONG type;
	ULONG configuration;
	ULONG maximum_instances;
	ULONG current_instances;
	ULONG inbound_quota;
	ULONG read_data_available;
	ULONG outbound_quota;
	ULONG write_quota_available;
	ULONG state;
	ULONG end;
};

/** An access list with the user of this process as its only entry. The default of a pipe lets every user read. */
class OwnerOnly
{
public:
	OwnerOnly()
	{
		HANDLE token = nullptr;
		DWORD size = 0;
		TOKEN_USER *const user = reinterpret_cast<TOKEN_USER *>(_user);
		ACL *const list = reinterpret_cast<ACL *>(_list);

		_valid = OpenProcessToken(GetCurrentProcess(), TOKEN_QUERY, &token)
			 && GetTokenInformation(token, TokenUser, user, sizeof(_user), &size)
			 && InitializeAcl(list, sizeof(_list), ACL_REVISION)
			 && AddAccessAllowedAce(list, ACL_REVISION, GENERIC_ALL, user->User.Sid)
			 && InitializeSecurityDescriptor(&_descriptor, SECURITY_DESCRIPTOR_REVISION)
			 && SetSecurityDescriptorDacl(&_descriptor, TRUE, list, FALSE);

		if (token) {
			CloseHandle(token);
		}
	}

	bool is_valid() const { return _valid; }
	SECURITY_ATTRIBUTES *get() { return &_attributes; }

private:
	void *_user[(sizeof(TOKEN_USER) + SECURITY_MAX_SID_SIZE) / sizeof(void *) + 1];
	void *_list[(sizeof(ACL) + sizeof(ACCESS_ALLOWED_ACE) + SECURITY_MAX_SID_SIZE) / sizeof(void *) + 1];
	SECURITY_DESCRIPTOR _descriptor;
	SECURITY_ATTRIBUTES _attributes{sizeof(SECURITY_ATTRIBUTES), &_descriptor, FALSE};
	bool _valid;
};

/**
 * Wine cannot say how much room a pipe has: 9.0 always answers 0 and 11.0 the size of the pipe
 * (server/named_pipe.c, FilePipeLocalInformation).
 */
bool knows_room()
{
	static const bool is_wine = GetProcAddress(GetModuleHandleW(L"ntdll.dll"), "wine_get_version") != nullptr;
	return !is_wine;
}

} // namespace

PipeState pipe_state(HANDLE pipe)
{
	PipeLocalInformation information{};
	IO_STATUS_BLOCK status{};
	NtQueryInformationFile(pipe, &status, &information, sizeof(information),
			       static_cast<FILE_INFORMATION_CLASS>(FILE_PIPE_LOCAL_INFORMATION_CLASS));
	return PipeState{information.state == LISTENING_STATE, information.state == CONNECTED_STATE,
			 information.read_data_available, information.write_quota_available};
}

PipeState PipeReader::state()
{
	const Use use(*this);
	return pipe_state(use.handle);
}

PipeState PipeWriter::state()
{
	const Use use(*this);
	return pipe_state(use.handle);
}

ssize_t PipeReader::read(void *buffer, size_t count, bool peek, bool &truncated)
{
	const Use use(*this);

	if (use.handle == INVALID_HANDLE_VALUE) {
		return fail(EBADF); // another thread has called close()
	}

	const PipeState state = pipe_state(use.handle);

	if (state.readable == 0) {
		return state.is_connected ? fail(EAGAIN) : 0;
	}

	const DWORD size = static_cast<DWORD>(std::min<size_t>(count, PIPE_SIZE));
	DWORD transferred = 0;

	if (peek) {
		return PeekNamedPipe(use.handle, buffer, size, &transferred, nullptr, nullptr) ? static_cast<ssize_t>(transferred)
		       : fail_windows();
	}

	OVERLAPPED operation{};
	operation.hEvent = this_threads_event();

	if (!ReadFile(use.handle, buffer, size, nullptr, &operation) && GetLastError() != ERROR_IO_PENDING
	    && GetLastError() != ERROR_MORE_DATA) {
		return GetLastError() == ERROR_BROKEN_PIPE ? 0 : fail_windows(); // the peer has ended
	}

	if (GetOverlappedResult(use.handle, &operation, &transferred, TRUE)) {
		return static_cast<ssize_t>(transferred);
	}

	if (GetLastError() != ERROR_MORE_DATA) {
		return fail_windows(); // another thread has called close()
	}

	// The rest of the message would be the next one
	truncated = true;
	char rest[256];
	DWORD ignored;

	do {
		operation = OVERLAPPED{};
		operation.hEvent = this_threads_event();
		ReadFile(use.handle, rest, sizeof(rest), nullptr, &operation);
	} while (!GetOverlappedResult(use.handle, &operation, &ignored, TRUE) && GetLastError() == ERROR_MORE_DATA);

	return static_cast<ssize_t>(transferred);
}

short PipeReader::poll()
{
	const PipeState now = state();
	return now.is_connected ? (now.readable ? READABLE : 0) : READABLE | HUNG_UP;
}

void PipeReader::watch(Waiter &waiter)
{
	const Use use(*this);
	waiter.operation = OVERLAPPED{};
	waiter.operation.hEvent = waiter.operation_event;

	operation_started(waiter, ReadFile(use.handle, &waiter.operation, 0, nullptr, &waiter.operation));
}

void PipeReader::watch_for_client(Waiter &waiter)
{
	const Use use(*this);
	waiter.operation = OVERLAPPED{};
	waiter.operation.hEvent = waiter.operation_event;

	operation_started(waiter, ConnectNamedPipe(use.handle, &waiter.operation));
}

void PipeReader::unwatch(Waiter &waiter)
{
	const Use use(*this);
	end_operation(use.handle, waiter.operation);
}

ssize_t PipeWriter::write(const void *buffer, size_t count, bool message)
{
	const Use use(*this);
	DWORD size = static_cast<DWORD>(std::min<size_t>(count, PIPE_SIZE));

	for (;;) {
		DWORD written = 0;

		if (!WriteFile(use.handle, buffer, size, &written, nullptr)) {
			return fail_windows();
		}

		if (written) {
			_full_since = 0;
			return static_cast<ssize_t>(written);
		}

		// Nothing is written if not everything fits. POSIX wants that for up to PIPE_BUF bytes, but
		// of a longer block it takes a part. Wine cannot tell how long that part may be
		const DWORD room = knows_room() ? pipe_state(use.handle).writable : size / 2;

		if (message || size <= PIPE_BUF || room == 0) {
			_full_since = clock_ns(CLOCK_MONOTONIC);
			return fail(EAGAIN);
		}

		size = std::min(room, size - 1);
	}
}

short PipeWriter::poll()
{
	const PipeState now = state();

	if (!now.is_connected) {
		return WRITABLE | BROKEN;
	}

	if (knows_room() && now.writable < PIPE_BUF) {
		return 0;
	}

	// There can be too little room for the message or the block of the last write, and under Wine a write
	// that fails is the only answer. The next attempt is worth it after a while
	const int64_t full_since = _full_since;
	return !full_since || clock_ns(CLOCK_MONOTONIC) - full_since > 1000000 ? WRITABLE : 0;
}

HANDLE create_pipe_server(const wchar_t *name, bool reads, bool messages, bool is_first)
{
	OwnerOnly access;

	if (!access.is_valid()) {
		return INVALID_HANDLE_VALUE;
	}

	// Open for both directions, because the state of the pipe cannot be read with the right to write only
	const DWORD open_mode = PIPE_ACCESS_DUPLEX | (reads ? FILE_FLAG_OVERLAPPED : 0) | (is_first ? FILE_FLAG_FIRST_PIPE_INSTANCE : 0);
	const DWORD pipe_mode = (messages ? PIPE_TYPE_MESSAGE | PIPE_READMODE_MESSAGE : PIPE_TYPE_BYTE | PIPE_READMODE_BYTE)
				| (reads ? PIPE_WAIT : PIPE_NOWAIT) | PIPE_REJECT_REMOTE_CLIENTS;
	SetLastError(ERROR_SUCCESS);
	const HANDLE pipe = CreateNamedPipeW(name, open_mode, pipe_mode, PIPE_UNLIMITED_INSTANCES, PIPE_SIZE, PIPE_SIZE, 0,
					     access.get());

	// Wine ignores FILE_FLAG_FIRST_PIPE_INSTANCE, but tells that the name existed
	if (is_first && pipe != INVALID_HANDLE_VALUE && GetLastError() == ERROR_ALREADY_EXISTS) {
		CloseHandle(pipe); // a name from 128 random bits is taken
		SetLastError(ERROR_ACCESS_DENIED);
		return INVALID_HANDLE_VALUE;
	}

	return pipe;
}

HANDLE open_pipe(const wchar_t *name, bool reads, bool messages)
{
	const DWORD access = reads ? GENERIC_READ | FILE_WRITE_ATTRIBUTES : GENERIC_WRITE | FILE_READ_ATTRIBUTES;

	// The server learns who the client is, but cannot act in its name
	const HANDLE pipe = CreateFileW(name, access, 0, nullptr, OPEN_EXISTING,
					(reads ? FILE_FLAG_OVERLAPPED : 0) | SECURITY_SQOS_PRESENT | SECURITY_IDENTIFICATION, nullptr);

	if (pipe != INVALID_HANDLE_VALUE) {
		DWORD mode = (reads ? PIPE_WAIT : PIPE_NOWAIT) | (messages && reads ? PIPE_READMODE_MESSAGE : PIPE_READMODE_BYTE);
		SetNamedPipeHandleState(pipe, &mode, nullptr, nullptr);
	}

	return pipe;
}

std::wstring random_pipe_name()
{
	unsigned char random[16];
	BCryptGenRandom(nullptr, random, sizeof(random), BCRYPT_USE_SYSTEM_PREFERRED_RNG);
	std::wstring name = L"\\\\.\\pipe\\px4-";

	for (unsigned char byte : random) {
		name += L"0123456789abcdef"[byte >> 4];
		name += L"0123456789abcdef"[byte & 15];
	}

	return name;
}

bool create_pipe(PipeReader &reader, PipeWriter &writer, bool messages)
{
	const std::wstring name = random_pipe_name();
	const HANDLE server = create_pipe_server(name.c_str(), true, messages, true);

	if (server == INVALID_HANDLE_VALUE) { // Windows has no handles left
		fail_windows();
		return false;
	}

	const HANDLE client = open_pipe(name.c_str(), false, messages);

	if (client == INVALID_HANDLE_VALUE) {
		fail_windows();
		CloseHandle(server);
		return false;
	}

	reader.open(server);
	writer.open(client);
	return true;
}

} // namespace px4_posix
