/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file process_windows.cpp
 *
 * px4.exe connects to a TCP port that only this computer can reach. Text is UTF-8 outside and UTF-16 for Windows.
 */

#include "process.hpp"

#include <algorithm>
#include <map>

#if !defined(NOMINMAX)
#define NOMINMAX // std::min()
#endif
#include <winsock2.h>
#include <windows.h>
#include <ws2tcpip.h>

namespace px4_sitl
{

namespace
{

std::wstring wide(const std::string &text)
{
	std::wstring result(static_cast<std::size_t>(MultiByteToWideChar(CP_UTF8, 0, text.data(), static_cast<int>(text.size()), nullptr, 0)),
			    L'\0');
	MultiByteToWideChar(CP_UTF8, 0, text.data(), static_cast<int>(text.size()), result.data(), static_cast<int>(result.size()));
	return result;
}

std::string narrow(const std::wstring &text)
{
	std::string result(static_cast<std::size_t>(WideCharToMultiByte(CP_UTF8, 0, text.data(), static_cast<int>(text.size()), nullptr, 0, nullptr,
			   nullptr)), '\0');
	WideCharToMultiByte(CP_UTF8, 0, text.data(), static_cast<int>(text.size()), result.data(), static_cast<int>(result.size()), nullptr,
			    nullptr);
	return result;
}

/** What has failed, and what Windows says about it in its own language */
std::string with_reason(const std::string &what, DWORD error)
{
	wchar_t text[512];
	const DWORD size = FormatMessageW(FORMAT_MESSAGE_FROM_SYSTEM | FORMAT_MESSAGE_IGNORE_INSERTS, nullptr, error, 0, text, 512, nullptr);
	std::string reason = narrow({text, size});
	reason.erase(reason.find_last_not_of(" .\r\n") + 1);
	return what + ": " + reason + " (" + std::to_string(error) + ')';
}

/** Closes a handle when nobody needs it any more */
struct Handle {
	explicit Handle(HANDLE handle) : value(handle) {}
	~Handle() { if (is_valid()) { CloseHandle(value); } }
	Handle(const Handle &) = delete;
	Handle &operator=(const Handle &) = delete;
	bool is_valid() const { return value != INVALID_HANDLE_VALUE; }
	const HANDLE value;
};

/** An argument in the way in which px4's C library takes a command line apart */
std::wstring quote(const std::wstring &argument)
{
	std::wstring result = L"\"";
	std::size_t backslashes = 0;

	for (const wchar_t character : argument) {
		if (character == L'"') { result.append(backslashes + 1, L'\\'); }

		backslashes = (character == L'\\') ? backslashes + 1 : 0;
		result += character;
	}

	return result.append(backslashes, L'\\') + L'"';
}

/** Windows wants the variables sorted by their names, without regard to upper and lower case. The first one of a name counts */
std::wstring block_of(const std::vector<std::string> &variables)
{
	struct IsLess {
		bool operator()(const std::wstring &a, const std::wstring &b) const { return CompareStringOrdinal(a.c_str(), -1, b.c_str(), -1, TRUE) == CSTR_LESS_THAN; }
	};
	std::map<std::wstring, std::wstring, IsLess> sorted;

	for (const std::string &variable : variables) {
		const std::wstring text = wide(variable);
		sorted.emplace(text.substr(0, text.find(L'=', 1)), text); // "=C:=C:\folder" is one too
	}

	std::wstring block;

	for (const auto &variable : sorted) { block += variable.second + L'\0'; }

	return block + L'\0';
}

/** A port of this computer, chosen by Windows */
Socket listen(std::string &port)
{
	Socket listener = Socket::make(SOCK_STREAM);
	const SOCKET socket = static_cast<SOCKET>(listener.handle());
	sockaddr_in address{};
	address.sin_family = AF_INET;
	address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
	int size = sizeof(address);

	if (!listener.is_open() || ::bind(socket, reinterpret_cast<const sockaddr *>(&address), size) != 0 || ::listen(socket, 1) != 0
	    || getsockname(socket, reinterpret_cast<sockaddr *>(&address), &size) != 0) {
		return {};
	}

	port = std::to_string(ntohs(address.sin_port));
	return listener;
}

} // namespace

Socket Process::start(const Command &command, Deadline deadline, std::string &problem)
{
	std::string port;
	const Socket listener = listen(port);

	if (!listener.is_open()) {
		problem = with_reason("no port for px4", static_cast<DWORD>(WSAGetLastError()));
		return {};
	}

	SECURITY_ATTRIBUTES inheritable{sizeof(inheritable), nullptr, TRUE};
	const Handle nothing{CreateFileW(L"NUL", GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE, &inheritable, OPEN_EXISTING, 0, nullptr)};
	const Handle output{CreateFileW(command.output.c_str(), FILE_APPEND_DATA, FILE_SHARE_READ | FILE_SHARE_DELETE, &inheritable, OPEN_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr)};
	DWORD error = GetLastError(); // the next call can change it

	if (!output.is_valid()) { // somebody else has it open
		problem = with_reason("cannot write " + to_text(command.output), error);
		return {};
	}

	std::wstring command_line;

	for (const std::string &argument : command.arguments) { command_line += quote(wide(argument)) + L' '; }

	std::vector<std::string> variables = command.variables;
	variables.push_back("PX4_SIM_PORT=" + port);
	std::wstring block = block_of(variables);

	// px4 gets these two and nothing else that this program has open
	HANDLE handles[] {nothing.value, output.value};
	SIZE_T list_size = 0;
	InitializeProcThreadAttributeList(nullptr, 1, 0, &list_size);
	std::vector<char> list(list_size);
	STARTUPINFOEXW startup{};
	startup.StartupInfo.cb = sizeof(startup);
	startup.StartupInfo.dwFlags = STARTF_USESTDHANDLES;
	startup.StartupInfo.hStdInput = nothing.value;
	startup.StartupInfo.hStdOutput = output.value;
	startup.StartupInfo.hStdError = output.value;
	startup.lpAttributeList = reinterpret_cast<LPPROC_THREAD_ATTRIBUTE_LIST>(list.data());
	InitializeProcThreadAttributeList(startup.lpAttributeList, 1, 0, &list_size);
	UpdateProcThreadAttribute(startup.lpAttributeList, 0, PROC_THREAD_ATTRIBUTE_HANDLE_LIST, handles, sizeof(handles), nullptr, nullptr);

	// First in line for a processor while it boots: beside eight busy programs on four processors that takes 5 s, and 24 s otherwise. But
	// if somebody has put this program behind others, px4 stays there too, as Windows does it for every child
	const DWORD priority = (GetPriorityClass(GetCurrentProcess()) == NORMAL_PRIORITY_CLASS) ? ABOVE_NORMAL_PRIORITY_CLASS : 0;

	// A console of its own that nobody sees: Ctrl-C in this one is for this program, whose end then ends px4
	PROCESS_INFORMATION child{};
	const BOOL is_started = CreateProcessW(command.program.c_str(), command_line.data(), nullptr, nullptr, TRUE,
					       EXTENDED_STARTUPINFO_PRESENT | CREATE_UNICODE_ENVIRONMENT | CREATE_NO_WINDOW | priority, block.data(), nullptr,
					       &startup.StartupInfo, &child);

	error = GetLastError();
	DeleteProcThreadAttributeList(startup.lpAttributeList);

	if (!is_started) {
		problem = with_reason("cannot start " + to_text(command.program), error);
		return {};
	}

	CloseHandle(child.hThread);
	_handle = reinterpret_cast<intptr_t>(child.hProcess);
	_id = static_cast<int>(child.dwProcessId);
	_status.running = true;

	// A px4 that cannot start never connects
	for (;;) {
		const Deadline soon = std::chrono::steady_clock::now() + std::chrono::milliseconds{20};

		if (listener.wait(std::min(deadline, soon))) {
			Socket socket{static_cast<intptr_t>(::accept(static_cast<SOCKET>(listener.handle()), nullptr, nullptr))};
			SetHandleInformation(reinterpret_cast<HANDLE>(socket.handle()), HANDLE_FLAG_INHERIT, 0);
			return socket;
		}

		if (soon > deadline || !status().running) { return {}; }
	}
}

void Process::end_boot() const
{
	const HANDLE process = reinterpret_cast<HANDLE>(_handle);

	if (GetPriorityClass(process) == ABOVE_NORMAL_PRIORITY_CLASS) { SetPriorityClass(process, NORMAL_PRIORITY_CLASS); }
}

ExitStatus Process::status()
{
	const HANDLE process = reinterpret_cast<HANDLE>(_handle);
	DWORD code = 0;

	if (_status.running && WaitForSingleObject(process, 0) == WAIT_OBJECT_0 && GetExitCodeProcess(process, &code)) {
		CloseHandle(process);
		_status.running = false;
		(code >= 0xC0000000 ? _status.signal : _status.code) = static_cast<int>(code);
	}

	return _status;
}

void Process::end(Deadline deadline)
{
	using std::chrono::milliseconds;

	if (!status().running) { return; }

	const HANDLE process = reinterpret_cast<HANDLE>(_handle);
	const auto left = std::chrono::ceil<milliseconds>(deadline - std::chrono::steady_clock::now()).count();

	if (WaitForSingleObject(process, static_cast<DWORD>(std::clamp<long long>(left, 0, INFINITE - 1))) == WAIT_TIMEOUT) {
		TerminateProcess(process, static_cast<UINT>(STATUS_CONTROL_C_EXIT));
		WaitForSingleObject(process, INFINITE);
	}

	status();
}

std::filesystem::path to_path(const std::string &text) { return wide(text); }
std::string to_text(const std::filesystem::path &path) { return narrow(path.generic_wstring()); } // PX4 writes paths with '/'

std::filesystem::path to_program(const std::string &text)
{
	std::filesystem::path path = to_path(text);
	return path.has_extension() ? path : path.replace_extension(L".exe");
}

bool is_taken(const std::filesystem::path &output)
{
	// Somebody who has it does not share it with others that write
	const Handle file{CreateFileW(output.c_str(), FILE_APPEND_DATA, FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE, nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr)};
	return !file.is_valid() && GetLastError() == ERROR_SHARING_VIOLATION;
}

std::vector<std::string> own_variables()
{
	std::vector<std::string> variables;
	wchar_t *const block = GetEnvironmentStringsW();

	for (const wchar_t *variable = block; *variable != L'\0'; variable += wcslen(variable) + 1) { variables.push_back(narrow(variable)); }

	FreeEnvironmentStringsW(block);
	return variables;
}

} // namespace px4_sitl
