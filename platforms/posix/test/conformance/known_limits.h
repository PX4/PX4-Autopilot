/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file known_limits.h
 *
 * Where Windows allows only a part of what POSIX describes. Everything else that the layer declares behaves as the
 * standard says, and what Windows cannot do at all is not declared (absent.cpp).
 *
 * A test that meets a limit asserts the behaviour given here when the limit applies, and the full behaviour of
 * POSIX elsewhere. The documentation of the port takes its list from this table.
 */

#pragma once

namespace conformance
{

/** Where a limit applies: always, only with the C++ runtime of Microsoft (MSVC, clang-cl), or only under Wine. */
enum class Where { Windows, MicrosoftRuntime, Wine, Wine9 };

struct Limit {
	const char *interfaces;
	const char *behaviour;
	const char *reason;
	Where where{Where::Windows};
};

/** Whether the limit applies here. The first call for each limit says so in the output of the test. */
bool applies(const Limit &limit);

namespace limits
{

constexpr Limit unix_datagram{
	"socket() with AF_UNIX and SOCK_DGRAM",
	"fails with EPROTOTYPE; SOCK_STREAM works, and so does socketpair() with both types",
	"The layer uses the named pipes of Windows, which carry nothing to a name without a connection"};

constexpr Limit process_shared{
	"sem_init() with pshared",
	"fails with ENOSYS; the attributes for sharing other objects between processes are not declared",
	"WaitOnAddress() works within one process"};

constexpr Limit signal_delivery{
	"pthread_kill(), kill() and sigqueue() to a thread that computes",
	"the handler runs when the thread next calls a function of the layer that can block or that changes its mask",
	"Windows cannot make a running thread call a function"};

constexpr Limit thread_ends{
	"pthread_create() and pthread_join() while a thread_local destructor of another thread runs",
	"wait until that destructor has ended",
	"The runtime of Microsoft calls these destructors while Windows lets no other thread start or end",
	Where::MicrosoftRuntime};

constexpr Limit signals_to_others{
	"kill() to another process",
	"takes 0, SIGKILL and SIGTERM only and ends the process at once for the last two; other signals fail with EINVAL",
	"Windows can only end another process"};

constexpr Limit signals_of_the_system{
	"SIGCHLD, SIGPIPE, SIGALRM and other signals that a system sends",
	"are never sent by Windows; the functions report EPIPE and the like as errors",
	"Windows reports these events only to those who ask"};

constexpr Limit time_zone_names{
	"tzset() with the name of a place such as Europe/Paris in TZ",
	"means UTC; rules such as CET-1CEST,M3.5.0,M10.5.0/3 work",
	"Windows has other names for its time zones"};

constexpr Limit set_clock{
	"clock_settime()",
	"fails with EPERM for every user",
	"The clock of the PC is not PX4's to set; in simulation PX4 keeps its own time"};

constexpr Limit file_names{
	"open(), mkdir(), rename() and symlink() with a new name that contains one of \\ : ? * < > | \"",
	"fail with EILSEQ",
	"Windows gives these characters a meaning of their own"};

constexpr Limit program_names{
	"posix_spawn() and dlopen() with a path that ends in a dot or a space, or that has a directory with one dot at the end",
	"fail, posix_spawn() with ENOEXEC",
	"Windows leaves these out when it starts a program or loads a library, so \"tool.\" would be the program \"tool\", or have its libraries"};

constexpr Limit working_directories{
	"chdir(), fchdir() and children in a directory whose path has more than 258 characters, ends in a dot or a space, has a directory "
	"with one dot at the end, or names a device",
	"fail with ENAMETOOLONG for the first, and with ENOENT for the others",
	"Windows starts no program in a longer one, and for the others it goes to another directory or to none"};

constexpr Limit link_targets{
	"symlink() and symlinkat() with a target that contains a backslash",
	"fail with EILSEQ",
	"In the text of a link, Windows separates names with it"};

constexpr Limit letter_case{
	"names that differ only in the case of their letters",
	"name the same file; the case is kept as it was written first",
	"NTFS compares names without their case"};

constexpr Limit symlink_permission{
	"symlink() and symlinkat() to anything but a directory",
	"fail with EPERM unless the user is an administrator or Developer Mode is on",
	"Windows allows symbolic links only with a privilege that ordinary users do not have; for directories the layer makes a junction"};

constexpr Limit permission_bits{
	"chmod(), umask() and the mode given to open() and mkdir()",
	"decide only whether the file can be written",
	"A Windows file has access lists instead of permission bits; the layer keeps the read-only attribute"};

constexpr Limit execute_permission{
	"access() with X_OK",
	"succeeds for every existing file",
	"NTFS has no permission bit that says whether a script can be run"};

constexpr Limit ownership{
	"chown(), fchown(), lchown() and fchownat()",
	"succeed only for the present owner and group",
	"Windows identifies owners by security identifiers, not by numbers"};

constexpr Limit data_before_a_reset{
	"recv(), read() and the like after the peer has reset a TCP connection",
	"fail with ECONNRESET at once, and what has arrived before is lost",
	"Windows drops it with the connection"};

constexpr Limit mapped_files{
	"unlink() of a file that is mapped",
	"fails with EBUSY",
	"Wine keeps a file as long as it is mapped, unlike Windows",
	Where::Wine};

constexpr Limit removed_directories{
	"openat() and mkdirat() with the descriptor of a directory that has been removed",
	"succeed as long as the descriptor is open",
	"Wine 9 keeps the directory until then, unlike Windows and later versions of Wine",
	Where::Wine9};

constexpr Limit unlinked_files{
	"fstat() of an open file whose name has been removed",
	"reports one name in st_nlink instead of none",
	"Wine 9 does not count it, unlike Windows and later versions of Wine",
	Where::Wine9};

constexpr Limit foreign_address{
	"bind() with the address of another machine",
	"succeeds",
	"Wine 9 does not check it, unlike Windows and later versions of Wine",
	Where::Wine9};

constexpr Limit keepalive_times{
	"setsockopt() and getsockopt() with TCP_KEEPIDLE, TCP_KEEPINTVL and TCP_KEEPCNT",
	"fail with ENOPROTOOPT",
	"Wine 9 does not know these options, unlike Windows and later versions of Wine",
	Where::Wine9};

} // namespace limits

} // namespace conformance
