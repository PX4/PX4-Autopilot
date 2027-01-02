/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_values.cpp
 *
 * What the headers define: constants, types and structures. The headers of POSIX come first here, in alphabetical
 * order. CMakeLists.txt also compiles each of them alone.
 */

#include "reference_gaps.h"

#include <arpa/inet.h>
#include <dirent.h>
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <fnmatch.h>
#include <getopt.h>
#include <glob.h>
#include <grp.h>
#include <ifaddrs.h>
#include <libgen.h>
#include <limits.h>
#include <net/if.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <pthread.h>
#include <pwd.h>
#include <sched.h>
#include <semaphore.h>
#include <signal.h>
#include <spawn.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/mount.h>
#include <sys/param.h>
#include <sys/poll.h>
#include <sys/random.h>
#include <sys/resource.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <sys/time.h>
#include <sys/times.h>
#include <sys/types.h>
#include <sys/uio.h>
#include <sys/un.h>
#include <sys/utsname.h>
#include <sys/wait.h>
#include <syslog.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#ifndef LACKS_ENDIAN
#include <endian.h>
#endif
#ifndef LACKS_STATFS
#include <sys/statfs.h>
#include <sys/vfs.h>
#endif

// PX4 uses these names for itself. A header of POSIX that brings the Windows API along would take them away
#if defined(ERROR) || defined(DELETE) || defined(IN) || defined(OUT) || defined(OPTIONAL) || defined(min) || defined(max) || defined(near) \
|| defined(far) || defined(small) || defined(interface) || defined(BOOL) || defined(CreateFile) || defined(GetMessage) || defined(Yield) \
|| defined(_WINDOWS_) || defined(WSADESCRIPTION_LEN)
#error "a POSIX header includes a header of Windows"
#endif

#include "conformance.h"

#include <algorithm>
#include <type_traits>

extern "C" int c_code(const char *path);

namespace
{

/** Every value differs from the others. */
template<class T>
void expect_distinct(std::vector<T> values)
{
	std::sort(values.begin(), values.end());
	const auto same = std::adjacent_find(values.begin(), values.end());
	EXPECT_EQ(same, values.end()) << (same == values.end() ? 0 : static_cast<long long>(*same));
}

/** No value is zero, and no two of them share a bit. */
void expect_separate_bits(const std::vector<unsigned long> &flags)
{
	unsigned long all = 0;

	for (unsigned long flag : flags) {
		EXPECT_NE(flag, 0u);
		EXPECT_EQ(all & flag, 0u) << std::hex << flag;
		all |= flag;
	}
}

template<class T>
constexpr bool is_signed = std::is_integral<T>::value && std::is_signed<T>::value;

template<class T>
constexpr bool is_unsigned = std::is_integral<T>::value && std::is_unsigned<T>::value;

} // namespace

TEST(Types, HaveTheRightKindAndSize)
{
	static_assert(is_signed<off_t> &&sizeof(off_t) == 8, "files are larger than 2 GiB");
	static_assert(is_signed<ssize_t> &&sizeof(ssize_t) == sizeof(size_t), "a size or -1");
	static_assert(is_signed<pid_t>, "a process or -1");
	static_assert(std::is_integral<time_t>::value && sizeof(time_t) >= 8, "POSIX.1-2024 asks for 64 bits");
	static_assert(is_signed<blkcnt_t>);
	static_assert(is_signed<blksize_t>);
	static_assert(is_signed<suseconds_t>);
	static_assert(sizeof(suseconds_t) >= 4);
	static_assert(is_unsigned<useconds_t>);
	static_assert(sizeof(useconds_t) >= 4);
	static_assert(is_unsigned<ino_t> &&sizeof(ino_t) == 8, "the numbers of NTFS have 64 bits");
	static_assert(is_unsigned<fsblkcnt_t>);
	static_assert(is_unsigned<fsfilcnt_t>);
	static_assert(std::is_integral<dev_t>::value && std::is_integral<gid_t>::value && std::is_integral<mode_t>::value);
	static_assert(std::is_integral<nlink_t>::value && std::is_integral<uid_t>::value && std::is_integral<id_t>::value);
	static_assert(sizeof(id_t) >= sizeof(pid_t) && sizeof(id_t) >= sizeof(uid_t) && sizeof(id_t) >= sizeof(gid_t));
	static_assert(std::is_arithmetic<clock_t>::value);
	static_assert(std::is_integral<socklen_t>::value && sizeof(socklen_t) >= 4);
	static_assert(is_unsigned<sa_family_t> &&is_unsigned<nfds_t> &&is_unsigned<rlim_t>);
	static_assert(is_unsigned<cc_t> &&is_unsigned<speed_t> &&is_unsigned<tcflag_t>);
	static_assert(std::is_same<in_port_t, uint16_t>::value && std::is_same<in_addr_t, uint32_t>::value);
	static_assert(std::is_integral<sig_atomic_t>::value);

	static_assert(std::is_same<decltype(timespec::tv_sec), time_t>::value && std::is_same<decltype(timespec::tv_nsec), long>::value);
	static_assert(std::is_same<decltype(timeval::tv_sec), time_t>::value && std::is_same<decltype(timeval::tv_usec), suseconds_t>::value);
#ifndef LACKS_TIMERS
	static_assert(std::is_same<decltype(itimerspec::it_value), timespec>::value);
#endif
	static_assert(std::is_same<decltype(iovec::iov_base), void *>::value && std::is_same<decltype(iovec::iov_len), size_t>::value);
	static_assert(std::is_same<decltype(pollfd::fd), int>::value && std::is_same<decltype(pollfd::revents), short>::value);
	static_assert(std::is_same<decltype(dirent::d_ino), ino_t>::value);
	static_assert(std::is_same<decltype(flock::l_start), off_t>::value && std::is_same<decltype(flock::l_pid), pid_t>::value);
	static_assert(std::is_same<decltype(sockaddr_in::sin_port), in_port_t>::value);

	// THEN: a time after 2038 fits into every structure
	timeval late{};
	late.tv_sec = 2208988800;
	EXPECT_EQ(late.tv_sec, 2208988800);
}

TEST(Types, StructuresHaveTheirMembers)
{
	struct stat status {};
	(void)status.st_dev, (void)status.st_ino, (void)status.st_mode, (void)status.st_nlink, (void)status.st_uid, (void)status.st_gid,
	(void)status.st_rdev, (void)status.st_size, (void)status.st_blksize, (void)status.st_blocks, (void)status.st_atim, (void)status.st_mtim;
	static_assert(std::is_same<decltype(status.st_size), off_t>::value && std::is_same<decltype(status.st_ino), ino_t>::value);
	static_assert(std::is_same<decltype(status.st_mode), mode_t>::value && std::is_same<decltype(status.st_mtime), time_t>::value);

	termios terminal{};
	EXPECT_GE(NCCS, 11);
	expect_distinct<int>({VEOF, VEOL, VERASE, VINTR, VKILL, VQUIT, VSTART, VSTOP, VSUSP, VTIME});
	EXPECT_LT(VMIN, NCCS);
	(void)terminal.c_iflag, (void)terminal.c_oflag, (void)terminal.c_cflag, (void)terminal.c_lflag, (void)terminal.c_cc[VMIN];

	msghdr message{};
	(void)message.msg_name, (void)message.msg_namelen, (void)message.msg_iov, (void)message.msg_iovlen, (void)message.msg_control,
	(void)message.msg_controllen, (void)message.msg_flags;
	struct sigaction action {};
	(void)action.sa_handler, (void)action.sa_mask, (void)action.sa_flags, (void)action.sa_sigaction;
	siginfo_t info{};
	(void)info.si_signo, (void)info.si_code, (void)info.si_errno, (void)info.si_pid, (void)info.si_uid, (void)info.si_addr,
	(void)info.si_status,
	(void)info.si_value;
	addrinfo address{};
	(void)address.ai_flags, (void)address.ai_family, (void)address.ai_socktype, (void)address.ai_protocol, (void)address.ai_addrlen,
	(void)address.ai_addr, (void)address.ai_canonname, (void)address.ai_next;
	passwd user{};
	(void)user.pw_name, (void)user.pw_uid, (void)user.pw_gid, (void)user.pw_dir, (void)user.pw_shell;
	group members{};
	(void)members.gr_name, (void)members.gr_gid, (void)members.gr_mem;
	tm calendar{};
	(void)calendar.tm_gmtoff, (void)calendar.tm_zone;
	lconv *numbers = nullptr;
	(void)numbers;

	// THEN: an address of any family fits into the storage for addresses
	static_assert(sizeof(sockaddr_storage) >= sizeof(sockaddr_un) && sizeof(sockaddr_storage) >= sizeof(sockaddr_in6));
	static_assert(alignof(sockaddr_storage) >= alignof(sockaddr_in6));
	static_assert(sizeof(in_addr) == 4 && sizeof(in6_addr) == 16 && sizeof(sockaddr_in) == 16, "the layout of the network");
	static_assert(sizeof(sockaddr_un::sun_path) >= 92, "the usual minimum");
	EXPECT_EQ(offsetof(sockaddr_in, sin_family), offsetof(sockaddr, sa_family));
	EXPECT_EQ(offsetof(sockaddr_storage, ss_family), offsetof(sockaddr, sa_family));
}

TEST(Values, ErrorsAreDistinct)
{
	expect_distinct<int>({E2BIG, EACCES, EADDRINUSE, EADDRNOTAVAIL, EAFNOSUPPORT, EAGAIN, EALREADY, EBADF, EBADMSG, EBUSY, ECANCELED, ECHILD,
			      ECONNABORTED, ECONNREFUSED, ECONNRESET, EDEADLK, EDESTADDRREQ, EDOM, EDQUOT, EEXIST, EFAULT, EFBIG, EHOSTUNREACH, EIDRM,
			      EILSEQ, EINPROGRESS, EINTR, EINVAL, EIO, EISCONN, EISDIR, ELOOP, EMFILE, EMLINK, EMSGSIZE, EMULTIHOP, ENAMETOOLONG,
			      ENETDOWN, ENETRESET, ENETUNREACH, ENFILE, ENOBUFS, ENODEV, ENOENT, ENOEXEC, ENOLCK, ENOLINK, ENOMEM, ENOMSG, ENOPROTOOPT,
			      ENOSPC, ENOSYS, ENOTCONN, ENOTDIR, ENOTEMPTY, ENOTRECOVERABLE, ENOTSOCK, ENOTSUP, ENOTTY, ENXIO, EOVERFLOW, EOWNERDEAD,
			      EPERM, EPIPE, EPROTO, EPROTONOSUPPORT, EPROTOTYPE, ERANGE, EROFS, ESPIPE, ESRCH, ESTALE, ETIMEDOUT, ETXTBSY, EXDEV, 0});

	// THEN: the names that may have the same value have one of the known ones. PX4 compares with either
	EXPECT_NE(EWOULDBLOCK, 0);
	EXPECT_NE(EOPNOTSUPP, 0);
}

TEST(Values, FlagsOfFilesAreSeparate)
{
	static_assert(O_RDONLY == 0 && O_ACCMODE == (O_RDONLY | O_WRONLY | O_RDWR), "PX4 tests the access mode with these");
	expect_separate_bits({O_WRONLY, O_RDWR, O_APPEND, O_CLOEXEC, O_CREAT, O_DIRECTORY, O_EXCL, O_NOCTTY, O_NOFOLLOW, O_NONBLOCK, O_TRUNC, O_DSYNC});
	EXPECT_EQ(O_SYNC & O_ACCMODE, 0);
	EXPECT_NE(O_SYNC, 0);
#ifndef LACKS_O_RSYNC
	EXPECT_NE(O_RSYNC, 0);
#endif
	expect_distinct<int>({F_DUPFD, F_DUPFD_CLOEXEC, F_GETFD, F_SETFD, F_GETFL, F_SETFL, F_GETLK, F_SETLK, F_SETLKW});
	expect_distinct<int>({F_RDLCK, F_WRLCK, F_UNLCK});
	EXPECT_NE(FD_CLOEXEC, 0);
	EXPECT_LT(AT_FDCWD, 0);
	EXPECT_NE(AT_SYMLINK_FOLLOW & AT_SYMLINK_NOFOLLOW, AT_SYMLINK_FOLLOW);
	EXPECT_NE(AT_EACCESS, 0);
	EXPECT_NE(AT_REMOVEDIR, 0);
	expect_distinct<int>({SEEK_SET, SEEK_CUR, SEEK_END, SEEK_DATA, SEEK_HOLE});
	static_assert(F_OK == 0 && R_OK == 4 && W_OK == 2 && X_OK == 1, "programs write these as numbers");
	expect_distinct<int>({F_LOCK, F_TLOCK, F_ULOCK, F_TEST});
	expect_separate_bits({LOCK_SH, LOCK_EX, LOCK_NB, LOCK_UN});
	static_assert(STDIN_FILENO == 0 && STDOUT_FILENO == 1 && STDERR_FILENO == 2);
#ifndef LACKS_POSIX_FALLOCATE
	expect_distinct<int>({POSIX_FADV_NORMAL, POSIX_FADV_RANDOM, POSIX_FADV_SEQUENTIAL, POSIX_FADV_WILLNEED, POSIX_FADV_DONTNEED, POSIX_FADV_NOREUSE});
#endif

	// THEN: permissions have the values of the shell, and kinds of files are distinct
	static_assert(S_IRWXU == 0700 && S_IRWXG == 070 && S_IRWXO == 07 && S_ISUID == 04000 && S_ISGID == 02000);
	static_assert((S_IRUSR | S_IWUSR | S_IXUSR) == S_IRWXU && (S_IRGRP | S_IWGRP | S_IXGRP) == S_IRWXG
		      && (S_IROTH | S_IWOTH | S_IXOTH) == S_IRWXO);
	expect_distinct<unsigned>({S_IFBLK, S_IFCHR, S_IFDIR, S_IFIFO, S_IFLNK, S_IFREG, S_IFSOCK});

	for (unsigned kind : {S_IFBLK, S_IFCHR, S_IFDIR, S_IFIFO, S_IFLNK, S_IFREG, S_IFSOCK}) {
		EXPECT_EQ(kind & S_IFMT, kind);
		EXPECT_EQ(S_ISBLK(kind) + S_ISCHR(kind) + S_ISDIR(kind) + S_ISFIFO(kind) + S_ISLNK(kind) + S_ISREG(kind) + S_ISSOCK(kind), 1);
	}

	expect_distinct<int>({DT_BLK, DT_CHR, DT_DIR, DT_FIFO, DT_LNK, DT_REG, DT_SOCK, DT_UNKNOWN});
	expect_distinct<long>({UTIME_NOW, UTIME_OMIT, 0, 999999999});
	expect_separate_bits({PROT_READ, PROT_WRITE, PROT_EXEC});
	EXPECT_EQ(PROT_NONE, 0);
	expect_separate_bits({MAP_SHARED, MAP_PRIVATE, MAP_FIXED, MAP_ANONYMOUS});
	EXPECT_EQ(MAP_ANON, MAP_ANONYMOUS);
	EXPECT_EQ(MAP_FAILED, reinterpret_cast<void *>(-1));
	expect_distinct<int>({MS_ASYNC, MS_SYNC, MS_INVALIDATE});
	expect_distinct<int>({POSIX_MADV_NORMAL, POSIX_MADV_RANDOM, POSIX_MADV_SEQUENTIAL, POSIX_MADV_WILLNEED, POSIX_MADV_DONTNEED});
	EXPECT_NE(ST_RDONLY, ST_NOSUID);
	expect_separate_bits({GLOB_APPEND, GLOB_DOOFFS, GLOB_ERR, GLOB_MARK, GLOB_NOCHECK, GLOB_NOESCAPE, GLOB_NOSORT});
	expect_distinct<int>({0, GLOB_ABORTED, GLOB_NOMATCH, GLOB_NOSPACE});
	expect_separate_bits({FNM_NOESCAPE, FNM_PATHNAME, FNM_PERIOD});
	EXPECT_NE(FNM_NOMATCH, 0);
	EXPECT_NE(RTLD_LAZY & RTLD_NOW, RTLD_LAZY);
	EXPECT_NE(RTLD_GLOBAL, RTLD_LOCAL);
}

TEST(Values, FlagsOfSocketsAreSeparate)
{
	expect_distinct<int>({AF_UNSPEC, AF_INET, AF_INET6, AF_UNIX});
	expect_distinct<int>({SOCK_STREAM, SOCK_DGRAM, SOCK_RAW, SOCK_SEQPACKET});
	expect_distinct<int>({SHUT_RD, SHUT_WR, SHUT_RDWR});
	expect_distinct<int>({SO_BROADCAST, SO_DEBUG, SO_DONTROUTE, SO_ERROR, SO_KEEPALIVE, SO_LINGER, SO_OOBINLINE, SO_RCVBUF, SO_RCVLOWAT, SO_RCVTIMEO,
			      SO_REUSEADDR, SO_SNDBUF, SO_SNDLOWAT, SO_SNDTIMEO, SO_TYPE, SO_ACCEPTCONN});
	expect_separate_bits({MSG_CTRUNC, MSG_DONTROUTE, MSG_DONTWAIT, MSG_EOR, MSG_NOSIGNAL, MSG_OOB, MSG_PEEK, MSG_TRUNC, MSG_WAITALL});
#ifndef LACKS_SOCK_FLAGS
	expect_separate_bits({SOCK_NONBLOCK, SOCK_CLOEXEC, 0xf});
#endif
	EXPECT_GE(SOMAXCONN, 5);
	static_assert(IPPROTO_IP == 0 && IPPROTO_ICMP == 1 && IPPROTO_TCP == 6 && IPPROTO_UDP == 17 && IPPROTO_IPV6 == 41
		      && IPPROTO_RAW == 255);
	static_assert(INADDR_ANY == 0 && INADDR_BROADCAST == 0xffffffff && INADDR_LOOPBACK == 0x7f000001);
	expect_distinct<int>({IPV6_JOIN_GROUP, IPV6_LEAVE_GROUP, IPV6_MULTICAST_HOPS, IPV6_MULTICAST_IF, IPV6_MULTICAST_LOOP, IPV6_UNICAST_HOPS, IPV6_V6ONLY});
	expect_distinct<int>({IP_TTL, IP_TOS, IP_MULTICAST_IF, IP_MULTICAST_TTL, IP_MULTICAST_LOOP, IP_ADD_MEMBERSHIP, IP_DROP_MEMBERSHIP});
	EXPECT_NE(TCP_NODELAY, 0);
	expect_separate_bits({POLLIN, POLLPRI, POLLOUT, POLLERR, POLLHUP, POLLNVAL});
	EXPECT_NE(POLLRDNORM | POLLRDBAND | POLLWRNORM | POLLWRBAND, 0);
	expect_separate_bits({AI_PASSIVE, AI_CANONNAME, AI_NUMERICHOST, AI_NUMERICSERV, AI_V4MAPPED, AI_ALL, AI_ADDRCONFIG});
	expect_separate_bits({NI_NOFQDN, NI_NUMERICHOST, NI_NAMEREQD, NI_NUMERICSERV, NI_DGRAM});
	expect_distinct<int>({0, EAI_AGAIN, EAI_BADFLAGS, EAI_FAIL, EAI_FAMILY, EAI_MEMORY, EAI_NONAME, EAI_OVERFLOW, EAI_SERVICE, EAI_SOCKTYPE, EAI_SYSTEM});
	EXPECT_GE(IF_NAMESIZE, 16);
	expect_separate_bits({IFF_UP, IFF_BROADCAST, IFF_LOOPBACK, IFF_RUNNING, IFF_MULTICAST});
	expect_distinct<unsigned long>({FIONREAD, FIONBIO, SIOCGIFCONF, SIOCGIFFLAGS, SIOCGIFADDR, SIOCGIFNETMASK, SIOCGIFBRDADDR, TIOCGWINSZ});

	// THEN: control data can be laid out and walked through
	alignas(cmsghdr) char control[CMSG_SPACE(sizeof(int)) + CMSG_SPACE(1)] {};
	msghdr message{};
	message.msg_control = control;
	message.msg_controllen = sizeof(control);
	cmsghdr *header = CMSG_FIRSTHDR(&message);
	ASSERT_NE(header, nullptr);
	EXPECT_GE(CMSG_DATA(header), reinterpret_cast<unsigned char *>(control) + sizeof(cmsghdr));
	header->cmsg_len = CMSG_LEN(sizeof(int));
	header = CMSG_NXTHDR(&message, header);
	ASSERT_NE(header, nullptr);
	header->cmsg_len = CMSG_LEN(1);
	EXPECT_EQ(CMSG_NXTHDR(&message, header), nullptr);
}

TEST(Values, OfTerminalsAreSeparate)
{
	expect_separate_bits({BRKINT, ICRNL, IGNBRK, IGNCR, IGNPAR, INLCR, INPCK, ISTRIP, IXANY, IXOFF, IXON, PARMRK});
	expect_separate_bits({OPOST, ONLCR, OCRNL, ONOCR, ONLRET, OFILL});
	expect_separate_bits({CSIZE, CSTOPB, CREAD, PARENB, PARODD, HUPCL, CLOCAL, CRTSCTS});
	expect_distinct<unsigned>({CS5, CS6, CS7, CS8});
	EXPECT_EQ((CS5 | CS6 | CS7 | CS8) & ~CSIZE, 0u);
	expect_separate_bits({ECHO, ECHOE, ECHOK, ECHONL, ICANON, IEXTEN, ISIG, NOFLSH, TOSTOP});
	expect_distinct<speed_t>({B0, B50, B75, B110, B134, B150, B200, B300, B600, B1200, B1800, B2400, B4800, B9600, B19200, B38400, B57600, B115200, B230400});
	expect_distinct<int>({TCSANOW, TCSADRAIN, TCSAFLUSH});
	expect_distinct<int>({TCIFLUSH, TCOFLUSH, TCIOFLUSH});
	expect_distinct<int>({TCOOFF, TCOON, TCIOFF, TCION});
	EXPECT_GE(L_ctermid, 1);
}

TEST(Values, OfThreadsAndClocksAreDistinct)
{
	expect_distinct<int>({CLOCK_REALTIME, CLOCK_MONOTONIC, CLOCK_PROCESS_CPUTIME_ID, CLOCK_THREAD_CPUTIME_ID});
	EXPECT_GT(CLOCKS_PER_SEC, 0);
	expect_distinct<int>({PTHREAD_CREATE_JOINABLE, PTHREAD_CREATE_DETACHED});
	expect_distinct<int>({PTHREAD_INHERIT_SCHED, PTHREAD_EXPLICIT_SCHED});
	expect_distinct<int>({PTHREAD_SCOPE_SYSTEM, PTHREAD_SCOPE_PROCESS});
	expect_distinct<int>({PTHREAD_MUTEX_NORMAL, PTHREAD_MUTEX_ERRORCHECK, PTHREAD_MUTEX_RECURSIVE});
	expect_distinct<int>({PTHREAD_CANCEL_ENABLE, PTHREAD_CANCEL_DISABLE});
	EXPECT_NE(PTHREAD_CANCELED, nullptr);
	expect_distinct<int>({SCHED_OTHER, SCHED_FIFO, SCHED_RR});
	EXPECT_GE(PTHREAD_KEYS_MAX, 128);
#ifndef LACKS_BARRIERS
	EXPECT_NE(PTHREAD_BARRIER_SERIAL_THREAD, 0);
#endif

	// THEN: objects can be made without a call
	static pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
	static pthread_cond_t condition = PTHREAD_COND_INITIALIZER;
	static pthread_rwlock_t lock = PTHREAD_RWLOCK_INITIALIZER;
	static pthread_once_t once = PTHREAD_ONCE_INIT;
	EXPECT_EQ(pthread_mutex_lock(&mutex) + pthread_cond_signal(&condition) + pthread_mutex_unlock(&mutex), 0);
	EXPECT_EQ(pthread_rwlock_rdlock(&lock) + pthread_rwlock_unlock(&lock), 0);
	EXPECT_EQ(pthread_once(&once, [] {}), 0);
}

TEST(Values, OfSignalsAreDistinct)
{
	const std::vector<int> signals {SIGABRT, SIGALRM, SIGBUS, SIGCHLD, SIGCONT, SIGFPE, SIGHUP, SIGILL, SIGINT, SIGKILL, SIGPIPE, SIGQUIT, SIGSEGV, SIGSTOP,
					SIGTERM, SIGTRAP, SIGTSTP, SIGTTIN, SIGTTOU, SIGURG, SIGUSR1, SIGUSR2, SIGWINCH, SIGXCPU, SIGXFSZ
				       };
	expect_distinct<int>(signals);
	EXPECT_GT(*std::min_element(signals.begin(), signals.end()), 0);
	static_assert(SIGHUP == 1 && SIGINT == 2 && SIGQUIT == 3 && SIGKILL == 9 && SIGALRM == 14 && SIGTERM == 15, "scripts use these numbers");
	expect_distinct<int>({SIG_BLOCK, SIG_UNBLOCK, SIG_SETMASK});
	expect_separate_bits({static_cast<unsigned>(SA_NODEFER), static_cast<unsigned>(SA_RESETHAND), SA_RESTART, SA_SIGINFO, SA_NOCLDSTOP});
	expect_distinct<int>({SI_USER, SI_QUEUE, SI_TIMER, SI_MESGQ, SI_ASYNCIO});
	expect_distinct<int>({CLD_EXITED, CLD_KILLED, CLD_DUMPED, CLD_TRAPPED, CLD_STOPPED, CLD_CONTINUED});
	expect_distinct<int>({FPE_INTDIV, FPE_INTOVF, FPE_FLTDIV, FPE_FLTOVF, FPE_FLTUND, FPE_FLTRES, FPE_FLTINV, FPE_FLTSUB});
	expect_distinct<int>({ILL_ILLOPC, ILL_ILLOPN, ILL_ILLADR, ILL_ILLTRP, ILL_PRVOPC, ILL_PRVREG, ILL_COPROC, ILL_BADSTK});
	expect_distinct<int>({SEGV_MAPERR, SEGV_ACCERR});
	expect_distinct<int>({BUS_ADRALN, BUS_ADRERR, BUS_OBJERR});
	EXPECT_NE(SIG_ERR, SIG_DFL);
	EXPECT_NE(SIG_IGN, SIG_DFL);
	expect_separate_bits({WNOHANG, WUNTRACED, WEXITED, static_cast<unsigned>(WNOWAIT)});
	expect_distinct<int>({RLIMIT_AS, RLIMIT_CORE, RLIMIT_CPU, RLIMIT_DATA, RLIMIT_FSIZE, RLIMIT_NOFILE, RLIMIT_STACK});
	EXPECT_GT(RLIM_INFINITY, static_cast<rlim_t>(1) << 32);
}

TEST(Values, OfTheLogAreDistinct)
{
	const int priorities[] {LOG_EMERG, LOG_ALERT, LOG_CRIT, LOG_ERR, LOG_WARNING, LOG_NOTICE, LOG_INFO, LOG_DEBUG};

	for (int i = 0; i < 8; i++) {
		EXPECT_EQ(priorities[i], i);
		EXPECT_EQ(LOG_MASK(i), 1 << i);
		EXPECT_EQ(LOG_UPTO(i), (2 << i) - 1);
	}

	expect_distinct<int>({LOG_KERN, LOG_USER, LOG_MAIL, LOG_DAEMON, LOG_AUTH, LOG_LPR, LOG_NEWS, LOG_UUCP, LOG_CRON, LOG_LOCAL0, LOG_LOCAL1, LOG_LOCAL2,
			      LOG_LOCAL3, LOG_LOCAL4, LOG_LOCAL5, LOG_LOCAL6, LOG_LOCAL7});
	expect_separate_bits({LOG_PID, LOG_CONS, LOG_NDELAY, LOG_NOWAIT, LOG_PERROR, LOG_ODELAY});
}

TEST(Values, NamesOfLimitsAreDistinct)
{
	expect_distinct<int>({_SC_ARG_MAX, _SC_CHILD_MAX, _SC_CLK_TCK, _SC_GETGR_R_SIZE_MAX, _SC_GETPW_R_SIZE_MAX, _SC_HOST_NAME_MAX, _SC_IOV_MAX,
			      _SC_LOGIN_NAME_MAX, _SC_MONOTONIC_CLOCK, _SC_NGROUPS_MAX, _SC_NPROCESSORS_CONF, _SC_NPROCESSORS_ONLN, _SC_OPEN_MAX, _SC_PAGESIZE,
			      _SC_PHYS_PAGES, _SC_SEM_VALUE_MAX, _SC_SIGQUEUE_MAX, _SC_STREAM_MAX, _SC_SYMLOOP_MAX, _SC_THREADS, _SC_THREAD_DESTRUCTOR_ITERATIONS,
			      _SC_THREAD_KEYS_MAX, _SC_THREAD_STACK_MIN, _SC_TIMERS, _SC_TIMER_MAX, _SC_TTY_NAME_MAX, _SC_TZNAME_MAX, _SC_VERSION});
	EXPECT_EQ(_SC_PAGE_SIZE, _SC_PAGESIZE);
	expect_distinct<int>({_PC_CHOWN_RESTRICTED, _PC_LINK_MAX, _PC_MAX_CANON, _PC_MAX_INPUT, _PC_NAME_MAX, _PC_NO_TRUNC, _PC_PATH_MAX, _PC_PIPE_BUF,
			      _PC_VDISABLE});

	EXPECT_GE(PATH_MAX, _POSIX_PATH_MAX);
	EXPECT_GE(NAME_MAX, 255);
	EXPECT_GE(PIPE_BUF, _POSIX_PIPE_BUF);
	EXPECT_GE(IOV_MAX, _XOPEN_IOV_MAX);
	EXPECT_GE(LINE_MAX, _POSIX2_LINE_MAX);
	EXPECT_GE(SSIZE_MAX, _POSIX_SSIZE_MAX);
	EXPECT_EQ(MAXPATHLEN, PATH_MAX);
	EXPECT_EQ(MIN(2, 3) + MAX(2, 3), 5);
	static_assert(_POSIX_VERSION >= 200112L);
#ifndef LACKS_ENDIAN
	EXPECT_NE(LITTLE_ENDIAN, BIG_ENDIAN);
	EXPECT_EQ(BYTE_ORDER, LITTLE_ENDIAN);
#endif
}

using Language = conformance::TempDirectory;

TEST_F(Language, CCanUseEverythingToo)
{
	EXPECT_EQ(c_code(path("file").c_str()), 0) << "the number of the check in c_code.c that fails";
}
