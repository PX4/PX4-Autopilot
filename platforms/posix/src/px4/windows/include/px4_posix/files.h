/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file files.h
 *
 * What <unistd.h>, <fcntl.h> and <stdio.h> forward to for names and contents of files, and the
 * functions of <unistd.h> for files, processes and ids.
 *
 * Limits against POSIX, all of them set by the file systems of Windows:
 *
 *  - Names differ in more than upper and lower case: "Log" and "log" are the same file. NTFS keeps
 *    the spelling of the first one.
 *  - A name cannot have the characters < > : " | ? * \ or one below 32: EILSEQ.
 *  - Who may open a file is up to the access list that it inherits from its directory. Of the mode
 *    of open(), chmod() and umask(), only the permission of the owner to write has a counterpart,
 *    the read-only attribute. stat() shows what is in effect.
 *  - A symbolic link to a file needs Developer Mode or an administrator, otherwise EPERM. One to a
 *    directory works for every user. FAT has neither, and no hard links.
 *  - On FAT, on network shares and under Wine before version 10, a file that is removed while it is
 *    open keeps a hidden name in its directory until it is closed, and a directory keeps its own. So
 *    rmdir() of the directory above fails until then. NFS does the same on other systems.
 *  - The working directory has at most 258 characters, or chdir() fails with ENAMETOOLONG. Other
 *    paths may have PATH_MAX.
 *  - The working directory cannot have a dot or a space at its end, a directory with one dot at the
 *    end above it, or the name of a device, such as "nul": ENOENT. Windows would go to another one.
 */

#pragma once

#include <px4_posix/configuration.h>
#include <px4_posix/linkage.h>

#include <stddef.h>
#include <stdlib.h> // _exit()
#include <sys/types.h>

struct flock;

PX4_POSIX_C_BEGIN

// `directory` is where a relative path starts: a descriptor or AT_FDCWD. `flags` are those of the
// function that has "at" in its name

int px4_posix_open(int directory, const char *path, int flags, mode_t mode);
int px4_posix_lock(int fd, int command, struct flock *lock);
int px4_posix_fadvise(int fd, off_t offset, off_t length, int advice);
int px4_posix_fallocate(int fd, off_t offset, off_t length);

int px4_posix_access(int directory, const char *path, int mode, int flags);
int px4_posix_chdir(const char *path);
int px4_posix_chown(int directory, const char *path, uid_t owner, gid_t group, int flags);
int px4_posix_fchdir(int fd);
int px4_posix_fchown(int fd, uid_t owner, gid_t group);
int px4_posix_fsync(int fd);
int px4_posix_ftruncate(int fd, off_t length);
char *px4_posix_getcwd(char *buffer, size_t size);
int px4_posix_link(int directory, const char *path, int new_directory, const char *new_path, int flags);
int px4_posix_lockf(int fd, int command, off_t size);
off_t px4_posix_lseek(int fd, off_t offset, int whence);
int px4_posix_pipe(int fds[2], int flags);
ssize_t px4_posix_pread(int fd, void *buffer, size_t count, off_t offset);
ssize_t px4_posix_pwrite(int fd, const void *buffer, size_t count, off_t offset);
ssize_t px4_posix_readlink(int directory, const char *path, char *buffer, size_t size);
int px4_posix_rmdir(const char *path);
int px4_posix_symlink(const char *target, int directory, const char *path);
void px4_posix_sync(void);
int px4_posix_truncate(const char *path, off_t length);
int px4_posix_unlink(int directory, const char *path, int flags);

size_t px4_posix_confstr(int name, char *buffer, size_t size);
long px4_posix_fpathconf(int fd, int name);
int px4_posix_getentropy(void *buffer, size_t size);
gid_t px4_posix_getgid(void);
int px4_posix_getgroups(int size, gid_t *list);
long px4_posix_gethostid(void);
int px4_posix_gethostname(char *name, size_t size);
char *px4_posix_getlogin(void);
int px4_posix_getlogin_r(char *buffer, size_t size);
pid_t px4_posix_getpid(void);
pid_t px4_posix_getppid(void);
uid_t px4_posix_getuid(void);
long px4_posix_pathconf(const char *path, int name);
void px4_posix_swab(const void *from, void *to, ssize_t count);
long px4_posix_sysconf(int name);

int px4_posix_getopt(int argc, char *const argv[], const char *options);
extern char *optarg;
extern int opterr;
extern int optind;
extern int optopt;

extern char **environ;

PX4_POSIX_C_END

// <unistd.h>

#define F_OK 0
#define X_OK 1
#define W_OK 2
#define R_OK 4

#ifndef SEEK_SET // the same values are in the <stdio.h> of the runtime
#define SEEK_SET 0
#define SEEK_CUR 1
#define SEEK_END 2
#endif
#define SEEK_DATA 3
#define SEEK_HOLE 4

#define F_ULOCK 0
#define F_LOCK  1
#define F_TLOCK 2
#define F_TEST  3

#define PX4_POSIX_AT_FDCWD (-100) // AT_FDCWD belongs to <fcntl.h>

#if !defined(__cplusplus) && !defined(_WINSOCKAPI_)
#define _WINSOCKAPI_ // in C, the gethostname() of a <windows.h> that comes later would clash with this one
#endif

PX4_POSIX_INLINE_BEGIN

PX4_POSIX_INLINE int access(const char *path, int mode) { return px4_posix_access(PX4_POSIX_AT_FDCWD, path, mode, 0); }
PX4_POSIX_INLINE int chdir(const char *path) { return px4_posix_chdir(path); }

PX4_POSIX_INLINE int chown(const char *path, uid_t owner, gid_t group)
{
	return px4_posix_chown(PX4_POSIX_AT_FDCWD, path, owner, group, 0);
}

PX4_POSIX_INLINE int faccessat(int directory, const char *path, int mode, int flags)
{
	return px4_posix_access(directory, path, mode, flags);
}

PX4_POSIX_INLINE int fchdir(int fd) { return px4_posix_fchdir(fd); }
PX4_POSIX_INLINE int fchown(int fd, uid_t owner, gid_t group) { return px4_posix_fchown(fd, owner, group); }

PX4_POSIX_INLINE int fchownat(int directory, const char *path, uid_t owner, gid_t group, int flags)
{
	return px4_posix_chown(directory, path, owner, group, flags);
}

PX4_POSIX_INLINE int fdatasync(int fd) { return px4_posix_fsync(fd); }
PX4_POSIX_INLINE int fsync(int fd) { return px4_posix_fsync(fd); }
PX4_POSIX_INLINE int ftruncate(int fd, off_t length) { return px4_posix_ftruncate(fd, length); }
PX4_POSIX_INLINE char *getcwd(char *buffer, size_t size) { return px4_posix_getcwd(buffer, size); }

PX4_POSIX_INLINE int lchown(const char *path, uid_t owner, gid_t group)
{
	return px4_posix_chown(PX4_POSIX_AT_FDCWD, path, owner, group, 0x0100); // AT_SYMLINK_NOFOLLOW
}

PX4_POSIX_INLINE int link(const char *path, const char *new_path)
{
	return px4_posix_link(PX4_POSIX_AT_FDCWD, path, PX4_POSIX_AT_FDCWD, new_path, 0);
}

PX4_POSIX_INLINE int linkat(int directory, const char *path, int new_directory, const char *new_path, int flags)
{
	return px4_posix_link(directory, path, new_directory, new_path, flags);
}

PX4_POSIX_INLINE int lockf(int fd, int command, off_t size) { return px4_posix_lockf(fd, command, size); }
PX4_POSIX_INLINE off_t lseek(int fd, off_t offset, int whence) { return px4_posix_lseek(fd, offset, whence); }
PX4_POSIX_INLINE int pipe(int fds[2]) { return px4_posix_pipe(fds, 0); }
PX4_POSIX_INLINE int pipe2(int fds[2], int flags) { return px4_posix_pipe(fds, flags); }

PX4_POSIX_INLINE ssize_t pread(int fd, void *buffer, size_t count, off_t offset)
{
	return px4_posix_pread(fd, buffer, count, offset);
}

PX4_POSIX_INLINE ssize_t pwrite(int fd, const void *buffer, size_t count, off_t offset)
{
	return px4_posix_pwrite(fd, buffer, count, offset);
}

PX4_POSIX_INLINE ssize_t readlink(const char *path, char *buffer, size_t size)
{
	return px4_posix_readlink(PX4_POSIX_AT_FDCWD, path, buffer, size);
}

PX4_POSIX_INLINE ssize_t readlinkat(int directory, const char *path, char *buffer, size_t size)
{
	return px4_posix_readlink(directory, path, buffer, size);
}

PX4_POSIX_INLINE int rmdir(const char *path) { return px4_posix_rmdir(path); }

PX4_POSIX_INLINE int symlinkat(const char *target, int directory, const char *path)
{
	return px4_posix_symlink(target, directory, path);
}

PX4_POSIX_INLINE void sync(void) { px4_posix_sync(); }
PX4_POSIX_INLINE int truncate(const char *path, off_t length) { return px4_posix_truncate(path, length); }
PX4_POSIX_INLINE int unlink(const char *path) { return px4_posix_unlink(PX4_POSIX_AT_FDCWD, path, 0); }
PX4_POSIX_INLINE int unlinkat(int directory, const char *path, int flags) { return px4_posix_unlink(directory, path, flags); }

/**
 * Makes a link. `target` may name something that does not exist.
 *
 * Without the right to make symbolic links, a link to a directory becomes a junction. That is a link
 * too, for readlink(), lstat() and unlink() and for other programs, but it leads to one place for
 * good: a relative target is resolved here and not when the link is used. Under the same condition a
 * link to a file, or to nothing, fails with EPERM.
 */
PX4_POSIX_INLINE int symlink(const char *target, const char *path)
{
	return px4_posix_symlink(target, PX4_POSIX_AT_FDCWD, path);
}

PX4_POSIX_INLINE size_t confstr(int name, char *buffer, size_t size) { return px4_posix_confstr(name, buffer, size); }
PX4_POSIX_INLINE long fpathconf(int fd, int name) { return px4_posix_fpathconf(fd, name); }
PX4_POSIX_INLINE gid_t getegid(void) { return px4_posix_getgid(); }
PX4_POSIX_INLINE int getentropy(void *buffer, size_t size) { return px4_posix_getentropy(buffer, size); }
PX4_POSIX_INLINE uid_t geteuid(void) { return px4_posix_getuid(); }
PX4_POSIX_INLINE gid_t getgid(void) { return px4_posix_getgid(); }
PX4_POSIX_INLINE int getgroups(int size, gid_t *list) { return px4_posix_getgroups(size, list); }
PX4_POSIX_INLINE long gethostid(void) { return px4_posix_gethostid(); }
#if defined(__cplusplus) || !defined(WSADESCRIPTION_LEN) // in C, the header of Winsock has declared its own
PX4_POSIX_INLINE int gethostname(char *name, size_t size) { return px4_posix_gethostname(name, size); }
#endif
PX4_POSIX_INLINE char *getlogin(void) { return px4_posix_getlogin(); }
PX4_POSIX_INLINE int getlogin_r(char *buffer, size_t size) { return px4_posix_getlogin_r(buffer, size); }
PX4_POSIX_INLINE int getopt(int argc, char *const argv[], const char *options) { return px4_posix_getopt(argc, argv, options); }
PX4_POSIX_INLINE int getpagesize(void) { return (int)px4_posix_sysconf(_SC_PAGESIZE); }
PX4_POSIX_INLINE pid_t getpid(void) { return px4_posix_getpid(); }
PX4_POSIX_INLINE pid_t getppid(void) { return px4_posix_getppid(); }
PX4_POSIX_INLINE uid_t getuid(void) { return px4_posix_getuid(); }
PX4_POSIX_INLINE long pathconf(const char *path, int name) { return px4_posix_pathconf(path, name); }
PX4_POSIX_INLINE void swab(const void *from, void *to, ssize_t count) { px4_posix_swab(from, to, count); }
PX4_POSIX_INLINE long sysconf(int name) { return px4_posix_sysconf(name); }

PX4_POSIX_INLINE int getresgid(gid_t *real, gid_t *effective, gid_t *saved)
{
	*real = *effective = *saved = px4_posix_getgid();
	return 0;
}

PX4_POSIX_INLINE int getresuid(uid_t *real, uid_t *effective, uid_t *saved)
{
	*real = *effective = *saved = px4_posix_getuid();
	return 0;
}

PX4_POSIX_INLINE_END
