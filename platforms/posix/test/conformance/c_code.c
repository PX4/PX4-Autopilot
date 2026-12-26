/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file c_code.c
 *
 * PX4 is also written in C. This file uses functions of every part of POSIX from C and returns the number of the
 * first check that fails, or 0.
 */

#include <sys/time.h>

/* Older code expects select() here, so this comes before the other headers */
typedef int select_function(int, fd_set *, fd_set *, fd_set *, struct timeval *);
static select_function *const select_of_time_h = select;

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

int c_code(const char *path);

static pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
static int counter;
static atomic_int atomic_counter;

static void *count(void *argument)
{
	for (int i = 0; i < 1000; i++) {
		pthread_mutex_lock(&mutex);
		counter++;
		pthread_mutex_unlock(&mutex);
		atomic_fetch_add(&atomic_counter, 1);
	}

	return argument;
}

int c_code(const char *path)
{
	int check = 0;
	char data[10] = {0};
	struct stat status;

#define CHECK(condition) do { check++; if (!(condition)) { return check; } } while (0)

	int fd = open(path, O_CREAT | O_EXCL | O_RDWR, 0644);
	CHECK(fd >= 0);
	CHECK(write(fd, "abc", 3) == 3);
	CHECK(lseek(fd, 0, SEEK_SET) == 0 && read(fd, data, sizeof(data)) == 3 && strcmp(data, "abc") == 0);
	CHECK(fstat(fd, &status) == 0 && status.st_size == 3 && S_ISREG(status.st_mode));
	CHECK(fcntl(fd, F_SETFD, FD_CLOEXEC) == 0 && fcntl(fd, F_GETFD) == FD_CLOEXEC);
	CHECK(close(fd) == 0 && close(fd) == -1 && errno == EBADF);
	CHECK(unlink(path) == 0 && access(path, F_OK) == -1 && errno == ENOENT);

	int fds[2];
	CHECK(pipe(fds) == 0);
	struct pollfd entry = {fds[0], POLLIN, 0};
	CHECK(poll(&entry, 1, 0) == 0 && write(fds[1], "x", 1) == 1 && poll(&entry, 1, 1000) == 1 && entry.revents == POLLIN);
	int available = 0;
	CHECK(ioctl(fds[0], FIONREAD, &available) == 0 && available == 1);
	fd_set set;
	FD_ZERO(&set);
	FD_SET(fds[0], &set);
	CHECK(select_of_time_h(fds[0] + 1, &set, NULL, NULL, NULL) == 1 && FD_ISSET(fds[0], &set));
	close(fds[0]);
	close(fds[1]);

	fd = socket(AF_INET, SOCK_DGRAM, 0);
	struct sockaddr_in address = {0};
	address.sin_family = AF_INET;
	address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
	socklen_t length = sizeof(address);
	CHECK(bind(fd, (struct sockaddr *)&address, length) == 0 && getsockname(fd, (struct sockaddr *)&address, &length) == 0);
	CHECK(sendto(fd, "me", 2, 0, (struct sockaddr *)&address, length) == 2 && recv(fd, data, sizeof(data), 0) == 2);
	close(fd);

	pthread_t threads[4];
	counter = 0;
	atomic_init(&atomic_counter, 0);

	for (int i = 0; i < 4; i++) {
		CHECK(pthread_create(&threads[i], NULL, count, NULL) == 0);
	}

	for (int i = 0; i < 4; i++) {
		CHECK(pthread_join(threads[i], NULL) == 0);
	}

	CHECK(counter == 4000 && atomic_load(&atomic_counter) == 4000);

	struct timespec before, after;
	const struct timespec pause = {0, 1000000};
	CHECK(clock_gettime(CLOCK_MONOTONIC, &before) == 0 && nanosleep(&pause, NULL) == 0 && clock_gettime(CLOCK_MONOTONIC, &after) == 0);
	CHECK((after.tv_sec - before.tv_sec) * 1000000000LL + after.tv_nsec - before.tv_nsec >= 1000000);
	sigset_t signals;
	CHECK(sigemptyset(&signals) == 0 && sigaddset(&signals, SIGINT) == 0 && sigismember(&signals, SIGINT) == 1);
	char *copy = strdup("copy");
	CHECK(copy != NULL && strcmp(copy, "copy") == 0);
	free(copy);
	return 0;
}
