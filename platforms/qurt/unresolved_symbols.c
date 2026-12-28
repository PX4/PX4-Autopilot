
#include <errno.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include <px4_log.h>
#include <qurt_alloc.h>
#include <termios.h>

#define MODULE_NAME "unresolved_symbols"

__attribute__((visibility("default"))) int __wrap_access(const char *pathname, int mode)
{
	if (mode & ~(R_OK | W_OK | X_OK)) {
		errno = EINVAL;
		return -1;
	}

	// Only existence checks are supported; stat() does not check file access permissions.
	if (mode != F_OK) {
		errno = ENOTSUP;
		return -1;
	}

	// SLPI's access() asserts. Use its filesystem stat() implementation instead.
	struct stat buffer;
	return stat(pathname, &buffer);
}

__attribute__((visibility("default"))) void free(void *ptr)
{
	qurt_free(ptr);
	ptr = 0;
}

__attribute__((visibility("default"))) void *malloc(size_t size)
{
	return qurt_malloc(size);
}

__attribute__((visibility("default"))) void *calloc(size_t nmemb, size_t size)
{
	PX4_ERR("Undefined calloc called");
	return (void *) 0;
}

__attribute__((visibility("default"))) void *realloc(void *ptr, size_t size)
{
	PX4_ERR("Undefined realloc called");
	return (void *) 0;
}

__attribute__((visibility("default"))) int nanosleep(const struct timespec *req, struct timespec *rem)
{
	PX4_ERR("Undefined nanosleep called");
	return -1;
}

__attribute__((visibility("default"))) int tcgetattr(int fd, struct termios *termiosp)
{
	PX4_ERR("Undefined tcgetattr called");
	return -1;
}

__attribute__((visibility("default"))) int cfsetspeed(struct termios *termiosp, speed_t speed)
{
	PX4_ERR("Undefined cfsetspeed called");
	return -1;
}

__attribute__((visibility("default"))) int tcsetattr(int fd, int options, const struct termios *termiosp)
{
	PX4_ERR("Undefined tcsetattr called");
	return -1;
}
