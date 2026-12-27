#pragma once

#include <unistd.h>
#include <sys/types.h>
#include <time.h>
#include <pthread.h>

#if defined(__PX4_POSIX)
__BEGIN_DECLS
__EXPORT int px4_clock_gettime(clockid_t clk_id, struct timespec *tp);
__END_DECLS
#else
#define px4_clock_gettime system_clock_gettime
#endif

#if defined(ENABLE_LOCKSTEP_SCHEDULER) || defined(__PX4_QURT)

__BEGIN_DECLS
__EXPORT int px4_clock_settime(clockid_t clk_id, const struct timespec *tp);
__END_DECLS

#else

#define px4_clock_settime system_clock_settime

#endif

__BEGIN_DECLS
__EXPORT int px4_usleep(useconds_t usec);
__END_DECLS

#if defined(ENABLE_LOCKSTEP_SCHEDULER)

__BEGIN_DECLS
__EXPORT unsigned int px4_sleep(unsigned int seconds);
__EXPORT int px4_pthread_cond_timedwait(pthread_cond_t *cond,
					pthread_mutex_t *mutex,
					const struct timespec *abstime);
__EXPORT int px4_pthread_cond_wait(pthread_cond_t *cond, pthread_mutex_t *mutex);
__EXPORT int px4_pthread_cond_signal(pthread_cond_t *cond);

/** Sleep while another thread of PX4 does what this one waits for. In wall time, because simulated time can stand still until then */
__EXPORT int px4_lockstep_usleep(useconds_t usec);
__END_DECLS

#else

#define px4_sleep system_sleep
#define px4_pthread_cond_timedwait system_pthread_cond_timedwait
#define px4_pthread_cond_wait pthread_cond_wait
#define px4_pthread_cond_signal pthread_cond_signal
#define px4_lockstep_usleep system_usleep

#endif
