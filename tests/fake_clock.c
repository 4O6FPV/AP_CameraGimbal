/* A camera clock for host tests, preloaded into camera-app (LD_PRELOAD): its
 * CLOCK_REALTIME starts at FAKE_CLOCK_START seconds since 1970 (default 100:
 * a camera clock unset since power-up) and runs with the host's, and
 * clock_settime moves it without needing, or changing, the host's clock. Waits
 * timed by the realtime clock are converted to the host's. The boot and
 * monotonic clocks are the host's. Build: cc -shared -fPIC -o fake_clock.so
 * fake_clock.c -ldl -lpthread */
#define _GNU_SOURCE
#include <dlfcn.h>
#include <errno.h>
#include <pthread.h>
#include <semaphore.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdlib.h>
#include <sys/time.h>
#include <time.h>

static int (*real_clock_gettime)(clockid_t, struct timespec *);
static int (*real_cond_init)(pthread_cond_t *, const pthread_condattr_t *);
static int (*real_cond_destroy)(pthread_cond_t *);
static int (*real_cond_timedwait)(pthread_cond_t *, pthread_mutex_t *, const struct timespec *);
static int (*real_cond_clockwait)(pthread_cond_t *, pthread_mutex_t *, clockid_t, const struct timespec *);
static int (*real_clock_nanosleep)(clockid_t, int, const struct timespec *, struct timespec *);
static int (*real_sem_timedwait)(sem_t *, const struct timespec *);
static _Atomic int64_t offset_ns; /* fake realtime minus the host's */
static pthread_once_t once = PTHREAD_ONCE_INIT;

/* Conditions timed by another clock than realtime (CLOCK_MONOTONIC). */
#define OTHER_CLOCK_SLOTS 1024
static pthread_cond_t *_Atomic other_clock[OTHER_CLOCK_SLOTS];

static int64_t to_ns(const struct timespec *t) { return (int64_t)t->tv_sec * 1000000000 + t->tv_nsec; }
static struct timespec from_ns(int64_t v)
{
    struct timespec t = {(time_t)(v / 1000000000), (long)(v % 1000000000)};
    if (t.tv_nsec < 0) { t.tv_nsec += 1000000000; t.tv_sec--; }
    return t;
}

static void setup(void)
{
    real_clock_gettime = (int (*)(clockid_t, struct timespec *))dlsym(RTLD_NEXT, "clock_gettime");
    real_cond_init = (int (*)(pthread_cond_t *, const pthread_condattr_t *))dlsym(RTLD_NEXT, "pthread_cond_init");
    real_cond_destroy = (int (*)(pthread_cond_t *))dlsym(RTLD_NEXT, "pthread_cond_destroy");
    real_cond_timedwait = (int (*)(pthread_cond_t *, pthread_mutex_t *, const struct timespec *))
        dlsym(RTLD_NEXT, "pthread_cond_timedwait");
    real_cond_clockwait = (int (*)(pthread_cond_t *, pthread_mutex_t *, clockid_t, const struct timespec *))
        dlsym(RTLD_NEXT, "pthread_cond_clockwait");
    real_clock_nanosleep = (int (*)(clockid_t, int, const struct timespec *, struct timespec *))
        dlsym(RTLD_NEXT, "clock_nanosleep");
    real_sem_timedwait = (int (*)(sem_t *, const struct timespec *))dlsym(RTLD_NEXT, "sem_timedwait");
    const char *start = getenv("FAKE_CLOCK_START");
    struct timespec host;
    real_clock_gettime(CLOCK_REALTIME, &host);
    const int64_t fake = start && *start ? (int64_t)(strtod(start, NULL) * 1e9) : INT64_C(100000000000);
    atomic_store(&offset_ns, fake - to_ns(&host));
}

static int64_t offset(void)
{
    pthread_once(&once, setup);
    return atomic_load(&offset_ns);
}

static int is_realtime(clockid_t clock)
{
    return clock == CLOCK_REALTIME || clock == CLOCK_REALTIME_COARSE;
}

int clock_gettime(clockid_t clock, struct timespec *value)
{
    const int64_t shift = offset();
    if (!is_realtime(clock)) return real_clock_gettime(clock, value);
    struct timespec host;
    if (real_clock_gettime(CLOCK_REALTIME, &host) < 0) return -1;
    *value = from_ns(to_ns(&host) + shift);
    return 0;
}

int clock_settime(clockid_t clock, const struct timespec *value)
{
    (void)offset();
    if (clock != CLOCK_REALTIME || value->tv_nsec < 0 || value->tv_nsec >= 1000000000) {
        errno = EINVAL;
        return -1;
    }
    struct timespec host;
    if (real_clock_gettime(CLOCK_REALTIME, &host) < 0) return -1;
    atomic_store(&offset_ns, to_ns(value) - to_ns(&host));
    return 0;
}

time_t time(time_t *result)
{
    struct timespec now;
    clock_gettime(CLOCK_REALTIME, &now);
    if (result) *result = now.tv_sec;
    return now.tv_sec;
}

int gettimeofday(struct timeval *restrict value, void *restrict zone)
{
    (void)zone;
    struct timespec now;
    if (clock_gettime(CLOCK_REALTIME, &now) < 0) return -1;
    value->tv_sec = now.tv_sec;
    value->tv_usec = now.tv_nsec / 1000;
    return 0;
}

int settimeofday(const struct timeval *value, const struct timezone *zone)
{
    (void)zone;
    if (!value) return 0;
    const struct timespec t = {value->tv_sec, value->tv_usec * 1000L};
    return clock_settime(CLOCK_REALTIME, &t);
}

int pthread_cond_init(pthread_cond_t *cond, const pthread_condattr_t *attr)
{
    (void)offset();
    clockid_t clock = CLOCK_REALTIME;
    if (attr) pthread_condattr_getclock(attr, &clock);
    for (unsigned i = 0; i < OTHER_CLOCK_SLOTS; i++) {
        pthread_cond_t *expected = cond;
        if (!is_realtime(clock)) {
            if (atomic_load(&other_clock[i]) == cond) break;
            expected = NULL;
            if (atomic_compare_exchange_strong(&other_clock[i], &expected, cond)) break;
        } else if (atomic_compare_exchange_strong(&other_clock[i], &expected, NULL)) {
            break;
        }
    }
    return real_cond_init(cond, attr);
}

int pthread_cond_destroy(pthread_cond_t *cond)
{
    (void)offset();
    for (unsigned i = 0; i < OTHER_CLOCK_SLOTS; i++) {
        pthread_cond_t *expected = cond;
        if (atomic_compare_exchange_strong(&other_clock[i], &expected, NULL)) break;
    }
    return real_cond_destroy(cond);
}

static int timed_by_realtime(pthread_cond_t *cond)
{
    for (unsigned i = 0; i < OTHER_CLOCK_SLOTS; i++)
        if (atomic_load(&other_clock[i]) == cond) return 0;
    return 1;
}

int pthread_cond_timedwait(pthread_cond_t *restrict cond, pthread_mutex_t *restrict mutex,
                           const struct timespec *restrict until)
{
    const int64_t shift = offset();
    if (!timed_by_realtime(cond)) return real_cond_timedwait(cond, mutex, until);
    const struct timespec host = from_ns(to_ns(until) - shift);
    return real_cond_timedwait(cond, mutex, &host);
}

int pthread_cond_clockwait(pthread_cond_t *restrict cond, pthread_mutex_t *restrict mutex, clockid_t clock,
                           const struct timespec *restrict until)
{
    const int64_t shift = offset();
    if (!is_realtime(clock)) return real_cond_clockwait(cond, mutex, clock, until);
    const struct timespec host = from_ns(to_ns(until) - shift);
    return real_cond_clockwait(cond, mutex, CLOCK_REALTIME, &host);
}

int clock_nanosleep(clockid_t clock, int flags, const struct timespec *request, struct timespec *remain)
{
    const int64_t shift = offset();
    if (!(flags & TIMER_ABSTIME) || !is_realtime(clock) || !request)
        return real_clock_nanosleep(clock, flags, request, remain);
    const struct timespec host = from_ns(to_ns(request) - shift);
    return real_clock_nanosleep(CLOCK_REALTIME, flags, &host, remain);
}

int sem_timedwait(sem_t *restrict semaphore, const struct timespec *restrict until)
{
    const int64_t shift = offset();
    const struct timespec host = from_ns(to_ns(until) - shift);
    return real_sem_timedwait(semaphore, &host);
}
