/* A failing card for host tests, preloaded into camera-app (LD_PRELOAD): to a
 * file whose name ends with FAIL_WRITES_SUFFIX, the first FAIL_WRITES_AFTER
 * pwrite calls succeed and later ones fail with EIO; other files are
 * untouched. And the first FAIL_EXCL_COUNT new files (O_CREAT | O_EXCL) whose
 * names end with FAIL_EXCL_SUFFIX find their names taken: each is made first,
 * holding "an older file", as a file of an earlier start would be, and the
 * open fails with EEXIST. Build: cc -shared -fPIC -o fail_writes.so
 * fail_writes.c -ldl */
#define _GNU_SOURCE
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <stdarg.h>
#include <stdatomic.h>
#include <stdlib.h>
#include <string.h>
#include <sys/types.h>
#include <unistd.h>

#define SLOTS 4096
static atomic_bool failing_file[SLOTS];
static atomic_llong calls[SLOTS];

static void note(int fd, const char *path)
{
    if (fd < 0 || fd >= SLOTS) return;
    const char *suffix = getenv("FAIL_WRITES_SUFFIX");
    const size_t n = strlen(path), m = suffix ? strlen(suffix) : 0;
    atomic_store(&calls[fd], 0);
    atomic_store(&failing_file[fd], m && n >= m && !strcmp(path + n - m, suffix));
}

static atomic_int taken;

/* Whether this new file finds its name taken (FAIL_EXCL_*). */
static int name_taken(const char *path, int flags)
{
    const char *suffix = getenv("FAIL_EXCL_SUFFIX"), *count = getenv("FAIL_EXCL_COUNT");
    const size_t n = strlen(path), m = suffix ? strlen(suffix) : 0;
    if (!(flags & O_CREAT) || !(flags & O_EXCL) || !m || n < m || strcmp(path + n - m, suffix)) return 0;
    return atomic_fetch_add(&taken, 1) < atoi(count ? count : "0");
}

static int opened(const char *name, const char *path, int flags, va_list ap)
{
    /* O_TMPFILE includes O_DIRECTORY: a folder opened alone passes no mode. */
    const int takes_mode = (flags & O_CREAT) || (flags & O_TMPFILE) == O_TMPFILE;
    mode_t mode = takes_mode ? (mode_t)va_arg(ap, int) : 0;
    int (*real)(const char *, int, ...) = (int (*)(const char *, int, ...))dlsym(RTLD_NEXT, name);
    if (name_taken(path, flags)) {
        const int older = real(path, O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0644);
        if (older >= 0) {
            static const char text[] = "an older file\n";
            if (write(older, text, sizeof(text) - 1) < 0) { /* the name is taken all the same */ }
            close(older);
        }
        errno = EEXIST;
        return -1;
    }
    const int fd = real(path, flags, mode);
    note(fd, path);
    return fd;
}
int open(const char *path, int flags, ...)
{
    va_list ap; va_start(ap, flags);
    const int fd = opened("open", path, flags, ap);
    va_end(ap); return fd;
}
int open64(const char *path, int flags, ...)
{
    va_list ap; va_start(ap, flags);
    const int fd = opened("open64", path, flags, ap);
    va_end(ap); return fd;
}

static int refuse(int fd)
{
    if (fd < 0 || fd >= SLOTS || !atomic_load(&failing_file[fd])) return 0;
    const char *after = getenv("FAIL_WRITES_AFTER");
    if (atomic_fetch_add(&calls[fd], 1) < atoll(after ? after : "0")) return 0;
    errno = EIO;
    return 1;
}
ssize_t pwrite(int fd, const void *data, size_t size, off_t at)
{
    if (refuse(fd)) return -1;
    ssize_t (*real)(int, const void *, size_t, off_t) =
        (ssize_t (*)(int, const void *, size_t, off_t))dlsym(RTLD_NEXT, "pwrite");
    return real(fd, data, size, at);
}
ssize_t pwrite64(int fd, const void *data, size_t size, off64_t at)
{
    if (refuse(fd)) return -1;
    ssize_t (*real)(int, const void *, size_t, off64_t) =
        (ssize_t (*)(int, const void *, size_t, off64_t))dlsym(RTLD_NEXT, "pwrite64");
    return real(fd, data, size, at);
}
