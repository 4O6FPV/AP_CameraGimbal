/* A FAT card for host tests, preloaded into camera-app (LD_PRELOAD): a file
 * under FAT_CARD_ROOT (one folder, or several joined by ':') is on FAT
 * (msdos) as fstatfs reports it, so that a recording there continues in
 * _partNNNN files, past CAMERA_APP_RECORD_SEGMENT_BYTES. And as Linux's FAT
 * and exFAT drivers number inodes, a regular file there keeps its inode
 * number only while it is in the inode cache: here it drops out of it each
 * time its last descriptor in this process closes, so that stat, lstat,
 * fstatat and fstat find another number from then on, until it is opened and
 * closed again. While it is open its number holds. Other files are as they
 * are. Build: cc -shared -fPIC -o fat_card.so fat_card.c -ldl -lpthread */
#define _GNU_SOURCE
#include <dlfcn.h>
#include <fcntl.h>
#include <limits.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/statfs.h>
#include <unistd.h>

#define MSDOS_MAGIC 0x4d44
#define MAX_FDS 4096
#define MAX_FILES 4096

/* Whether the absolute path is under FAT_CARD_ROOT. */
static int under_card(const char *path)
{
    const char *roots = getenv("FAT_CARD_ROOT");
    if (!roots || !*roots || !path || path[0] != '/') return 0;
    for (const char *root = roots; *root;) {
        const char *end = strchr(root, ':');
        const size_t m = end ? (size_t)(end - root) : strlen(root);
        if (m && !strncmp(path, root, m) && path[m] == '/') return 1;
        if (!end) break;
        root = end + 1;
    }
    return 0;
}

/* Whether the file open as fd is under FAT_CARD_ROOT. */
static int on_card(int fd)
{
    char link[64], target[PATH_MAX];
    snprintf(link, sizeof(link), "/proc/self/fd/%d", fd);
    const ssize_t n = readlink(link, target, sizeof(target) - 1);
    if (n <= 0) return 0;
    target[n] = '\0';
    return under_card(target);
}

/* path, made absolute from dirfd (or the working folder), into out. */
static const char *absolute(int dirfd, const char *path, char *out, size_t size)
{
    if (!path) return NULL;
    if (path[0] == '/') return path;
    char base[PATH_MAX];
    if (dirfd == AT_FDCWD) {
        if (!getcwd(base, sizeof(base))) return NULL;
    } else {
        char link[64];
        snprintf(link, sizeof(link), "/proc/self/fd/%d", dirfd);
        const ssize_t n = readlink(link, base, sizeof(base) - 1);
        if (n <= 0) return NULL;
        base[n] = '\0';
    }
    if (snprintf(out, size, "%s/%s", base, path) >= (int)size) return NULL;
    return out;
}

int fstatfs(int fd, struct statfs *fs)
{
    int (*real)(int, struct statfs *) = (int (*)(int, struct statfs *))dlsym(RTLD_NEXT, "fstatfs");
    const int result = real(fd, fs);
    if (result == 0 && on_card(fd)) fs->f_type = MSDOS_MAGIC;
    return result;
}

int fstatfs64(int fd, struct statfs64 *fs)
{
    int (*real)(int, struct statfs64 *) = (int (*)(int, struct statfs64 *))dlsym(RTLD_NEXT, "fstatfs64");
    const int result = real(fd, fs);
    if (result == 0 && on_card(fd)) fs->f_type = MSDOS_MAGIC;
    return result;
}

/* ---- inode numbers ---- */

/* A regular file on the card, by its real device and inode: how many of this
 * process's descriptors have it open, whether it has dropped out of the
 * cache since the last of them closed, and the generation its number is
 * made with (0: its real number). */
struct card_file { dev_t dev; ino_t ino; unsigned open; int dropped; unsigned long generation; };
static struct card_file card_files[MAX_FILES];
static unsigned card_file_count;
static unsigned long generations;
/* Which card_files entry each descriptor is open on, plus one (0: none). */
static unsigned fd_file[MAX_FDS];
static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;

/* Under lock. */
static struct card_file *card_file(dev_t dev, ino_t ino)
{
    for (unsigned i = 0; i < card_file_count; i++)
        if (card_files[i].dev == dev && card_files[i].ino == ino) return &card_files[i];
    if (card_file_count == MAX_FILES) return NULL;
    struct card_file *file = &card_files[card_file_count++];
    memset(file, 0, sizeof(*file));
    file->dev = dev;
    file->ino = ino;
    return file;
}

/* The number the card gives st's file, a regular file on it: the one it has
 * in the cache, or, after it dropped out of it, a new one. */
static void renumber(struct stat *st)
{
    if (!S_ISREG(st->st_mode)) return;
    pthread_mutex_lock(&lock);
    struct card_file *file = card_file(st->st_dev, st->st_ino);
    if (file) {
        if (!file->open && file->dropped) {
            file->generation = ++generations;
            file->dropped = 0;
        }
        st->st_ino ^= (ino_t)file->generation << 40;
    }
    pthread_mutex_unlock(&lock);
}

/* A descriptor just opened: counted against its file if that is a regular
 * file on the card. */
static void opened(int fd)
{
    if (fd < 0 || fd >= MAX_FDS || !on_card(fd)) return;
    int (*real)(int, struct stat *) = (int (*)(int, struct stat *))dlsym(RTLD_NEXT, "fstat");
    struct stat st;
    if (real(fd, &st) < 0 || !S_ISREG(st.st_mode)) return;
    pthread_mutex_lock(&lock);
    struct card_file *file = card_file(st.st_dev, st.st_ino);
    if (file) {
        /* Opened after it dropped out: read in again, with a new number. */
        if (!file->open && file->dropped) {
            file->generation = ++generations;
            file->dropped = 0;
        }
        file->open++;
        fd_file[fd] = (unsigned)(file - card_files) + 1U;
    }
    pthread_mutex_unlock(&lock);
}

static int (*real_open(void))(const char *, int, ...)
{
    return (int (*)(const char *, int, ...))dlsym(RTLD_NEXT, "open");
}

static mode_t mode_of(int flags, va_list ap)
{
    return (flags & O_CREAT) || (flags & O_TMPFILE) == O_TMPFILE ? (mode_t)va_arg(ap, int) : 0;
}

int open(const char *path, int flags, ...)
{
    va_list ap;
    va_start(ap, flags);
    const mode_t mode = mode_of(flags, ap);
    va_end(ap);
    const int fd = real_open()(path, flags, mode);
    opened(fd);
    return fd;
}

int open64(const char *path, int flags, ...)
{
    va_list ap;
    va_start(ap, flags);
    const mode_t mode = mode_of(flags, ap);
    va_end(ap);
    int (*real)(const char *, int, ...) = (int (*)(const char *, int, ...))dlsym(RTLD_NEXT, "open64");
    const int fd = real(path, flags, mode);
    opened(fd);
    return fd;
}

int openat(int dirfd, const char *path, int flags, ...)
{
    va_list ap;
    va_start(ap, flags);
    const mode_t mode = mode_of(flags, ap);
    va_end(ap);
    int (*real)(int, const char *, int, ...) = (int (*)(int, const char *, int, ...))dlsym(RTLD_NEXT, "openat");
    const int fd = real(dirfd, path, flags, mode);
    opened(fd);
    return fd;
}

int openat64(int dirfd, const char *path, int flags, ...)
{
    va_list ap;
    va_start(ap, flags);
    const mode_t mode = mode_of(flags, ap);
    va_end(ap);
    int (*real)(int, const char *, int, ...) = (int (*)(int, const char *, int, ...))dlsym(RTLD_NEXT, "openat64");
    const int fd = real(dirfd, path, flags, mode);
    opened(fd);
    return fd;
}

int creat(const char *path, mode_t mode)
{
    return open(path, O_CREAT | O_WRONLY | O_TRUNC, mode);
}

int creat64(const char *path, mode_t mode)
{
    return open64(path, O_CREAT | O_WRONLY | O_TRUNC, mode);
}

int close(int fd)
{
    if (fd >= 0 && fd < MAX_FDS) {
        pthread_mutex_lock(&lock);
        if (fd_file[fd]) {
            struct card_file *file = &card_files[fd_file[fd] - 1U];
            fd_file[fd] = 0;
            if (file->open && --file->open == 0) file->dropped = 1; /* out of the cache at once */
        }
        pthread_mutex_unlock(&lock);
    }
    int (*real)(int) = (int (*)(int))dlsym(RTLD_NEXT, "close");
    return real(fd);
}

int stat(const char *path, struct stat *st)
{
    int (*real)(const char *, struct stat *) = (int (*)(const char *, struct stat *))dlsym(RTLD_NEXT, "stat");
    char full[PATH_MAX];
    const int result = real(path, st);
    if (result == 0 && under_card(absolute(AT_FDCWD, path, full, sizeof(full)))) renumber(st);
    return result;
}

int stat64(const char *path, struct stat64 *st)
{
    int (*real)(const char *, struct stat64 *) = (int (*)(const char *, struct stat64 *))dlsym(RTLD_NEXT, "stat64");
    char full[PATH_MAX];
    const int result = real(path, st);
    if (result == 0 && under_card(absolute(AT_FDCWD, path, full, sizeof(full)))) renumber((struct stat *)st);
    return result;
}

int lstat(const char *path, struct stat *st)
{
    int (*real)(const char *, struct stat *) = (int (*)(const char *, struct stat *))dlsym(RTLD_NEXT, "lstat");
    char full[PATH_MAX];
    const int result = real(path, st);
    if (result == 0 && under_card(absolute(AT_FDCWD, path, full, sizeof(full)))) renumber(st);
    return result;
}

int lstat64(const char *path, struct stat64 *st)
{
    int (*real)(const char *, struct stat64 *) = (int (*)(const char *, struct stat64 *))dlsym(RTLD_NEXT, "lstat64");
    char full[PATH_MAX];
    const int result = real(path, st);
    if (result == 0 && under_card(absolute(AT_FDCWD, path, full, sizeof(full)))) renumber((struct stat *)st);
    return result;
}

int fstat(int fd, struct stat *st)
{
    int (*real)(int, struct stat *) = (int (*)(int, struct stat *))dlsym(RTLD_NEXT, "fstat");
    const int result = real(fd, st);
    if (result == 0 && S_ISREG(st->st_mode) && on_card(fd)) renumber(st);
    return result;
}

int fstat64(int fd, struct stat64 *st)
{
    int (*real)(int, struct stat64 *) = (int (*)(int, struct stat64 *))dlsym(RTLD_NEXT, "fstat64");
    const int result = real(fd, st);
    if (result == 0 && S_ISREG(st->st_mode) && on_card(fd)) renumber((struct stat *)st);
    return result;
}

int fstatat(int dirfd, const char *path, struct stat *st, int flags)
{
    int (*real)(int, const char *, struct stat *, int) =
        (int (*)(int, const char *, struct stat *, int))dlsym(RTLD_NEXT, "fstatat");
    char full[PATH_MAX];
    const int result = real(dirfd, path, st, flags);
    if (result != 0 || !S_ISREG(st->st_mode)) return result;
    if ((flags & AT_EMPTY_PATH) && !*path ? on_card(dirfd) : under_card(absolute(dirfd, path, full, sizeof(full))))
        renumber(st);
    return result;
}

int fstatat64(int dirfd, const char *path, struct stat64 *st, int flags)
{
    int (*real)(int, const char *, struct stat64 *, int) =
        (int (*)(int, const char *, struct stat64 *, int))dlsym(RTLD_NEXT, "fstatat64");
    char full[PATH_MAX];
    const int result = real(dirfd, path, st, flags);
    if (result != 0 || !S_ISREG(st->st_mode)) return result;
    if ((flags & AT_EMPTY_PATH) && !*path ? on_card(dirfd) : under_card(absolute(dirfd, path, full, sizeof(full))))
        renumber((struct stat *)st);
    return result;
}
