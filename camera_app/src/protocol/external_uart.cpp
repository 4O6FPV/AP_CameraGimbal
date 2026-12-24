#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "camera_app/external_uart.h"

#include <errno.h>
#include <fcntl.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

int ca_external_uart_open(const char *device)
{
    struct termios settings;
    int fd;

    if (device == NULL || device[0] == '\0') {
        errno = EINVAL;
        return -1;
    }
    /* "fd:N": a copy of an open descriptor that already carries the UART's
     * bytes, such as a backend's bridge to a relayed connector. */
    if (strncmp(device, "fd:", 3) == 0) {
        char *end;
        long source = strtol(device + 3, &end, 10);
        if (end == device + 3 || *end != '\0' || source < 0 || source > 65535) {
            errno = EINVAL;
            return -1;
        }
        int on = 1;
        fd = dup((int)source);
        if (fd < 0) return -1;
#ifdef FIOCLEX
        /* ioctl rather than fcntl: on 32-bit ARM, fcntl with 64-bit file
         * offsets needs a newer glibc than some cameras have. */
        if (ioctl(fd, FIOCLEX) < 0) goto fail;
#else
        if (fcntl(fd, F_SETFD, FD_CLOEXEC) < 0) goto fail; /* Cygwin has no FIOCLEX */
#endif
        if (ioctl(fd, FIONBIO, &on) < 0) goto fail;
        return fd;
    }
    fd = open(device, O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) return -1;
    if (tcgetattr(fd, &settings) < 0) goto fail;
    cfmakeraw(&settings);
    settings.c_cflag &= (tcflag_t)~(CSIZE | PARENB | CSTOPB | CRTSCTS);
    settings.c_cflag |= CS8 | CLOCAL | CREAD;
    settings.c_cc[VMIN] = 0;
    settings.c_cc[VTIME] = 0;
    if (cfsetispeed(&settings, B230400) < 0 ||
        cfsetospeed(&settings, B230400) < 0 ||
        tcsetattr(fd, TCSANOW, &settings) < 0 || tcflush(fd, TCIOFLUSH) < 0) {
        goto fail;
    }
    return fd;

fail:
    {
        int saved_errno = errno;
        close(fd);
        errno = saved_errno;
        return -1;
    }
}
