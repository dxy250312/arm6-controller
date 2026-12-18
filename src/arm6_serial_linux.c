#define _POSIX_C_SOURCE 200809L
#define _DEFAULT_SOURCE
#include "arm6_serial.h"
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <poll.h>
#include <string.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

static long long monotonic_ms(void) {
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) return -1;
    return (long long)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static int begin_deadline(arm6_serial_t *s, unsigned timeout_ms) {
    if (!s || s->fd < 0) return ARM6_EINVAL;
    if (!s->deadline_active) {
        long long now = monotonic_ms();
        if (now < 0) return ARM6_EIO;
        s->deadline_ms = now + timeout_ms;
        s->deadline_active = 1;
    }
    return ARM6_OK;
}

static int wait_ready(arm6_serial_t *s, short events) {
    for (;;) {
        long long now = monotonic_ms();
        if (now < 0) return ARM6_EIO;
        long long remaining = s->deadline_ms - now;
        if (remaining <= 0) return ARM6_ETIMEOUT;
        struct pollfd pfd = {s->fd, events, 0};
        int result = poll(&pfd, 1, remaining > INT_MAX ? INT_MAX : (int)remaining);
        if (result < 0) {
            if (errno == EINTR) continue;
            return ARM6_EIO;
        }
        if (!result) continue;
        if (pfd.revents & events) return ARM6_OK;
        if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) return ARM6_EIO;
    }
}

static int serial_flush(void *context) {
    arm6_serial_t *s = context;
    if (!s || s->fd < 0) return ARM6_EINVAL;
    s->rx_used = 0;
    s->deadline_active = 0;
    return tcflush(s->fd, TCIFLUSH) == 0 ? ARM6_OK : ARM6_EIO;
}

/* A successful write() only means the kernel accepted the bytes. Wait for the
 * driver's queued output within this transaction's deadline, rather than using
 * the potentially unbounded tcdrain(). Queue empty is NOT a servo ACK. */
static int drain_output(arm6_serial_t *s) {
    for (;;) {
        long long now = monotonic_ms();
        if (now < 0) return ARM6_EIO;
        long long remaining = s->deadline_ms - now;
        if (remaining <= 0) return ARM6_ETIMEOUT;
        int queued = 0;
        if (ioctl(s->fd, TIOCOUTQ, &queued) != 0) {
            if (errno == EINTR) continue;
            return ARM6_EIO;
        }
        if (queued == 0) return ARM6_OK;
        /* POLLOUT can stay true with data queued, so avoid a tight poll loop. */
        int result = poll(NULL, 0, remaining > 5 ? 5 : (int)remaining);
        if (result < 0 && errno != EINTR) return ARM6_EIO;
    }
}

static int serial_write(void *context, const char *data, size_t length,
                        unsigned timeout_ms) {
    arm6_serial_t *s = context;
    if (!data) return ARM6_EINVAL;
    int result = begin_deadline(s, timeout_ms);
    if (result < 0) return result;
    size_t sent = 0;
    while (sent < length) {
        result = wait_ready(s, POLLOUT);
        if (result < 0) goto fail;
        ssize_t count = write(s->fd, data + sent, length - sent);
        if (count < 0) {
            if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) continue;
            result = ARM6_EIO;
            goto fail;
        }
        if (count == 0) { result = ARM6_EIO; goto fail; }
        sent += (size_t)count;
    }
    result = drain_output(s);
    if (result < 0) goto fail;
    return ARM6_OK;
fail:
    /* A failed transaction must not leave unsent commands queued for later. */
    (void)tcflush(s->fd, TCOFLUSH);
    return result;
}

static int terminator(char ch) { return ch == '\r' || ch == '\n' || ch == '!'; }

static int serial_read(void *context, char *line, size_t capacity,
                       unsigned timeout_ms) {
    arm6_serial_t *s = context;
    if (!line || capacity < 2) return ARM6_EINVAL;
    line[0] = '\0';
    int result = begin_deadline(s, timeout_ms);
    if (result < 0) return result;
    for (;;) {
        /* A CRLF pair may arrive in separate reads. Ignore only empty frames. */
        size_t leading = 0;
        while (leading < s->rx_used && terminator(s->rx[leading])) ++leading;
        if (leading) {
            memmove(s->rx, s->rx + leading, s->rx_used - leading);
            s->rx_used -= leading;
        }
        for (size_t i = 0; i < s->rx_used; ++i) {
            if (!terminator(s->rx[i])) continue;
            if (i >= capacity || memchr(s->rx, '\0', i)) {
                (void)serial_flush(s);
                return ARM6_EPROTO;
            }
            memcpy(line, s->rx, i);
            line[i] = '\0';
            size_t consumed = i + 1;
            memmove(s->rx, s->rx + consumed, s->rx_used - consumed);
            s->rx_used -= consumed;
            return (int)i;
        }
        if (s->rx_used >= capacity || s->rx_used == sizeof(s->rx)) {
            (void)serial_flush(s);
            return ARM6_EPROTO;
        }
        result = wait_ready(s, POLLIN);
        if (result < 0) return result;
        ssize_t count = read(s->fd, s->rx + s->rx_used, sizeof(s->rx) - s->rx_used);
        if (count < 0) {
            if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) continue;
            return ARM6_EIO;
        }
        if (count == 0) return ARM6_EIO;
        s->rx_used += (size_t)count;
    }
}

static speed_t standard_speed(unsigned baud) {
    switch (baud) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
#ifdef B128000
    case 128000: return B128000;
#endif
#ifdef B256000
    case 256000: return B256000;
#endif
#ifdef B1000000
    case 1000000: return B1000000;
#endif
    default: return (speed_t)0;
    }
}

/* Linux asm-generic termios2 ABI, isolated from libc's struct termios. The
 * Raspberry Pi ARM/AArch64 and x86 Linux ABIs use 19 control characters.
 * Other architectures fail explicitly rather than guessing an ioctl layout. */
static int set_custom_baud(int fd, unsigned baud) {
#if defined(__linux__) && (defined(__arm__) || defined(__aarch64__) || defined(__i386__) || defined(__x86_64__))
    struct arm6_termios2 {
        unsigned int iflag, oflag, cflag, lflag;
        unsigned char line, cc[19];
        unsigned int ispeed, ospeed;
    } settings;
    const unsigned int cbaud_mask = 0010017U;
    const unsigned int bother_flag = 0010000U;
    if (ioctl(fd, _IOR('T', 0x2A, struct arm6_termios2), &settings) != 0)
        return ARM6_ENOTSUP;
    settings.cflag = (settings.cflag & ~(cbaud_mask | (cbaud_mask << 16))) |
        bother_flag | (bother_flag << 16);
    settings.ispeed = settings.ospeed = baud;
    if (ioctl(fd, _IOW('T', 0x2B, struct arm6_termios2), &settings) != 0)
        return ARM6_ENOTSUP;
    if (ioctl(fd, _IOR('T', 0x2A, struct arm6_termios2), &settings) != 0 ||
        settings.ispeed != baud || settings.ospeed != baud)
        return ARM6_ENOTSUP;
    return ARM6_OK;
#else
    (void)fd; (void)baud;
    return ARM6_ENOTSUP;
#endif
}

int arm6_serial_open(arm6_serial_t *s, const char *device, unsigned baud) {
    if (!s || !device || !*device) return ARM6_EINVAL;
    memset(s, 0, sizeof(*s));
    s->fd = -1;
    switch (baud) {
    case 9600: case 19200: case 38400: case 57600:
    case 115200: case 128000: case 256000: case 1000000: break;
    default: return ARM6_ENOTSUP;
    }
    int fd = open(device, O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) return ARM6_EIO;
    int result = ARM6_EIO;
    /* Cooperating CLI/GUI processes cannot race commands on the same tty. */
    if (flock(fd, LOCK_EX | LOCK_NB) != 0) goto fail;
    struct termios settings;
    if (tcgetattr(fd, &settings) != 0) goto fail;
    cfmakeraw(&settings);
    settings.c_cflag &= ~(CSIZE | PARENB | CSTOPB);
#ifdef CRTSCTS
    settings.c_cflag &= ~CRTSCTS;
#endif
    settings.c_cflag |= CS8 | CLOCAL | CREAD;
    settings.c_iflag &= ~(IXON | IXOFF | IXANY);
    settings.c_cc[VMIN] = 0;
    settings.c_cc[VTIME] = 0;
    speed_t speed = standard_speed(baud);
    /* A temporary standard speed establishes raw 8N1 before BOTHER. */
    if (cfsetispeed(&settings, speed ? speed : B38400) != 0 ||
        cfsetospeed(&settings, speed ? speed : B38400) != 0 ||
        tcsetattr(fd, TCSANOW, &settings) != 0) goto fail;
    if (!speed) {
        result = set_custom_baud(fd, baud);
        if (result < 0) goto fail;
    }
    result = ARM6_EIO;
    if (tcflush(fd, TCIOFLUSH) != 0) goto fail;
    s->fd = fd;
    return ARM6_OK;
fail:
    (void)close(fd);
    return result;
}

void arm6_serial_close(arm6_serial_t *s) {
    if (!s) return;
    if (s->fd >= 0) {
        (void)tcflush(s->fd, TCIOFLUSH);
        (void)close(s->fd);
    }
    memset(s, 0, sizeof(*s));
    s->fd = -1;
}

arm6_bus_t arm6_serial_bus(arm6_serial_t *s, unsigned timeout_ms) {
    arm6_bus_t bus = {s, serial_write, serial_read, serial_flush, timeout_ms};
    return bus;
}
