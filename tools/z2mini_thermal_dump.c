/* Read raw frames from the XFRobot Z2-Mini's USB thermal core (04b4:f7f7).
 *
 * Development probe for thermal support; it is not part of the firmware.
 * Run it on the camera over SSH. The stock XFRobot camera program reads the
 * same device, so on stock firmware stop it first (killall main) and reboot
 * afterwards. The AP application does not use the device yet.
 *
 * Each bulk transfer from endpoint 0x81 is one frame of 512x193 16-bit words
 * by default. The stock program displays the right half of the first 192 rows
 * as 256x192 YUYV video and discards the rest. For each frame this writes:
 *   thermal-N.raw        the complete transfer
 *   thermal-N-image.pgm  the right half's Y samples (8 bit, 256x192)
 *   thermal-N-left.pgm   the left half as 16-bit little-endian words (256x192)
 * and prints statistics and the extra line, to identify the left half's data.
 *
 * Build: make -f tools/dev.mk z2mini-thermal-dump (static ARM executable).
 * Usage: z2mini-thermal-dump [-n FRAMES] [-o DIRECTORY] [-f WIDTHxHEIGHT]
 *        z2mini-thermal-dump --self-test DIRECTORY
 */
#define _DEFAULT_SOURCE
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/usbdevice_fs.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <unistd.h>

#define THERMAL_VID 0x04b4
#define THERMAL_PID 0xf7f7
#define EP_FRAMES 0x81
#define EP_REPLIES 0x83
#define EP_COMMANDS 0x02
#define DESCRIPTORS_MAX 4096

struct thermal_interface {
    int number;
    unsigned endpoints;     /* bit 0: 0x81, bit 1: 0x83, bit 2: 0x02 */
    unsigned max_packet;    /* endpoint 0x81 */
};

/* Parse usbfs descriptors (device descriptor, then configurations). Returns 1
 * for the thermal core with its three-endpoint interface, 0 for another
 * device, -1 for malformed descriptors. */
static int parse_descriptors(const uint8_t *d, size_t length, unsigned *vid, unsigned *pid,
                             struct thermal_interface *found)
{
    if (length < 18 || d[0] < 18 || d[1] != 1) return -1;
    *vid = d[8] | (unsigned)d[9] << 8;
    *pid = d[10] | (unsigned)d[11] << 8;
    if (*vid != THERMAL_VID || *pid != THERMAL_PID) return 0;
    struct thermal_interface current = {-1, 0, 0};
    found->number = -1;
    for (size_t at = d[0]; at + 2 <= length;) {
        unsigned size = d[at], type = d[at + 1];
        if (size < 2 || at + size > length) return -1;
        if (type == 4 && size >= 9) {               /* interface */
            if (current.number >= 0 && current.endpoints == 7 && found->number < 0) *found = current;
            current.number = d[at + 2];
            current.endpoints = 0;
            current.max_packet = 0;
            if (d[at + 4] != 3) current.number = -2;  /* the stock driver wants three endpoints */
        } else if (type == 5 && size >= 7 && current.number >= 0) {   /* endpoint */
            unsigned address = d[at + 2];
            if (address == EP_FRAMES) {
                current.endpoints |= 1;
                current.max_packet = (d[at + 4] | (unsigned)d[at + 5] << 8) & 0x7ff;
            } else if (address == EP_REPLIES) current.endpoints |= 2;
            else if (address == EP_COMMANDS) current.endpoints |= 4;
        }
        at += size;
    }
    if (current.number >= 0 && current.endpoints == 7 && found->number < 0) *found = current;
    return found->number >= 0 ? 1 : -1;
}

static int write_file(const char *path, const void *header, size_t header_length,
                      const void *data, size_t length)
{
    FILE *f = fopen(path, "wb");
    if (!f) return -1;
    int ok = fwrite(header, 1, header_length, f) == header_length &&
             fwrite(data, 1, length, f) == length;
    return fclose(f) == 0 && ok ? 0 : -1;
}

/* Write the frame's files and print its summary. width counts 16-bit words. */
static int save_frame(const char *directory, unsigned index, const uint8_t *frame,
                      unsigned width, unsigned height)
{
    const unsigned half = width / 2, rows = height - 1;
    const size_t row_bytes = (size_t)width * 2;
    char path[512], header[64];
    uint8_t *image = malloc((size_t)half * rows);
    uint8_t *left = malloc((size_t)half * rows * 2);
    if (!image || !left) { free(image); free(left); return -1; }
    unsigned left_min = 65535, left_max = 0, y_min = 255, y_max = 0;
    double left_sum = 0;
    for (unsigned r = 0; r < rows; r++) {
        const uint8_t *row = frame + r * row_bytes;
        for (unsigned c = 0; c < half; c++) {
            unsigned word = row[2 * c] | (unsigned)row[2 * c + 1] << 8;
            if (word < left_min) left_min = word;
            if (word > left_max) left_max = word;
            left_sum += word;
            left[2 * ((size_t)r * half + c)] = word >> 8;     /* PGM samples are big-endian */
            left[2 * ((size_t)r * half + c) + 1] = word & 255;
            unsigned y = row[row_bytes / 2 + 2 * c];          /* YUYV: Y at even bytes */
            image[(size_t)r * half + c] = y;
            if (y < y_min) y_min = y;
            if (y > y_max) y_max = y;
        }
    }
    int result = 0;
    snprintf(path, sizeof(path), "%s/thermal-%u.raw", directory, index);
    result |= write_file(path, "", 0, frame, row_bytes * height);
    int header_length = snprintf(header, sizeof(header), "P5\n%u %u\n255\n", half, rows);
    snprintf(path, sizeof(path), "%s/thermal-%u-image.pgm", directory, index);
    result |= write_file(path, header, (size_t)header_length, image, (size_t)half * rows);
    header_length = snprintf(header, sizeof(header), "P5\n%u %u\n65535\n", half, rows);
    snprintf(path, sizeof(path), "%s/thermal-%u-left.pgm", directory, index);
    result |= write_file(path, header, (size_t)header_length, left, (size_t)half * rows * 2);
    const uint8_t *centre = frame + (rows / 2) * row_bytes + (half / 2) * 2;
    printf("frame %u: left words min %u max %u mean %.1f, centre %u; image Y min %u max %u\n",
           index, left_min, left_max, left_sum / ((double)half * rows),
           centre[0] | (unsigned)centre[1] << 8, y_min, y_max);
    printf("  line %u:", height);
    const uint8_t *extra = frame + rows * row_bytes;
    for (unsigned i = 0; i < 64 && i < row_bytes; i++) printf("%s%02x", i % 16 ? " " : "\n    ", extra[i]);
    printf("\n");
    free(image);
    free(left);
    return result ? -1 : 0;
}

static int find_device(char *path, size_t path_size, struct thermal_interface *found)
{
    DIR *buses = opendir("/dev/bus/usb");
    if (!buses) { perror("/dev/bus/usb"); return -1; }
    int result = -1;
    struct dirent *bus;
    while (result < 0 && (bus = readdir(buses))) {
        if (bus->d_name[0] == '.') continue;
        char bus_path[300];
        snprintf(bus_path, sizeof(bus_path), "/dev/bus/usb/%s", bus->d_name);
        DIR *devices = opendir(bus_path);
        if (!devices) continue;
        struct dirent *device;
        while (result < 0 && (device = readdir(devices))) {
            if (device->d_name[0] == '.') continue;
            char candidate[600];
            snprintf(candidate, sizeof(candidate), "%s/%s", bus_path, device->d_name);
            int fd = open(candidate, O_RDONLY | O_CLOEXEC);
            if (fd < 0) continue;
            uint8_t descriptors[DESCRIPTORS_MAX];
            ssize_t length = read(fd, descriptors, sizeof(descriptors));
            close(fd);
            unsigned vid = 0, pid = 0;
            int kind = length > 0 ? parse_descriptors(descriptors, (size_t)length, &vid, &pid, found) : -1;
            printf("USB %s: %04x:%04x%s\n", candidate, vid, pid,
                   kind > 0 ? " thermal core" : vid == THERMAL_VID && pid == THERMAL_PID ? " (unexpected interfaces)" : "");
            if (kind > 0) {
                snprintf(path, path_size, "%s", candidate);
                result = 0;
            }
        }
        closedir(devices);
    }
    closedir(buses);
    return result;
}

static int capture(unsigned frames, const char *directory, unsigned width, unsigned height)
{
    char path[600];
    struct thermal_interface interface;
    if (find_device(path, sizeof(path), &interface) < 0) {
        fprintf(stderr, "No %04x:%04x thermal core with endpoints 0x81, 0x83 and 0x02 found\n",
                THERMAL_VID, THERMAL_PID);
        return 1;
    }
    printf("Thermal core %s, interface %d, endpoint 0x81 max packet %u\n", path,
           interface.number, interface.max_packet);
    int fd = open(path, O_RDWR | O_CLOEXEC);
    if (fd < 0) { perror(path); return 1; }
    struct usbdevfs_ioctl detach = {.ifno = interface.number, .ioctl_code = USBDEVFS_DISCONNECT, .data = NULL};
    if (ioctl(fd, USBDEVFS_IOCTL, &detach) < 0 && errno != ENODATA)
        fprintf(stderr, "Detaching the kernel driver: %s\n", strerror(errno));
    unsigned number = (unsigned)interface.number;
    if (ioctl(fd, USBDEVFS_CLAIMINTERFACE, &number) < 0) {
        int error = errno;
        fprintf(stderr, "Claiming interface %u: %s\n", number, strerror(error));
        if (error == EBUSY) fprintf(stderr, "Another program is using the camera: on stock firmware run 'killall main' first\n");
        close(fd);
        return 1;
    }
    const size_t frame_bytes = (size_t)width * 2 * height;
    uint8_t *frame = malloc(frame_bytes);
    int status = frame ? 0 : 1;
    unsigned saved = 0, attempts = 0;
    while (!status && saved < frames && attempts < frames * 10 + 10) {
        attempts++;
        struct usbdevfs_bulktransfer transfer = {.ep = EP_FRAMES, .len = (unsigned)frame_bytes,
                                                 .timeout = 1000, .data = frame};
        int received = ioctl(fd, USBDEVFS_BULK, &transfer);
        if (received < 0) {
            fprintf(stderr, "Reading endpoint 0x81: %s\n", strerror(errno));
            if (errno == ETIMEDOUT) continue;
            status = 1;
        } else if ((size_t)received != frame_bytes) {
            /* The stock program resynchronises the same way: a short read is a partial frame. */
            printf("Skipped a %d-byte transfer (expected %zu)\n", received, frame_bytes);
        } else if (save_frame(directory, saved, frame, width, height) < 0) {
            perror("Saving frame");
            status = 1;
        } else saved++;
    }
    if (!status && saved < frames) {
        fprintf(stderr, "Only %u of %u frames were complete\n", saved, frames);
        status = 1;
    }
    free(frame);
    ioctl(fd, USBDEVFS_RELEASEINTERFACE, &number);
    struct usbdevfs_ioctl attach = {.ifno = interface.number, .ioctl_code = USBDEVFS_CONNECT, .data = NULL};
    ioctl(fd, USBDEVFS_IOCTL, &attach);
    close(fd);
    if (saved) printf("Saved %u frame%s in %s\n", saved, saved == 1 ? "" : "s", directory);
    return status;
}

/* Checks the descriptor parser and the file output without hardware. */
static int self_test(const char *directory)
{
    static const uint8_t descriptors[] = {
        18, 1, 0x00, 0x02, 0, 0, 0, 64, 0xb4, 0x04, 0xf7, 0xf7, 0, 0, 1, 2, 3, 1,
        9, 2, 50, 0, 2, 1, 0, 0x80, 50,
        9, 4, 0, 0, 1, 0xff, 0, 0, 0,                 /* one endpoint: ignored */
        7, 5, 0x84, 2, 0x00, 0x02, 0,
        9, 4, 1, 0, 3, 0xff, 0, 0, 0,
        7, 5, 0x81, 2, 0x00, 0x02, 0,
        7, 5, 0x83, 2, 0x00, 0x02, 0,
        7, 5, 0x02, 2, 0x00, 0x02, 0,
    };
    unsigned vid, pid;
    struct thermal_interface interface;
    if (parse_descriptors(descriptors, sizeof(descriptors), &vid, &pid, &interface) != 1 ||
        interface.number != 1 || interface.max_packet != 512) {
        fprintf(stderr, "self-test: descriptor parsing failed\n");
        return 1;
    }
    uint8_t other[sizeof(descriptors)];
    memcpy(other, descriptors, sizeof(other));
    other[10] = 0x01;
    if (parse_descriptors(other, sizeof(other), &vid, &pid, &interface) != 0 ||
        parse_descriptors(descriptors, 30, &vid, &pid, &interface) != -1) {
        fprintf(stderr, "self-test: wrong device or truncated descriptors accepted\n");
        return 1;
    }
    const unsigned width = 512, height = 193;
    uint8_t *frame = calloc((size_t)width * 2, height);
    if (!frame) return 1;
    for (unsigned r = 0; r < height - 1; r++)
        for (unsigned c = 0; c < width / 2; c++) {
            unsigned word = 20000 + r * 10 + c;
            frame[r * width * 2 + 2 * c] = word & 255;
            frame[r * width * 2 + 2 * c + 1] = word >> 8;
            frame[r * width * 2 + width + 2 * c] = (uint8_t)(r + c);       /* Y */
            frame[r * width * 2 + width + 2 * c + 1] = 128;               /* U or V */
        }
    memcpy(frame + (height - 1) * width * 2, "extra line", 10);
    int result = save_frame(directory, 0, frame, width, height);
    free(frame);
    char path[512];
    struct stat st;
    static const struct { const char *name; off_t size; } outputs[] = {
        {"thermal-0.raw", 512 * 2 * 193}, {"thermal-0-image.pgm", 15 + 256 * 192},
        {"thermal-0-left.pgm", 17 + 256 * 192 * 2},
    };
    for (unsigned i = 0; !result && i < sizeof(outputs) / sizeof(outputs[0]); i++) {
        snprintf(path, sizeof(path), "%s/%s", directory, outputs[i].name);
        if (stat(path, &st) < 0 || st.st_size != outputs[i].size) {
            fprintf(stderr, "self-test: %s has the wrong size\n", outputs[i].name);
            result = -1;
        }
    }
    if (!result) printf("PASS thermal dump self-test\n");
    return result ? 1 : 0;
}

int main(int argc, char **argv)
{
    unsigned frames = 5, width = 512, height = 193;
    const char *directory = "/tmp";
    if (argc == 3 && !strcmp(argv[1], "--self-test")) return self_test(argv[2]);
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "-n") && i + 1 < argc) frames = (unsigned)strtoul(argv[++i], NULL, 10);
        else if (!strcmp(argv[i], "-o") && i + 1 < argc) directory = argv[++i];
        else if (!strcmp(argv[i], "-f") && i + 1 < argc && sscanf(argv[++i], "%ux%u", &width, &height) == 2) {}
        else {
            fprintf(stderr, "Usage: %s [-n FRAMES] [-o DIRECTORY] [-f WIDTHxHEIGHT]\n"
                            "       %s --self-test DIRECTORY\n", argv[0], argv[0]);
            return 2;
        }
    }
    if (!frames || frames > 100 || width < 4 || width % 4 || width > 4096 || height < 2 || height > 4096) {
        fprintf(stderr, "Use 1-100 frames and an even frame size with a whole number of YUYV pairs\n");
        return 2;
    }
    return capture(frames, directory, width, height);
}
