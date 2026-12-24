#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "native.h"
#include "camera_app/log.h"
#include <errno.h>
#include <poll.h>
#include <signal.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

static int receive_exact(int fd, void *data, size_t size, const atomic_bool *stop)
{
    unsigned char *p = (unsigned char*)(data);
    while (size && !atomic_load(stop)) {
        struct pollfd fds = {.fd = fd, .events = POLLIN};
        int result = poll(&fds, 1, 100);
        if (result < 0 && errno == EINTR) continue;
        if (result < 0) return -1;
        if (!result) continue;
        ssize_t n = read(fd, p, size);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) return -1;
        p += n;
        size -= (size_t)n;
    }
    return size ? -1 : 0;
}

int ca_z1_native_receive(const char *helper, const atomic_bool *stop,
                         ca_z1_native_frame_fn publish, ca_z1_native_exposure_fn exposure, void *opaque,
                         struct ca_z1_overlay_control *overlay, bool inverted, ca_z1_native_tracking_fn tracking,
                         struct ca_z1_photo_control *photo, ca_z1_native_photo_fn photo_reply,
                         struct ca_z1_zoom_control *zoom)
{
    /* Until this helper says which lenses it can photograph; a request meant
     * for the last one is not sent to it. */
    if (photo) {
        atomic_store(&photo->announced, false);
        atomic_store(&photo->supported, 0U);
        atomic_store(&photo->request, 0U);
    }
    /* Likewise until it says how far it can zoom; it starts with the whole picture. */
    if (zoom) {
        atomic_store(&zoom->supported, 0U);
        atomic_store(&zoom->applied, CA_Z1_ZOOM_NONE);
    }
    int sockets[2];
    if (socketpair(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0, sockets)) return -1;
    long max_fd = sysconf(_SC_OPEN_MAX);
    if (max_fd < 0) max_fd = 1024;
    pid_t child = fork();
    if (child == 0) {
        /* Only async-signal-safe calls between fork and exec in this threaded
         * app. dup2 clears CLOEXEC; handle the rare already-fd-3 case too. */
        if (sockets[1] == 3) {
            int copy = dup(sockets[1]);
            if (copy < 0 || dup2(copy, 3) < 0) _exit(127);
            close(copy);
        } else if (dup2(sockets[1], 3) < 0) {
            _exit(127);
        }
        for (int fd = 4; fd < max_fd; fd++) close(fd);
        /* An older helper rejects this extra argument, rather than silently
         * delivering upright frames for an inverted mount. */
        if (inverted) execl(helper, helper, "fd:3", "0", "--inverted", (char *)NULL);
        else execl(helper, helper, "fd:3", "0", (char *)NULL);
        _exit(127);
    }
    close(sockets[1]);
    if (child < 0) { close(sockets[0]); return -1; }
    ca_log("Z1 native capture helper PID=%ld", (long)child);
    unsigned char *frame = NULL;
    size_t capacity = 0;
    int result = -1;
    bool awaiting_overlay=false;
    bool pending_overlay=false;
    bool overlay_supported=false;
    bool overlay_warned=false;
    struct ca_z1_overlay_request overlay_request= {};
    size_t overlay_request_offset=0;
    uint32_t next_overlay_sequence=0, awaiting_overlay_sequence=0;
    unsigned overlay_wait_frames=0;
    /* A photo request goes out whole, never between the bytes of an overlay
     * request, nor the other way round. */
    bool pending_photo=false;
    struct ca_z1_photo_request photo_request= {};
    size_t photo_request_offset=0;
    /* One zoom request at a time, always the latest zoom wanted: answered
     * once the live frames have it (see native.h). */
    bool pending_zoom=false, awaiting_zoom=false;
    struct ca_z1_zoom_request zoom_request= {};
    size_t zoom_request_offset=0;
    uint32_t zoom_sequence=0;
    unsigned zoom_sent=CA_Z1_ZOOM_NONE, zoom_wait_frames=0;
    while (!atomic_load(stop)) {
        /* A live helper can lose an acknowledgement while still producing
         * video. Retry after three seconds of frames rather than leaving the
         * channel permanently latched busy. */
        if (awaiting_overlay && overlay_wait_frames >= 180) {
            awaiting_overlay=false;
            overlay_wait_frames=0;
        }
        if (overlay && overlay_supported && !awaiting_overlay && !pending_overlay && !pending_photo && !pending_zoom &&
            atomic_load(&overlay->applied)==-EINPROGRESS) {
            if (++next_overlay_sequence==0) ++next_overlay_sequence;
            overlay_request=(struct ca_z1_overlay_request){
                .sequence=next_overlay_sequence,
                .desired=(uint8_t)atomic_load(&overlay->desired),
                .reserved={CA_Z1_NATIVE_OVERLAY_VERSION,0,0},
            };
            overlay_request_offset=0;
            pending_overlay=true;
        }
        if (pending_overlay) {
            ssize_t sent=send(sockets[0],(const uint8_t *)&overlay_request+overlay_request_offset,
                              sizeof(overlay_request)-overlay_request_offset,
                              MSG_NOSIGNAL|MSG_DONTWAIT);
            if (sent>0) {
                overlay_request_offset+=(size_t)sent;
                if (overlay_request_offset==sizeof(overlay_request)) {
                    awaiting_overlay=true;
                    awaiting_overlay_sequence=overlay_request.sequence;
                    overlay_wait_frames=0;
                    pending_overlay=false;
                }
            } else if (sent<0 && errno!=EAGAIN && errno!=EWOULDBLOCK && errno!=EINTR) {
                atomic_store(&overlay->applied,-errno);
                pending_overlay=false;
            }
        }
        if (photo && !pending_photo && !pending_overlay && !pending_zoom && atomic_load(&photo->supported)) {
            const unsigned asked=atomic_exchange(&photo->request,0U);
            if (asked) {
                photo_request=(struct ca_z1_photo_request){
                    .sequence=asked>>2,
                    .lenses=(uint8_t)(asked&CA_Z1_PHOTO_LENSES),
                    .kind=CA_Z1_NATIVE_PHOTO_KIND,
                    .reserved={0,0},
                };
                photo_request_offset=0;
                pending_photo=true;
            }
        }
        if (pending_photo) {
            ssize_t sent=send(sockets[0],(const uint8_t *)&photo_request+photo_request_offset,
                              sizeof(photo_request)-photo_request_offset,
                              MSG_NOSIGNAL|MSG_DONTWAIT);
            if (sent>0) {
                photo_request_offset+=(size_t)sent;
                if (photo_request_offset==sizeof(photo_request)) pending_photo=false;
            } else if (sent<0 && errno!=EAGAIN && errno!=EWOULDBLOCK && errno!=EINTR) {
                const int error=errno;
                pending_photo=false;
                for (unsigned lens=1; lens<=CA_Z1_PHOTO_THERMAL; lens<<=1)
                    if ((photo_request.lenses&lens) && photo_reply)
                        photo_reply(opaque,photo_request.sequence,lens,NULL,0,(uint64_t)error);
            }
        }
        /* As for the overlay, an answer lost is not waited for forever. */
        if (awaiting_zoom && zoom_wait_frames >= 180) {
            awaiting_zoom=false;
            zoom_wait_frames=0;
            zoom_sent=atomic_load(&zoom->applied);
        }
        if (zoom && !pending_zoom && !awaiting_zoom && !pending_overlay && !pending_photo &&
            atomic_load(&zoom->supported)) {
            const unsigned wanted=atomic_load(&zoom->desired);
            if (wanted!=zoom_sent && wanted>=CA_Z1_ZOOM_NONE && wanted<=atomic_load(&zoom->supported)) {
                if (++zoom_sequence==0) ++zoom_sequence;
                zoom_request=(struct ca_z1_zoom_request){
                    .sequence=zoom_sequence,
                    .tenths=(uint8_t)wanted,
                    .kind=CA_Z1_NATIVE_ZOOM_KIND,
                    .reserved={0,0},
                };
                zoom_request_offset=0;
                pending_zoom=true;
                zoom_sent=wanted;
            }
        }
        if (pending_zoom) {
            ssize_t sent=send(sockets[0],(const uint8_t *)&zoom_request+zoom_request_offset,
                              sizeof(zoom_request)-zoom_request_offset,
                              MSG_NOSIGNAL|MSG_DONTWAIT);
            if (sent>0) {
                zoom_request_offset+=(size_t)sent;
                if (zoom_request_offset==sizeof(zoom_request)) {
                    pending_zoom=false;
                    awaiting_zoom=true;
                    zoom_wait_frames=0;
                }
            } else if (sent<0 && errno!=EAGAIN && errno!=EWOULDBLOCK && errno!=EINTR) {
                pending_zoom=false;
                zoom_sent=atomic_load(&zoom->applied);
            }
        }
        struct ca_z1_native_header header;
        if (receive_exact(sockets[0], &header, sizeof(header), stop)) break;
        if (header.magic==CA_Z1_NATIVE_ZOOM_MAGIC) {
            if (header.size) break;
            if (header.pts==CA_Z1_NATIVE_ZOOM_READY) {
                if (header.stream || (header.key && (header.key<=CA_Z1_ZOOM_NONE || header.key>255))) break;
                if (zoom) atomic_store(&zoom->supported,header.key);
                if (header.key) ca_log("Z1 native capture helper zooms up to %u.%ux", header.key/10, header.key%10);
                continue;
            }
            if (header.stream<CA_Z1_ZOOM_NONE || header.stream>255 || header.key>4095) {
                ca_log("Z1 native capture helper sent an invalid zoom header");
                break;
            }
            if (zoom) {
                atomic_store(&zoom->applied,header.stream);
                if (header.key) {
                    if (atomic_load(&zoom->supported))
                        ca_log("Z1 zoom failed: %s; the live stream shows the whole picture",
                               strerror((int)header.key));
                    atomic_store(&zoom->supported,0U);
                    atomic_store(&zoom->desired,CA_Z1_ZOOM_NONE);
                    zoom_sent=CA_Z1_ZOOM_NONE;
                }
            }
            if (awaiting_zoom && header.pts==zoom_sequence) {
                awaiting_zoom=false;
                zoom_wait_frames=0;
            }
            continue;
        }
        if (header.magic==CA_Z1_NATIVE_PHOTO_MAGIC) {
            if (header.pts==CA_Z1_NATIVE_PHOTO_READY && !header.size && !header.stream) {
                if (header.key&~CA_Z1_PHOTO_LENSES) break;
                if (photo) {
                    atomic_store(&photo->supported,header.key);
                    atomic_store(&photo->announced,true);
                }
                ca_log("Z1 native capture helper takes photos:%s%s",
                       (header.key&CA_Z1_PHOTO_COLOR) ? " 4K" : "",
                       (header.key&CA_Z1_PHOTO_THERMAL) ? " thermal" : (header.key ? "" : " none"));
                continue;
            }
            if ((header.stream!=1 && header.stream!=2) || header.size>CA_Z1_NATIVE_MAX_FRAME ||
                (!header.size && (!header.pts || header.pts>4095))) {
                ca_log("Z1 native capture helper sent an invalid photo header");
                break;
            }
            const unsigned lens=header.stream==2 ? CA_Z1_PHOTO_THERMAL : CA_Z1_PHOTO_COLOR;
            if (header.size > capacity) {
                unsigned char *next = (unsigned char*)(realloc(frame, header.size));
                if (!next) break;
                frame = next;
                capacity = header.size;
            }
            if (header.size && receive_exact(sockets[0], frame, header.size, stop)) break;
            if (photo_reply)
                photo_reply(opaque, header.key, lens, header.size ? frame : NULL, header.size, header.pts);
            continue;
        }
        if (header.magic==CA_Z1_NATIVE_OVERLAY_MAGIC) {
            if (header.size || header.stream>1 || header.key>4095) break;
            if (header.pts==CA_Z1_NATIVE_OVERLAY_READY && !header.key) {
                overlay_supported=true;
                continue;
            }
            /* A legacy ack is not video corruption. Do not send the new
             * request format to a helper that has not advertised it. */
            if (!header.pts) continue;
            /* A previous request can be acknowledged after a retry has
             * already completed. It is stale, not a video transport error. */
            if (!awaiting_overlay || header.pts!=awaiting_overlay_sequence) continue;
            if (overlay) {
                int applied=header.key ? -(int)header.key : (int)header.stream;
                atomic_store(&overlay->applied,applied);
                /* Re-read after publishing the ack: a control thread may have
                 * changed desired and set EINPROGRESS just before this store.
                 * A later control update leaves its own EINPROGRESS intact. */
                if ((int)header.stream!=atomic_load(&overlay->desired))
                    atomic_store(&overlay->applied,-EINPROGRESS);
                if (header.key)
                    ca_log("Z1 video overlay request failed: %s", strerror((int)header.key));
            }
            awaiting_overlay=false;
            overlay_wait_frames=0;
            continue;
        }
        if (header.magic==CA_Z1_NATIVE_AE_MAGIC) {
            struct ca_exposure sample;
            if (header.size!=sizeof(sample) || header.stream || header.key ||
                receive_exact(sockets[0],&sample,sizeof(sample),stop)) break;
            if (sample.lens || sample.source) break;
            if (exposure) exposure(opaque,&sample);
            continue;
        }
        if(header.magic==CA_Z1_NATIVE_LUMA_MAGIC) {
            ca_tracking_frame luma;
            if(header.size!=320*180 || header.stream || header.key ||
               receive_exact(sockets[0],luma.pixels,header.size,stop)) break;
            luma.width=320; luma.height=180; luma.timestamp_ms=header.pts;
            if(tracking) tracking(opaque,luma);
            continue;
        }
        if (header.magic != CA_Z1_NATIVE_MAGIC || header.stream > CA_Z1_NATIVE_MAX_STREAM ||
            header.key > 1 || !header.size || header.size > CA_Z1_NATIVE_MAX_FRAME) {
            ca_log("Z1 native capture helper sent an invalid frame header");
            break;
        }
        if (overlay && !overlay_supported && atomic_load(&overlay->applied)==-EINPROGRESS) {
            if (!overlay_warned) {
                ca_log("Z1 native helper lacks sequenced overlay support; video remains available");
                overlay_warned=true;
            }
            atomic_store(&overlay->applied,-ENOTSUP);
        }
        if (header.size > capacity) {
            unsigned char *next = (unsigned char*)(realloc(frame, header.size));
            if (!next) break;
            frame = next;
            capacity = header.size;
        }
        if (receive_exact(sockets[0], frame, header.size, stop)) break;
        publish(opaque, frame, header.size, header.pts, header.key != 0, header.stream);
        if (awaiting_overlay && overlay_wait_frames < 180) overlay_wait_frames++;
        if (awaiting_zoom && zoom_wait_frames < 180) zoom_wait_frames++;
    }
    if (atomic_load(stop)) result = 0;
    if (photo) {
        atomic_store(&photo->announced, false);
        atomic_store(&photo->supported, 0U);
    }
    if (zoom) atomic_store(&zoom->supported, 0U);
    free(frame);
    close(sockets[0]);
    kill(child, SIGTERM);
    int status;
    bool reaped = false;
    for (unsigned i = 0; i < 50; i++) {
        pid_t waited = waitpid(child, &status, WNOHANG);
        if (waited == child || (waited < 0 && errno == ECHILD)) { reaped = true; break; }
        usleep(100000);
    }
    if (!reaped) {
        ca_log("Z1 native capture helper did not stop; killing PID=%ld", (long)child);
        kill(child, SIGKILL);
        while (waitpid(child, &status, 0) < 0 && errno == EINTR) {}
    }
    return result;
}
