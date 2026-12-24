#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "../src/backends/z1mini/native.h"
#include <assert.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

static atomic_bool stopped;
static unsigned count, exposure_count, luma_count, stop_after=2;
static bool thermal_mode;
static void tracking(void *, const ca_tracking_frame &f)
{
    assert(f.width==320 && f.height==180 && f.timestamp_ms==1234);
    for(unsigned i=0;i<f.width*f.height;i++) assert(f.pixels[i]==uint8_t(i));
    luma_count++;
}
static int read_exact_fd(int fd, void *data, size_t size)
{
    size_t offset=0;
    while (offset<size) {
        ssize_t n=read(fd,(char *)data+offset,size-offset);
        if (n<=0) return -1;
        offset+=(size_t)n;
    }
    return 0;
}
static int read_request(int fd, struct ca_z1_overlay_request *request)
{
    fd_set ready;
    FD_ZERO(&ready); FD_SET(fd,&ready);
    struct timeval timeout={.tv_sec=5,.tv_usec=0};
    if (select(fd+1,&ready,NULL,NULL,&timeout)<=0) return -1;
    return read_exact_fd(fd,request,sizeof(*request));
}
static void exposure(void *unused, const struct ca_exposure *s)
{
    (void)unused;
    assert(s->time_us==1234567 && s->shutter_us==10000 && s->analog_gain==2);
    assert(s->valid==(CA_AE_SHUTTER|CA_AE_AGAIN));
    exposure_count++;
}
static void frame(void *unused, const uint8_t *data, size_t length, uint64_t pts, bool key, unsigned stream)
{
    (void)unused;
    assert(length == 5 && !memcmp(data, "\0\0\0\1\x65", 5));
    assert(pts == 1234567 && key);
    /* Streams alternate 0, 1; the thermal mode sends stream 2 (Z2-Mini) then 0. */
    assert(stream == (thermal_mode ? (count ? 0U : 2U) : count & 1U));
    count++;
    if (count == stop_after) atomic_store(&stopped, true);
}

int main(int argc, char **argv)
{
    if ((argc == 3 || argc == 4) && !strcmp(argv[1], "fd:3")) {
        const char *mode = getenv("Z1_NATIVE_TEST_MODE");
        bool inverted=!strcmp(mode,"inverted");
        assert(argc == (inverted ? 4 : 3));
        if (inverted) assert(!strcmp(argv[3],"--inverted"));
        bool valid=inverted || !strcmp(mode,"valid") || !strcmp(mode,"overlay") || !strcmp(mode,"legacy");
        if (!strcmp(mode,"thermal")) {
            struct ca_z1_native_header thermal={CA_Z1_NATIVE_MAGIC,5,1234567,1,2};
            if (write(3,&thermal,sizeof(thermal))!=sizeof(thermal) || write(3,"\0\0\0\1\x65",5)!=5) return 1;
            thermal.stream=0;
            if (write(3,&thermal,sizeof(thermal))!=sizeof(thermal) || write(3,"\0\0\0\1\x65",5)!=5) return 1;
            pause();
            return 0;
        }
        if (!strncmp(mode,"zoom",4)) {
            /* Zoom: offered before any frame, asked for, answered before the
             * frames that have it; a failure turns it off. */
            const bool fail=!strcmp(mode,"zoom-fail"), bad=!strcmp(mode,"zoom-bad");
            struct ca_z1_native_header ready={CA_Z1_NATIVE_ZOOM_MAGIC,0,CA_Z1_NATIVE_ZOOM_READY,80,0};
            if (write(3,&ready,sizeof(ready))!=sizeof(ready)) return 1;
            struct ca_z1_zoom_request request;
            if (read_request(3,(struct ca_z1_overlay_request *)&request) || !request.sequence ||
                request.kind!=CA_Z1_NATIVE_ZOOM_KIND || request.tenths!=25 || request.reserved[0] ||
                request.reserved[1]) return 1;
            struct ca_z1_native_header frame_header={CA_Z1_NATIVE_MAGIC,5,1234567,1,0};
            if (!fail && !bad) {
                /* Frames still of the whole picture: told, not yet the answer. */
                struct ca_z1_native_header whole={CA_Z1_NATIVE_ZOOM_MAGIC,0,0,0,10};
                if (write(3,&whole,sizeof(whole))!=sizeof(whole)) return 1;
            }
            struct ca_z1_native_header said={CA_Z1_NATIVE_ZOOM_MAGIC,0,request.sequence,fail ? (uint32_t)EIO : 0U,
                                             fail ? 10U : bad ? 300U : 25U};
            if (write(3,&said,sizeof(said))!=sizeof(said)) return 1;
            if (fail) {
                /* Off: nothing more is asked of this helper. */
                usleep(50000);
                uint8_t byte;
                if (recv(3,&byte,1,MSG_DONTWAIT)>0) return 1;
            }
            for (unsigned i=0;i<2;i++) {
                frame_header.stream=i;
                if (write(3,&frame_header,sizeof(frame_header))!=sizeof(frame_header) ||
                    write(3,"\0\0\0\1\x65",5)!=5) return 1;
            }
            pause();
            return 0;
        }
        if (!strcmp(mode,"overlay") || !strcmp(mode,"retry")) {
            struct ca_z1_native_header hello={CA_Z1_NATIVE_OVERLAY_MAGIC,0,CA_Z1_NATIVE_OVERLAY_READY,0,0};
            if (write(3,&hello,sizeof(hello))!=sizeof(hello)) return 1;
        }
        if (!strcmp(mode,"legacy")) {
            struct ca_z1_native_header old={CA_Z1_NATIVE_OVERLAY_MAGIC,0,0,0,0};
            if (write(3,&old,sizeof(old))!=sizeof(old)) return 1;
            usleep(10000);
            uint8_t byte;
            if (recv(3,&byte,1,MSG_DONTWAIT)>0) return 1;
        }
        if (!strcmp(mode,"overlay")) {
            struct ca_z1_overlay_request request;
            if (read_exact_fd(3,&request,sizeof(request)) || !request.sequence || request.desired!=1) return 1;
            struct ca_z1_native_header old={CA_Z1_NATIVE_OVERLAY_MAGIC,0,0,0,0};
            if (write(3,&old,sizeof(old))!=sizeof(old)) return 1;
            struct ca_z1_native_header reply={CA_Z1_NATIVE_OVERLAY_MAGIC,0,request.sequence,0,request.desired};
            if (write(3,&reply,sizeof(reply))!=sizeof(reply)) return 1;
        }
        if (!strcmp(mode,"retry")) {
            struct ca_z1_overlay_request first, retry;
            if (read_exact_fd(3,&first,sizeof(first)) || !first.sequence || first.desired!=1) return 1;
            struct ca_z1_native_header frame_header={CA_Z1_NATIVE_MAGIC,5,1234567,1,0};
            for (unsigned i=0;i<190;i++) {
                frame_header.stream=i&1U;
                if (write(3,&frame_header,sizeof(frame_header))!=sizeof(frame_header) ||
                    write(3,"\0\0\0\1\x65",5)!=5) return 1;
            }
            if (read_request(3,&retry) || retry.sequence==first.sequence || retry.desired!=1) return 1;
            /* A stale acknowledgement with the same state value must not
             * complete the newer request. The current ack reports OFF, so
             * the parent must send a fresh ON request and wait for its ack. */
            struct ca_z1_native_header stale={CA_Z1_NATIVE_OVERLAY_MAGIC,0,first.sequence,0,1};
            if (write(3,&stale,sizeof(stale))!=sizeof(stale)) return 1;
            struct ca_z1_native_header off={CA_Z1_NATIVE_OVERLAY_MAGIC,0,retry.sequence,0,0};
            if (write(3,&off,sizeof(off))!=sizeof(off)) return 1;
            struct ca_z1_overlay_request final;
            if (read_request(3,&final) || final.sequence==retry.sequence || final.desired!=1) return 1;
            struct ca_z1_native_header reply={CA_Z1_NATIVE_OVERLAY_MAGIC,0,final.sequence,0,final.desired};
            if (write(3,&reply,sizeof(reply))!=sizeof(reply)) return 1;
            for (unsigned i=190;i<200;i++) {
                frame_header.stream=i&1U;
                if (write(3,&frame_header,sizeof(frame_header))!=sizeof(frame_header) ||
                    write(3,"\0\0\0\1\x65",5)!=5) return 1;
            }
            return 0;
        }
        struct ca_z1_native_header h = {CA_Z1_NATIVE_MAGIC, 5, 1234567, 1, 0};
        if(valid || !strcmp(mode,"luma-size")) {
            uint8_t pixels[320*180];
            for(unsigned i=0;i<sizeof(pixels);i++) pixels[i]=uint8_t(i);
            ca_z1_native_header luma={CA_Z1_NATIVE_LUMA_MAGIC,sizeof(pixels),1234,0,0};
            if(!strcmp(mode,"luma-size")) luma.size++;
            if(write(3,&luma,sizeof(luma))!=sizeof(luma)) return 1;
            if(write(3,pixels,sizeof(pixels))!=sizeof(pixels)) return 0;
        }
        if (valid || !strcmp(mode,"ae-size")) {
            struct ca_exposure s=ca_exposure_empty(0,1234567);
            s.shutter_us=10000; s.analog_gain=2; s.valid=CA_AE_SHUTTER|CA_AE_AGAIN;
            struct ca_z1_native_header a={CA_Z1_NATIVE_AE_MAGIC,sizeof(s),1234567,0,0};
            if (!strcmp(mode,"ae-size")) a.size++;
            if (write(3,&a,sizeof(a))!=sizeof(a)) return 1;
            for (size_t i=0;i<sizeof(s);i++) if (write(3,(char *)&s+i,1)!=1) return 0;
        }
        if (!strcmp(mode, "stream")) h.stream = CA_Z1_NATIVE_MAX_STREAM + 1U;
        if (!strcmp(mode, "oversized")) h.size = CA_Z1_NATIVE_MAX_FRAME + 1U;
        size_t size = !strcmp(mode, "truncated") ? 7 : sizeof(h);
        /* Exercise socket fragmentation rather than assuming full reads. */
        for (size_t i = 0; i < size; i++) {
            if (write(3, (char *)&h + i, 1) != 1) return 0;
        }
        if (valid) {
            if (write(3, "\0\0\0\1\x65", 5) != 5) return 1;
            h.stream = 1;
            if (write(3, &h, sizeof(h)) != sizeof(h) ||
                write(3, "\0\0\0\1\x65", 5) != 5) return 1;
            pause(); /* parent must terminate and reap us after callback stop */
        }
        return 0;
    }
    const char *modes[] = {"valid", "oversized", "truncated", "stream", "ae-size", "overlay", "retry", "legacy", "inverted", "luma-size", "thermal",
                           "zoom", "zoom-fail", "zoom-bad"};
    for (unsigned i = 0; i < sizeof(modes)/sizeof(modes[0]); i++) {
        setenv("Z1_NATIVE_TEST_MODE", modes[i], 1);
        atomic_store(&stopped, false);
        count = exposure_count = luma_count = 0;
        thermal_mode = i == 10;
        stop_after = i==6 ? 195 : 2;
        struct ca_z1_overlay_control overlay={.desired=1,.applied=-EINPROGRESS};
        const bool zoom_test=i>=11, zoom_bad=i==13;
        struct ca_z1_zoom_control zoom={};
        atomic_store(&zoom.desired, 25U);
        atomic_store(&zoom.applied, 0U);
        atomic_store(&zoom.supported, 7U);
        bool valid=i==0 || i==5 || i==7 || i==8;
        bool overlay_test=i>=5 && i<=7;
        int result = ca_z1_native_receive(argv[0], &stopped, frame, exposure, NULL, overlay_test ? &overlay : NULL, i==8, tracking,
                                          NULL, NULL, zoom_test ? &zoom : NULL);
        if (overlay_test) assert(atomic_load(&overlay.applied)==(i==7 ? -ENOTSUP : 1));
        assert(result == (valid || i==6 || thermal_mode || (zoom_test && !zoom_bad) ? 0 : -1));
        assert(exposure_count == (valid ? 1U : 0U));
        assert(luma_count == (valid ? 1U : 0U));
        assert(count == (valid || thermal_mode || (zoom_test && !zoom_bad) ? 2U : i==6 ? 195U : 0U));
        if (i == 11) assert(atomic_load(&zoom.applied) == 25U && atomic_load(&zoom.desired) == 25U);
        if (i == 12) assert(atomic_load(&zoom.applied) == 10U && atomic_load(&zoom.desired) == 10U);
        /* None offered once the helper has gone. */
        if (zoom_test) assert(atomic_load(&zoom.supported) == 0U);
        assert(waitpid(-1, NULL, WNOHANG) == -1); /* no leaked helper children */
    }
    puts("Z1 native IPC: two fragmented streams, thermal stream 2, zoom requests and answers, malformed size/stream, "
         "truncated header and child cleanup passed");
    return 0;
}
