#ifndef CAMERA_APP_MP4_H
#define CAMERA_APP_MP4_H

#include "apcam/config.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <time.h>

#ifdef __cplusplus
extern "C" {
#define CA_MP4_DEFAULT_CODEC = CA_VIDEO_H264
#else
#define CA_MP4_DEFAULT_CODEC
#endif

struct ca_mp4;
struct ca_fmp4;

typedef int (*ca_fmp4_write_fn)(void *opaque, const void *data,
                                size_t length);

/* Shared recorder: APCG uses fragmented MP4 with per-frame telemetry SEI;
 * MISB uses MPEG-TS with frame-synchronous ST 0601 KLV. The format is captured
 * when opening; callers name files with ca_video_recording_extension().
 * Complete fragments/transport packets are playable
 * before close; background data syncs limit buffered loss on a crash.
 * FAT/vfat recordings roll on an IDR after 4 GiB minus 64 MiB, with a hard
 * ceiling of 4 GiB minus one byte. Size-based rollover applies only to FAT/vfat.
 * On any filesystem, changed MP4 parameter sets start a new part at the next
 * random-access picture. Continuations use <stem>_part0002.<extension>,
 * preserve decoder headers, and restart the sample/telemetry timeline at zero.
 * Close waits for the last sync of every part and reports asynchronous I/O errors. */
int ca_mp4_open(struct ca_mp4 **writer, const char *path,
                unsigned width, unsigned height, unsigned frame_rate,
                enum ca_video_codec codec CA_MP4_DEFAULT_CODEC);
/* Time samples from the frame pts (us), not the nominal rate. Call after open. */
void ca_mp4_use_pts_timing(struct ca_mp4 *writer);
/* One complete Annex-B access unit per call, including all slices/SEI.
 * Playback uses the configured constant frame rate unless pts timing is on. */
struct ca_optics;
int ca_mp4_write_video(struct ca_mp4 *writer, const uint8_t *annex_b,
                      size_t length, uint64_t pts, bool key_frame, const struct ca_optics *optics);
int ca_mp4_close(struct ca_mp4 *writer);
/* A recording file's identity, which a file put under its name since, as by
 * hand, does not have. While the file is open: its device and inode, as stat
 * gives them (inode 0: not known). Once it has closed (closed): its size and
 * the FNV-1a digest of its first 64 KiB as it closed (known: they could be
 * read), as Linux's FAT and exFAT drivers give a file another inode number
 * once it has dropped out of the inode cache, as a closed file can. */
struct ca_file_id {
    unsigned long long device, inode;
    bool closed, known;
    unsigned long long size, digest;
};
/* Whether path now names a file other than id's: by its device and inode
 * while id's file is open, by its size and digest once it has closed. Not if
 * it is gone, nor if either cannot be told. */
bool ca_file_id_replaced(const char *path, const struct ca_file_id *id);
/* As ca_mp4_close, also giving the identities of the recording's files as
 * they closed, first to last (at most max of them into ids), and how many it
 * has (parts, when given). */
int ca_mp4_close_ids(struct ca_mp4 *writer, struct ca_file_id *ids, unsigned max, unsigned *parts);
/* A recording's files under new names: path and its _partNNNN continuations,
 * to the same name made from to. parts: how many there are (0: as many as
 * exist). ids, when given, are its files' identities as they were recorded
 * (ca_mp4_file_ids), for the first known of them: a later part whose name
 * another file has taken since, as one put there by hand, stays as it is,
 * neither renamed nor dated, and the others go on; with the first's taken,
 * none are (ENOENT). modified, when given, becomes each file's access and
 * modification time, set before it is renamed: a file whose time cannot be
 * set fails the call with that error, under its old name. With to the same
 * as from, only the times. No file under a new name is replaced, not even
 * one put there as this renames (EEXIST). On a failure the files renamed go
 * back, each only to an old name still free. */
int ca_mp4_rename_files(const char *from, const char *to, unsigned parts, const struct timespec *modified,
                        const struct ca_file_id *ids, unsigned known);
/* How many files a recording has so far: its first and its _partNNNN ones. */
unsigned ca_mp4_parts(const struct ca_mp4 *writer);
/* The identities of a recording's files so far, first to last (the open one
 * as it was made, the others as they closed): at most max of them into ids.
 * Returns how many files it has. */
unsigned ca_mp4_file_ids(const struct ca_mp4 *writer, struct ca_file_id *ids, unsigned max);
/* An open recording's files under a new name, as ca_mp4_rename_files with
 * their identities; later parts follow it. */
int ca_mp4_rename(struct ca_mp4 *writer, const char *path);
/* Whether another file has taken the place of the recording's first under
 * its name, as one put there by hand. Not if it is gone. */
bool ca_mp4_first_part_replaced(const struct ca_mp4 *writer);

/* Sequential fragmented MP4 for non-seekable transports.  The callback is
 * invoked synchronously and must consume the complete buffer before returning.
 */
int ca_fmp4_open(struct ca_fmp4 **writer, unsigned width, unsigned height,
                 unsigned frame_rate, ca_fmp4_write_fn write, void *opaque,
                 enum ca_video_codec codec CA_MP4_DEFAULT_CODEC);
int ca_fmp4_write_video(struct ca_fmp4 *writer, const uint8_t *annex_b,
                       size_t length, uint64_t pts, bool key_frame, const struct ca_optics *optics);
int ca_fmp4_close(struct ca_fmp4 *writer);

#undef CA_MP4_DEFAULT_CODEC
#ifdef __cplusplus
}
#endif

#endif
