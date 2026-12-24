#ifndef CAMERA_APP_MAVLINK_SERVER_H
#define CAMERA_APP_MAVLINK_SERVER_H

#include "camera_app/config.h"
#include <stddef.h>
#include <stdint.h>

struct ca_backend;
struct ca_media;
struct ca_mavlink_server;

struct ca_mavlink_server_config {
    const bool *manual_control;
    /* APCAM_MAVLINK_ENDS_MANUAL: ends the browser's manual control, before a
     * MAVLink gimbal command is carried out; NULL for none. */
    void (*end_manual_control)(void *context, const char *reason);
    void *manual_context;
    unsigned tcp_port;
    unsigned udp_port;
    const char *uart_device;
    unsigned rtsp_port;
    const char *record_root;
    const char *capture_root;
    const char *log_root;
    const char *config_path;
    const char *network_error;
    enum ca_photo_scope photo_scope;
    struct ca_config settings;
    struct ca_backend *backend;
    struct ca_media *media;
    const char *upload_ca_file; /* uploads; targets with APCAM_HAVE_UPLOAD */
    const char *rclone_config;
    /* APCAM_MAVLINK_QUIET_REPEATS: a file, in a RAM file system, noting the
     * gimbal information the flight controller was last given; NULL for none. */
    const char *gimbal_note_path;
};

int ca_mavlink_server_open(struct ca_mavlink_server **server,
                           const struct ca_mavlink_server_config *config);
int ca_mavlink_server_fd(const struct ca_mavlink_server *server);
int ca_mavlink_server_handle(struct ca_mavlink_server *server);
void ca_mavlink_server_suspend_gimbal(struct ca_mavlink_server *server);
/* true while a survey holds the gimbal; external pointing is ignored then */
bool ca_mavlink_server_survey_owns_gimbal(const struct ca_mavlink_server *server);
/* Milliseconds since the current recording started, as CAMERA_CAPTURE_STATUS
 * reports it; 0 when not recording or without a server. */
uint32_t ca_mavlink_server_recording_ms(const struct ca_mavlink_server *server);
/* A recording started or stopped by the local control channel: its time
 * starts again, as for MAV_CMD_VIDEO_START_CAPTURE and _STOP_CAPTURE. */
void ca_mavlink_server_recording_changed(struct ca_mavlink_server *server, bool recording);
/* A zoom from the local control channel (the Live page's slider) ends a
 * continuous MAVLink zoom, also one that asks for the same zoom just then. */
void ca_mavlink_server_stop_zoom(struct ca_mavlink_server *server);
void ca_mavlink_server_feed_mcu(struct ca_mavlink_server *server,
                                const uint8_t *data, size_t length);
void ca_mavlink_server_periodic(struct ca_mavlink_server *server);
void ca_mavlink_server_close(struct ca_mavlink_server *server);

#endif
