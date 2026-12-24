#pragma once
#include "camera_app/media.h"
#include "camera_app/exposure.h"
#include "camera_app/survey.h"
#include <atomic>
#include "camera_app/image_tracker.h"
#include <memory>
#include <cerrno>
#include <cmath>
#include <string>
struct ca_flow_frame;

// Image pipeline only. Gimbal transport/control remains a separate backend.
// A backend owns its SDK, capture workers and stream/recording resources. The
// frontend joins diagnostic readers before destroying or replacing it.
class APC_Media_Backend {
public:
    virtual ~APC_Media_Backend() = default;
    APC_Media_Backend(const APC_Media_Backend &) = delete;
    APC_Media_Backend &operator=(const APC_Media_Backend &) = delete;
    static std::unique_ptr<APC_Media_Backend> create(const ca_media_config &config);
    // Any thread (the cloud uploader's): whether a file is not to be uploaded yet, sent neither as it is nor deleted,
    // as the camera is not done with it (such as a photo saved before the clock was set, still to be re-dated). Not a
    // question for an instance, as a new recording resolution replaces it while the uploader asks: a backend whose
    // answer outlives its instances sets it (any thread). None set: no file is held.
    typedef bool (*upload_hold)(const char *path);
    static void set_upload_hold(upload_hold held);
    static bool upload_held(const char *path);
    virtual bool ready() const = 0;
    virtual void periodic(uint64_t) {} // main-thread maintenance only
    virtual int set_recording(bool active) = 0;
    // set_recording(true) with the settings a recording started now uses: settings that change no stream (such as
    // which camera to record) reach a running backend this way, taken under its own lock as it starts one, so one
    // that starts just after another ended by itself (a card write failing) has them too. *started says whether this
    // call started a recording, as against finding one running. This one, for a backend without such settings, tells
    // a new recording from the one running by its file's name.
    virtual int start_recording(const struct ca_config *settings, bool *started) {
        (void)settings;
        const bool was = recording();
        const char *name = was ? recording_path() : nullptr;
        const std::string before = name ? name : "";
        const int result = set_recording(true);
        const char *after = result == 0 && was ? recording_path() : nullptr;
        *started = result == 0 && (!was || (after && before != after));
        return result;
    }
    virtual bool recording() const = 0;
    // Whether recording files are open: true from the start until they are closed, so it can outlast recording() while a
    // slow card flushes (the uploader leaves a recording's files alone for as long as this is true).
    virtual bool recording_files_open() const { return recording(); }
    virtual const char * recording_path() const = 0;
    // Every file being recorded to (a camera that records the thermal view separately has a second); NULL past the last.
    virtual const char * recording_path_at(unsigned index) const { return index == 0 ? recording_path() : NULL; }
    virtual int set_zoom(float zoom) = 0;
    virtual float zoom() const = 0;
    virtual int set_lens_zoom(enum ca_media_lens lens, float zoom) { if (lens != CA_MEDIA_LENS_WIDE) { errno = EINVAL; return -1; } return set_zoom(zoom); }
    virtual float lens_zoom(enum ca_media_lens lens) const { return lens == CA_MEDIA_LENS_WIDE ? zoom() : NAN; }
    // Asynchronous lenses report measured zoom separately from their accepted
    // command, so moving feedback does not look like another owner's request.
    virtual float lens_zoom_command(enum ca_media_lens lens) const { return lens_zoom(lens); }
    virtual void cancel_zoom() {}
    virtual float hfov(bool thermal) const = 0;
    virtual unsigned frame_rate(bool thermal) const = 0;
    // Whether a camera's video frames arrive: false while they have stopped, or never came, as from a thermal camera
    // whose encoder did not start. A backend that cannot tell says true.
    virtual bool video_arriving(bool thermal) const { (void)thermal; return true; }
    virtual int set_lens(enum ca_media_lens lens) = 0;
    virtual enum ca_media_lens lens() const = 0;
    virtual int set_thermal_main(bool thermal_main) = 0;
    virtual bool thermal_main() const = 0;
    virtual bool side_by_side() const { return false; }
    virtual int set_side_by_side(bool enabled) { if(enabled) { errno=ENOTSUP; return -1; } return 0; }
    virtual int autofocus(uint16_t x, uint16_t y) = 0;
    virtual int manual_focus(int direction) = 0;
    virtual int set_focus_percent(float percent) = 0;
    virtual bool thermal_range(struct ca_thermal_range *range) = 0;
    virtual bool photo_available() const { return ready(); }
    virtual int capture_photo(enum ca_photo_scope scope) = 0;
    virtual float survey_hfov(unsigned) const { return 0; }
    virtual bool survey_available(unsigned) const { return false; }
    virtual int capture_survey(const ca_survey_request &, ca_survey_result &,
                              const std::atomic<uint64_t> &) { errno=ENOTSUP; return -1; }
    virtual int get_thermal_gain(uint8_t *gain) = 0;
    virtual int set_thermal_gain(uint8_t gain) = 0;
    virtual int get_thermal_palette(uint8_t *palette) = 0;
    virtual int set_thermal_palette(uint8_t palette) = 0;
    virtual int set_inverted(bool inverted) = 0;
    virtual int exposure(unsigned lens, struct ca_exposure *sample) = 0;
    virtual int apply_overlay(const struct ca_config *settings) = 0;
    virtual int configure_raw_thermal(const ca_config *) { return 0; }
    virtual int apply_image(const struct ca_config *settings) = 0;
    virtual bool tracking_available() const { return false; }
    // Called by the tracking or optical flow worker; bounded to 50ms, false if no new frame.
    virtual bool tracking_frame(ca_tracking_frame &) { return false; }
    // Main thread. nullptr removes the tracking box.
    virtual void tracking_overlay(const ca_tracking_status *) {}
    virtual bool flow_available() const { return false; }
    // Optical flow worker: the luma of the next frame's centre crop.
    virtual bool flow_frame(ca_flow_frame &, unsigned /*timeout_ms*/) { return false; }
protected:
    APC_Media_Backend() = default;
};
