/* SPDX-License-Identifier: MPL-2.0

Copyright (c) 2026 Adrian Cruceru - https://github.com/AdrianCX/picohive-firmware

This Source Code Form is subject to the terms of the Mozilla Public
License, v. 2.0. If a copy of the MPL was not distributed with this
file, You can obtain one at https://mozilla.org/MPL/2.0/.
*/

#pragma once

// A USB webcam: one JPEG on request, or video (MJPEG or the camera's own
// H.264) frame after frame. Detection, negotiation, streaming, reassembly,
// warm-up and recovery are all inside; everything advances from update(),
// which never blocks.
//
//   on_boot():   UvcCamera::get().begin();
//   on_update(): UvcCamera::get().update(now_us);
//
// A picture: request_frame(), then once capture() says Ready: frame(), release_frame().
// Video:      start_video() gives an owner id; next_video_frame() / release_video_frame()
//             with it until stop_video(). One video at a time: a new start_video() takes
//             it over and the old owner's calls fail. No pictures while video runs.

#include <cstdint>
#include <span>

#include "general_config.h"
#include "uvc_control.h"
#include "uvc_descriptors.h"
#include "uvc_stream.h"
#include "uvc_transport.h"

// The frames kept are on the heap only while the camera streams: sized at the
// largest warm-up frame plus UVC_FRAME_BUFFER_MARGIN_PERCENT (a picture) or
// UVC_VIDEO_BUFFER_FRAMES of them (video, so frames can wait while the link
// sends), taken again bigger when frames keep coming larger (checked every
// UVC_FRAME_BUFFER_CHECK_FRAMES frames, or at once when one does not fit),
// freed when the stream stops. 320x240 or 640x480 MJPEG from a webcam is
// 10-30 KB, H.264 a few KB with key frames several times that.
#ifndef UVC_FRAME_BUFFER_BYTES
#define UVC_FRAME_BUFFER_BYTES (64 * 1024)          // the most it may grow to
#endif

#ifndef UVC_FRAME_BUFFER_MARGIN_PERCENT
#define UVC_FRAME_BUFFER_MARGIN_PERCENT 10
#endif

#ifndef UVC_FRAME_BUFFER_CHECK_FRAMES
#define UVC_FRAME_BUFFER_CHECK_FRAMES 8
#endif

#ifndef UVC_FRAME_BUFFER_MIN_BYTES
#define UVC_FRAME_BUFFER_MIN_BYTES (8 * 1024)
#endif

#ifndef UVC_VIDEO_BUFFER_FRAMES
#define UVC_VIDEO_BUFFER_FRAMES 4
#endif

#ifndef UVC_VIDEO_BUFFER_MIN_BYTES
#define UVC_VIDEO_BUFFER_MIN_BYTES (48 * 1024)
#endif

// H.264 frames waiting longer than this (the link is behind) are skipped up
// to the next key frame, so the picture stays live instead of falling behind.
#ifndef UVC_VIDEO_MAX_LAG_MS
#define UVC_VIDEO_MAX_LAG_MS 500
#endif

// Heap left for everything else (TLS, the network) when taking the buffer.
#ifndef UVC_HEAP_RESERVE_BYTES
#define UVC_HEAP_RESERVE_BYTES (48 * 1024)
#endif

struct UvcCameraConfig
{
    uint16_t width = 320;            // the closest MJPEG size the camera offers
    uint16_t height = 240;
    uint8_t fps = 0;                 // 0: the camera's default rate for that size
    uint8_t warmup_frames = 15;      // dropped after a cold start (auto exposure: 8 was still dark on a C922)
    uint32_t keep_warm_ms = 30000;   // keep streaming this long after a capture, 0 = stop at once
    uint32_t timeout_ms = 3000;      // give up on a request after this
    uint16_t max_packet = 0;         // cap on bytes per (micro)frame, 0: 1023 at full speed, any at high speed
    uint32_t key_frame_ms = 1500;    // H.264: no key frame this long after asking for one, restart the stream
};

// How video is asked for beyond codec and size. Zero: the camera's own.
struct UvcVideoTuning
{
    uint8_t fps = 0;                 // at most the size's default rate
    uint32_t kbps = 0;               // H.264 average bitrate (peak the same), through UVCX
    uint8_t rate_control = 0;        // H.264 through UVCX: 1 constant bitrate, 2 variable, 3 constant quality
    uint8_t key_s = 0;               // H.264 through UVCX: a key frame every this many seconds

    bool operator==(const UvcVideoTuning&) const = default;
};

class UvcCamera
{
public:
    static UvcCamera& get();

    enum class State : uint8_t { NoCamera, Idle, Starting, Warm, Capturing, FrameReady, Video, Error };
    enum class Capture : uint8_t { None, Pending, Ready, Failed };

    bool begin(const UvcCameraConfig& config = UvcCameraConfig());
    void update(uint64_t now_us);

    // false: no camera, video running, or a request is already running / its frame not yet released.
    // With a size: the closest MJPEG size the camera offers (0 x 0: the configured one).
    // A size other than the one streaming restarts the stream at that size.
    bool request_frame(uint16_t width = 0, uint16_t height = 0);
    void cancel_request();

    State state() const;
    Capture capture() const { return m_capture; }
    bool frame_ready() const { return m_capture == Capture::Ready; }
    std::span<const uint8_t> frame() const;
    void release_frame();

    // Video. 0: refused (no camera, no such codec, a picture on its way), see last_error().
    uint32_t start_video(UvcCodec codec, uint16_t width, uint16_t height, const UvcVideoTuning& tuning = UvcVideoTuning());
    void stop_video(uint32_t owner);
    bool video_owned_by(uint32_t owner) const { return (owner != 0) && (m_video_owner == owner); }

    // The frame to send next, kept until release_video_frame(); false while
    // there is none yet. MJPEG skips to the newest frame, H.264 keeps the order
    // (skipping to a key frame when they wait over UVC_VIDEO_MAX_LAG_MS).
    bool next_video_frame(uint32_t owner, UvcQueuedFrame& out);
    void release_video_frame(uint32_t owner);

    // What the video is (once its stream runs): codec and size.
    bool video_streaming() const;
    UvcCodec video_codec() const { return m_want_codec; }
    uint16_t video_width() const { return m_want_width; }
    uint16_t video_height() const { return m_want_height; }
    const UvcVideoTuning& video_tuning() const { return m_tuning; }

    bool has_codec(UvcCodec codec) const { return uvc_has_codec(m_info, codec); }

    const char *last_error() const { return m_error; }

    void park(bool on);
    bool parked() const { return !m_started || m_parked; }

    // The time update() was last given.
    uint64_t now_us() const { return m_now_us; }

    // Single-line status for a command reply / the log.
    void describe(char *out, uint32_t len) const;

    // "sizes: 160x120 320x240 ...; h264: 160x90 ...", the MJPEG (and H.264) sizes the camera offers.
    void list_sizes(char *out, uint32_t len) const;

    // The size the last frame was taken at.
    uint16_t width() const { return m_frame_info ? m_frame_info->width : 0; }
    uint16_t height() const { return m_frame_info ? m_frame_info->height : 0; }

    const UvcStreamStats& stream_stats() const { return m_assembler.stats(); }

    // The frame buffer's size now, 0 while not streaming.
    uint32_t buffer_bytes() const { return m_buffer_bytes; }

private:
    enum class Step : uint8_t
    {
        NoCamera,
        Idle,
        UvcxConfig,
        ProbeDefault,
        ProbeSet,
        ProbeGet,
        CommitSet,
        Tune,
        SetAlt,
        Warmup,
        Streaming,
        StopIso,
        AltZero,
        Error,
    };

    void open_device();
    void start_stream();
    void probe_default();
    void probe_set(bool have_defaults);

    // Before the probe (H.264, a UVCX unit, something to set): UVCX video
    // config GET_CUR, SET_CUR with the tuning, GET_CUR to log what stuck,
    // COMMIT. false: nothing (more) to send.
    bool uvcx_config_next();

    // After commit, before the stream runs (the Pico cannot send controls
    // while it does): the UVCX settings of m_tuning, then a read back of the
    // bitrate for the log. false: nothing left, go on to set the alt.
    bool tune_next();
    void set_alt_for_stream();
    void restart_stream(bool quick);
    void advance();
    void streaming();
    void begin_taking();
    bool wait_op(const char *what);
    void fail_step(const char *why);
    void fail_request(const char *why);
    void teardown();
    void set_error(const char *why);
    void set_no_camera_error();
    void enter(Step step);
    bool consumer_active() const;

    // H.264 key frames: asked of the camera through UVCX, the stream restarted
    // when none comes.
    void want_key_frame();
    void key_frame_step();

    // Back to back captures (the page's live view) would log one line each:
    // the first of a run is traced in full, the rest are counted and summed
    // up once per LOG_WINDOW_US. Failures the same. Video logs its own window.
    bool log_capture();
    bool log_failure();
    void log_window();

    // The frame buffer: taken when warm-up ends, taken again bigger while
    // streaming (check_buffer), given back when the stream stops.
    uint32_t buffer_size_for(uint32_t largest_frame) const;
    bool take_buffer(uint32_t bytes);
    void check_buffer();
    void free_buffer();

    UvcTransport *m_transport = nullptr;
    UvcCameraConfig m_config;
    UvcDeviceInfo m_info;
    const UvcFrameInfo *m_frame_info = nullptr;     // what is streaming
    const UvcFrameInfo *m_want_frame = nullptr;     // what the next capture wants
    UvcCodec m_want_codec = UvcCodec::Mjpeg;
    uint16_t m_want_width = 0;                      // what was asked, to pick again after a replug
    uint16_t m_want_height = 0;
    const UvcAltInfo *m_alt = nullptr;
    UvcProbe m_probe;
    alignas(4) uint8_t m_probe_bytes[UVC_PROBE_MAX_BYTES] = {};
    uint16_t m_probe_len = 26;

    UvcFrameAssembler m_assembler;
    UvcFrameQueue m_queue;

    Step m_step = Step::NoCamera;
    Capture m_capture = Capture::None;
    bool m_requested = false;
    bool m_started = false;
    bool m_quick = false;              // the stream restarts with no warm-up, keeping the buffer

    // Video.
    uint32_t m_video_owner = 0;
    uint32_t m_last_owner = 0;
    bool m_video_held = false;

    // H.264 key frames.
    bool m_key_wanted = false;         // waiting for one
    bool m_key_asked = false;          // asked the camera since
    bool m_xu_busy = false;            // the UVCX control transfer is on its way
    bool m_xu_works = true;            // false once the camera refused it
    uint64_t m_key_since_us = 0;
    uint64_t m_key_restarted_us = 0;   // the last stream restart for a key frame
    alignas(4) uint8_t m_xu_bytes[4] = {};

    // Tuning: what is wanted, and what the running stream was started with.
    UvcVideoTuning m_tuning;
    UvcVideoTuning m_tuned;
    uint8_t m_tune_stage = 0;
    alignas(4) uint8_t m_tune_bytes[12] = {};
    alignas(4) uint8_t m_uvcx_config[48] = {};
    uint8_t m_uvcx_stage = 0;
    bool m_uvcx_have = false;          // GET_CUR answered, the block is the camera's

    uint64_t m_now_us = 0;
    uint64_t m_step_us = 0;
    uint64_t m_request_us = 0;
    uint64_t m_stream_start_us = 0;
    uint64_t m_last_use_us = 0;
    uint64_t m_retry_us = 0;
    uint32_t m_warmup_from = 0;

    // Measurements, for the log and describe().
    uint32_t m_cold_start_ms = 0;
    uint32_t m_last_capture_ms = 0;
    uint32_t m_captures = 0;
    uint32_t m_failures = 0;
    uint32_t m_video_frames = 0;
    uint32_t m_video_skipped = 0;      // frames never sent (MJPEG: older ones; H.264: lag)
    uint32_t m_key_requests = 0;
    uint32_t m_key_restarts = 0;

    // The current log window (0: none open), see log_capture().
    uint64_t m_window_us = 0;
    uint32_t m_window_captures = 0;
    uint32_t m_window_failures = 0;
    uint64_t m_window_ms = 0;
    uint64_t m_window_bytes = 0;
    uint32_t m_window_largest = 0;
    uint32_t m_window_video = 0;
    uint32_t m_window_keys_from = 0;   // key_frames when the window opened

    uint8_t *m_buffer = nullptr;
    uint32_t m_buffer_bytes = 0;
    bool m_free_pending = false;       // stopped while a frame was held
    bool m_grow_logged = false;        // "can't grow" said once per stream
    uint32_t m_overflow_seen = 0;

    char m_error[160] = {};
    bool m_parking = false;
    bool m_parked = false;
};
