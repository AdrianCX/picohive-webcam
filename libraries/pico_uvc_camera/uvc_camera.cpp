/* SPDX-License-Identifier: MPL-2.0

Copyright (c) 2026 Adrian Cruceru - https://github.com/AdrianCX/picohive-firmware

This Source Code Form is subject to the terms of the Mozilla Public
License, v. 2.0. If a copy of the MPL was not distributed with this
file, You can obtain one at https://mozilla.org/MPL/2.0/.
*/

#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "memory_stats.h"
#include "pico_logger.h"
#include "uvc_camera.h"

namespace
{
    constexpr uint64_t RETRY_US = 5000000;
    constexpr uint64_t LOG_WINDOW_US = 10000000;
    constexpr uint16_t FULL_SPEED_MAX_PACKET = 1023;
    constexpr uint16_t HIGH_SPEED_MAX_PACKET = 3072;

    // UVCX (USB Video Class Extensions for H.264).
    constexpr uint8_t UVCX_VIDEO_CONFIG_PROBE = 0x01;    // the 46 byte uvcx_video_config_probe_commit_t
    constexpr uint8_t UVCX_VIDEO_CONFIG_COMMIT = 0x02;
    constexpr uint16_t UVCX_CONFIG_BYTES = 46;
    constexpr uint8_t UVCX_RATE_CONTROL_MODE = 0x03;     // wLayerID, bRateControlMode
    constexpr uint8_t UVCX_PICTURE_TYPE_CONTROL = 0x09;  // wLayerID, wPicType
    constexpr uint8_t UVCX_BITRATE_LAYERS = 0x0e;        // wLayerID, dwPeakBitrate, dwAverageBitrate (bit/s)
    constexpr uint16_t UVCX_PICTURE_IDR_WITH_SPS_PPS = 0x0002;

    uint32_t ms_between(uint64_t from_us, uint64_t to_us) { return (uint32_t)((to_us - from_us) / 1000); }
}

UvcCamera& UvcCamera::get()
{
    static UvcCamera instance;
    return instance;
}

bool UvcCamera::begin(const UvcCameraConfig& config)
{
    m_config = config;
    m_want_width = m_config.width;
    m_want_height = m_config.height;
    m_transport = &uvc_platform_transport();
    m_queue.set_buffer(nullptr, 0);
    m_assembler.set_queue(&m_queue);
    m_started = m_transport->begin();

    trace("UvcCamera::begin: want %ux%u, frame buffer taken while streaming (up to %u bytes), transport %s",
          m_config.width, m_config.height, (unsigned)UVC_FRAME_BUFFER_BYTES, m_started ? "up" : "failed");

    return m_started;
}

UvcCamera::State UvcCamera::state() const
{
    switch (m_step)
    {
        case Step::NoCamera:
            return State::NoCamera;
        case Step::Idle:
        case Step::StopIso:
        case Step::AltZero:
            return State::Idle;
        case Step::Error:
            return State::Error;
        case Step::Streaming:
            if (m_video_owner != 0) return State::Video;
            if (m_capture == Capture::Pending) return State::Capturing;
            if (m_capture == Capture::Ready) return State::FrameReady;
            return State::Warm;
        case Step::UvcxConfig:
        case Step::ProbeDefault:
        case Step::ProbeSet:
        case Step::ProbeGet:
        case Step::CommitSet:
        case Step::Tune:
        case Step::SetAlt:
        case Step::Warmup:
            return State::Starting;
    }
    return State::Error;
}

void UvcCamera::enter(Step step)
{
    m_step = step;
    m_step_us = m_now_us;
}

void UvcCamera::set_error(const char *why)
{
    snprintf(m_error, sizeof(m_error), "%s", why);
}

void UvcCamera::park(bool on)
{
    if (on)
    {
        m_parking = true;
        return;
    }
    if (!m_parking)
    {
        return;
    }
    trace("UvcCamera: no restart after all, finding the camera again");
    m_parking = false;
    m_parked = false;
    m_transport->unpark();
}

void UvcCamera::set_no_camera_error()
{
    if (!m_started)
    {
        set_error("camera not started");
        return;
    }
    if (m_parking)
    {
        set_error("board restarting");
        return;
    }
    if (m_step == Step::Error)
    {
        return;
    }
    char why[128];
    m_transport->why_absent(why, sizeof(why));
    snprintf(m_error, sizeof(m_error), "no camera%s%s", why[0] ? ": " : "", why);
}

bool UvcCamera::consumer_active() const
{
    return (m_video_owner != 0) || (m_capture == Capture::Pending) || (m_capture == Capture::Ready);
}

bool UvcCamera::request_frame(uint16_t width, uint16_t height)
{
    if (!m_started || (m_step == Step::NoCamera) || (m_step == Step::Error))
    {
        set_no_camera_error();
        return false;
    }

    if (m_video_owner != 0)
    {
        set_error("busy: video is on");
        return false;
    }

    if ((m_capture == Capture::Pending) || (m_capture == Capture::Ready))
    {
        set_error("busy");
        return false;
    }

    const UvcFrameInfo *frame = uvc_pick_frame(m_info, UvcCodec::Mjpeg, width ? width : m_config.width, height ? height : m_config.height);
    if (frame == nullptr)
    {
        set_error("the camera has no MJPEG");
        return false;
    }

    m_want_codec = UvcCodec::Mjpeg;
    m_want_frame = frame;
    m_want_width = frame->width;
    m_want_height = frame->height;
    m_tuning = UvcVideoTuning();

    m_requested = true;
    m_capture = Capture::Pending;
    m_request_us = m_now_us;
    m_error[0] = 0;

    if (m_step == Step::Streaming)
    {
        if (m_want_frame != m_frame_info)
        {
            trace("UvcCamera: switching %s %ux%u -> mjpeg %ux%u", uvc_codec_name(m_frame_info->codec), m_frame_info->width,
                  m_frame_info->height, m_want_frame->width, m_want_frame->height);
            restart_stream(false);
        }
        else
        {
            begin_taking();
        }
    }
    else if (m_step == Step::Idle)
    {
        start_stream();
    }

    return true;
}

void UvcCamera::cancel_request()
{
    if (m_capture == Capture::Pending)
    {
        m_requested = false;
        m_capture = Capture::None;
        m_assembler.set_take(UvcFrameAssembler::Take::None);
        m_queue.clear();
        m_last_use_us = m_now_us;
    }
}

std::span<const uint8_t> UvcCamera::frame() const
{
    UvcQueuedFrame f;
    if ((m_capture != Capture::Ready) || !m_queue.front(f))
    {
        return {};
    }
    return std::span<const uint8_t>(f.data, f.size);
}

void UvcCamera::release_frame()
{
    if (m_capture == Capture::Ready)
    {
        m_queue.pop();
    }

    if (m_capture != Capture::Pending)
    {
        m_capture = Capture::None;
    }

    m_last_use_us = m_now_us;

    if (m_free_pending)
    {
        free_buffer();
    }
}

uint32_t UvcCamera::start_video(UvcCodec codec, uint16_t width, uint16_t height, const UvcVideoTuning& tuning)
{
    if (!m_started || (m_step == Step::NoCamera) || (m_step == Step::Error))
    {
        set_no_camera_error();
        return 0;
    }

    if ((m_capture == Capture::Pending) || (m_capture == Capture::Ready))
    {
        set_error("busy: a picture is on its way");
        return 0;
    }

    const UvcFrameInfo *frame = uvc_pick_frame(m_info, codec, width ? width : m_config.width, height ? height : m_config.height);
    if (frame == nullptr)
    {
        snprintf(m_error, sizeof(m_error), "the camera has no %s", uvc_codec_name(codec));
        return 0;
    }

    if (m_video_owner != 0)
    {
        trace("UvcCamera: video taken over by a new viewer");
        if (m_video_held)
        {
            m_queue.pop();
            m_video_held = false;
        }
    }

    if (++m_last_owner == 0)
    {
        ++m_last_owner;
    }

    m_video_owner = m_last_owner;
    m_video_held = false;
    m_tuning = tuning;
    m_want_codec = codec;
    m_want_frame = frame;
    m_want_width = frame->width;
    m_want_height = frame->height;
    m_error[0] = 0;
    m_last_use_us = m_now_us;

    trace("UvcCamera: video %s %ux%u asked for (fps %u, %u kbit/s, rate control %u, key frame every %u s; 0: the camera's)",
          uvc_codec_name(codec), frame->width, frame->height, m_tuning.fps, (unsigned)m_tuning.kbps, m_tuning.rate_control,
          m_tuning.key_s);

    if (m_step == Step::Streaming)
    {
        if ((m_want_frame != m_frame_info) || !(m_tuning == m_tuned))
        {
            trace("UvcCamera: switching %s %ux%u -> %s %ux%u", uvc_codec_name(m_frame_info->codec), m_frame_info->width,
                  m_frame_info->height, uvc_codec_name(codec), frame->width, frame->height);
            restart_stream(false);
        }
        else
        {
            begin_taking();
        }
    }
    else if (m_step == Step::Idle)
    {
        start_stream();
    }

    return m_video_owner;
}

void UvcCamera::stop_video(uint32_t owner)
{
    if (!video_owned_by(owner))
    {
        return;
    }

    trace("UvcCamera: video stopped, %u frames sent, %u skipped", (unsigned)m_video_frames, (unsigned)m_video_skipped);

    m_video_owner = 0;
    m_video_held = false;
    m_key_wanted = false;
    m_assembler.set_take(UvcFrameAssembler::Take::None);
    m_queue.clear();
    m_last_use_us = m_now_us;

    if (m_free_pending)
    {
        free_buffer();
    }
}

bool UvcCamera::video_streaming() const
{
    return (m_step == Step::Streaming) && (m_video_owner != 0) && (m_frame_info != nullptr) && (m_frame_info == m_want_frame);
}

bool UvcCamera::next_video_frame(uint32_t owner, UvcQueuedFrame& out)
{
    if (!video_owned_by(owner) || !video_streaming())
    {
        return false;
    }

    if (m_video_held)
    {
        return m_queue.front(out);
    }

    if (m_queue.count() == 0)
    {
        return false;
    }

    if (m_frame_info->codec == UvcCodec::Mjpeg)
    {
        // Only the newest picture matters.
        while (m_queue.count() > 1)
        {
            m_queue.pop();
            ++m_video_skipped;
        }
    }
    else
    {
        UvcQueuedFrame oldest;
        UvcQueuedFrame newest;
        m_queue.front(oldest);
        m_queue.back(newest);

        if ((newest.time_ms - oldest.time_ms) > UVC_VIDEO_MAX_LAG_MS)
        {
            // The link is behind: jump to the newest key frame waiting, or to the next one coming.
            int32_t key = -1;
            UvcQueuedFrame f;
            for (uint32_t i = 0; m_queue.at(i, f); ++i)
            {
                if (f.key)
                {
                    key = (int32_t)i;
                }
            }

            uint32_t skip = (key >= 0) ? (uint32_t)key : m_queue.count();
            for (uint32_t i = 0; i < skip; ++i)
            {
                m_queue.pop();
                ++m_video_skipped;
            }

            if (key < 0)
            {
                trace("UvcCamera: video %u ms behind, %u frames skipped, waiting for a key frame",
                      (unsigned)(newest.time_ms - oldest.time_ms), (unsigned)skip);
                m_assembler.wait_for_key();
                want_key_frame();
                return false;
            }
        }
    }

    if (!m_queue.front(out))
    {
        return false;
    }

    m_video_held = true;
    ++m_video_frames;
    ++m_window_video;
    m_window_bytes += out.size;
    if (out.size > m_window_largest)
    {
        m_window_largest = out.size;
    }
    if (m_window_us == 0)
    {
        m_window_us = m_now_us;
        m_window_keys_from = m_assembler.stats().key_frames;
    }
    m_last_use_us = m_now_us;
    return true;
}

void UvcCamera::release_video_frame(uint32_t owner)
{
    if (video_owned_by(owner) && m_video_held)
    {
        m_queue.pop();
        m_video_held = false;
    }

    if (m_free_pending)
    {
        free_buffer();
    }
}

void UvcCamera::want_key_frame()
{
    if (!m_key_wanted)
    {
        m_key_wanted = true;
        m_key_asked = false;
        m_key_since_us = m_now_us;
    }
}

void UvcCamera::key_frame_step()
{
    if (m_assembler.waiting_for_key())
    {
        want_key_frame();
    }

    if (!m_key_wanted)
    {
        return;
    }

    if (!m_assembler.waiting_for_key())
    {
        m_key_wanted = false;
        return;
    }

    // No way to ask (no UVCX, or the transport cannot while streaming): a
    // restarted stream begins with one, once per key_frame_ms at most.
    bool can_ask = (m_info.uvcx_unit != 0) && m_xu_works && m_transport->control_while_streaming();
    if (!can_ask)
    {
        if ((m_key_restarted_us == 0) || (ms_between(m_key_restarted_us, m_now_us) > m_config.key_frame_ms))
        {
            ++m_key_restarts;
            m_key_restarted_us = m_now_us;
            m_key_wanted = false;
            restart_stream(true);
        }
        return;
    }

    if (!m_key_asked && !m_xu_busy)
    {
        UsbSetup setup;
        setup.bmRequestType = 0x21;
        setup.bRequest = 0x01;                     // SET_CUR
        setup.wValue = (uint16_t)(UVCX_PICTURE_TYPE_CONTROL << 8);
        setup.wIndex = (uint16_t)((m_info.uvcx_unit << 8) | m_info.control_interface);
        setup.wLength = sizeof(m_xu_bytes);

        m_xu_bytes[0] = 0;                         // wLayerOrViewID
        m_xu_bytes[1] = 0;
        m_xu_bytes[2] = (uint8_t)(UVCX_PICTURE_IDR_WITH_SPS_PPS & 0xff);
        m_xu_bytes[3] = (uint8_t)(UVCX_PICTURE_IDR_WITH_SPS_PPS >> 8);

        if (m_transport->control(setup, m_xu_bytes))
        {
            m_xu_busy = true;
            ++m_key_requests;
        }
        m_key_asked = true;
    }

    if (ms_between(m_key_since_us, m_now_us) > m_config.key_frame_ms)
    {
        trace("UvcCamera: no H.264 key frame %u ms after %s, restarting the stream", (unsigned)m_config.key_frame_ms,
              ((m_key_requests > 0) && m_xu_works) ? "asking the camera for one" : "a gap");
        ++m_key_restarts;
        m_key_restarted_us = m_now_us;
        m_key_wanted = false;
        restart_stream(true);
    }
}

void UvcCamera::fail_request(const char *why)
{
    set_error(why);
    if (log_failure())
    {
        trace("UvcCamera: capture failed: %s", why);
    }

    m_assembler.set_take(UvcFrameAssembler::Take::None);
    m_requested = false;

    if (m_capture == Capture::Pending)
    {
        m_capture = Capture::Failed;
        ++m_failures;
    }
}

bool UvcCamera::log_capture()
{
    if (m_window_us == 0)
    {
        m_window_us = m_now_us;
        m_window_keys_from = m_assembler.stats().key_frames;
        return true;
    }

    ++m_window_captures;
    m_window_ms += m_last_capture_ms;
    uint32_t size = frame().size();
    m_window_bytes += size;
    if (size > m_window_largest)
    {
        m_window_largest = size;
    }
    return false;
}

bool UvcCamera::log_failure()
{
    if (m_window_us == 0)
    {
        m_window_us = m_now_us;
        m_window_keys_from = m_assembler.stats().key_frames;
        return true;
    }

    ++m_window_failures;
    return false;
}

void UvcCamera::log_window()
{
    if ((m_window_us == 0) || ((m_now_us - m_window_us) < LOG_WINDOW_US))
    {
        return;
    }

    const UvcStreamStats& s = m_assembler.stats();
    uint32_t secs = (uint32_t)((m_now_us - m_window_us) / 1000000);

    if (m_window_video > 0)
    {
        uint32_t tenths = (uint32_t)((uint64_t)m_window_video * 10000000 / (m_now_us - m_window_us));
        trace("UvcCamera: last %u s: video %s %ux%u, %u frames sent (%u.%u fps, avg %u bytes, largest %u, %u kbit/s), "
              "%u key frames, skipped so far %u, waited for key %u, dropped %u error, %u overflow, %u invalid, queue %u of %u B",
              (unsigned)secs, uvc_codec_name(m_frame_info ? m_frame_info->codec : m_want_codec), width(), height(),
              (unsigned)m_window_video, (unsigned)(tenths / 10), (unsigned)(tenths % 10),
              (unsigned)(m_window_bytes / m_window_video), (unsigned)m_window_largest,
              (unsigned)(m_window_bytes * 8 / 1000 / (secs ? secs : 1)), (unsigned)(s.key_frames - m_window_keys_from),
              (unsigned)m_video_skipped, (unsigned)s.dropped_wait_key, (unsigned)s.dropped_error, (unsigned)s.dropped_overflow,
              (unsigned)s.dropped_invalid, (unsigned)m_queue.used(), (unsigned)m_queue.capacity());
    }
    else if ((m_window_captures > 0) || (m_window_failures > 0))
    {
        uint32_t captures = (m_window_captures > 0) ? m_window_captures : 1;
        trace("UvcCamera: last %u s: %u more frames (avg %u ms, avg %u bytes, largest %u), %u failed (last: %s); dropped so far %u error, %u overflow, %u invalid",
              (unsigned)secs, (unsigned)m_window_captures, (unsigned)(m_window_ms / captures),
              (unsigned)(m_window_bytes / captures), (unsigned)m_window_largest, (unsigned)m_window_failures,
              (m_window_failures > 0) ? m_error : "-", (unsigned)s.dropped_error, (unsigned)s.dropped_overflow, (unsigned)s.dropped_invalid);
    }
    else
    {
        m_window_us = 0;
        return;
    }

    m_window_us = m_now_us;
    m_window_keys_from = s.key_frames;
    m_window_captures = 0;
    m_window_failures = 0;
    m_window_ms = 0;
    m_window_bytes = 0;
    m_window_largest = 0;
    m_window_video = 0;
}

uint32_t UvcCamera::buffer_size_for(uint32_t largest_frame) const
{
    uint64_t want;
    uint64_t least;

    if (m_video_owner != 0)
    {
        want = (uint64_t)largest_frame * UVC_VIDEO_BUFFER_FRAMES;
        least = UVC_VIDEO_BUFFER_MIN_BYTES;
    }
    else
    {
        want = (uint64_t)largest_frame * (100 + UVC_FRAME_BUFFER_MARGIN_PERCENT) / 100;
        least = UVC_FRAME_BUFFER_MIN_BYTES;
    }

    want = (want + 1023) & ~(uint64_t)1023;
    if (want < least)
    {
        want = least;
    }
    if (want > UVC_FRAME_BUFFER_BYTES)
    {
        want = UVC_FRAME_BUFFER_BYTES;
    }
    return (uint32_t)want;
}

bool UvcCamera::take_buffer(uint32_t bytes)
{
    if ((m_buffer != nullptr) && (bytes <= m_buffer_bytes))
    {
        return true;
    }

    // Frames kept in the buffer there is would move: keep it, small or not.
    if ((m_buffer != nullptr) && ((m_capture == Capture::Ready) || m_video_held || (m_queue.count() > 0)))
    {
        return true;
    }

    uint32_t free_heap = getFreeHeap();
    uint32_t largest = getLargestFreeBlock();
    if ((free_heap < bytes + UVC_HEAP_RESERVE_BYTES) || (largest < bytes))
    {
        if (!m_grow_logged)
        {
            trace("UvcCamera: no room for a %u byte frame buffer: %u bytes free, largest block %u, %u kept free",
                  (unsigned)bytes, (unsigned)free_heap, (unsigned)largest, (unsigned)UVC_HEAP_RESERVE_BYTES);
            m_grow_logged = true;
        }
        return (m_buffer != nullptr);
    }

    uint8_t *buffer = static_cast<uint8_t *>(malloc(bytes));
    if (buffer == nullptr)
    {
        return (m_buffer != nullptr);
    }

    m_queue.set_buffer(buffer, bytes);
    m_assembler.set_queue(&m_queue);         // gives up a frame half copied

    free(m_buffer);
    m_buffer = buffer;
    m_buffer_bytes = bytes;
    return true;
}

void UvcCamera::check_buffer()
{
    // Only with nothing kept in it: the frames there would move.
    if ((m_queue.count() > 0) || m_video_held || (m_capture == Capture::Ready))
    {
        return;
    }

    const UvcStreamStats& s = m_assembler.stats();
    bool overflowed = (s.dropped_overflow != m_overflow_seen);
    m_overflow_seen = s.dropped_overflow;

    if (!overflowed && (m_assembler.measured_frames() < UVC_FRAME_BUFFER_CHECK_FRAMES))
    {
        return;
    }

    uint32_t largest = m_assembler.measured_largest();
    m_assembler.reset_measure();

    uint32_t want = buffer_size_for(largest);
    if (overflowed && (want <= m_buffer_bytes))
    {
        // Frames did not fit while others waited: a quarter more room.
        uint32_t step = m_buffer_bytes + m_buffer_bytes / 4;
        want = (step > UVC_FRAME_BUFFER_BYTES) ? UVC_FRAME_BUFFER_BYTES : step;
    }

    if (want > m_buffer_bytes)
    {
        uint32_t old = m_buffer_bytes;
        if (take_buffer(want) && (m_buffer_bytes != old))
        {
            trace("UvcCamera: frame buffer %u -> %u bytes (a frame of %u bytes%s)", (unsigned)old, (unsigned)m_buffer_bytes,
                  (unsigned)largest, overflowed ? ", frames did not fit" : "");
        }
        return;
    }

    if (overflowed && !m_grow_logged)
    {
        trace("UvcCamera: frames do not fit the %u byte buffer (a frame of %u bytes), which can't grow (up to %u)",
              (unsigned)m_buffer_bytes, (unsigned)largest, (unsigned)UVC_FRAME_BUFFER_BYTES);
        m_grow_logged = true;
    }
}

void UvcCamera::free_buffer()
{
    if ((m_capture == Capture::Ready) || m_video_held)
    {
        m_free_pending = true;
        return;
    }

    m_queue.set_buffer(nullptr, 0);
    m_assembler.set_queue(&m_queue);
    free(m_buffer);
    m_buffer = nullptr;
    m_buffer_bytes = 0;
    m_free_pending = false;
}

void UvcCamera::fail_step(const char *why)
{
    trace("UvcCamera: %s, retrying in %u s", why, (unsigned)(RETRY_US / 1000000));

    if (m_capture == Capture::Pending)
    {
        fail_request(why);
    }
    set_error(why);

    teardown();
    m_retry_us = m_now_us + RETRY_US;
    enter(Step::Error);
}

void UvcCamera::teardown()
{
    if (m_transport->iso_running())
    {
        m_transport->stop_iso();
    }
    m_transport->release();
    m_assembler.set_take(UvcFrameAssembler::Take::None);
    m_assembler.reset();
    free_buffer();
    m_frame_info = nullptr;
    m_alt = nullptr;
    m_xu_busy = false;
    m_key_wanted = false;
    m_quick = false;
}

void UvcCamera::open_device()
{
    std::span<const uint8_t> desc = m_transport->config_descriptor();

    if (!uvc_parse_config(desc, m_info))
    {
        fail_step("no MJPEG or H.264 video streaming in the descriptors");
        return;
    }

    UvcCodec first = uvc_has_codec(m_info, UvcCodec::Mjpeg) ? UvcCodec::Mjpeg : UvcCodec::H264;
    m_frame_info = uvc_pick_frame(m_info, first, m_config.width, m_config.height);

    // What was asked before a replug, picked again from the new descriptors.
    if (!uvc_has_codec(m_info, m_want_codec))
    {
        m_want_codec = first;
    }
    m_want_frame = uvc_pick_frame(m_info, m_want_codec, m_want_width, m_want_height);

    m_probe_len = uvc_probe_length(m_info.bcd_uvc);

    uint32_t mjpeg = 0;
    uint32_t h264 = 0;
    for (uint8_t i = 0; i < m_info.frame_count; ++i)
    {
        if (m_info.frames[i].codec == UvcCodec::Mjpeg)
        {
            ++mjpeg;
        }
        else
        {
            ++h264;
        }
    }

    trace("UvcCamera: UVC %x.%02x, control if %u, streaming if %u ep 0x%02x, %u MJPEG sizes, %u H.264 sizes%s, %u alt settings, %s speed",
          m_info.bcd_uvc >> 8, m_info.bcd_uvc & 0xff, m_info.control_interface, m_info.streaming_interface,
          m_info.endpoint, (unsigned)mjpeg, (unsigned)h264, (m_info.uvcx_unit != 0) ? " (UVCX unit)" : "",
          m_info.alt_count, m_transport->full_speed() ? "full" : "high");

    for (uint8_t i = 0; i < m_info.alt_count; ++i)
    {
        trace("UvcCamera:   alt %u: %u bytes per (micro)frame", m_info.alts[i].alt, m_info.alts[i].packet_bytes);
    }

    if (!m_transport->claim(m_info.control_interface, m_info.streaming_interface))
    {
        fail_step("cannot claim the video interfaces");
        return;
    }

    trace("UvcCamera: using %s %ux%u (frame %u), default interval %u us", uvc_codec_name(m_frame_info->codec),
          m_frame_info->width, m_frame_info->height, m_frame_info->index, (unsigned)(m_frame_info->default_interval / 10));

    enter(Step::Idle);

    if (consumer_active())
    {
        start_stream();
    }
}

// UVCX video config (H.264 tuning) -> GET_DEF -> probe SET_CUR -> GET_CUR ->
// commit -> UVCX rate control / bitrate / read back -> set alt -> iso.
void UvcCamera::start_stream()
{
    m_stream_start_us = m_now_us;
    m_frame_info = m_want_frame ? m_want_frame : m_frame_info;
    m_tuned = m_tuning;
    m_uvcx_stage = 0;
    m_uvcx_have = false;

    if (uvcx_config_next())
    {
        return;
    }

    probe_default();
}

bool UvcCamera::uvcx_config_next()
{
    if ((m_frame_info->codec != UvcCodec::H264) || (m_info.uvcx_unit == 0) ||
        ((m_tuned.kbps == 0) && (m_tuned.rate_control == 0) && (m_tuned.key_s == 0)))
    {
        return false;
    }

    UsbSetup setup;
    setup.wIndex = (uint16_t)((m_info.uvcx_unit << 8) | m_info.control_interface);
    setup.wLength = UVCX_CONFIG_BYTES;

    auto put16 = [this](uint32_t at, uint32_t v) { m_uvcx_config[at] = (uint8_t)v; m_uvcx_config[at + 1] = (uint8_t)(v >> 8); };
    auto put32 = [&](uint32_t at, uint32_t v) { put16(at, v & 0xffff); put16(at + 2, v >> 16); };

    switch (++m_uvcx_stage)
    {
        case 1:
            memset(m_uvcx_config, 0, sizeof(m_uvcx_config));
            setup.bmRequestType = 0xa1;
            setup.bRequest = 0x81;                          // GET_CUR
            setup.wValue = (uint16_t)(UVCX_VIDEO_CONFIG_PROBE << 8);
            break;
        case 2:
        {
            if (!m_uvcx_have)
            {
                return false;                               // no block to start from: leave the camera's
            }
            // dwFrameInterval 0, dwBitRate 4, bmHints 8, wWidth 12, wHeight 14, wIFramePeriod 22 (ms), bRateControlMode 29.
            uint16_t hints = 0x0001;                        // resolution
            put16(12, m_frame_info->width);
            put16(14, m_frame_info->height);
            if (m_tuned.kbps != 0)
            {
                put32(4, m_tuned.kbps * 1000);
                hints |= 0x2000;
            }
            if (m_tuned.rate_control != 0)
            {
                m_uvcx_config[29] = m_tuned.rate_control;
                hints |= 0x0004;
            }
            if (m_tuned.key_s != 0)
            {
                put16(22, (uint32_t)m_tuned.key_s * 1000);
                hints |= 0x8000;
            }
            put16(8, hints);
            setup.bmRequestType = 0x21;
            setup.bRequest = 0x01;                          // SET_CUR
            setup.wValue = (uint16_t)(UVCX_VIDEO_CONFIG_PROBE << 8);
            break;
        }
        case 3:
            setup.bmRequestType = 0xa1;
            setup.bRequest = 0x81;
            setup.wValue = (uint16_t)(UVCX_VIDEO_CONFIG_PROBE << 8);
            break;
        case 4:
            setup.bmRequestType = 0x21;
            setup.bRequest = 0x01;
            setup.wValue = (uint16_t)(UVCX_VIDEO_CONFIG_COMMIT << 8);
            break;
        default:
            return false;
    }

    if (!m_transport->control(setup, m_uvcx_config))
    {
        return false;
    }
    enter(Step::UvcxConfig);
    return true;
}

void UvcCamera::probe_default()
{
    // The camera's defaults first, as uvcvideo does (the C920 gives quality 13, the rest 0).
    memset(m_probe_bytes, 0, sizeof(m_probe_bytes));
    if (!m_transport->control(uvc_probe_default_setup(m_info.streaming_interface, m_probe_len), m_probe_bytes))
    {
        probe_set(false);
        return;
    }

    enter(Step::ProbeDefault);
}

void UvcCamera::probe_set(bool have_defaults)
{
    UvcProbe defaults;
    uint32_t len = 0;
    m_transport->op_state(&len);
    if (!have_defaults || !uvc_probe_unpack(m_probe_bytes, len, defaults))
    {
        defaults = UvcProbe();
    }

    m_probe = UvcProbe();
    m_probe.key_frame_rate = defaults.key_frame_rate;
    m_probe.p_frame_rate = defaults.p_frame_rate;
    m_probe.comp_quality = defaults.comp_quality;
    m_probe.comp_window = defaults.comp_window;
    m_probe.delay = defaults.delay;
    m_probe.hint = 0x0001;
    m_probe.format = m_frame_info->format;
    m_probe.frame = m_frame_info->index;
    m_probe.interval = m_frame_info->default_interval;

    uint8_t fps = (m_tuned.fps != 0) ? m_tuned.fps : m_config.fps;
    if (fps != 0)
    {
        uint32_t interval = 10000000u / fps;
        if (interval > m_frame_info->max_interval)
        {
            interval = m_frame_info->max_interval;
        }
        if (interval > m_probe.interval)
        {
            m_probe.interval = interval;
        }
    }

    memset(m_probe_bytes, 0, sizeof(m_probe_bytes));
    uvc_probe_pack(m_probe, m_probe_bytes, m_probe_len);

    UsbSetup setup = uvc_probe_setup(true, false, m_info.streaming_interface, m_probe_len);
    if (!m_transport->control(setup, m_probe_bytes))
    {
        fail_step("probe SET_CUR would not start");
        return;
    }

    enter(Step::ProbeSet);
}

void UvcCamera::restart_stream(bool quick)
{
    m_quick = quick && (m_buffer != nullptr);
    m_assembler.set_take(UvcFrameAssembler::Take::None);
    m_transport->stop_iso();
    enter(Step::StopIso);
}

// The stream runs at what is wanted: copy frames for whoever waits for them.
void UvcCamera::begin_taking()
{
    if (m_video_held || (m_capture == Capture::Ready))
    {
        return;
    }

    m_queue.clear();
    m_assembler.set_codec(m_frame_info->codec);

    if (m_video_owner != 0)
    {
        m_assembler.set_take(UvcFrameAssembler::Take::All);
        if (m_frame_info->codec == UvcCodec::H264)
        {
            m_assembler.wait_for_key();
            want_key_frame();
        }
    }
    else if (m_capture == Capture::Pending)
    {
        m_assembler.set_take(UvcFrameAssembler::Take::One);
    }
}

bool UvcCamera::wait_op(const char *what)
{
    UsbOp op = m_transport->op_state();

    if (op == UsbOp::Done)
    {
        return true;
    }

    if (op == UsbOp::Failed)
    {
        char why[48];
        snprintf(why, sizeof(why), "%s failed", what);
        fail_step(why);
        return false;
    }

    if (ms_between(m_step_us, m_now_us) > m_config.timeout_ms)
    {
        char why[48];
        snprintf(why, sizeof(why), "%s timed out", what);
        fail_step(why);
    }

    return false;
}

void UvcCamera::update(uint64_t now_us)
{
    m_now_us = now_us;

    if (!m_started)
    {
        return;
    }

    m_assembler.set_now_ms((uint32_t)(now_us / 1000));
    m_transport->poll(now_us);

    if (m_parking)
    {
        if (m_step != Step::NoCamera)
        {
            trace("UvcCamera: board restarting, stopping the camera (%s)", (m_video_owner != 0) ? "video was on" : "idle");
            if (m_capture == Capture::Pending)
            {
                fail_request("board restarting");
            }
            m_video_owner = 0;
            m_queue.clear();
            teardown();
            enter(Step::NoCamera);
        }
        if (!m_parked && m_transport->park(now_us))
        {
            trace("UvcCamera: camera parked, ready for the restart");
            m_parked = true;
        }
        return;
    }

    log_window();

    if (!m_transport->device_present())
    {
        if ((m_step != Step::NoCamera) && (m_step != Step::Error))
        {
            trace("UvcCamera: camera gone");
            if (m_capture == Capture::Pending)
            {
                fail_request("camera unplugged");
            }
            teardown();
        }
        else if ((m_step == Step::NoCamera) && (m_capture == Capture::Pending))
        {
            fail_request("no camera");
        }

        if (m_step != Step::NoCamera)
        {
            enter(Step::NoCamera);
        }
        return;
    }

    // The UVCX control transfer (a key frame asked for) runs beside the stream.
    if (m_xu_busy)
    {
        UsbOp op = m_transport->op_state();
        if (op != UsbOp::Pending)
        {
            m_xu_busy = false;
            if (op == UsbOp::Failed)
            {
                trace("UvcCamera: the camera refused the UVCX key frame request, restarting the stream instead from now on");
                m_xu_works = false;
            }
        }
    }

    advance();

    if ((m_capture == Capture::Pending) && (ms_between(m_request_us, m_now_us) > m_config.timeout_ms))
    {
        fail_request("no good frame in time");
        m_last_use_us = m_now_us;
    }
}

void UvcCamera::streaming()
{
    check_buffer();

    if ((m_capture == Capture::Pending) && (m_queue.count() > 0))
    {
        m_last_capture_ms = ms_between(m_request_us, m_now_us);
        ++m_captures;
        m_requested = false;
        m_capture = Capture::Ready;

        if (log_capture())
        {
            const UvcStreamStats& s = m_assembler.stats();
            trace("UvcCamera: %ux%u frame of %u bytes, %u ms after the request (dropped so far: %u error, %u overflow, %u invalid; largest %u)",
                  m_frame_info->width, m_frame_info->height, (unsigned)frame().size(), m_last_capture_ms, (unsigned)s.dropped_error,
                  (unsigned)s.dropped_overflow, (unsigned)s.dropped_invalid, (unsigned)s.largest_frame);
        }
    }

    if ((m_video_owner != 0) && (m_frame_info->codec == UvcCodec::H264))
    {
        key_frame_step();
        if (m_step != Step::Streaming)
        {
            return;
        }
    }

    if (!consumer_active() && (ms_between(m_last_use_us, m_now_us) >= m_config.keep_warm_ms))
    {
        restart_stream(false);
    }
}

void UvcCamera::set_alt_for_stream()
{
    uint16_t cap = m_config.max_packet;
    if (cap == 0)
    {
        cap = m_transport->packet_cap();
    }
    if (cap == 0)
    {
        cap = m_transport->full_speed() ? FULL_SPEED_MAX_PACKET : HIGH_SPEED_MAX_PACKET;
    }

    m_alt = uvc_pick_alt(m_info, m_probe.max_payload, cap);
    if (m_alt == nullptr)
    {
        fail_step("no alternate setting fits");
        return;
    }

    if (m_alt->packet_bytes < m_probe.max_payload)
    {
        trace("UvcCamera: camera wants %u bytes per packet, the best fit is %u: expect lost frames",
              (unsigned)m_probe.max_payload, m_alt->packet_bytes);
    }

    if (!m_transport->set_alt(m_info.streaming_interface, m_alt->alt))
    {
        fail_step("set alt would not start");
        return;
    }
    enter(Step::SetAlt);
}

bool UvcCamera::tune_next()
{
    if ((m_frame_info->codec != UvcCodec::H264) || (m_info.uvcx_unit == 0))
    {
        return false;
    }

    UsbSetup setup;
    setup.wIndex = (uint16_t)((m_info.uvcx_unit << 8) | m_info.control_interface);
    memset(m_tune_bytes, 0, sizeof(m_tune_bytes));

    while (++m_tune_stage <= 3)
    {
        if ((m_tune_stage == 1) && (m_tuned.rate_control != 0))
        {
            setup.bmRequestType = 0x21;
            setup.bRequest = 0x01;                          // SET_CUR
            setup.wValue = (uint16_t)(UVCX_RATE_CONTROL_MODE << 8);
            setup.wLength = 3;
            m_tune_bytes[2] = m_tuned.rate_control;         // wLayerID 0
        }
        else if ((m_tune_stage == 2) && (m_tuned.kbps != 0))
        {
            uint32_t bps = m_tuned.kbps * 1000;
            setup.bmRequestType = 0x21;
            setup.bRequest = 0x01;
            setup.wValue = (uint16_t)(UVCX_BITRATE_LAYERS << 8);
            setup.wLength = 10;
            for (int i = 0; i < 4; ++i)
            {
                m_tune_bytes[2 + i] = (uint8_t)(bps >> (8 * i));      // peak
                m_tune_bytes[6 + i] = (uint8_t)(bps >> (8 * i));      // average
            }
        }
        else if (m_tune_stage == 3)
        {
            setup.bmRequestType = 0xa1;
            setup.bRequest = 0x81;                          // GET_CUR
            setup.wValue = (uint16_t)(UVCX_BITRATE_LAYERS << 8);
            setup.wLength = 10;
        }
        else
        {
            continue;
        }

        if (m_transport->control(setup, m_tune_bytes))
        {
            enter(Step::Tune);
            return true;
        }
    }

    return false;
}

void UvcCamera::advance()
{
    uint32_t len = 0;

    switch (m_step)
    {
        case Step::NoCamera:
        {
            open_device();
            break;
        }
        case Step::Error:
        {
            if (m_now_us >= m_retry_us)
            {
                enter(Step::NoCamera);
            }
            break;
        }
        case Step::Idle:
        {
            break;
        }
        case Step::UvcxConfig:
        {
            UsbOp op = m_transport->op_state();
            if ((op == UsbOp::Pending) && (ms_between(m_step_us, m_now_us) <= m_config.timeout_ms))
            {
                break;
            }

            static const char *const WHAT[] = { "", "GET_CUR", "SET_CUR", "GET_CUR", "COMMIT" };
            uint8_t stage = m_uvcx_stage;
            if (op != UsbOp::Done)
            {
                trace("UvcCamera: UVCX video config %s %s, going on without it", WHAT[(stage <= 4) ? stage : 0],
                      (op == UsbOp::Failed) ? "refused" : "timed out");
                m_uvcx_stage = 4;           // nothing more of it
            }
            else if ((stage == 1) || (stage == 3))
            {
                m_transport->op_state(&len);
                const uint8_t *b = m_uvcx_config;
                m_uvcx_have = (len >= UVCX_CONFIG_BYTES);
                if (m_uvcx_have)
                {
                    uint32_t bitrate = (uint32_t)b[4] | ((uint32_t)b[5] << 8) | ((uint32_t)b[6] << 16) | ((uint32_t)b[7] << 24);
                    trace("UvcCamera: UVCX video config %s: %ux%u, %u kbit/s, rate control %u, key frame every %u ms, profile 0x%04x",
                          (stage == 1) ? "was" : "now", b[12] | (b[13] << 8), b[14] | (b[15] << 8), (unsigned)(bitrate / 1000),
                          b[29], b[22] | (b[23] << 8), b[20] | (b[21] << 8));
                }
            }

            if (!uvcx_config_next())
            {
                probe_default();
            }
            break;
        }
        case Step::ProbeDefault:
        {
            // Not all cameras answer GET_DEF: then the probe starts from zeros.
            UsbOp op = m_transport->op_state();
            if (op == UsbOp::Done)
            {
                probe_set(true);
            }
            else if ((op == UsbOp::Failed) || (ms_between(m_step_us, m_now_us) > m_config.timeout_ms))
            {
                trace("UvcCamera: probe GET_DEF %s, starting the probe from zeros", (op == UsbOp::Failed) ? "refused" : "timed out");
                probe_set(false);
            }
            break;
        }
        case Step::ProbeSet:
        {
            if (wait_op("probe SET_CUR"))
            {
                memset(m_probe_bytes, 0, sizeof(m_probe_bytes));
                if (!m_transport->control(uvc_probe_setup(false, false, m_info.streaming_interface, m_probe_len), m_probe_bytes))
                {
                    fail_step("probe GET_CUR would not start");
                    break;
                }
                enter(Step::ProbeGet);
            }
            break;
        }
        case Step::ProbeGet:
        {
            if (wait_op("probe GET_CUR"))
            {
                m_transport->op_state(&len);
                if (!uvc_probe_unpack(m_probe_bytes, len, m_probe))
                {
                    fail_step("probe GET_CUR came back short");
                    break;
                }

                trace("UvcCamera: negotiated %s frame %u interval %u us, max frame %u bytes, payload %u bytes, key rate %u, P rate %u, quality %u, window %u",
                      uvc_codec_name(m_frame_info->codec), m_probe.frame, (unsigned)(m_probe.interval / 10),
                      (unsigned)m_probe.max_frame_size, (unsigned)m_probe.max_payload, m_probe.key_frame_rate,
                      m_probe.p_frame_rate, m_probe.comp_quality, m_probe.comp_window);

                if (!m_transport->control(uvc_probe_setup(true, true, m_info.streaming_interface, m_probe_len), m_probe_bytes))
                {
                    fail_step("commit SET_CUR would not start");
                    break;
                }
                enter(Step::CommitSet);
            }
            break;
        }
        case Step::CommitSet:
        {
            if (wait_op("commit SET_CUR"))
            {
                m_tune_stage = 0;
                if (!tune_next())
                {
                    set_alt_for_stream();
                }
            }
            break;
        }
        case Step::Tune:
        {
            // A setting the camera refuses is logged and left: the stream goes on without it.
            UsbOp op = m_transport->op_state();
            if ((op == UsbOp::Pending) && (ms_between(m_step_us, m_now_us) <= m_config.timeout_ms))
            {
                break;
            }

            static const char *const WHAT[] = { "", "UVCX rate control", "UVCX bitrate", "UVCX bitrate read" };
            if (op != UsbOp::Done)
            {
                trace("UvcCamera: %s %s", WHAT[(m_tune_stage <= 3) ? m_tune_stage : 0], (op == UsbOp::Failed) ? "refused" : "timed out");
            }
            else if (m_tune_stage == 3)
            {
                m_transport->op_state(&len);
                if (len >= 10)
                {
                    const uint8_t *b = m_tune_bytes;
                    uint32_t peak = (uint32_t)b[2] | ((uint32_t)b[3] << 8) | ((uint32_t)b[4] << 16) | ((uint32_t)b[5] << 24);
                    uint32_t avg = (uint32_t)b[6] | ((uint32_t)b[7] << 8) | ((uint32_t)b[8] << 16) | ((uint32_t)b[9] << 24);
                    trace("UvcCamera: UVCX bitrate now average %u kbit/s, peak %u kbit/s", (unsigned)(avg / 1000), (unsigned)(peak / 1000));
                }
            }

            if (!tune_next())
            {
                set_alt_for_stream();
            }
            break;
        }
        case Step::SetAlt:
        {
            if (wait_op("set alt"))
            {
                m_assembler.reset();
                m_assembler.reset_measure();
                m_assembler.set_codec(m_frame_info->codec);
                if (!m_transport->start_iso(m_alt->endpoint, m_alt->packet_bytes, &m_assembler))
                {
                    fail_step("isochronous transfers would not start");
                    break;
                }

                trace("UvcCamera: streaming %s on alt %u (%u bytes), %u ms after start%s", uvc_codec_name(m_frame_info->codec),
                      m_alt->alt, m_alt->packet_bytes, ms_between(m_stream_start_us, m_now_us), m_quick ? ", no warm-up" : "");

                if (m_quick && (m_buffer != nullptr))
                {
                    // Restarted for a key frame: the first frame is one.
                    m_quick = false;
                    m_last_use_us = m_now_us;
                    enter(Step::Streaming);
                    begin_taking();
                    break;
                }

                m_quick = false;
                m_warmup_from = m_assembler.stats().frames_seen;
                enter(Step::Warmup);
            }
            break;
        }
        case Step::Warmup:
        {
            if (m_assembler.stats().frames_seen - m_warmup_from >= m_config.warmup_frames)
            {
                m_cold_start_ms = ms_between(m_stream_start_us, m_now_us);
                trace("UvcCamera: warm after %u frames, %u ms from cold", m_config.warmup_frames, m_cold_start_ms);

                uint32_t largest = m_assembler.measured_largest();
                m_grow_logged = false;
                if (!take_buffer(buffer_size_for(largest)))
                {
                    fail_step("not enough memory for a frame");
                    break;
                }
                trace("UvcCamera: frame buffer %u bytes (largest of %u warm-up frames: %u)",
                      (unsigned)m_buffer_bytes, (unsigned)m_assembler.measured_frames(), (unsigned)largest);
                m_assembler.reset_measure();
                m_overflow_seen = m_assembler.stats().dropped_overflow;

                m_last_use_us = m_now_us;
                if (consumer_active() && ((m_want_frame != m_frame_info) || !(m_tuning == m_tuned)))
                {
                    restart_stream(false);
                }
                else
                {
                    enter(Step::Streaming);
                    begin_taking();
                }
            }
            else if (ms_between(m_step_us, m_now_us) > m_config.timeout_ms)
            {
                fail_step("no frames from the camera");
            }
            break;
        }
        case Step::Streaming:
        {
            streaming();
            break;
        }
        case Step::StopIso:
        {
            if (!m_transport->iso_running() && !m_xu_busy)
            {
                if (!m_transport->set_alt(m_info.streaming_interface, 0))
                {
                    fail_step("set alt 0 would not start");
                    break;
                }
                enter(Step::AltZero);
            }
            else if (ms_between(m_step_us, m_now_us) > m_config.timeout_ms)
            {
                fail_step("isochronous transfers would not stop");
            }
            break;
        }
        case Step::AltZero:
        {
            if (wait_op("set alt 0"))
            {
                enter(Step::Idle);

                bool again = consumer_active();
                if (!again || !m_quick)
                {
                    if (!again)
                    {
                        trace("UvcCamera: stream stopped, idle, frame buffer of %u bytes given back", (unsigned)m_buffer_bytes);
                    }
                    free_buffer();
                    m_quick = false;
                }

                if (again)
                {
                    start_stream();
                }
            }
            break;
        }
    }
}

void UvcCamera::describe(char *out, uint32_t len) const
{
    static const char *const NAMES[] = { "no camera", "idle", "starting", "warm", "capturing", "frame ready", "video", "error" };
    const UvcStreamStats& s = m_assembler.stats();

    char why[128] = "";
    const char *detail = m_error;
    if (state() == State::NoCamera)
    {
        if (m_parking)
        {
            snprintf(why, sizeof(why), "board restarting");
        }
        else if (m_started)
        {
            m_transport->why_absent(why, sizeof(why));
        }
        detail = why;
    }

    snprintf(out, len,
             "%s%s%s, %s %ux%u, alt %u (%u B), buffer %u B, captures %u, failures %u, cold start %u ms, last capture %u ms, "
             "video frames %u (skipped %u), key frames %u (asked %u, restarts %u%s), "
             "frames %u, largest %u B, dropped %u/%u/%u/%u, packets %u (%u bad)",
             NAMES[(int)state()], detail[0] ? ": " : "", detail,
             m_frame_info ? uvc_codec_name(m_frame_info->codec) : "-",
             m_frame_info ? m_frame_info->width : 0, m_frame_info ? m_frame_info->height : 0,
             m_alt ? m_alt->alt : 0, m_alt ? m_alt->packet_bytes : 0, (unsigned)m_buffer_bytes,
             (unsigned)m_captures, (unsigned)m_failures, (unsigned)m_cold_start_ms, (unsigned)m_last_capture_ms,
             (unsigned)m_video_frames, (unsigned)m_video_skipped,
             (unsigned)s.key_frames, (unsigned)m_key_requests, (unsigned)m_key_restarts,
             (m_info.uvcx_unit == 0) ? ", no UVCX" : (m_xu_works ? "" : ", UVCX refused"),
             (unsigned)s.frames_seen, (unsigned)s.largest_frame,
             (unsigned)s.dropped_error, (unsigned)s.dropped_overflow, (unsigned)s.dropped_invalid, (unsigned)s.dropped_wait_key,
             (unsigned)s.packets, (unsigned)s.bad_packets);
}

void UvcCamera::list_sizes(char *out, uint32_t len) const
{
    uint32_t used = (uint32_t)snprintf(out, len, "sizes:");

    for (uint8_t i = 0; (i < m_info.frame_count) && (used < len); ++i)
    {
        if (m_info.frames[i].codec == UvcCodec::Mjpeg)
        {
            used += (uint32_t)snprintf(out + used, len - used, " %ux%u", m_info.frames[i].width, m_info.frames[i].height);
        }
    }

    if (uvc_has_codec(m_info, UvcCodec::H264) && (used < len))
    {
        used += (uint32_t)snprintf(out + used, len - used, "; h264:");
        for (uint8_t i = 0; (i < m_info.frame_count) && (used < len); ++i)
        {
            if (m_info.frames[i].codec == UvcCodec::H264)
            {
                used += (uint32_t)snprintf(out + used, len - used, " %ux%u", m_info.frames[i].width, m_info.frames[i].height);
            }
        }
    }
}
