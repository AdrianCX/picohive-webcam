/* SPDX-License-Identifier: MPL-2.0

Copyright (c) 2026 Adrian Cruceru - https://github.com/AdrianCX/picohive-firmware

This Source Code Form is subject to the terms of the Mozilla Public
License, v. 2.0. If a copy of the MPL was not distributed with this
file, You can obtain one at https://mozilla.org/MPL/2.0/.
*/

#include "video.h"
#include "pico_helper.h"
#include "pico_logger.h"
#include "uvc_camera.h"

namespace
{
    constexpr uint64_t SAY_WAITING_US = 5000000;

    void put16(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
    void put32(uint8_t *p, uint32_t v) { put16(p, v & 0xffff); put16(p + 2, v >> 16); }
}

bool Video::on_header(CommandContext& ctx)
{
    UvcCamera& camera = UvcCamera::get();

    // Arriving here already stopped the video this socket had (another command on it does).
    if (ctx.args == "stop")
    {
        return ctx.reply("stopped: asked to");
    }

    // video/<codec>[/<w>x<h>][/fps=<n>][/kbps=<n>][/rc=cbr|vbr|cqp], in any order after the codec.
    static const char USAGE[] = "error: video/<auto|h264|mjpeg>[/<w>x<h>][/fps=<n>][/kbps=<n>][/rc=cbr|vbr|cqp][/key=<s>]";

    std::string_view args = ctx.args;
    std::string_view codec_arg;
    uint32_t width = 0;
    uint32_t height = 0;
    UvcVideoTuning tuning;
    bool first = true;

    while (!args.empty() || first)
    {
        size_t slash = args.find('/');
        std::string_view part = args.substr(0, slash);
        args = (slash == std::string_view::npos) ? std::string_view() : args.substr(slash + 1);

        if (first)
        {
            codec_arg = part;
            first = false;
            continue;
        }

        uint32_t value = 0;
        size_t x = part.find('x');
        if (part.starts_with("fps="))
        {
            if (!PicoHelper::parse_number(part.substr(4), value) || (value > 120))
            {
                return ctx.reply(USAGE);
            }
            tuning.fps = (uint8_t)value;
        }
        else if (part.starts_with("kbps="))
        {
            if (!PicoHelper::parse_number(part.substr(5), value) || (value > 50000))
            {
                return ctx.reply(USAGE);
            }
            tuning.kbps = value;
        }
        else if (part.starts_with("key="))
        {
            if (!PicoHelper::parse_number(part.substr(4), value) || (value > 60))
            {
                return ctx.reply(USAGE);
            }
            tuning.key_s = (uint8_t)value;
        }
        else if (part.starts_with("rc="))
        {
            std::string_view rc = part.substr(3);
            tuning.rate_control = (rc == "cbr") ? 1 : (rc == "vbr") ? 2 : (rc == "cqp") ? 3 : 0;
            if ((tuning.rate_control == 0) && (rc != "camera") && !rc.empty())
            {
                return ctx.reply(USAGE);
            }
        }
        else if ((x != std::string_view::npos) &&
                 PicoHelper::parse_number(part.substr(0, x), width) &&
                 PicoHelper::parse_number(part.substr(x + 1), height) &&
                 (width > 0) && (height > 0) && (width <= 4096) && (height <= 4096))
        {
        }
        else
        {
            return ctx.reply(USAGE);
        }
    }

    UvcCodec codec;
    if (codec_arg.empty() || (codec_arg == "auto"))
    {
        codec = camera.has_codec(UvcCodec::H264) ? UvcCodec::H264 : UvcCodec::Mjpeg;
    }
    else if (codec_arg == "h264")
    {
        codec = UvcCodec::H264;
    }
    else if (codec_arg == "mjpeg")
    {
        codec = UvcCodec::Mjpeg;
    }
    else
    {
        return ctx.reply(USAGE);
    }

    m_owner = camera.start_video(codec, (uint16_t)width, (uint16_t)height, tuning);
    if (m_owner == 0)
    {
        return ctx.reply_fmt(96, "error: %s", camera.last_error());
    }

    m_idle_since_us = camera.now_us();
    ctx.send_more_later();
    static const char *const RC[] = { "camera", "cbr", "vbr", "cqp" };
    return ctx.reply_fmt(112, "started: %s %ux%u, fps %u, kbps %u, rc %s, key %u s (0: the camera's)", uvc_codec_name(camera.video_codec()),
                         camera.video_width(), camera.video_height(), tuning.fps, (unsigned)tuning.kbps, RC[tuning.rate_control & 3],
                         tuning.key_s);
}

bool Video::on_send_space(CommandContext& ctx)
{
    UvcCamera& camera = UvcCamera::get();

    if (!camera.video_owned_by(m_owner))
    {
        if (m_sending)
        {
            // Half a frame out and its bytes gone: the socket cannot be kept in step.
            trace("video: taken over half way through a frame, closing");
            return false;
        }
        m_owner = 0;
        ctx.sending_done();
        return ctx.reply("stopped: another viewer took the video");
    }

    if (camera.now_us() != m_slice_pass)
    {
        m_slice_pass = camera.now_us();
        m_slice = 0;
    }

    while (true)
    {
        if (m_slice >= SEND_SLICE)
        {
            ctx.send_more_later();     // the rest next pass, after the camera had its turn
            return true;
        }

        if (!m_sending)
        {
            if (!next_frame(ctx))
            {
                ctx.send_more_later();
                return true;
            }
        }

        if (!pump(ctx))
        {
            return false;
        }

        if (m_sending)
        {
            ctx.send_more_later();     // the link is full, more once it drains
            return true;
        }
    }
}

bool Video::next_frame(CommandContext& ctx)
{
    UvcCamera& camera = UvcCamera::get();
    UvcQueuedFrame f;

    if (!camera.next_video_frame(m_owner, f))
    {
        uint64_t now = camera.now_us();
        if (!m_said_waiting && ((now - m_idle_since_us) > SAY_WAITING_US) && !ctx.stream_open())
        {
            m_said_waiting = true;
            const char *why = camera.last_error();
            ctx.reply_fmt(96, "waiting: no frames for %u s%s%s", (unsigned)((now - m_idle_since_us) / 1000000),
                          why[0] ? ", " : "", why);
        }
        return false;
    }

    m_said_waiting = false;
    m_idle_since_us = camera.now_us();

    UvcCodec codec = camera.video_codec();
    uint32_t dht_len = 0;
    uvc_standard_dht(dht_len);

    m_data = f.data;
    m_size = f.size;
    m_dht_at = (codec == UvcCodec::Mjpeg) ? uvc_jpeg_dht_insert_offset(f.data, f.size) : 0;
    m_total = HEADER_BYTES + f.size + ((m_dht_at != 0) ? dht_len : 0);
    m_sent = 0;

    m_header[0] = 'V';
    m_header[1] = HEADER_BYTES;
    m_header[2] = (uint8_t)codec;
    m_header[3] = f.key ? 1 : 0;
    put16(m_header + 4, camera.width());
    put16(m_header + 6, camera.height());
    put32(m_header + 8, f.seq);
    put32(m_header + 12, f.time_ms);
    put32(m_header + 16, (uint32_t)(camera.now_us() / 1000));

    if (!ctx.begin_stream(name, m_total))
    {
        camera.release_video_frame(m_owner);
        return false;
    }

    m_sending = true;
    return true;
}

bool Video::pump(CommandContext& ctx)
{
    uint32_t dht_len = 0;
    const uint8_t *dht = uvc_standard_dht(dht_len);
    uint32_t body_at = HEADER_BYTES;

    while (m_sent < m_total)
    {
        uint32_t space = ctx.send_space();
        if ((space == 0) || (m_slice >= SEND_SLICE))
        {
            return true;
        }
        if (space > SEND_SLICE - m_slice)
        {
            space = SEND_SLICE - m_slice;
        }

        const uint8_t *from;
        uint32_t left;
        if (m_sent < HEADER_BYTES)
        {
            from = m_header + m_sent;
            left = HEADER_BYTES - m_sent;
        }
        else
        {
            uint32_t at = m_sent - body_at;     // where in the image as sent
            if ((m_dht_at == 0) || (at < m_dht_at))
            {
                from = m_data + at;
                left = ((m_dht_at == 0) ? m_size : m_dht_at) - at;
            }
            else if (at < m_dht_at + dht_len)
            {
                from = dht + (at - m_dht_at);
                left = m_dht_at + dht_len - at;
            }
            else
            {
                uint32_t in = at - dht_len;
                from = m_data + in;
                left = m_size - in;
            }
        }

        uint32_t n = (left < space) ? left : space;
        if (!ctx.send_chunk(from, n))
        {
            trace("video: send failed with %u of %u bytes left", m_total - m_sent, m_total);
            stop();
            return false;
        }
        m_sent += n;
        m_slice += n;
    }

    m_sending = false;
    UvcCamera::get().release_video_frame(m_owner);
    return true;
}

void Video::stop()
{
    if (m_owner != 0)
    {
        UvcCamera::get().stop_video(m_owner);
    }
    m_owner = 0;
    m_sending = false;
}

void Video::on_abort(CommandContext&, const char *reason)
{
    trace("video: stopped: %s", reason);
    stop();
}

// The page only: video through the MQTT broker would be the whole stream through the cloud.
WS_COMMAND(Video);
