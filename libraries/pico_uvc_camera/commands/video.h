/* SPDX-License-Identifier: MPL-2.0

Copyright (c) 2026 Adrian Cruceru - https://github.com/AdrianCX/picohive-firmware

This Source Code Form is subject to the terms of the Mozilla Public
License, v. 2.0. If a copy of the MPL was not distributed with this
file, You can obtain one at https://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "command_registration.h"

// video[/<codec>[/<width>x<height>]] - frames from the webcam, one after the
// other, until video/stop, another command on the socket, or the socket goes.
// codec: auto (h264 when the camera has it), h264 or mjpeg. Tuning, each left
// to the camera when not given: fps, and for H.264 (through UVCX) kbps (the
// average and peak bitrate), rc (rate control: cbr, vbr, cqp) and key (a key
// frame every that many seconds).
//
// Each frame is a streamed message "/rc/video\0<total>" then the bytes:
//   [0] 'V'  [1] header bytes (20)  [2] codec (1 mjpeg, 2 h264)  [3] flags (bit 0: key frame)
//   [4] width u16  [6] height u16  [8] seq u32
//   [12] captured ms u32 (its last packet came)  [16] sent ms u32 (it started out)   (little endian)
//   then the JPEG (Huffman tables put in when missing) or the H.264 access unit (Annex B).
// The times are the board's clock, the one camera/clock answers with, so the
// page can tell how late a frame is when it shows it.
// Text answers on the same path: "started: h264 640x480", "waiting: <why>", "stopped: <why>", "error: <why>".
// Quick commands (camera, usb, ...) still answer while it runs when the app has
// WS_COMMAND_SLOTS 2; another streaming one (snap, video) stops it.
struct Video
{
    static constexpr std::string_view name = "video";
    static constexpr std::string_view help = "video[/auto|h264|mjpeg[/<w>x<h>][/fps=<n>][/kbps=<n>][/rc=cbr|vbr|cqp][/key=<s>]] or video/stop - stream video from the USB webcam";

    static constexpr bool streams_output = true;

    bool on_header(CommandContext& ctx);
    bool on_send_space(CommandContext& ctx);
    void on_abort(CommandContext& ctx, const char *reason);

    static constexpr uint32_t HEADER_BYTES = 20;

    // Bytes sent per main loop pass (a camera update to the next), so the
    // camera's USB ring is drained between them: TLS encrypts in software, a
    // whole frame at once overflowed the ring. Sends from sent callbacks in
    // the same pass count to it too.
    static constexpr uint32_t SEND_SLICE = 4096;

private:
    bool next_frame(CommandContext& ctx);
    bool pump(CommandContext& ctx);
    void stop();

    uint32_t m_owner = 0;
    bool m_sending = false;            // a frame is on its way
    bool m_said_waiting = false;
    uint64_t m_idle_since_us = 0;

    // The frame as sent: header, jpeg[0, dht_at), tables, jpeg[dht_at, end).
    const uint8_t *m_data = nullptr;
    uint32_t m_size = 0;
    uint32_t m_dht_at = 0;
    uint32_t m_total = 0;
    uint32_t m_sent = 0;
    uint32_t m_slice = 0;              // sent this pass
    uint64_t m_slice_pass = 0;         // the camera's update time the pass is
    uint8_t m_header[HEADER_BYTES] = {};
};
