/* SPDX-License-Identifier: MPL-2.0

Copyright (c) 2026 Adrian Cruceru - https://github.com/AdrianCX/picohive-firmware

This Source Code Form is subject to the terms of the Mozilla Public
License, v. 2.0. If a copy of the MPL was not distributed with this
file, You can obtain one at https://mozilla.org/MPL/2.0/.
*/

#include <cstring>

#include "uvc_stream.h"

namespace
{
    constexpr uint8_t HEADER_FID = 0x01;
    constexpr uint8_t HEADER_EOF = 0x02;
    constexpr uint8_t HEADER_ERR = 0x40;
}

void UvcFrameQueue::set_buffer(uint8_t *buffer, uint32_t capacity)
{
    m_buffer = buffer;
    m_capacity = (buffer != nullptr) ? capacity : 0;
    clear();
}

void UvcFrameQueue::clear()
{
    m_head = 0;
    m_count = 0;
    m_writing = false;
    m_write_at = 0;
    m_write_len = 0;
}

// Where the free room starting at from ends: the nearest queued frame at or
// after it (those are the oldest ones, wrapped around), else the buffer's end.
uint32_t UvcFrameQueue::room_end(uint32_t from) const
{
    uint32_t end = m_capacity;
    for (uint32_t i = 0; i < m_count; ++i)
    {
        const Entry& e = entry(i);
        if ((e.offset >= from) && (e.offset < end))
        {
            end = e.offset;
        }
    }
    return end;
}

bool UvcFrameQueue::begin()
{
    if ((m_buffer == nullptr) || (m_count >= UVC_FRAME_QUEUE_LENGTH))
    {
        m_writing = false;
        return false;
    }

    if (m_count == 0)
    {
        m_write_at = 0;
    }
    else
    {
        const Entry& newest = entry(m_count - 1);
        m_write_at = newest.offset + newest.size;
    }

    m_write_len = 0;
    m_writing = true;
    return true;
}

bool UvcFrameQueue::append(const uint8_t *data, uint32_t len)
{
    if (!m_writing)
    {
        return false;
    }

    uint32_t end = room_end(m_write_at);
    if (m_write_at + m_write_len + len <= end)
    {
        memcpy(m_buffer + m_write_at + m_write_len, data, len);
        m_write_len += len;
        return true;
    }

    // Nothing after the frame but the buffer's end: move it to the start, if
    // it fits before the oldest frame there.
    if ((end == m_capacity) && (m_write_at > 0) && (m_write_len + len <= room_end(0)))
    {
        memmove(m_buffer, m_buffer + m_write_at, m_write_len);
        m_write_at = 0;
        memcpy(m_buffer + m_write_len, data, len);
        m_write_len += len;
        return true;
    }

    return false;
}

void UvcFrameQueue::commit(uint32_t seq, uint32_t time_ms, bool key)
{
    if (!m_writing || (m_count >= UVC_FRAME_QUEUE_LENGTH))
    {
        abandon();
        return;
    }

    Entry& e = m_entries[(m_head + m_count) % UVC_FRAME_QUEUE_LENGTH];
    e.offset = m_write_at;
    e.size = m_write_len;
    e.seq = seq;
    e.time_ms = time_ms;
    e.key = key;
    ++m_count;

    m_writing = false;
    m_write_len = 0;
}

void UvcFrameQueue::fill(const Entry& e, UvcQueuedFrame& out) const
{
    out.data = m_buffer + e.offset;
    out.size = e.size;
    out.seq = e.seq;
    out.time_ms = e.time_ms;
    out.key = e.key;
}

bool UvcFrameQueue::front(UvcQueuedFrame& out) const
{
    if (m_count == 0)
    {
        return false;
    }
    fill(entry(0), out);
    return true;
}

bool UvcFrameQueue::back(UvcQueuedFrame& out) const
{
    if (m_count == 0)
    {
        return false;
    }
    fill(entry(m_count - 1), out);
    return true;
}

bool UvcFrameQueue::at(uint32_t i, UvcQueuedFrame& out) const
{
    if (i >= m_count)
    {
        return false;
    }
    fill(entry(i), out);
    return true;
}

void UvcFrameQueue::pop()
{
    if (m_count > 0)
    {
        m_head = (m_head + 1) % UVC_FRAME_QUEUE_LENGTH;
        --m_count;
    }
}

uint32_t UvcFrameQueue::used() const
{
    uint32_t bytes = 0;
    for (uint32_t i = 0; i < m_count; ++i)
    {
        bytes += entry(i).size;
    }
    return bytes;
}

void UvcFrameAssembler::set_queue(UvcFrameQueue *queue)
{
    if (m_copying && (m_queue != nullptr))
    {
        m_queue->abandon();
        if (m_codec == UvcCodec::H264)
        {
            m_need_key = true;
        }
    }
    m_copying = false;
    m_queue = queue;
}

void UvcFrameAssembler::set_take(Take take)
{
    if ((take == Take::None) && m_copying)
    {
        m_queue->abandon();
        m_copying = false;
    }
    m_take = take;
}

void UvcFrameAssembler::reset()
{
    if (m_copying && (m_queue != nullptr))
    {
        m_queue->abandon();
    }
    m_copying = false;
    m_damaged = false;
    m_overflow = false;
    m_at_start = false;
    m_need_key = true;
    m_fid = -1;
    m_frame_bytes = 0;
}

void UvcFrameAssembler::on_iso_packet(const uint8_t *data, uint32_t len, bool ok)
{
    ++m_stats.packets;

    if (!ok)
    {
        ++m_stats.bad_packets;
        m_damaged = m_damaged || m_copying;
        return;
    }

    if (len == 0)
    {
        ++m_stats.empty_packets;
        return;
    }

    uint8_t header_len = data[0];

    if ((header_len < 2) || (header_len > len))
    {
        ++m_stats.bad_packets;
        m_damaged = m_damaged || m_copying;
        return;
    }

    uint8_t info = data[1];
    int fid = info & HEADER_FID;
    const uint8_t *payload = data + header_len;
    uint32_t payload_len = len - header_len;

    m_stats.bytes += payload_len;

    if ((m_fid >= 0) && (fid != m_fid) && !m_at_start)
    {
        end_of_frame();
    }
    m_fid = fid;

    bool eof = (info & HEADER_EOF) != 0;

    if (m_at_start && ((payload_len > 0) || eof))
    {
        m_at_start = false;

        if ((m_take != Take::None) && (m_queue != nullptr))
        {
            if (m_queue->begin())
            {
                m_copying = true;
                m_damaged = false;
                m_overflow = false;
            }
            else
            {
                // No room left in the queue: the reader is behind, this frame is lost.
                ++m_stats.dropped_overflow;
                if (m_codec == UvcCodec::H264)
                {
                    m_need_key = true;
                }
            }
        }
    }

    m_frame_bytes += payload_len;

    if (m_copying)
    {
        if (info & HEADER_ERR)
        {
            m_damaged = true;
        }

        if ((payload_len > 0) && !m_overflow && !m_queue->append(payload, payload_len))
        {
            m_overflow = true;
        }
    }

    if (eof)
    {
        end_of_frame();
    }
}

void UvcFrameAssembler::end_of_frame()
{
    if (m_copying)
    {
        finish();
    }
    ++m_stats.frames_seen;
    m_at_start = true;

    if (m_frame_bytes > 0)
    {
        ++m_measured_frames;
        if (m_frame_bytes > m_measured_largest)
        {
            m_measured_largest = m_frame_bytes;
        }
    }
    m_frame_bytes = 0;
}

void UvcFrameAssembler::drop()
{
    m_queue->abandon();
    if (m_codec == UvcCodec::H264)
    {
        m_need_key = true;
    }
}

bool UvcFrameAssembler::valid_jpeg()
{
    uint32_t size = m_queue->written_size();
    const uint8_t *b = m_queue->written();

    uint32_t trimmed = 0;
    while ((size > 4) && (b[size - 1] == 0) && (trimmed < 64))
    {
        --size;
        ++trimmed;
    }
    m_queue->shrink(size);

    return (size >= 4) && (b[0] == 0xff) && (b[1] == 0xd8) && (b[size - 2] == 0xff) && (b[size - 1] == 0xd9);
}

// Annex B: starts with a start code; a key frame has an IDR slice or an SPS
// among its first units (cameras put SPS, PPS then the IDR slices up front).
bool UvcFrameAssembler::valid_h264(bool& key)
{
    uint32_t size = m_queue->written_size();
    const uint8_t *b = m_queue->written();
    key = false;

    if ((size < 5) || (b[0] != 0) || (b[1] != 0) || !((b[2] == 1) || ((b[2] == 0) && (b[3] == 1))))
    {
        return false;
    }

    constexpr uint32_t SCAN_BYTES = 512;
    uint32_t scan = (size < SCAN_BYTES) ? size : SCAN_BYTES;
    for (uint32_t i = 0; i + 3 < scan; ++i)
    {
        if ((b[i] == 0) && (b[i + 1] == 0) && (b[i + 2] == 1))
        {
            uint8_t type = b[i + 3] & 0x1f;
            if ((type == 5) || (type == 7))
            {
                key = true;
                break;
            }
            i += 2;
        }
    }
    return true;
}

void UvcFrameAssembler::finish()
{
    m_copying = false;

    uint32_t size = m_queue->written_size();
    if (size > m_stats.largest_frame)
    {
        m_stats.largest_frame = size;
    }

    if (m_overflow)
    {
        ++m_stats.dropped_overflow;
        drop();
        return;
    }

    if (m_damaged)
    {
        ++m_stats.dropped_error;
        drop();
        return;
    }

    bool key = true;
    bool valid = (m_codec == UvcCodec::Mjpeg) ? valid_jpeg() : valid_h264(key);
    if (!valid)
    {
        ++m_stats.dropped_invalid;
        drop();
        return;
    }

    if (m_codec == UvcCodec::H264)
    {
        if (key)
        {
            ++m_stats.key_frames;
            m_need_key = false;
        }
        else if (m_need_key)
        {
            ++m_stats.dropped_wait_key;
            m_queue->abandon();
            return;
        }
    }

    m_queue->commit(m_stats.frames_seen, m_now_ms, key);
    ++m_stats.frames_taken;

    if (m_take == Take::One)
    {
        m_take = Take::None;
    }
}

uint32_t uvc_jpeg_dht_insert_offset(const uint8_t *jpeg, uint32_t len)
{
    if ((len < 4) || (jpeg[0] != 0xff) || (jpeg[1] != 0xd8))
    {
        return 0;
    }

    uint32_t pos = 2;
    while (pos + 4 <= len)
    {
        if (jpeg[pos] != 0xff)
        {
            return 0;
        }

        uint8_t marker = jpeg[pos + 1];

        if (marker == 0xff)
        {
            ++pos;
            continue;
        }
        if (marker == 0xc4)
        {
            return 0;
        }
        if (marker == 0xda)
        {
            return pos;
        }

        uint32_t segment = ((uint32_t)jpeg[pos + 2] << 8) | jpeg[pos + 3];
        pos += 2 + segment;
    }

    return 0;
}

// ITU T.81 Annex K.3, the tables MJPEG (AVI1) streams assume.
static const uint8_t STANDARD_DHT[] = {
    0xff, 0xc4, 0x01, 0xa2,
    0x00, 0x00, 0x01, 0x05, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0a, 0x0b,
    0x01, 0x00, 0x03, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0a, 0x0b,
    0x10, 0x00, 0x02, 0x01, 0x03, 0x03, 0x02, 0x04, 0x03, 0x05, 0x05, 0x04, 0x04, 0x00, 0x00, 0x01, 0x7d,
    0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07,
    0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xa1, 0x08, 0x23, 0x42, 0xb1, 0xc1, 0x15, 0x52, 0xd1, 0xf0,
    0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0a, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x25, 0x26, 0x27, 0x28,
    0x29, 0x2a, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49,
    0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69,
    0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89,
    0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7,
    0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3, 0xc4, 0xc5,
    0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe1, 0xe2,
    0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf1, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
    0xf9, 0xfa,
    0x11, 0x00, 0x02, 0x01, 0x02, 0x04, 0x04, 0x03, 0x04, 0x07, 0x05, 0x04, 0x04, 0x00, 0x01, 0x02, 0x77,
    0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21, 0x31, 0x06, 0x12, 0x41, 0x51, 0x07, 0x61, 0x71,
    0x13, 0x22, 0x32, 0x81, 0x08, 0x14, 0x42, 0x91, 0xa1, 0xb1, 0xc1, 0x09, 0x23, 0x33, 0x52, 0xf0,
    0x15, 0x62, 0x72, 0xd1, 0x0a, 0x16, 0x24, 0x34, 0xe1, 0x25, 0xf1, 0x17, 0x18, 0x19, 0x1a, 0x26,
    0x27, 0x28, 0x29, 0x2a, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48,
    0x49, 0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68,
    0x69, 0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x82, 0x83, 0x84, 0x85, 0x86, 0x87,
    0x88, 0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5,
    0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3,
    0xc4, 0xc5, 0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda,
    0xe2, 0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
    0xf9, 0xfa,
};

static_assert(sizeof(STANDARD_DHT) == 420, "the standard DHT segment is 420 bytes");

const uint8_t *uvc_standard_dht(uint32_t& len)
{
    len = sizeof(STANDARD_DHT);
    return STANDARD_DHT;
}
