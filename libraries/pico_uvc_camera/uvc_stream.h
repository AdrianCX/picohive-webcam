/* SPDX-License-Identifier: MPL-2.0

Copyright (c) 2026 Adrian Cruceru - https://github.com/AdrianCX/picohive-firmware

This Source Code Form is subject to the terms of the Mozilla Public
License, v. 2.0. If a copy of the MPL was not distributed with this
file, You can obtain one at https://mozilla.org/MPL/2.0/.
*/

#pragma once

// Payload headers and frame reassembly. Packets stream in all the time the
// camera is on; only an armed assembler copies, and only from the start of a
// frame (after an EOF or an FID flip) to its end, into a UvcFrameQueue.
// A frame with a damaged packet, the ERR bit, an overflow or a broken body
// (MJPEG: no FF D8 ... FF D9; H.264: no start code) is dropped and the next
// one taken. H.264 frames depend on the ones before them, so after a drop the
// assembler skips frames until the next key frame.

#include <cstdint>

#include "uvc_descriptors.h"
#include "uvc_transport.h"

#ifndef UVC_FRAME_QUEUE_LENGTH
#define UVC_FRAME_QUEUE_LENGTH 16
#endif

struct UvcStreamStats
{
    uint32_t packets = 0;
    uint32_t empty_packets = 0;
    uint32_t bad_packets = 0;        // controller error or broken header
    uint32_t frames_seen = 0;        // boundaries, armed or not
    uint32_t frames_taken = 0;
    uint32_t dropped_error = 0;      // ERR bit or a damaged packet
    uint32_t dropped_overflow = 0;   // the frame did not fit the room left
    uint32_t dropped_invalid = 0;    // not a JPEG / H.264 from start to end
    uint32_t dropped_wait_key = 0;   // H.264 frames skipped waiting for a key frame
    uint32_t key_frames = 0;
    uint32_t largest_frame = 0;      // of the frames copied, kept or not
    uint64_t bytes = 0;
};

struct UvcQueuedFrame
{
    const uint8_t *data = nullptr;
    uint32_t size = 0;
    uint32_t seq = 0;                // counts frames seen, so gaps show what was skipped
    uint32_t time_ms = 0;            // when its last packet came, from the stream start
    bool key = false;                // H.264: carries an IDR (or SPS); MJPEG: always
};

// Whole frames, oldest first, each kept contiguous in one buffer: a frame
// that runs into the end moves to the start when there is room before the
// oldest one (a bip buffer). One frame is written at a time.
class UvcFrameQueue
{
public:
    void set_buffer(uint8_t *buffer, uint32_t capacity);
    uint32_t capacity() const { return m_capacity; }

    // Writing: begin(), append() until the frame is whole, then commit() or abandon().
    bool begin();
    bool append(const uint8_t *data, uint32_t len);
    bool writing() const { return m_writing; }
    uint8_t *written() { return m_buffer + m_write_at; }
    uint32_t written_size() const { return m_write_len; }
    void shrink(uint32_t size) { if (size < m_write_len) m_write_len = size; }
    void commit(uint32_t seq, uint32_t time_ms, bool key);
    void abandon() { m_writing = false; m_write_len = 0; }

    // Reading.
    uint32_t count() const { return m_count; }
    bool front(UvcQueuedFrame& out) const;
    bool back(UvcQueuedFrame& out) const;
    bool at(uint32_t i, UvcQueuedFrame& out) const;     // 0: the oldest
    void pop();
    void clear();

    // Bytes the queued frames take.
    uint32_t used() const;

private:
    struct Entry
    {
        uint32_t offset;
        uint32_t size;
        uint32_t seq;
        uint32_t time_ms;
        bool key;
    };

    const Entry& entry(uint32_t i) const { return m_entries[(m_head + i) % UVC_FRAME_QUEUE_LENGTH]; }
    void fill(const Entry& e, UvcQueuedFrame& out) const;
    uint32_t room_end(uint32_t from) const;

    uint8_t *m_buffer = nullptr;
    uint32_t m_capacity = 0;

    Entry m_entries[UVC_FRAME_QUEUE_LENGTH] = {};
    uint32_t m_head = 0;
    uint32_t m_count = 0;

    bool m_writing = false;
    uint32_t m_write_at = 0;
    uint32_t m_write_len = 0;
};

class UvcFrameAssembler : public UvcPacketSink
{
public:
    enum class Take : uint8_t
    {
        None,        // copy nothing
        One,         // the next good frame, then None again
        All,         // every good frame (video)
    };

    // Where frames go. Changing it while streaming gives up the frame being
    // copied (the frame boundaries are kept, so the next frame lands in it).
    void set_queue(UvcFrameQueue *queue);
    void set_codec(UvcCodec codec) { m_codec = codec; }
    UvcCodec codec() const { return m_codec; }

    void set_take(Take take);
    Take take() const { return m_take; }
    void reset();

    // H.264: drop frames until the next key frame (after a gap the sender made).
    void wait_for_key() { m_need_key = true; }
    bool waiting_for_key() const { return m_need_key; }

    // ms since the stream started, for the frame times; set by the owner.
    void set_now_ms(uint32_t now_ms) { m_now_ms = now_ms; }

    // Every frame's size, copied or not (warm-up frames, or one too big for
    // the buffer): the largest since reset_measure(), to size a buffer by.
    uint32_t measured_largest() const { return m_measured_largest; }
    uint32_t measured_frames() const { return m_measured_frames; }
    void reset_measure() { m_measured_largest = 0; m_measured_frames = 0; }

    const UvcStreamStats& stats() const { return m_stats; }

    void on_iso_packet(const uint8_t *data, uint32_t len, bool ok) override;

private:
    void finish();
    void end_of_frame();
    void drop();
    bool valid_jpeg();
    bool valid_h264(bool& key);

    UvcFrameQueue *m_queue = nullptr;
    UvcCodec m_codec = UvcCodec::Mjpeg;
    Take m_take = Take::None;

    bool m_copying = false;
    bool m_damaged = false;
    bool m_overflow = false;
    bool m_at_start = false;         // the next packet with data begins a frame
    bool m_need_key = true;
    int m_fid = -1;
    uint32_t m_now_ms = 0;

    uint32_t m_frame_bytes = 0;      // of the frame going by, copied or not
    uint32_t m_measured_largest = 0;
    uint32_t m_measured_frames = 0;

    UvcStreamStats m_stats;
};

// MJPEG from webcams often leaves the Huffman tables out (they are the
// standard ones). Where they go: the offset to insert uvc_standard_dht() at,
// or 0 when the image has its own (or is not a JPEG).
uint32_t uvc_jpeg_dht_insert_offset(const uint8_t *jpeg, uint32_t len);
const uint8_t *uvc_standard_dht(uint32_t& len);
