// H.264 for pages where WebCodecs is not offered (it needs https or localhost;
// the board serves plain http): the board's Annex B frames are wrapped into
// fragmented MP4, one frame per fragment, and played by a <video> through
// Media Source Extensions, kept at the live edge.

// Annex B into its NAL units (start codes and the zeros before them left out).
function cameraNalUnits(data) {
    var out = [];
    var n = data.length;
    var start = -1;
    var i = 0;
    while (i + 2 < n) {
        if (data[i] === 0 && data[i + 1] === 0 && data[i + 2] === 1) {
            if (start >= 0) {
                var end = i;
                while (end > start && data[end - 1] === 0) --end;
                if (end > start) out.push(data.subarray(start, end));
            }
            i += 3;
            start = i;
        } else {
            ++i;
        }
    }
    if (start >= 0 && start < n) out.push(data.subarray(start, n));
    return out;
}

// avc1.PPCCLL from an SPS NAL unit (its header byte first).
function cameraAvcCodecOf(sps) {
    var hex = function (b) { return ("0" + b.toString(16)).slice(-2).toUpperCase(); };
    return "avc1." + hex(sps[1]) + hex(sps[2]) + hex(sps[3]);
}

var CameraMp4 = (function () {
    var TIMESCALE = 1000;      // ms, as the board's frame times

    function u16(n) { return [(n >>> 8) & 255, n & 255]; }
    function u32(n) { return [(n >>> 24) & 255, (n >>> 16) & 255, (n >>> 8) & 255, n & 255]; }
    function u64(n) { return u32(Math.floor(n / 4294967296)).concat(u32(n >>> 0)); }
    function zeros(n) { return new Array(n).fill(0); }

    // A box: size, type, then its parts (arrays of bytes or Uint8Arrays).
    function box(type) {
        var parts = Array.prototype.slice.call(arguments, 1);
        var size = 8;
        parts.forEach(function (p) { size += p.length; });
        var out = new Uint8Array(size);
        out.set(u32(size), 0);
        for (var i = 0; i < 4; ++i) out[4 + i] = type.charCodeAt(i);
        var at = 8;
        parts.forEach(function (p) { out.set(p, at); at += p.length; });
        return out;
    }

    var MATRIX = [].concat(u32(0x10000), u32(0), u32(0), u32(0), u32(0x10000), u32(0), u32(0), u32(0), u32(0x40000000));

    function avcC(sps, pps) {
        return box("avcC", [1, sps[1], sps[2], sps[3], 0xff, 0xe1], u16(sps.length), sps, [1], u16(pps.length), pps);
    }

    function avc1(width, height, sps, pps) {
        var name = zeros(32);
        return box("avc1",
            zeros(6), u16(1),                       // reserved, data reference index
            zeros(16),                              // pre_defined, reserved
            u16(width), u16(height),
            u32(0x00480000), u32(0x00480000),       // 72 dpi
            u32(0), u16(1), name,                   // reserved, frame count, compressor name
            u16(0x18), [0xff, 0xff],                // depth, pre_defined -1
            avcC(sps, pps));
    }

    // ftyp + moov for one H.264 track of that size.
    function init(width, height, sps, pps) {
        var ftyp = box("ftyp", [0x69, 0x73, 0x6f, 0x6d], u32(0x200),
                       [0x69, 0x73, 0x6f, 0x6d, 0x69, 0x73, 0x6f, 0x32, 0x61, 0x76, 0x63, 0x31, 0x6d, 0x70, 0x34, 0x31]);
        var mvhd = box("mvhd", u32(0), u32(0), u32(0), u32(TIMESCALE), u32(0), u32(0x10000), u16(0x100), zeros(10),
                       MATRIX, zeros(24), u32(2));
        var tkhd = box("tkhd", u32(3), u32(0), u32(0), u32(1), u32(0), u32(0), zeros(8), u16(0), u16(0), u16(0), u16(0),
                       MATRIX, u32(width << 16), u32(height << 16));
        var mdhd = box("mdhd", u32(0), u32(0), u32(0), u32(TIMESCALE), u32(0), u16(0x55c4), u16(0));
        var hdlr = box("hdlr", u32(0), u32(0), [0x76, 0x69, 0x64, 0x65], zeros(12),
                       [0x56, 0x69, 0x64, 0x65, 0x6f, 0x00]);               // "Video"
        var vmhd = box("vmhd", u32(1), zeros(8));
        var dinf = box("dinf", box("dref", u32(0), u32(1), box("url ", u32(1))));
        var stbl = box("stbl",
            box("stsd", u32(0), u32(1), avc1(width, height, sps, pps)),
            box("stts", u32(0), u32(0)),
            box("stsc", u32(0), u32(0)),
            box("stsz", u32(0), u32(0), u32(0)),
            box("stco", u32(0), u32(0)));
        var trak = box("trak", tkhd, box("mdia", mdhd, hdlr, box("minf", vmhd, dinf, stbl)));
        var mvex = box("mvex", box("trex", u32(0), u32(1), u32(1), u32(0), u32(0), u32(0)));
        var moov = box("moov", mvhd, trak, mvex);

        var out = new Uint8Array(ftyp.length + moov.length);
        out.set(ftyp, 0);
        out.set(moov, ftyp.length);
        return out;
    }

    // The NAL units as an AVC sample: 4 byte lengths, no SPS / PPS / AUD (those are in the init).
    function sample(units) {
        var keep = units.filter(function (u) { var t = u[0] & 0x1f; return t !== 7 && t !== 8 && t !== 9; });
        var size = 0;
        keep.forEach(function (u) { size += 4 + u.length; });
        var out = new Uint8Array(size);
        var at = 0;
        keep.forEach(function (u) { out.set(u32(u.length), at); out.set(u, at + 4); at += 4 + u.length; });
        return out;
    }

    // moof + mdat for one frame starting at decodeMs (from the stream start), lasting durationMs.
    function fragment(seq, decodeMs, durationMs, key, data) {
        var flags = key ? 0x02000000 : 0x01010000;  // sync / depends on others, not sync
        var build = function (offset) {
            return box("moof",
                box("mfhd", u32(0), u32(seq)),
                box("traf",
                    box("tfhd", u32(0x020000), u32(1)),                    // default base is moof
                    box("tfdt", u32(0x01000000), u64(decodeMs)),
                    box("trun", u32(0x000701), u32(1), u32(offset), u32(durationMs), u32(data.length), u32(flags))));
        };
        var moof = build(0);
        moof = build(moof.length + 8);
        var mdat = box("mdat", data);
        var out = new Uint8Array(moof.length + mdat.length);
        out.set(moof, 0);
        out.set(mdat, moof.length);
        return out;
    }

    return { init: init, sample: sample, fragment: fragment };
})();

// Plays H.264 frames in a <video>. push() each frame as it comes; a key frame
// (re)starts it when the stream's SPS or size changed. onShown(timeMs) is
// called with the board time of each frame as it is put on screen, where the
// browser can say (requestVideoFrameCallback).
function CameraMsePlayer(video, onShown, onError) {
    this.video = video;
    this.onShown = onShown;
    this.onError = onError;
    this.source = null;
    this.buffer = null;
    this.queue = [];
    this.url = null;
    this.key = "";
    this.t0 = 0;
    this.last = 0;
    this.duration = 33;
    this.seq = 0;
    this.closed = false;
    this.watching = false;
}

CameraMsePlayer.mediaSource = function () {
    return window.ManagedMediaSource || window.MediaSource || null;
};

CameraMsePlayer.supported = function () {
    var MS = CameraMsePlayer.mediaSource();
    return !!MS && MS.isTypeSupported('video/mp4; codecs="avc1.42E01E"');
};

CameraMsePlayer.prototype.push = function (data, key, timeMs, width, height) {
    if (this.closed) return;
    var units = cameraNalUnits(data);
    if (key) {
        var sps = units.find(function (u) { return (u[0] & 0x1f) === 7; });
        var pps = units.find(function (u) { return (u[0] & 0x1f) === 8; });
        if (sps && pps) {
            var id = cameraAvcCodecOf(sps) + "/" + width + "x" + height + "/" + Array.prototype.join.call(sps, ",");
            if (id !== this.key) this.open(id, cameraAvcCodecOf(sps), width, height, sps, pps, timeMs);
        }
    }
    if (!this.key) return;                      // nothing to decode a delta frame against yet

    if (this.last) {
        var gap = timeMs - this.last;
        if (gap > 5 && gap < 1000) this.duration = gap;
    }
    this.last = timeMs;

    this.queue.push(CameraMp4.fragment(++this.seq, Math.max(timeMs - this.t0, 0), this.duration, key, CameraMp4.sample(units)));
    this.pump();
};

CameraMsePlayer.prototype.open = function (id, codec, width, height, sps, pps, timeMs) {
    this.close(true);
    this.closed = false;
    var MS = CameraMsePlayer.mediaSource();
    var type = 'video/mp4; codecs="' + codec + '"';
    if (!MS || !MS.isTypeSupported(type)) {
        this.onError("no player for " + type);
        return;
    }
    var self = this;
    var source = new MS();
    this.source = source;
    this.key = id;
    this.t0 = timeMs;
    this.last = 0;
    this.seq = 0;
    this.queue = [CameraMp4.init(width, height, sps, pps)];
    this.video.disableRemotePlayback = true;    // ManagedMediaSource wants it
    source.addEventListener("sourceopen", function () {
        if (self.source !== source) return;
        try {
            self.buffer = source.addSourceBuffer(type);
            self.buffer.mode = "segments";
            self.buffer.addEventListener("updateend", function () { self.pump(); });
            self.buffer.addEventListener("error", function () { self.onError("the video buffer failed"); });
        } catch (e) {
            self.onError(String(e && e.message ? e.message : e));
            return;
        }
        self.pump();
    });
    this.url = URL.createObjectURL(source);
    this.video.src = this.url;
    this.video.muted = true;
    this.video.playsInline = true;
    this.watch();
};

// Appends what waits, keeps the picture near the newest frame and the buffer short.
CameraMsePlayer.prototype.pump = function () {
    var sb = this.buffer;
    if (!sb || sb.updating || this.closed) return;
    var video = this.video;

    if (this.video.error) {
        this.onError("the video element failed: " + (video.error.message || video.error.code));
        return;
    }

    var b = video.buffered;
    if (b.length) {
        var start = b.start(0);
        var end = b.end(b.length - 1);
        var behind = end - video.currentTime;
        if (video.currentTime < start || behind > 0.4) video.currentTime = Math.max(end - 0.05, start);
        // A little faster while behind, so the picture creeps up to the newest frame without jumps.
        else if (behind > 0.12) video.playbackRate = 1.1;
        else if (behind < 0.06) video.playbackRate = 1.0;
        if (end - start > 30 && !this.queue.length) {
            sb.remove(start, end - 10);
            return;
        }
    }

    if (this.queue.length) {
        try {
            sb.appendBuffer(this.queue.shift());
        } catch (e) {
            if (e && e.name === "QuotaExceededError" && b.length) {
                sb.remove(b.start(0), b.end(b.length - 1) - 2);
            } else {
                this.onError(String(e && e.message ? e.message : e));
                return;
            }
        }
    }

    if (video.paused) {
        var p = video.play();
        if (p && p.catch) p.catch(function () {});
    }
};

// How late each frame shows, where the browser tells when it painted one.
CameraMsePlayer.prototype.watch = function () {
    var video = this.video;
    var self = this;
    if (this.watching || !video.requestVideoFrameCallback) return;
    this.watching = true;
    var step = function (now, meta) {
        if (self.closed) { self.watching = false; return; }
        if (meta && typeof meta.mediaTime === "number") self.onShown(Math.round(meta.mediaTime * 1000) + self.t0, now);
        video.requestVideoFrameCallback(step);
    };
    video.requestVideoFrameCallback(step);
};

CameraMsePlayer.prototype.close = function (keepVideo) {
    this.closed = true;
    this.key = "";
    this.queue = [];
    this.buffer = null;
    if (this.source && this.source.readyState === "open") {
        try { this.source.endOfStream(); } catch (e) {}
    }
    this.source = null;
    if (this.url) URL.revokeObjectURL(this.url);
    this.url = null;
    if (!keepVideo) {
        this.video.removeAttribute("src");
        try { this.video.load(); } catch (e) {}
    }
};
