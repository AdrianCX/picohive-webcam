// The snap command streams the JPEG back: "/rc/snap\0<size>", then the bytes.
// snap/<w>x<h> asks for a size; camera/sizes lists the ones the camera offers
// ("sizes: 160x120 ...; h264: 160x90 ..." when it has H.264 too).
//
// Live: the video command streams frames until video/stop, each one
// "/rc/video\0<size>" then a 16 byte header and the frame (see video.h):
// MJPEG goes to the <img>, H.264 through WebCodecs onto the <canvas> or, where
// WebCodecs is not offered (plain http), as MP4 into the <video> (camera_mp4.js).
var cameraUrl = null;
var cameraAsked = 0;
var cameraSizesKnown = false;
var cameraSizes = { mjpeg: [], h264: [] };

var CAMERA_LIVE_STALL_MS = 8000;      // no frame this long: ask again
var CAMERA_CLOCK_EVERY = 5;            // ticks (s) between board clock checks while live
var cameraLive = { on: false, started: false, codec: "", ws: null, ticker: null, since: 0, frames: 0, bytes: 0, keys: 0, last: "",
                   lastFrameAt: 0, sentAt: 0, chain: Promise.resolve(), decoder: null, avc: "", needKey: true,
                   width: 0, height: 0, said: {}, ticks: 0,
                   // Board clock - page clock (ms), from the camera/clock answer with the shortest round trip.
                   clocks: [], clockAsked: 0, offset: null, rtt: 0,
                   // Per tick: capture to shown, and its parts (board queue, board to page, page to screen).
                   lat: { n: 0, sum: 0, max: 0, board: 0, link: 0, show: 0 } };

function cameraSaved(key, fallback) {
    try { return localStorage.getItem(key) || fallback; } catch (e) { return fallback; }
}

function cameraSave(key, value) {
    try { localStorage.setItem(key, value); } catch (e) {}
}

function cameraSizeChosen() {
    cameraSave("cameraSize", document.getElementById("cameraSize").value);
    if (cameraLive.on) cameraLiveSend();
}

// fps, H.264 bitrate and rate control: remembered here, sent with video/..., a running video restarts with them.
var CAMERA_TUNING = [["cameraFps", "fps"], ["cameraKbps", "kbps"], ["cameraRc", "rc"], ["cameraKey", "key"]];

function cameraTuningChosen() {
    CAMERA_TUNING.forEach(function (t) { cameraSave(t[0], document.getElementById(t[0]).value); });
    if (cameraLive.on) cameraLiveSend();
}

function cameraTuningRestore() {
    CAMERA_TUNING.forEach(function (t) {
        var select = document.getElementById(t[0]);
        var saved = cameraSaved(t[0], select.value);
        for (var i = 0; i < select.options.length; ++i) {
            if (select.options[i].value === saved) { select.value = saved; break; }
        }
    });
}

// "/fps=15/kbps=1000/rc=vbr", only what is not left to the camera (bitrate and rate control for H.264 only).
function cameraTuningArgs(codec) {
    var out = "";
    CAMERA_TUNING.forEach(function (t) {
        var v = document.getElementById(t[0]).value;
        if (!v || v === "0") return;
        if (t[1] !== "fps" && codec !== "h264") return;
        out += "/" + t[1] + "=" + v;
    });
    return out;
}

function cameraCodecChosen() {
    cameraSave("cameraCodec", document.getElementById("cameraCodec").value);
    cameraFillSizes();
    if (cameraLive.on) cameraLiveSend();
}

// How this browser plays H.264: "webcodecs" (https / localhost), "mse" (any page), or "".
function cameraH264Mode() {
    if (window.isSecureContext && typeof VideoDecoder !== "undefined" && typeof EncodedVideoChunk !== "undefined") return "webcodecs";
    if (typeof CameraMsePlayer !== "undefined" && CameraMsePlayer.supported()) return "mse";
    return "";
}

function cameraCanH264() {
    return cameraH264Mode() !== "";
}

// What Live will ask for: auto takes H.264 when both ends can.
function cameraLiveCodec() {
    var want = document.getElementById("cameraCodec").value;
    var h264 = cameraSizes.h264.length > 0;
    if (want === "mjpeg") return "mjpeg";
    if (want === "h264" && !cameraCanH264()) {
        cameraSayOnce("noDecoder", "info", T("cam.noDecoder"));
        return "mjpeg";
    }
    if (want === "auto") return (h264 && cameraCanH264()) ? "h264" : "mjpeg";
    return h264 ? "h264" : "mjpeg";
}

function cameraSayOnce(key, kind, text) {
    if (cameraLive.said[key]) return;
    cameraLive.said[key] = true;
    hudToast(kind, text);
}

// The size list follows the codec Live would use (pictures take the closest MJPEG size).
function cameraFillSizes() {
    var select = document.getElementById("cameraSize");
    var sizes = (cameraLiveCodec() === "h264") ? cameraSizes.h264 : cameraSizes.mjpeg;
    if (!sizes.length) sizes = cameraSizes.mjpeg.length ? cameraSizes.mjpeg : ["320x240", "640x480"];
    var want = cameraSaved("cameraSize", "320x240");
    select.innerHTML = "";
    sizes.forEach(function (size) {
        var option = document.createElement("option");
        option.value = size;
        option.textContent = size;
        select.appendChild(option);
    });
    select.value = (sizes.indexOf(want) >= 0) ? want : (sizes.indexOf("320x240") >= 0 ? "320x240" : sizes[0]);
}

function cameraAskSizes() {
    handler.send(new Blob(["/rc/camera/sizes"]), T("lbl.camStatus"), true, false);
}

// Which one shows: "img" (pictures, MJPEG), "canvas" (H.264 by WebCodecs) or "video" (H.264 as MP4).
function cameraShow(view) {
    document.getElementById("cameraImage").hidden = (view !== "img");
    document.getElementById("cameraCanvas").hidden = (view !== "canvas");
    document.getElementById("cameraVideo").hidden = (view !== "video");
}

function cameraShowBlob(blob) {
    if (cameraUrl) URL.revokeObjectURL(cameraUrl);
    cameraUrl = URL.createObjectURL(blob);
    var image = document.getElementById("cameraImage");
    cameraShow("img");
    image.src = cameraUrl;
    return image;
}

onStreamedBlob("/rc/snap", function (blob) {
    // A failed snap answers with text instead: "no picture: <why>".
    if (typeof blob === "string") {
        document.getElementById("cameraInfo").textContent = blob;
        hudToast("bad", blob);
        return;
    }
    var image = cameraShowBlob(blob);
    image.onload = function () {
        var ms = cameraAsked ? (Date.now() - cameraAsked) : 0;
        document.getElementById("cameraInfo").textContent = image.naturalWidth + "x" + image.naturalHeight + ", " +
            fmtBytes(blob.size) + (ms ? ", " + ms + " ms" : "") + ", " + new Date().toLocaleTimeString();
    };
});

// camera answers its sizes, the board clock or its status line.
onMessage("/rc/camera", function (text) {
    if (text.indexOf("clock:") === 0) {
        cameraClockAnswer(Number(text.substring(6)));
        return;
    }
    if (text.indexOf("sizes:") === 0) {
        var parts = text.substring(6).split(";");
        var list = function (s) { return s.trim().split(/\s+/).filter(function (x) { return /^\d+x\d+$/.test(x); }); };
        cameraSizes.mjpeg = list(parts[0] || "");
        cameraSizes.h264 = [];
        for (var i = 1; i < parts.length; ++i) {
            var p = parts[i].trim();
            if (p.indexOf("h264:") === 0) cameraSizes.h264 = list(p.substring(5));
        }
        if (cameraSizes.mjpeg.length || cameraSizes.h264.length) {
            cameraSizesKnown = true;
            cameraFillSizes();
        }
        return;
    }
    // While live the line below the picture is the video's own; the status goes to a toast.
    if (cameraLive.on) hudToast("info", text);
    else document.getElementById("cameraInfo").textContent = text;
});

// Once connected (the config arrives first): what sizes does the camera have?
onConfigLoaded(function () {
    document.getElementById("cameraCodec").value = cameraSaved("cameraCodec", "auto");
    cameraTuningRestore();
    cameraFillSizes();
    cameraAskSizes();
});

function cameraSnap() {
    if (cameraLive.on) cameraLiveStop();       // the board takes one or the other
    if (!cameraSizesKnown) cameraAskSizes();   // the camera may have come up since
    cameraAsked = Date.now();
    var size = document.getElementById("cameraSize").value;
    sendCommand("snap/" + size, T("lbl.snap"));
}

function cameraStatus() {
    sendCommand("camera", T("lbl.camStatus"));
}

// --- Live ------------------------------------------------------------------

function cameraLiveToggle() {
    if (cameraLive.on) {
        cameraLiveStop();
        return;
    }
    if (!cameraSizesKnown) cameraAskSizes();
    cameraLive.on = true;
    cameraLive.said = {};
    cameraLive.ticks = 0;
    cameraLive.clocks = [];
    cameraLive.offset = null;
    cameraClockAsk();
    cameraLive.ticker = setInterval(cameraLiveTick, 1000);
    cameraLiveLabel("cam.liveStop");
    cameraLiveSend();
}

// Asks for video as the selects say; a running one on this socket is replaced.
function cameraLiveSend() {
    cameraLive.started = false;
    cameraDecoderClose();
    cameraLive.codec = cameraLiveCodec();
    cameraLive.frames = 0;
    cameraLive.bytes = 0;
    cameraLive.keys = 0;
    cameraLive.since = Date.now();
    cameraLive.sentAt = Date.now();
    cameraLive.lastFrameAt = 0;
    cameraLive.last = "";
    cameraLive.needKey = true;
    var size = document.getElementById("cameraSize").value;
    // quiet and not locking: it runs until stopped.
    var command = "/rc/video/" + cameraLive.codec + "/" + size + cameraTuningArgs(cameraLive.codec);
    if (!handler.send(new Blob([command]), T("lbl.video"), true, false)) {
        cameraLiveStop();
        return;
    }
    cameraLive.ws = handler.ws;
}

function cameraLiveStop() {
    var was = cameraLive.on;
    cameraLive.on = false;
    if (cameraLive.ticker) clearInterval(cameraLive.ticker);
    cameraLive.ticker = null;
    if (was && handler.ws && handler.ws === cameraLive.ws && handler.ws.readyState === WebSocket.OPEN) {
        handler.send(new Blob(["/rc/video/stop"]), T("lbl.video"), true, false);
    }
    cameraLive.ws = null;
    cameraLive.started = false;
    cameraDecoderClose();
    cameraFeedCut();
    cameraLiveLabel("cam.live");
}

function cameraFeedCut() {
    var canvas = document.getElementById("cameraCanvas");
    var image = document.getElementById("cameraImage");
    var video = document.getElementById("cameraVideo");
    if (canvas) {
        try { canvas.getContext("2d").clearRect(0, 0, canvas.width, canvas.height); } catch (e) {}
    }
    if (video) {
        try { video.pause(); video.removeAttribute("src"); video.load(); } catch (e) {}
    }
    if (image) image.removeAttribute("src");
    if (cameraUrl) { URL.revokeObjectURL(cameraUrl); cameraUrl = null; }
    cameraShow("");
    cameraDecoding.clear();
    var info = document.getElementById("cameraInfo");
    if (info) info.textContent = T("cam.liveStopped");
}

// data-t too, so a skin change keeps the right label.
function cameraLiveLabel(key) {
    var button = document.getElementById("cameraLive");
    button.setAttribute("data-t", key);
    button.value = T(key);
}

// The Camera tab is the one showing, and the browser tab is in front.
function cameraShown() {
    var tab = document.getElementById("Camera");
    return !document.hidden && tab && tab.offsetParent !== null;
}

function cameraLiveText() {
    var secs = Math.max((Date.now() - cameraLive.since) / 1000, 0.001);
    var text = T("cam.liveOn") + " " + cameraLive.codec;
    var lat = cameraLive.lat;
    if (cameraLive.width) text += " " + cameraLive.width + "x" + cameraLive.height;
    text += ", " + (cameraLive.frames / secs).toFixed(1) + " fps";
    if (cameraLive.frames > 0) {
        text += ", " + Math.round(cameraLive.bytes * 8 / 1000 / secs) + " kbit/s, avg " + fmtBytes(Math.round(cameraLive.bytes / cameraLive.frames));
        if (cameraLive.codec === "h264") text += ", " + cameraLive.keys + " key";
    }
    if (lat.n > 0) {
        text += ", " + T("cam.delay") + " " + Math.round(lat.sum / lat.n) + " ms (" + T("cam.delayBoard") + " " + Math.round(lat.board / lat.n) +
            " + " + T("cam.delayLink") + " " + Math.round(lat.link / lat.n) + " + " + T("cam.delayShow") + " " + Math.round(lat.show / lat.n) +
            "), max " + Math.round(lat.max) + " ms, \u00b1" + Math.max(1, Math.round(cameraLive.rtt / 2));
    }
    if (cameraLive.last) text += ", " + cameraLive.last;
    return text;
}

// Once a second: the rate since the last tick, and a new ask when the video went quiet.
function cameraLiveTick() {
    if (!cameraLive.on) return;
    if (!cameraShown()) {
        cameraLiveStop();
        return;
    }
    var now = Date.now();
    var open = handler.ws && (handler.ws.readyState === WebSocket.OPEN);
    var quiet = now - Math.max(cameraLive.lastFrameAt, cameraLive.sentAt);
    if (open && ((handler.ws !== cameraLive.ws) || (quiet > CAMERA_LIVE_STALL_MS))) {
        cameraLive.last = T("cam.liveLost");
        cameraLiveSend();
        return;
    }
    document.getElementById("cameraInfo").textContent = cameraLiveText();
    cameraLive.frames = 0;
    cameraLive.bytes = 0;
    cameraLive.keys = 0;
    cameraLive.since = now;
    cameraLive.lat = { n: 0, sum: 0, max: 0, board: 0, link: 0, show: 0 };
    if (++cameraLive.ticks % CAMERA_CLOCK_EVERY === 0) cameraClockAsk();
}

document.addEventListener("visibilitychange", function () {
    if (document.hidden && cameraLive.on) cameraLiveStop();
});

onStreamedBlob("/rc/video", function (data) {
    if (typeof data === "string") {
        cameraLiveMessage(data);
        return;
    }
    // Frames are read in the order they came, one at a time.
    cameraLive.chain = cameraLive.chain.then(function () { return cameraLiveFrame(data); })
        .catch(function (err) { console.log("video frame failed", err); });
});

// "started: h264 640x480", "waiting: ...", "stopped: <why>", "error: <why>".
function cameraLiveMessage(text) {
    if (!cameraLive.on) return;
    if (text.indexOf("started:") === 0) {
        cameraLive.started = true;
        var m = /(\d+)x(\d+)/.exec(text);
        if (m) { cameraLive.width = +m[1]; cameraLive.height = +m[2]; }
        cameraLive.last = "";
        return;
    }
    if (text.indexOf("waiting:") === 0) {
        cameraLive.last = text.substring(8).trim();
        return;
    }
    if (text.indexOf("stopped:") === 0) {
        if (!cameraLive.started || /asked to/.test(text)) return;
        hudToast("info", text);
        cameraLiveStop();
        return;
    }
    hudToast("bad", text);
    document.getElementById("cameraInfo").textContent = text;
    cameraLiveStop();
}

// --- How late the picture is -------------------------------------------------
// The frame header has the board's capture and send times; camera/clock lines
// the board's clock up with this page's (within half a round trip).

function cameraClockAsk() {
    cameraLive.clockAsked = performance.now();
    handler.send(new Blob(["/rc/camera/clock"]), T("lbl.camStatus"), true, false);
}

function cameraClockAnswer(boardMs) {
    if (!cameraLive.clockAsked || !isFinite(boardMs)) return;
    var now = performance.now();
    var rtt = now - cameraLive.clockAsked;
    cameraLive.clockAsked = 0;
    cameraLive.clocks.push({ offset: boardMs - (now - rtt / 2), rtt: rtt });
    if (cameraLive.clocks.length > 6) cameraLive.clocks.shift();
    var best = cameraLive.clocks.reduce(function (a, b) { return (b.rtt < a.rtt) ? b : a; });
    cameraLive.offset = best.offset;
    cameraLive.rtt = best.rtt;
}

// A board time (ms, 32 bits) as this page's performance.now().
function cameraBoardToPage(ms) {
    return ms - cameraLive.offset;
}

function cameraLatency(times, shownAt) {
    if (cameraLive.offset === null || !times) return;
    var lat = cameraLive.lat;
    var total = shownAt - cameraBoardToPage(times.captured);
    lat.n += 1;
    lat.sum += total;
    lat.max = Math.max(lat.max, total);
    lat.board += times.sent - times.captured;
    lat.link += times.arrived - cameraBoardToPage(times.sent);
    lat.show += shownAt - times.arrived;
}

async function cameraLiveFrame(blob) {
    var arrived = performance.now();
    if (!cameraLive.on || blob.size < 16) return;
    var head = new DataView(await blob.slice(0, 20).arrayBuffer());
    if (head.getUint8(0) !== 0x56) return;
    var headerBytes = (head.getUint8(1) >= 16) ? head.getUint8(1) : 16;
    var codec = head.getUint8(2);
    if (codec !== ((cameraLive.codec === "h264") ? 2 : 1)) return;
    var key = (head.getUint8(3) & 1) !== 0;
    cameraLive.width = head.getUint16(4, true);
    cameraLive.height = head.getUint16(6, true);
    var timeMs = head.getUint32(12, true);
    var times = (headerBytes >= 20) ? { captured: timeMs, sent: head.getUint32(16, true), arrived: arrived } : null;

    cameraLive.frames += 1;
    cameraLive.bytes += blob.size - headerBytes;
    cameraLive.lastFrameAt = Date.now();
    if (key && codec === 2) cameraLive.keys += 1;

    if (codec === 1) {
        var image = cameraShowBlob(blob.slice(headerBytes, blob.size, "image/jpeg"));
        image.onload = function () { cameraLatency(times, performance.now()); };
        return;
    }

    var data = new Uint8Array(await blob.slice(headerBytes).arrayBuffer());
    if (cameraH264Mode() === "mse") cameraMseFrame(data, key, timeMs, times);
    else cameraH264(data, key, timeMs, times);
}

// --- H.264 through WebCodecs --------------------------------------------------

// avc1.PPCCLL from the SPS (profile, constraint flags, level); the board's frames are Annex B.
function cameraAvcCodec(data) {
    for (var i = 0; i + 7 < data.length; ++i) {
        if (data[i] === 0 && data[i + 1] === 0 && data[i + 2] === 1 && (data[i + 3] & 0x1f) === 7) {
            var hex = function (b) { return ("0" + b.toString(16)).slice(-2).toUpperCase(); };
            return "avc1." + hex(data[i + 4]) + hex(data[i + 5]) + hex(data[i + 6]);
        }
    }
    return "";
}

// --- H.264 as MP4 into the <video> (camera_mp4.js) -----------------------------

var cameraMse = null;

function cameraMseFrame(data, key, timeMs, times) {
    if (!cameraMse) {
        var video = document.getElementById("cameraVideo");
        cameraMse = new CameraMsePlayer(video, function (shownMs, now) {
            var t = cameraDecoding.get(shownMs * 1000);
            cameraDecoding.delete(shownMs * 1000);
            cameraLatency(t, now);
        }, function (why) {
            console.log("MP4 player: " + why);
            var was = cameraMse;
            cameraMse = null;
            if (was) was.close();
            if (!cameraLive.on) return;
            cameraLive.last = T("cam.decodeFailed") + " " + why;
            cameraLiveSend();       // a fresh start comes with a key frame
        });
        video.addEventListener("loadedmetadata", cameraApplyRotation);
    }
    if (times) {
        cameraDecoding.set(timeMs * 1000, times);
        if (cameraDecoding.size > 60) cameraDecoding.delete(cameraDecoding.keys().next().value);
    }
    cameraMse.push(data, key, timeMs, cameraLive.width, cameraLive.height);
    if (cameraMse && cameraMse.key) cameraShow("video");
}

function cameraDecoderClose() {
    if (cameraMse) {
        cameraMse.close();
        cameraMse = null;
    }
    if (cameraLive.decoder && cameraLive.decoder.state !== "closed") {
        try { cameraLive.decoder.close(); } catch (e) {}
    }
    cameraLive.decoder = null;
    cameraLive.avc = "";
    cameraLive.needKey = true;
}

// Frames on their way through the decoder, by timestamp, for how late they show.
var cameraDecoding = new Map();

function cameraDecoderOpen(avc) {
    cameraDecoderClose();
    var canvas = document.getElementById("cameraCanvas");
    var decoder = new VideoDecoder({
        output: function (frame) {
            if (canvas.width !== frame.displayWidth || canvas.height !== frame.displayHeight) {
                canvas.width = frame.displayWidth;
                canvas.height = frame.displayHeight;
                cameraApplyRotation();
            }
            canvas.getContext("2d").drawImage(frame, 0, 0);
            var times = cameraDecoding.get(frame.timestamp);
            cameraDecoding.delete(frame.timestamp);
            cameraLatency(times, performance.now());
            frame.close();
            cameraShow("canvas");
        },
        error: function (err) {
            if (cameraLive.decoder !== decoder) return;
            console.log("H.264 decoder error", err);
            cameraLive.decoder = null;
            cameraLive.needKey = true;
            if (!cameraLive.on) return;
            cameraLive.last = T("cam.decodeFailed") + " " + (err && err.message ? err.message : err);
            cameraLiveSend();       // a fresh start comes with a key frame
        }
    });
    decoder.configure({ codec: avc, optimizeForLatency: true });
    cameraLive.decoder = decoder;
    cameraLive.avc = avc;
}

function cameraH264(data, key, timeMs, times) {
    if (key) {
        var avc = cameraAvcCodec(data) || cameraLive.avc || "avc1.640028";
        if (!cameraLive.decoder || cameraLive.decoder.state === "closed" || avc !== cameraLive.avc) {
            try {
                cameraDecoderOpen(avc);
            } catch (e) {
                console.log("H.264 decoder refused " + avc, e);
                cameraDecoderClose();
                cameraSayOnce("noDecoder", "info", T("cam.noDecoder"));
                document.getElementById("cameraCodec").value = "mjpeg";
                cameraLiveSend();
                return;
            }
        }
        cameraLive.needKey = false;
    }

    var decoder = cameraLive.decoder;
    if (!decoder || cameraLive.needKey) return;      // a delta frame means nothing before its key frame

    // The decoder fell behind (a slow machine): wait for the next key frame to catch up.
    if (decoder.decodeQueueSize > 30) {
        cameraLive.needKey = true;
        return;
    }

    if (times) {
        cameraDecoding.set(timeMs * 1000, times);
        if (cameraDecoding.size > 60) cameraDecoding.delete(cameraDecoding.keys().next().value);
    }
    decoder.decode(new EncodedVideoChunk({ type: key ? "key" : "delta", timestamp: timeMs * 1000, data: data }));
}

// --- Rotation ------------------------------------------------------------------

var cameraRotation = cameraSavedRotation();

function cameraSavedRotation() {
    try { return ((parseInt(localStorage.getItem("cameraRotation"), 10) || 0) % 360 + 360) % 360; } catch (e) { return 0; }
}

function cameraRotate(step) {
    cameraRotation = ((cameraRotation + step) % 360 + 360) % 360;
    cameraSave("cameraRotation", String(cameraRotation));
    cameraApplyRotation();
}

function cameraApplyRotation() {
    var canvas = document.getElementById("cameraCanvas");
    var image = document.getElementById("cameraImage");
    var video = document.getElementById("cameraVideo");
    if (!image || !canvas || !video) return;
    [image, canvas, video].forEach(function (view) {
        var w = (view === canvas) ? canvas.width : (view === video) ? video.videoWidth : view.naturalWidth;
        var h = (view === canvas) ? canvas.height : (view === video) ? video.videoHeight : view.naturalHeight;
        view.style.transform = cameraRotation ? "rotate(" + cameraRotation + "deg)" : "";
        view.style.maxWidth = "";
        view.style.marginTop = "";
        view.style.marginBottom = "";
        view.style.width = "";
        view.style.height = "";
        if (cameraFull.on) {
            if (!w || !h || view.hidden) return;
            var frame = view.parentNode;
            var turned = (cameraRotation % 180 !== 0);
            var scale = turned ? Math.min(frame.clientWidth / h, frame.clientHeight / w)
                               : Math.min(frame.clientWidth / w, frame.clientHeight / h);
            view.style.maxWidth = "none";
            view.style.width = (w * scale) + "px";
            view.style.height = (h * scale) + "px";
            return;
        }
        if (cameraRotation % 180 === 0 || !w || !h || view.hidden) return;
        var room = view.parentNode.clientWidth;
        view.style.maxWidth = Math.min(room, room * w / h) + "px";
        var shift = Math.max((view.offsetWidth - view.offsetHeight) / 2, 0) + "px";
        view.style.marginTop = shift;
        view.style.marginBottom = shift;
    });
}

document.addEventListener("load", function (event) {
    if (event.target && event.target.id === "cameraImage") cameraApplyRotation();
}, true);
window.addEventListener("resize", cameraApplyRotation);

var cameraFull = { on: false, native: false, history: false, dropPop: false, stopDrive: null };

function cameraFullEnter() {
    var frame = document.querySelector(".camera-frame");
    if (!frame || cameraFull.on) return;

    cameraFull.on = true;
    frame.classList.add("camera-full");
    document.documentElement.classList.add("camera-full-page");

    try { history.pushState({ cameraFull: true }, ""); cameraFull.history = true; } catch (e) {}

    var ask = frame.requestFullscreen || frame.webkitRequestFullscreen;
    if (ask) {
        try {
            var asked = ask.call(frame, { navigationUI: "hide" });
            cameraFull.native = true;
            if (asked && asked.catch) asked.catch(function () { cameraFull.native = false; });
        } catch (e) { cameraFull.native = false; }
    }

    cameraApplyRotation();
}

function cameraFullLeave(how) {
    if (!cameraFull.on) return;
    var frame = document.querySelector(".camera-frame");

    cameraFull.on = false;
    if (cameraFull.stopDrive) cameraFull.stopDrive();
    frame.classList.remove("camera-full");
    document.documentElement.classList.remove("camera-full-page");

    var shown = document.fullscreenElement || document.webkitFullscreenElement;
    if (how !== "screen" && shown) {
        var leave = document.exitFullscreen || document.webkitExitFullscreen;
        try { var left = leave.call(document); if (left && left.catch) left.catch(function () {}); } catch (e) {}
    }
    cameraFull.native = false;

    if (how !== "back" && cameraFull.history && history.state && history.state.cameraFull) {
        cameraFull.dropPop = true;
        history.back();
    }
    cameraFull.history = false;

    cameraApplyRotation();
}

function cameraFullChanged() {
    var shown = document.fullscreenElement || document.webkitFullscreenElement;
    if (!shown && cameraFull.on && cameraFull.native) cameraFullLeave("screen");
    else cameraApplyRotation();
}

document.addEventListener("fullscreenchange", cameraFullChanged);
document.addEventListener("webkitfullscreenchange", cameraFullChanged);

window.addEventListener("popstate", function () {
    if (cameraFull.dropPop) { cameraFull.dropPop = false; return; }
    if (cameraFull.on) cameraFullLeave("back");
});

document.addEventListener("keydown", function (event) {
    if (event.key === "Escape" && cameraFull.on) { cameraFullLeave(); event.preventDefault(); }
});

document.addEventListener("DOMContentLoaded", function () {
    var frame = document.querySelector(".camera-frame");
    if (!frame) return;

    frame.addEventListener("click", function () {
        if (cameraFull.on) return;
        var shown = ["cameraImage", "cameraCanvas", "cameraVideo"].some(function (id) {
            var view = document.getElementById(id);
            return view && !view.hidden && (id !== "cameraImage" || view.getAttribute("src"));
        });
        if (shown) cameraFullEnter();
    });

    if (typeof drivepadSurface === "function") {
        cameraFull.stopDrive = drivepadSurface(frame, function () { return cameraFull.on; });
    }
});
