#!/usr/bin/env python3

#
# This file is part of USB3-PIPE project.
#
# SPDX-License-Identifier: BSD-2-Clause

"""Captures the image stream of the IMX585 bring-up logic (examples/rtl/imx585) and rebuilds frames.

The device sends, on Bulk IN, records of CSI-2 packets (csi2_stream.sv): a tag word {lost[63:48],
N[47:32], "CSI2"[31:0]} followed by the N bytes of the packet (header, payload, CRC) padded to 8
bytes, and status records ("CAM1", 128 bytes, see usb3_camera.py) and filler words ("PAD!") in
the same byte stream. Frames are delimited by the frame start (data type 0x00) and frame end (0x01)
packets; RAW10 lines are data type 0x2b, the 20 lines of data type 0x37 are optical black.

  ./bench/usb3_camera.py bringup                    # sensor streaming, D-PHY running.
  ./bench/usb3_camera_capture.py capture --frames 3 # frame_000.png/.npy ... in the current directory.
  ./bench/usb3_camera_capture.py capture --frames 1 --save-raw stream.bin
  ./bench/usb3_camera_capture.py live               # Live preview in the browser (needs numpy).
  ./bench/usb3_camera_capture.py record --seconds 10   # rec_000.raw10 + rec_000.json (25 fps: 259 MB/s, 15.5 GB per minute).
  ./bench/usb3_camera_capture.py video rec_000      # rec_000.mp4 (ffmpeg), fixed white balance, repeated frames for gaps.
  ./bench/usb3_camera_capture.py parse stream.bin   # Offline: parse a saved stream.
  ./bench/usb3_camera_capture.py develop frame_000.npy --full --bayer BGGR   # Re-render a saved frame.
  ./bench/usb3_camera_capture.py selftest           # Parser and RAW10 unpacking checks, no hardware.

`live` reads the stream in one thread, parses and develops the newest frame in another and shows it
in a browser page (http://127.0.0.1:8765, standard library only; `--backend tk|cv2|mpl` for a window,
`--backend file` writes a PNG): the preview
skips frames when it is slower than the camera, the USB reading never waits for it. Keys: b next Bayer
order (to find the right one), l lock the white balance and exposure, f full resolution (slow), s save
the frame (frame_live_000.png/.npy), q quit. The statistics line shows the camera and preview frame
rates, the development time per frame (`--jobs` frames are developed at the same time) and the peak
signal (a few hundred counts of 1023 or less: dark scene, the preview stretches and amplifies the noise).
`--check-crc N` compares the CRC of every N-th line with the one the sensor sent: a mismatch means
corrupted data on the way (a CRC error count of 0 means the noise is the sensor's, not the link's).

A frame is kept when it has all its lines and no packet was lost between its frame start and its
frame end (the "lost" counter of the tags); the device has no frame memory, so when the host does not
read fast enough packets are dropped (counted, see `usb3_camera.py status`).
"""

import os
import sys
import time
import struct
import zlib
import argparse

MAGIC_IMG  = 0x32495343      # "CSI2"
MAGIC_STAT = 0x314d4143      # "CAM1"
PAD_WORD   = 0x21444150      # "PAD!" (upper 32 bits 0)

DT_FS, DT_FE, DT_RAW10, DT_OB = 0x00, 0x01, 0x2b, 0x37

USB3_VID, USB3_PID = 0x1d50, 0x605a
EP_IN, EP_OUT      = 0x81, 0x02

# Stream parser (pure Python) ----------------------------------------------------------------------

class Record:
    """One CSI-2 packet: lost = device loss counter in the tag, data = the bytes of the packet that
    arrived, n = the length announced by the tag, complete = all n bytes arrived."""
    def __init__(self, lost, n, data, complete):
        self.lost, self.n, self.data, self.complete = lost, n, data, complete

    @property
    def dt(self):
        return self.data[0] & 0x3f if self.data else None

    @property
    def wc(self):
        return self.data[1] | self.data[2] << 8 if len(self.data) >= 3 else None

def _next_magic(buf, pos):
    """Position (multiple of 8) of the next tag or status word at or after pos, or -1."""
    best = -1
    for magic in (b"CSI2", b"CAM1"):
        p = pos
        while True:
            p = buf.find(magic, p)
            if p < 0 or p % 8 == 0:
                break
            p += 1
        if p >= 0 and (best < 0 or p < best):
            best = p
    return best

def parse(buf):
    """Walks a stream buffer. Returns (records, statuses, consumed, stats): `consumed` is the offset
    of the first byte that could not be handled yet (incomplete record at the end of the buffer)."""
    records, statuses = [], []
    stats = {"resync": 0, "pad_words": 0, "truncated": 0}
    o, n = 0, len(buf)
    while o + 8 <= n:
        lo = struct.unpack_from("<I", buf, o)[0]
        if lo == MAGIC_IMG:
            w     = struct.unpack_from("<Q", buf, o)[0]
            size  = w >> 32 & 0xffff
            lost  = w >> 48
            end   = o + 8 + (size + 7)//8*8
            if end > n:
                # Incomplete at the end of the buffer, unless another tag shows that it was truncated.
                p = _next_magic(buf, o + 8)
                if p < 0:
                    break
                end = p
            elif end + 8 <= n:
                nxt = struct.unpack_from("<I", buf, end)[0]
                if nxt not in (MAGIC_IMG, MAGIC_STAT) and struct.unpack_from("<Q", buf, end)[0] != PAD_WORD:
                    p = _next_magic(buf, o + 8)             # Truncated record: the next tag comes earlier.
                    if 0 <= p < end:
                        end = p
            data = bytes(buf[o + 8:min(o + 8 + size, end)])
            ok   = len(data) == size and end - (o + 8) >= (size + 7)//8*8
            if not ok:
                stats["truncated"] += 1
            records.append(Record(lost, size, data, ok))
            o = end
        elif lo == MAGIC_STAT:
            if o + 128 > n:
                break
            statuses.append(bytes(buf[o:o + 128]))
            o += 128
        elif struct.unpack_from("<Q", buf, o)[0] == PAD_WORD:
            stats["pad_words"] += 1
            o += 8
        else:
            p = _next_magic(buf, o + 8)
            stats["resync"] += 1
            if p < 0:
                o += 8 * ((n - o) // 8)                     # Nothing recognisable left in the buffer.
                break
            o = p
    return records, statuses, o, stats

_REV8 = bytes(int(f"{i:08b}"[::-1], 2) for i in range(256))

def csi2_crc16(data):
    """CSI-2 long packet CRC: x^16 + x^12 + x^5 + 1, initial value 0xFFFF, bits taken least significant first,
    no final inversion (CRC-16/MCRF4XX; check value of b"123456789": 0x6f91). Sent low byte first after the payload."""
    import binascii
    return int(f"{binascii.crc_hqx(data.translate(_REV8), 0xFFFF):016b}"[::-1], 2)

class Frame:
    def __init__(self, number, lost0):
        self.number, self.lost0, self.lines, self.ob = number, lost0, [], 0
        self.crc_checked, self.crc_bad = 0, 0    # Lines whose CRC was checked / did not match (check_crc).
        self.ob_lines = []                 # Payload of the optical black lines (data type 0x37).
        self.ok, self.lost1, self.problem, self.fe_seen = True, lost0, "", False

class FrameBuilder:
    """Builds frames from CSI-2 records, one record at a time (`feed` returns a finished Frame or None).

    A frame ends with its frame end packet, or, when that one is missing, with the next frame start: the
    hard D-PHY block needs a reset at the start of each burst to find the sync byte again, and the frame end
    follows the last line so closely that it can be swallowed (frame.fe_seen False). The frame is kept when
    all its lines are there and the device loss counter did not move between its start and the next marker
    (require_fe: only frames with a frame end packet). A finished Frame has ok False with `problem` when
    something is missing. check_crc N: the CRC of every N-th line is compared with the one received
    (frame.crc_checked / frame.crc_bad): a wrong CRC means that the data was corrupted on the way."""
    def __init__(self, width=3840, height=2160, bits=10, require_fe=False, check_crc=0):
        self.height, self.line_bytes, self.require_fe, self.check_crc = height, width * bits // 8, require_fe, check_crc
        self.cur = None

    def finish(self, frame, lost, fe):
        frame.lost1, frame.fe_seen = lost, fe
        if lost != frame.lost0:
            frame.ok, frame.problem = False, frame.problem or f"{(lost - frame.lost0) & 0xffff} packets lost"
        if len(frame.lines) != self.height:
            frame.ok, frame.problem = False, frame.problem or f"{len(frame.lines)} lines of {self.height}"
        if self.require_fe and not fe:
            frame.ok, frame.problem = False, frame.problem or "no frame end"
        return frame

    def feed(self, r):
        dt, cur, done = r.dt, self.cur, None
        if dt == DT_FS:
            if cur is not None:
                done = self.finish(cur, r.lost, False)
            self.cur = Frame(r.wc if r.wc is not None else 0, r.lost)
        elif cur is None:
            pass
        elif dt == DT_RAW10:
            if not r.complete or r.wc != self.line_bytes or len(r.data) != 4 + r.wc + 2:
                cur.ok = False
                cur.problem = cur.problem or (f"damaged line {len(cur.lines)}: {len(r.data)} of {r.n} bytes arrived"
                                              f" (word count {r.wc}, expected {self.line_bytes})")
            else:
                if self.check_crc and len(cur.lines) % self.check_crc == 0:      # Every check_crc-th line.
                    cur.crc_checked += 1
                    if csi2_crc16(r.data[4:4 + r.wc]) != int.from_bytes(r.data[4 + r.wc:], "little"):
                        cur.crc_bad += 1
                cur.lines.append(r.data[4:4 + r.wc])
        elif dt == DT_OB:
            cur.ob += 1
            if r.complete and r.wc == self.line_bytes and len(r.data) == 4 + r.wc + 2:
                cur.ob_lines.append(r.data[4:4 + r.wc])
        elif dt == DT_FE:
            done, self.cur = self.finish(cur, r.lost, True), None
        return done

def frames(records, width=3840, height=2160, bits=10, require_fe=False, check_crc=0):
    """Frames from the records (see FrameBuilder): yields Frame, ok False with `problem` when something is missing."""
    builder = FrameBuilder(width, height, bits, require_fe, check_crc)
    for r in records:
        f = builder.feed(r)
        if f is not None:
            yield f

# RAW10 -------------------------------------------------------------------------------------------

def unpack_raw10_py(line):
    """Reference (slow): bytes of one packed line -> list of 10-bit pixels. 5 bytes = 4 pixels, the 5th
    byte holds the 2 low bits of each (pixel 0 in bits 1:0)."""
    out = []
    for i in range(0, len(line), 5):
        b = line[i:i + 5]
        for k in range(4):
            out.append(b[k] << 2 | (b[4] >> (2*k)) & 3)
    return out

def unpack_raw10_buf(buf, width, height):
    """Packed RAW10 frame (bytes, height lines of width*10/8 bytes) -> numpy uint16 array (height, width)."""
    import numpy as np
    a  = np.frombuffer(buf, dtype=np.uint8).reshape(height, width//4, 5)
    lo = a[:, :, 4]
    px = np.empty((height, width//4, 4), dtype=np.uint16)
    for k in range(4):
        px[:, :, k] = (a[:, :, k].astype(np.uint16) << 2) | ((lo >> (2*k)) & 3)
    return px.reshape(height, width)

def unpack_raw10(lines, width):
    """List of packed lines -> numpy uint16 array (height, width)."""
    return unpack_raw10_buf(b"".join(lines), width, len(lines))

def demosaic_half(img, bayer="RGGB"):
    """Half-resolution RGB (uint8) from a Bayer array of 10-bit pixels: no interpolation, one RGB per 2x2 cell."""
    import numpy as np
    pos = {"RGGB": ((0, 0), (0, 1), (1, 0), (1, 1)), "BGGR": ((1, 1), (0, 1), (1, 0), (0, 0)),
           "GRBG": ((0, 1), (0, 0), (1, 1), (1, 0)), "GBRG": ((1, 0), (0, 0), (1, 1), (0, 1))}[bayer]
    cell = lambda p: img[p[0]::2, p[1]::2].astype(np.uint32)
    r, g1, g2, b = cell(pos[0]), cell(pos[1]), cell(pos[2]), cell(pos[3])
    rgb = np.stack([r, (g1 + g2)//2, b], axis=-1) >> 2
    return rgb.astype(np.uint8)

def png_bytes(arr, level=3):
    """8-bit grayscale (h, w) or RGB (h, w, 3) numpy array -> PNG file content (zlib level 1 is fastest)."""
    import numpy as np
    h, w = arr.shape[:2]
    ch   = 1 if arr.ndim == 2 else arr.shape[2]
    raw  = np.zeros((h, w*ch + 1), dtype=np.uint8)
    raw[:, 1:] = arr.reshape(h, w*ch)
    def chunk(tag, data):
        c = struct.pack(">I", len(data)) + tag + data
        return c + struct.pack(">I", zlib.crc32(tag + data) & 0xffffffff)
    ihdr = struct.pack(">IIBBBBB", w, h, 8, 0 if ch == 1 else 2, 0, 0, 0)
    return b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", zlib.compress(raw.tobytes(), level)) + chunk(b"IEND", b"")

def write_png(path, arr):
    """8-bit grayscale (h, w) or RGB (h, w, 3) numpy array -> PNG."""
    with open(path, "wb") as f:
        f.write(png_bytes(arr))

# Bayer positions of (R, G1, G2, B) in a 2x2 cell: (row, column).
BAYER = {"RGGB": ((0, 0), (0, 1), (1, 0), (1, 1)), "BGGR": ((1, 1), (0, 1), (1, 0), (0, 0)),
         "GRBG": ((0, 1), (0, 0), (1, 1), (1, 0)), "GBRG": ((1, 0), (0, 0), (1, 1), (0, 1))}

def demosaic_bilinear_py(pix, bayer="RGGB"):
    """Reference (slow, lists): full-resolution bilinear demosaic of a mosaic (list of rows) -> rows of (r, g, b).
    Missing colours are the weighted mean of the neighbours of that colour (edges mirrored)."""
    h, w = len(pix), len(pix[0])
    (ry, rx), (g1y, g1x), (g2y, g2x), (by, bx) = BAYER[bayer]
    def colour(y, x):
        c = (y % 2, x % 2)
        return 0 if c == (ry, rx) else 2 if c == (by, bx) else 1
    def at(y, x):                                  # Mirror at the edges (parity kept).
        y = -y if y < 0 else (2*h - 2 - y if y >= h else y)
        x = -x if x < 0 else (2*w - 2 - x if x >= w else x)
        return y, x
    out = []
    for y in range(h):
        row = []
        for x in range(w):
            px = []
            for ch in range(3):
                num = 0.0
                for dy in (-1, 0, 1):
                    for dx in (-1, 0, 1):
                        yy, xx = at(y + dy, x + dx)
                        if colour(yy, xx) != ch:
                            continue
                        # Kernels: green [[0,1,0],[1,4,1],[0,1,0]], red/blue [[1,2,1],[2,4,2],[1,2,1]] (/4).
                        k = (2 - abs(dy)) * (2 - abs(dx)) if ch != 1 else (0 if dy and dx else 4 if not dy and not dx else 1)
                        num += k * pix[yy][xx]
                px.append(num / 4.0)                   # The weights of the neighbours of a colour sum to 4.
            row.append(tuple(px))
        out.append(row)
    return out

def _conv3(a, k):
    """3x3 filter of a float array, edges mirrored (numpy)."""
    import numpy as np
    h, w = a.shape
    p, out = np.pad(a, 1, mode="reflect"), np.zeros_like(a)
    for dy in range(3):
        for dx in range(3):
            if k[dy][dx]:
                out += np.float32(k[dy][dx]) * p[dy:dy + h, dx:dx + w]
    return out

def demosaic_bilinear(f, bayer="RGGB"):
    """Full-resolution bilinear demosaic of a float32 mosaic (h, w) -> (h, w, 3) float32 (numpy)."""
    import numpy as np
    h, w = f.shape
    (ry, rx), (g1y, g1x), (g2y, g2x), (by, bx) = BAYER[bayer]
    mr, mg, mb = (np.zeros((h, w), dtype=np.float32) for _ in range(3))
    mr[ry::2, rx::2] = 1
    mg[g1y::2, g1x::2] = 1; mg[g2y::2, g2x::2] = 1
    mb[by::2, bx::2] = 1
    krb = [[.25, .5, .25], [.5, 1, .5], [.25, .5, .25]]
    kg  = [[0, .25, 0], [.25, 1, .25], [0, .25, 0]]
    return np.stack([_conv3(f*mr, krb), _conv3(f*mg, kg), _conv3(f*mb, krb)], axis=-1)

def estimate_black(frame, width):
    """Black level in 10-bit counts: mean of the optical black lines (data type 0x37) of the frame. None when
    they are missing or do not look like a black level."""
    if not frame.ob_lines:
        return None
    px = unpack_raw10_py(b"".join(frame.ob_lines[:4]))
    mean = sum(px) / len(px)
    return mean if 0 <= mean < 400 else None

def develop(img, bayer="RGGB", black=None, wb="gray", gamma=2.2, full=False, white_pct=99.7, white=None):
    """10-bit mosaic (numpy uint16) -> (uint8 RGB image, info): black level subtracted, white balance, stretch, gamma.
    wb: "gray" (gray world), "none", or (r, g, b) gains. black: counts, or None (1st percentile of the image).
    white: level mapped to full scale after the gains, or None (percentile white_pct of the image).
    Half resolution (default) works on the four colour planes only, gamma is a lookup table: this is the
    speed-critical part of the live view."""
    import numpy as np
    if black is None:
        black = float(np.percentile(img[::8, ::8].astype(np.float32), 1.0))
    blk = np.float32(black)
    if full:
        rgb = demosaic_bilinear(np.maximum(img.astype(np.float32) - blk, 0), bayer)
    else:
        (ry, rx), (g1y, g1x), (g2y, g2x), (by, bx) = BAYER[bayer]
        plane = lambda p: np.maximum(img[p[0]::2, p[1]::2].astype(np.float32) - blk, 0)
        rgb = np.empty((img.shape[0] // 2, img.shape[1] // 2, 3), dtype=np.float32)
        rgb[..., 0] = plane((ry, rx))
        rgb[..., 1] = plane((g1y, g1x))
        rgb[..., 1] += plane((g2y, g2x))
        rgb[..., 1] *= np.float32(0.5)
        rgb[..., 2] = plane((by, bx))
    if wb == "gray":
        means = rgb[::4, ::4].reshape(-1, 3).mean(axis=0) + 1e-6
        gains = np.clip((means[1] / means).astype(np.float32), 0.25, 8.0)
    elif wb == "none":
        gains = np.ones(3, dtype=np.float32)
    else:
        gains = np.array(wb, dtype=np.float32)
    rgb *= gains
    if white is None:
        white = float(np.percentile(rgb[::4, ::4], white_pct)) + 1e-6
    n   = 4095
    lut = (np.arange(n + 1, dtype=np.float32) / n) ** np.float32(1.0 / gamma) * 255 + 0.5
    rgb *= np.float32(n / white)
    np.clip(rgb, 0, n, out=rgb)
    out = lut.astype(np.uint8)[(rgb + np.float32(0.5)).astype(np.uint16)]
    return out, {"black": black, "gains": [float(g) for g in gains], "white": white}

def downscale(rgb, max_width):
    """8-bit RGB image no wider than max_width: average of step x step blocks (numpy; edges cropped), for the live display."""
    import numpy as np
    step = -(-rgb.shape[1] // max_width)
    if step <= 1:
        return rgb
    h, w = rgb.shape[0] // step * step, rgb.shape[1] // step * step
    acc  = np.zeros((h // step, w // step, rgb.shape[2]), dtype=np.uint16)
    for dy in range(step):
        for dx in range(step):
            acc += rgb[dy:h:step, dx:w:step]
    return (acc // (step * step)).astype(np.uint8)

def save_frame(frame, prefix, width, args):
    import numpy as np
    img = unpack_raw10(frame.lines, width)
    np.save(f"{prefix}.npy", img)
    write_png(f"{prefix}_raw.png", (img >> 2).astype(np.uint8))
    black = args.black if args.black is not None else estimate_black(frame, width)
    wb = args.wb if args.wb in ("gray", "none") else tuple(float(v) for v in args.wb.split(","))
    rgb, info = develop(img, args.bayer, black, wb, args.gamma, args.full)
    write_png(f"{prefix}.png", rgb)
    src = "set" if args.black is not None else ("optical black lines" if black is not None else "1st percentile")
    print(f"  black level {info['black']:.1f} ({src}), white balance gains R {info['gains'][0]:.2f} G {info['gains'][1]:.2f} B {info['gains'][2]:.2f}, "
          f"{'full' if args.full else 'half'} resolution, Bayer {args.bayer}")
    return img

# Device ------------------------------------------------------------------------------------------

def capture(nbytes, queue=8, transfer=1 << 20, timeout=15.0, settle=0.3):
    """Enables the stream and reads about nbytes on Bulk IN with asynchronous libusb transfers."""
    import usb1
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from usb3_camera import command, OP_STREAM, OP_CLEAR, OP_REPORT

    context = usb1.USBContext()
    handle  = context.openByVendorIDAndProductID(USB3_VID, USB3_PID)
    if handle is None:
        raise SystemExit(f"Device {USB3_VID:04x}:{USB3_PID:04x} not found.")
    handle.claimInterface(0)

    chunks, state = [], {"got": 0, "run": True, "fail": 0}
    def callback(t):
        st = t.getStatus()
        if st == usb1.TRANSFER_COMPLETED:
            n = t.getActualLength()
            chunks.append(bytes(t.getBuffer()[:n]))
            state["got"] += n
        elif st != usb1.TRANSFER_CANCELLED:
            state["fail"] += 1
        if state["run"] and st != usb1.TRANSFER_CANCELLED:
            t.submit()

    transfers = []
    for _ in range(queue):
        t = handle.getTransfer()
        t.setBulk(EP_IN, transfer, callback=callback, timeout=5000)
        t.submit()
        transfers.append(t)

    handle.bulkWrite(EP_OUT, command(OP_CLEAR))
    handle.bulkWrite(EP_OUT, command(OP_STREAM, arg=1))
    t0 = time.time()
    status_asked = False
    while state["got"] < nbytes and time.time() - t0 < timeout:
        context.handleEventsTimeout(0.05)
        if not status_asked and state["got"] > nbytes // 2:
            handle.bulkWrite(EP_OUT, command(OP_REPORT))     # One status record, in the stream.
            status_asked = True
    t1 = time.time()
    state["run"] = False
    handle.bulkWrite(EP_OUT, command(OP_STREAM, arg=0))
    for t in transfers:
        try:
            t.cancel()
        except usb1.USBError:
            pass
    t2 = time.time()
    while any(t.isSubmitted() for t in transfers) and time.time() - t2 < 3.0:
        context.handleEventsTimeout(0.1)
    return b"".join(chunks), t1 - t0, state["fail"]

# Live view ---------------------------------------------------------------------------------------

class Settings:
    """Preview settings shared by the window and the worker thread (`version` increases at each change)."""
    BAYER_ORDERS = ("RGGB", "BGGR", "GRBG", "GBRG")

    def __init__(self, args):
        self.bayer, self.full, self.gamma, self.black = args.bayer, args.full, args.gamma, args.black
        self.wb      = args.wb if args.wb in ("gray", "none") else tuple(float(v) for v in args.wb.split(","))
        self.locked  = None          # (gains, white level) while the white balance and exposure are locked.
        self.version = 0
        self.save    = False
        self.record  = bool(getattr(args, "record", False))

    def changed(self):
        self.version += 1

class Recorder:
    """Writes the good frames as packed RAW10, one after the other without headers (frame_bytes each, as the
    sensor sent them, optical black lines left out), in <prefix>.raw10 and, when closed, <prefix>.json with the
    sensor frame number and the host time of each frame. A writer thread does the disk writes: when the disk
    cannot follow, frames are dropped and counted (`dropped`) after `queue_frames` frames are waiting."""
    def __init__(self, prefix, meta, queue_frames=48):
        import queue
        import threading
        self.prefix, self.meta = prefix, dict(meta)
        self.queue, self.index = queue.Queue(queue_frames), []
        self.dropped, self.bytes, self.error = 0, 0, None
        self.file   = open(prefix + ".raw10", "wb")
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    @property
    def frames(self):
        return len(self.index)

    def add(self, frame):
        import queue
        try:
            self.queue.put_nowait((frame.number, time.time(), b"".join(frame.lines)))
        except queue.Full:
            self.dropped += 1

    def run(self):
        try:
            while True:
                item = self.queue.get()
                if item is None:
                    break
                number, t, data = item
                self.file.write(data)
                self.index.append([number, round(t, 4)])
                self.bytes += len(data)
        except Exception:
            import traceback
            self.error = traceback.format_exc()

    def close(self, **extra):
        import json
        self.queue.put(None)
        self.thread.join()
        self.file.close()
        t = [i[1] for i in self.index]
        rate = (len(t) - 1) / (t[-1] - t[0]) if len(t) > 1 and t[-1] > t[0] else 0.0
        self.meta.update(extra, frames=self.index, recorder_dropped=self.dropped, measured_fps=round(rate, 3))
        with open(self.prefix + ".json", "w") as f:
            json.dump(self.meta, f)
        return rate

class LiveWorker:
    """Parses the byte stream chunk by chunk, builds frames, keeps the newest good one and develops it.

    Developing a 4K frame takes tens of milliseconds, more than the frame period of a fast camera, so up to
    `jobs` frames are developed at the same time (numpy releases the GIL in its array operations) and the
    results are shown in frame order: a frame is dropped when a newer one was shown already, and when the
    preview is slower than the camera the frames in between are skipped (the USB reading is in another
    thread and never waits for the preview)."""
    MAX_BACKLOG = 256                                    # Chunks queued before the oldest data is dropped.

    def __init__(self, settings, width=3840, height=2160, max_width=1280, require_fe=False, out="frame", jobs=3, check_crc=0,
                 preview=True, rec_prefix="rec", fps=25.0):
        import threading
        from concurrent.futures import ThreadPoolExecutor
        self.settings, self.width, self.max_width, self.out, self.jobs = settings, width, max_width, out, jobs
        self.height, self.preview, self.rec_prefix, self.fps = height, preview, rec_prefix, fps
        self.recorder, self.last_recording, self.rec_bad0 = None, None, 0
        self.builder = FrameBuilder(width, height, require_fe=require_fe, check_crc=check_crc)
        self.buf     = bytearray()
        self.lock    = threading.Lock()
        self.pool    = ThreadPoolExecutor(jobs)
        self.stop    = None
        self.latest  = None                              # Newest good frame, not developed yet.
        self.seq     = 0                                 # Number of the last frame sent to develop.
        self.inflight = 0
        self.cur     = None                              # (seq, 10-bit mosaic, black level) of the newest developed frame.
        self.pub     = (-1, -1)                          # (seq, settings version) of the image shown.
        self.info    = None
        self.ob_black = None                             # Mean of the optical black lines of the last frame (10-bit counts).
        self.rgb, self.rgb_img = None, None              # Developed image (full size) and its mosaic.
        self.image, self.image_id = None, 0              # Image to show (averaged down to max_width), counter.
        self.saved   = 0
        self.error   = None
        self.stats   = {"ok": 0, "bad": 0, "shown": 0, "backlog_drops": 0, "resync": 0, "problem": "",
                        "ms": 0.0, "crc_lines": 0, "crc_bad": 0}

    def process(self, chunk):
        """Parses one chunk of the stream."""
        self.buf += chunk
        records, statuses, used, stats = parse(self.buf)
        del self.buf[:used]
        self.stats["resync"] += stats["resync"]
        for r in records:
            f = self.builder.feed(r)
            if f is None:
                continue
            self.stats["crc_lines"] += f.crc_checked
            self.stats["crc_bad"]   += f.crc_bad
            if f.ok:
                self.stats["ok"] += 1
                self.latest = f
                if self.recorder is not None:
                    self.recorder.add(f)
            else:
                self.stats["bad"] += 1
                self.stats["problem"] = f"frame {f.number}: {f.problem}"

    def drop_backlog(self):
        self.buf = bytearray()
        self.builder.cur = None
        self.stats["backlog_drops"] += 1

    def dispatch(self):
        """Starts developing the newest frame when a job is free, or the last frame again when the settings
        changed and nothing else is running. Returns True when a job was started."""
        s = self.settings
        if not self.preview:
            self.latest = None
            return False
        with self.lock:
            if self.inflight >= self.jobs:
                return False
            if self.latest is not None:
                self.seq += 1
                job, self.latest = (self.seq, s.version, self.latest, None, None), None
            elif self.inflight == 0 and self.cur is not None and s.version != self.pub[1]:
                seq, img, black = self.cur
                job = (seq, s.version, None, img, black)
            else:
                return False
            self.inflight += 1
        self.pool.submit(self.render_job, *job)
        return True

    def render_job(self, seq, version, frame, img, black):
        try:
            t0 = time.time()
            s = self.settings
            if frame is not None:
                img, black = unpack_raw10(frame.lines, self.width), estimate_black(frame, self.width)
            wb, white = (s.wb, None) if s.locked is None else s.locked
            rgb, info = develop(img, s.bayer, s.black if s.black is not None else black, wb, s.gamma, s.full, white=white)
            image = downscale(rgb, self.max_width)
            dt = time.time() - t0
            with self.lock:
                if self.cur is None or seq >= self.cur[0]:
                    self.cur = (seq, img, black)
                if (seq, version) >= self.pub:                       # Not older than what is shown.
                    self.pub, self.info, self.rgb, self.rgb_img = (seq, version), info, rgb, img
                    self.ob_black = black
                    self.image = image
                    self.image_id += 1
                    self.stats["shown"] += 1
                self.stats["ms"] = dt * 1000 if self.stats["ms"] == 0 else 0.9 * self.stats["ms"] + 0.1 * dt * 1000
        except Exception:
            import traceback
            self.error = traceback.format_exc()
            if self.stop is not None:
                self.stop.set()
        finally:
            with self.lock:
                self.inflight -= 1

    def wait_idle(self, timeout=10.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            with self.lock:
                if self.inflight == 0:
                    return True
            time.sleep(0.005)
        return False

    def start_recording(self):
        """Starts <rec_prefix>_NNN.raw10 (first unused number); the settings say where the preview is at."""
        import shutil
        n = 0
        while os.path.exists(f"{self.rec_prefix}_{n:03d}.raw10") or os.path.exists(f"{self.rec_prefix}_{n:03d}.json"):
            n += 1
        prefix = f"{self.rec_prefix}_{n:03d}"
        s = self.settings
        meta = {"format": "raw10-packed", "width": self.width, "height": self.height, "line_bytes": self.width * 10 // 8,
                "frame_bytes": self.width * 10 // 8 * self.height, "bayer": s.bayer, "black": s.black if s.black is not None else 50.0,
                "nominal_fps": self.fps, "started": time.strftime("%Y-%m-%d %H:%M:%S")}
        free = shutil.disk_usage(os.path.dirname(os.path.abspath(prefix))).free
        try:
            self.recorder = Recorder(prefix, meta)
        except OSError as e:
            print(f"cannot record to {prefix}.raw10: {e}")
            s.record = False
            return
        self.rec_bad0 = self.stats["bad"]
        print(f"recording to {prefix}.raw10 ({meta['frame_bytes']/1e6:.1f} MB per frame, {free/1e9:.0f} GB free: "
              f"{free/meta['frame_bytes']/self.fps:.0f} s at {self.fps:g} fps)")

    def finish_recording(self):
        rec, self.recorder = self.recorder, None
        if rec is None:
            return
        rate = rec.close(bad_frames=self.stats["bad"] - self.rec_bad0)
        self.last_recording = {"prefix": rec.prefix, "frames": rec.frames, "bytes": rec.bytes, "dropped": rec.dropped,
                               "bad": self.stats["bad"] - self.rec_bad0, "fps": rate, "error": rec.error}
        print(f"recording finished: {rec.prefix}.raw10, {rec.frames} frames, {rec.bytes/1e9:.2f} GB, {rate:.1f} frames/s measured, "
              f"{self.last_recording['bad']} bad frames not recorded, {rec.dropped} frames not written (disk too slow)"
              + (f"\n{rec.error}" if rec.error else ""))

    def save_current(self):
        import numpy as np
        with self.lock:
            img, rgb = self.rgb_img, self.rgb
        if img is None or rgb is None:
            print("nothing to save yet")
            return
        prefix = f"{self.out}_live_{self.saved:03d}"
        self.saved += 1
        np.save(f"{prefix}.npy", img)
        write_png(f"{prefix}.png", rgb)
        print(f"saved {prefix}.png and {prefix}.npy")

    def run(self, source, stop):
        import queue
        self.stop = stop
        try:
            while not stop.is_set():
                try:
                    chunk = source.get(timeout=0.02)
                except queue.Empty:
                    chunk = None
                for _ in range(16):                      # Then look at the settings and the free jobs.
                    if chunk is None:
                        break
                    if source.qsize() > self.MAX_BACKLOG:
                        while True:
                            try:
                                source.get_nowait()
                            except queue.Empty:
                                break
                        self.drop_backlog()
                        break
                    self.process(chunk)
                    try:
                        chunk = source.get_nowait()
                    except queue.Empty:
                        chunk = None
                if self.settings.save:
                    self.settings.save = False
                    self.save_current()
                if self.settings.record != (self.recorder is not None):
                    if self.settings.record:
                        self.start_recording()
                    else:
                        self.finish_recording()
                self.dispatch()
        except Exception:
            import traceback
            self.error = traceback.format_exc()
            stop.set()
        finally:
            self.finish_recording()
            self.pool.shutdown(wait=True)

class LiveReader:
    """Reads Bulk IN with queued asynchronous transfers and puts the chunks in a queue (own thread: all the
    libusb calls after the constructor are made by that thread)."""
    def __init__(self, source, queue=8, transfer=1 << 20):
        import usb1
        self.usb1, self.source, self.queue, self.transfer = usb1, source, queue, transfer
        self.context = usb1.USBContext()
        self.handle  = self.context.openByVendorIDAndProductID(USB3_VID, USB3_PID)
        if self.handle is None:
            raise SystemExit(f"Device {USB3_VID:04x}:{USB3_PID:04x} not found.")
        self.handle.claimInterface(0)
        self.bytes, self.failures, self.error = 0, 0, None

    def run(self, stop):
        usb1 = self.usb1
        from usb3_camera import command, OP_STREAM, OP_CLEAR
        def callback(t):
            st = t.getStatus()
            if st == usb1.TRANSFER_COMPLETED:
                n = t.getActualLength()
                self.bytes += n
                self.source.put(bytes(t.getBuffer()[:n]))
            elif st != usb1.TRANSFER_CANCELLED:
                self.failures += 1
            if not stop.is_set() and st != usb1.TRANSFER_CANCELLED:
                t.submit()
        transfers = []
        try:
            for _ in range(self.queue):
                t = self.handle.getTransfer()
                t.setBulk(EP_IN, self.transfer, callback=callback, timeout=5000)
                t.submit()
                transfers.append(t)
            self.handle.bulkWrite(EP_OUT, command(OP_CLEAR))
            self.handle.bulkWrite(EP_OUT, command(OP_STREAM, arg=1))
            while not stop.is_set():
                self.context.handleEventsTimeout(0.05)
        except Exception:
            import traceback
            self.error = traceback.format_exc()
            stop.set()
        finally:
            try:
                self.handle.bulkWrite(EP_OUT, command(OP_STREAM, arg=0))
            except Exception:
                pass
            for t in transfers:
                try:
                    t.cancel()
                except usb1.USBError:
                    pass
            t0 = time.time()
            while any(t.isSubmitted() for t in transfers) and time.time() - t0 < 3.0:
                self.context.handleEventsTimeout(0.1)

class LiveView:
    """Keys, statistics line and the display backends of the live view."""
    HELP = "keys: q quit, b next Bayer order, l lock/unlock white balance and exposure, f full/half resolution, [ ] black level -/+1, s save frame, r start/stop recording"

    def __init__(self, settings, worker, reader, stop):
        self.settings, self.worker, self.reader, self.stop = settings, worker, reader, stop
        self.t0 = self.t = time.time()
        self.last, self.problem, self.title = (0, 0, 0), "", "IMX585 live"

    def key(self, k):
        s, w = self.settings, self.worker
        if k in ("q", "Q", "\x1b"):
            self.stop.set()
        elif k in ("b", "B"):
            s.bayer = s.BAYER_ORDERS[(s.BAYER_ORDERS.index(s.bayer) + 1) % 4]
            s.changed()
            print(f"Bayer order {s.bayer}")
        elif k in ("l", "L"):
            if s.locked is not None:
                s.locked = None
            elif w.info is not None:
                s.locked = (tuple(w.info["gains"]), w.info["white"])
            print("white balance and exposure " + ("locked" if s.locked else "automatic"))
            s.changed()
        elif k in ("f", "F"):
            s.full = not s.full
            print("full resolution (slow)" if s.full else "half resolution")
            s.changed()
        elif k in ("[", "]"):
            cur = s.black if s.black is not None else (w.info["black"] if w.info else 50.0)
            s.black = cur + (1 if k == "]" else -1)
            s.changed()
            print(f"black level {s.black:.0f}")
        elif k in ("s", "S"):
            s.save = True
        elif k in ("r", "R"):
            s.record = not s.record

    def report(self):
        """Prints the statistics once per second."""
        now = time.time()
        if now - self.t < 1.0:
            return
        st, rd = self.worker.stats, self.reader
        cur = (rd.bytes, st["ok"], st["shown"])
        dt  = now - self.t
        rate, fps, shown = ((c - l) / dt for c, l in zip(cur, self.last))
        self.t, self.last = now, cur
        info = self.worker.info
        line = (f"{rate/1e6:5.1f} MB/s, camera {fps:4.1f} frames/s, shown {shown:4.1f}/s (develop {st['ms']:3.0f} ms, "
                f"{self.worker.jobs} jobs), good {st['ok']}, bad {st['bad']}, backlog drops {st['backlog_drops']}, resyncs {st['resync']}"
                + (f", black {info['black']:.0f}" + (f" (optical black lines: {self.worker.ob_black:.1f})" if self.worker.ob_black is not None else "")
                   + f", peak signal {info['white']:.0f}/1023" if info else "")
                + (f", CRC errors {st['crc_bad']} of {st['crc_lines']} lines" if st["crc_lines"] else "")
                + (f", USB failures {rd.failures}" if rd.failures else "")
                + ((f", REC {self.worker.recorder.frames} frames {self.worker.recorder.bytes/1e9:.2f} GB"
                    + (f", {self.worker.recorder.dropped} NOT WRITTEN" if self.worker.recorder.dropped else "")) if self.worker.recorder else ""))
        self.title = f"IMX585 live: {line}"
        print(line)
        if st["problem"] != self.problem:
            self.problem = st["problem"]
            print(f"  last bad frame: {self.problem}")
        if cur[0] == 0 and now - self.t0 > 3:
            print("  no data: is the sensor streaming? (./bench/usb3_camera.py bringup --fps 5)")

def ui_tk(view):
    import tkinter as tk
    root  = tk.Tk()
    root.title(view.title)
    label = tk.Label(root, text="waiting for a frame...")
    label.pack()
    shown = [-1]
    def tick():
        if view.stop.is_set():
            root.destroy()
            return
        rgb, n = view.worker.image, view.worker.image_id
        if rgb is not None and n != shown[0]:
            h, w  = rgb.shape[:2]
            photo = tk.PhotoImage(data=b"P6 %d %d 255\n" % (w, h) + rgb.tobytes(), format="PPM")
            label.configure(image=photo, text="")
            label.image, shown[0] = photo, n
        view.report()
        root.title(view.title)
        root.after(20, tick)
    root.bind("<Key>", lambda e: view.key(e.char))
    root.protocol("WM_DELETE_WINDOW", view.stop.set)
    tick()
    root.mainloop()

def ui_cv2(view):
    import cv2
    shown = -1
    while not view.stop.is_set():
        rgb, n = view.worker.image, view.worker.image_id
        if rgb is not None and n != shown:
            cv2.imshow("IMX585 live", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
            shown = n
        k = cv2.waitKey(20)
        if k >= 0:
            view.key(chr(k & 0xff))
        view.report()
    cv2.destroyAllWindows()

def ui_mpl(view):
    import matplotlib.pyplot as plt
    for k in ("keymap.save", "keymap.fullscreen", "keymap.yscale", "keymap.quit"):
        plt.rcParams[k] = []                         # The keys of the live view come first.
    fig, ax = plt.subplots()
    ax.axis("off")
    fig.canvas.mpl_connect("key_press_event", lambda e: view.key(e.key or ""))
    fig.canvas.mpl_connect("close_event", lambda e: view.stop.set())
    shown, im = -1, None
    while not view.stop.is_set():
        rgb, n = view.worker.image, view.worker.image_id
        if rgb is not None and n != shown:
            if im is None:
                im = ax.imshow(rgb)
            else:
                im.set_data(rgb)
            shown = n
        view.report()
        fig.canvas.manager.set_window_title(view.title)
        plt.pause(0.02)
    plt.close(fig)

PAGE = b"""<!doctype html><meta charset=utf-8><title>IMX585 live</title>
<style>body{margin:0;background:#111;color:#ddd;font:13px monospace}#s{padding:6px}
img{display:block;margin:0 auto;max-width:100vw;max-height:calc(100vh - 3em)}</style>
<div id=s>waiting for a frame...</div><img id=i>
<script>
const KEYS = "   keys: b Bayer order, l lock white balance/exposure, f full resolution, [ ] black level, s save, r record, q quit";
let n = -1;
const wait = ms => new Promise(t => setTimeout(t, ms));
async function loop() {
  for (;;) {
    try {
      const r = await fetch('/frame?after=' + n);
      if (r.status == 200) {
        n = +r.headers.get('X-Id');
        const im = document.getElementById('i'), old = im.src;
        im.src = URL.createObjectURL(await r.blob());
        if (old) URL.revokeObjectURL(old);
        document.getElementById('s').textContent = r.headers.get('X-Stats') + KEYS;
      } else if (r.status != 204) await wait(500);
    } catch (e) {
      document.getElementById('s').textContent = 'connection lost (live view stopped?)';
      await wait(1000);
    }
  }
}
loop();
addEventListener('keydown', e => { if (e.key.length == 1) fetch('/key?k=' + encodeURIComponent(e.key)); });
</script>
"""

def ui_http(view, port=8765, open_browser=True, encode=None, on_ready=None):
    """Serves the live image to a browser on http://127.0.0.1:port (Python standard library only): the page
    asks for the next image (long poll), the keys of the page go to LiveView.key."""
    import http.server
    import threading
    import urllib.parse
    import webbrowser
    encode = encode or (lambda a: png_bytes(a, 1))
    cache, lock = {"id": -1, "png": b""}, threading.Lock()

    class Handler(http.server.BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def reply(self, code, body=b"", ctype="text/plain", headers=()):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            for k, v in headers:
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            url = urllib.parse.urlparse(self.path)
            q   = urllib.parse.parse_qs(url.query)
            try:
                if url.path == "/":
                    self.reply(200, PAGE, "text/html; charset=utf-8")
                elif url.path == "/frame":
                    after, t0 = int(q.get("after", ["-1"])[0]), time.time()
                    while view.worker.image_id <= after and time.time() - t0 < 5 and not view.stop.is_set():
                        time.sleep(0.01)
                    n = view.worker.image_id
                    rgb = view.worker.image
                    if rgb is None or n <= after:
                        self.reply(204)
                        return
                    with lock:
                        if cache["id"] != n:
                            cache["png"], cache["id"] = encode(rgb), n
                        png = cache["png"]
                    self.reply(200, png, "image/png", (("X-Id", str(n)), ("X-Stats", view.title.encode("ascii", "replace").decode())))
                elif url.path == "/key":
                    view.key(q.get("k", [""])[0])
                    self.reply(204)
                else:
                    self.reply(404)
            except (BrokenPipeError, ConnectionResetError):
                pass

    server = http.server.ThreadingHTTPServer(("127.0.0.1", port), Handler)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    url = f"http://127.0.0.1:{server.server_port}/"
    print(f"Open {url} in a browser.")
    if on_ready:
        on_ready(server.server_port)
    if open_browser:
        webbrowser.open(url)
    try:
        while not view.stop.is_set():
            view.report()
            time.sleep(0.1)
    finally:
        server.shutdown()
        server.server_close()

def ui_file(view, out):
    """No window: writes <out>_live.png at each new image (open it with any viewer that reloads)."""
    shown = -1
    while not view.stop.is_set():
        rgb, n = view.worker.image, view.worker.image_id
        if rgb is not None and n != shown:
            write_png(out + "_live.tmp", rgb)
            os.replace(out + "_live.tmp", out + "_live.png")
            shown = n
        view.report()
        time.sleep(0.05)

def pick_backend(name):
    """auto = a browser window (http): only the standard library, works with any Python."""
    return "http" if name == "auto" else name

def live(args):
    import queue
    import threading
    import numpy                                          # Fail early when it is missing.
    settings = Settings(args)
    source, stop = queue.Queue(), threading.Event()
    worker  = LiveWorker(settings, args.width, args.height, args.max_width or 1280, args.require_fe, args.out, args.jobs, args.check_crc,
                         rec_prefix=args.rec_prefix, fps=args.fps)
    reader  = LiveReader(source, queue=args.queue)
    view    = LiveView(settings, worker, reader, stop)
    backend = pick_backend(args.backend)
    print(f"Live view ({backend}). {LiveView.HELP}" if backend not in ("file", "http") else
          f"Live view: writing {args.out}_live.png (Ctrl-C to stop)." if backend == "file" else f"Live view ({backend}), Ctrl-C to stop.")
    threads = [threading.Thread(target=reader.run, args=(stop,), daemon=True),
               threading.Thread(target=worker.run, args=(source, stop), daemon=True)]
    for t in threads:
        t.start()
    try:
        {"http": lambda v: ui_http(v, args.port, not args.no_browser), "tk": ui_tk, "cv2": ui_cv2, "mpl": ui_mpl,
         "file": lambda v: ui_file(v, args.out)}[backend](view)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        for t in threads:
            t.join(10)
    for who, err in (("reader", reader.error), ("worker", worker.error)):
        if err:
            print(f"{who} stopped on an error:\n{err}")

# Recording ---------------------------------------------------------------------------------------

def record(args):
    """Records --seconds of good frames to <rec-prefix>_NNN.raw10 (+ .json) without a preview."""
    import queue
    import threading
    settings = Settings(args)
    settings.record = True
    source, stop = queue.Queue(), threading.Event()
    worker  = LiveWorker(settings, args.width, args.height, 1280, args.require_fe, args.out, 1, args.check_crc,
                         preview=False, rec_prefix=args.rec_prefix, fps=args.fps)
    reader  = LiveReader(source, queue=args.queue)
    view    = LiveView(settings, worker, reader, stop)
    threads = [threading.Thread(target=reader.run, args=(stop,), daemon=True),
               threading.Thread(target=worker.run, args=(source, stop), daemon=True)]
    for t in threads:
        t.start()
    t0 = time.time()
    try:
        while time.time() - t0 < args.seconds and not stop.is_set():
            view.report()
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()                                       # The worker closes the recording (writes the index).
        for t in threads:
            t.join(120)
    for who, err in (("reader", reader.error), ("worker", worker.error)):
        if err:
            print(f"{who} stopped on an error:\n{err}")

def ffmpeg_command(width, height, fps, out):
    return ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{width}x{height}", "-r", f"{fps:g}",
            "-i", "-", "-c:v", "libx264", "-preset", "veryfast", "-crf", "16", "-pix_fmt", "yuv420p", out]

def video(args, encoder=None):
    """Develops a recording (<prefix>.raw10 + .json) to a video file with ffmpeg (or numbered PNG files without it).
    The white balance and the exposure are fixed for the whole video (taken from the middle frame, or --wb), a frame
    that the sensor numbered but the recording lacks is repeated (up to 15 in a row) to keep the timing."""
    import json
    import shutil
    import subprocess
    from concurrent.futures import ThreadPoolExecutor
    base = args.file[:-len(".raw10")] if args.file.endswith((".raw10", ".json")) else args.file
    base = base[:-len(".json")] if base.endswith(".json") else base
    meta   = json.load(open(base + ".json"))
    width, height, fb = meta["width"], meta["height"], meta["frame_bytes"]
    index  = meta["frames"][:os.path.getsize(base + ".raw10") // fb]
    if not index:
        raise SystemExit(f"{base}.raw10 has no complete frame.")
    bayer  = args.bayer if args.bayer_given else meta.get("bayer", "RGGB")
    fps    = args.fps if args.fps_given else meta.get("nominal_fps", 25.0)
    max_w  = args.max_width or 1 << 30
    fd     = os.open(base + ".raw10", os.O_RDONLY)
    def load(i):
        return unpack_raw10_buf(os.pread(fd, fb, i * fb), width, height)
    wb = args.wb if args.wb in ("gray", "none") else tuple(float(v) for v in args.wb.split(","))
    mid = len(index) // 2
    _, info = develop(load(mid), bayer, args.black, wb, args.gamma, args.full)
    gains, white = tuple(info["gains"]), info["white"]
    def work(i):
        rgb, _ = develop(load(i), bayer, args.black, gains, args.gamma, args.full, white=white)
        return downscale(rgb, max_w)

    first = work(mid)
    out_w, out_h = first.shape[1], first.shape[0]
    out = args.out if args.out != "frame" else base + ".mp4"
    cmd = encoder
    if cmd is None and not args.png and shutil.which("ffmpeg"):
        cmd = ffmpeg_command(out_w, out_h, fps, out)
    proc, folder, counter = None, None, [0]
    if cmd is not None:
        proc = subprocess.Popen(cmd, stdin=subprocess.PIPE)
    else:
        folder = base + "_frames"
        os.makedirs(folder, exist_ok=True)
    def emit(img):
        if proc is not None:
            proc.stdin.write(img.tobytes())
        else:
            write_png(f"{folder}/{counter[0]:06d}.png", img)
        counter[0] += 1
    # A gap in the sensor frame numbers (8 bit counter, 1..255 or 0..255) repeats the previous frame.
    repeats, prev = [0] * len(index), None
    for i, (number, _) in enumerate(index):
        if prev is not None:
            gap = 1 if (prev == 255 and number == 1) else (number - prev) % 256
            repeats[i] = gap - 1 if 2 <= gap <= 16 else 0
        prev = number
    pool, batch, last = ThreadPoolExecutor(args.jobs), args.jobs * 2, None
    t0 = time.time()
    try:
        for start in range(0, len(index), batch):
            ids = list(range(start, min(start + batch, len(index))))
            for i, img in zip(ids, pool.map(work, ids)):
                for _ in range(repeats[i]):
                    emit(last)
                emit(img)
                last = img
            print(f"\r{counter[0]} frames", end="", flush=True)
    finally:
        pool.shutdown()
        os.close(fd)
        if proc is not None:
            proc.stdin.close()
            proc.wait()
    print(f"\n{len(index)} recorded frames + {sum(repeats)} repeated = {counter[0]} frames at {fps:g} fps ({counter[0]/fps:.1f} s) in {time.time() - t0:.0f} s, "
          f"{out_w}x{out_h}, Bayer {bayer}, gains R {gains[0]:.2f} G {gains[1]:.2f} B {gains[2]:.2f}")
    if proc is not None and encoder is None:
        print(f"saved {out}")
    elif folder is not None:
        print(f"ffmpeg not found (or --png): {counter[0]} PNG files in {folder}/. With ffmpeg: "
              f"ffmpeg -framerate {fps:g} -i {folder}/%06d.png -c:v libx264 -crf 16 -pix_fmt yuv420p {out}")

# Self test ---------------------------------------------------------------------------------------

def _record(dt, wc, lost, payload=None, short=False, truncate=0, bad_crc=False):
    di = dt
    hdr = bytes([di, wc & 0xff, wc >> 8, di ^ (wc & 0xff) ^ (wc >> 8)])
    pl  = payload if payload is not None else bytes(i & 0xff for i in range(wc))
    body = hdr if short else hdr + pl + (csi2_crc16(pl) ^ bad_crc).to_bytes(2, "little")
    n = len(body)
    words = (n + 7)//8
    padded = (body + b"\xee"*8)[:words*8] if n % 8 else body
    if truncate:
        padded = padded[:len(padded) - truncate*8]
    tag = struct.pack("<Q", lost << 48 | n << 32 | MAGIC_IMG)
    return tag + padded

def _status():
    return struct.pack("<16Q", MAGIC_STAT, *([0]*15))

def selftest():
    width, height = 16, 3      # 20-byte lines.
    line_bytes = width * 10 // 8
    def frame_stream(num, lost, n_lines=height, damage=None):
        s = _record(DT_FS, num, lost, short=True)
        s += b"".join(_record(DT_OB, line_bytes, lost) for _ in range(2))
        for l in range(n_lines):
            pl = bytes((l*37 + i) & 0xff for i in range(line_bytes))
            s += _record(DT_RAW10, line_bytes, lost + (1 if damage == l else 0), pl)
        s += _record(DT_FE, num, lost + (1 if damage is not None else 0), short=True)
        return s

    # 1. A good frame, with a status record and filler words between the records, in a stream cut at an odd place.
    stream  = _status() + struct.pack("<Q", PAD_WORD)*3 + frame_stream(1, 0) + frame_stream(2, 0)
    recs, sts, used, stats = parse(stream)
    assert used == len(stream) and len(sts) == 1 and stats["pad_words"] == 3 and stats["resync"] == 0, (used, len(stream), stats)
    assert len(recs) == 2*(1 + 2 + height + 1) and all(r.complete for r in recs)
    fl = list(frames(recs, width, height))
    assert len(fl) == 2 and all(f.ok for f in fl) and fl[0].number == 1 and fl[1].number == 2 and fl[0].ob == 2, [(f.ok, f.problem) for f in fl]
    assert fl[0].lines[1] == bytes((1*37 + i) & 0xff for i in range(line_bytes))

    # 2. Incomplete record at the end of the buffer: not consumed.
    recs, sts, used, stats = parse(stream[:-5])
    assert used < len(stream) - 5 and len(recs) == 2*(1 + 2 + height + 1) - 1, (used, len(recs))
    rest = stream[used:]
    assert parse(rest)[0][0].dt == DT_FE

    # 2b. Frame end packets swallowed by the hard block: the next frame start ends the frame.
    def frame_no_fe(num, lost, n_lines=height):
        return frame_stream(num, lost, n_lines)[:-len(_record(DT_FE, num, lost, short=True))]
    nofe = frame_no_fe(10, 0) + frame_no_fe(11, 0) + frame_no_fe(12, 0)
    fl = list(frames(parse(nofe)[0], width, height))
    assert len(fl) == 2 and all(f.ok and not f.fe_seen for f in fl) and [f.number for f in fl] == [10, 11], [(f.ok, f.problem) for f in fl]
    assert not any(f.ok for f in frames(parse(nofe)[0], width, height, require_fe=True))
    lossy = frame_no_fe(13, 0) + frame_no_fe(14, 1)                      # Loss counter moved: frame 13 rejected.
    fl = list(frames(parse(lossy + _record(DT_FS, 15, 1, short=True))[0], width, height))
    assert len(fl) == 2 and not fl[0].ok and "lost" in fl[0].problem and fl[1].ok, [(f.ok, f.problem) for f in fl]
    fl = list(frames(parse(frame_no_fe(16, 0, n_lines=height - 1) + _record(DT_FS, 17, 0, short=True))[0], width, height))
    assert len(fl) == 1 and not fl[0].ok and "lines" in fl[0].problem, [(f.ok, f.problem) for f in fl]

    # 3. A packet lost between FS and FE (loss counter increases): frame rejected, the next one is fine.
    bad = frame_stream(3, 0, damage=1) + frame_stream(4, 1)
    fl = list(frames(parse(bad)[0], width, height))
    assert len(fl) == 2 and not fl[0].ok and "lost" in fl[0].problem and fl[1].ok, [(f.ok, f.problem) for f in fl]

    # 3b. A frame with a missing line and no loss counter change (e.g. a line dropped by the sensor side): rejected too.
    short = list(frames(parse(frame_stream(8, 0, n_lines=height - 1) + frame_stream(9, 0))[0], width, height))
    assert len(short) == 2 and not short[0].ok and "lines" in short[0].problem and short[1].ok, [(f.ok, f.problem) for f in short]

    # 4. A record truncated by a full FIFO (fewer words than announced, next tag follows at once): resynchronised.
    trunc = _record(DT_FS, 5, 0, short=True) + _record(DT_RAW10, line_bytes, 0, truncate=1) + frame_stream(6, 1)
    recs, sts, used, stats = parse(trunc)
    assert stats["truncated"] == 1 and not recs[1].complete and recs[2].dt == DT_FS and used == len(trunc), stats
    fl = list(frames(recs, width, height))
    assert not fl[0].ok and fl[-1].ok, [(f.ok, f.problem) for f in fl]

    # 4b. The report names the damaged packets (also one that arrived without any byte).
    import io, contextlib
    empty = struct.pack("<Q", 6 << 32 | MAGIC_IMG)                      # Tag announcing 6 bytes, nothing behind it.
    recs, sts, used, stats = parse(trunc + empty + _record(DT_FS, 9, 0, short=True))
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        report(recs, sts, stats, list(frames(recs, width, height)))
    text = out.getvalue()
    assert "incomplete packet #1: DT 0x2b announced 26 bytes" in text and "DT -" in text, text

    # 5. Junk before the first tag and between records: resynchronisation on the next tag.
    junk = b"\x11"*24 + frame_stream(7, 0)
    recs, sts, used, stats = parse(junk)
    assert stats["resync"] >= 1 and len(recs) == 1 + 2 + height + 1 and recs[0].dt == DT_FS, stats

    # 5b. Optical black lines are kept, black level estimated from them.
    ob = _record(DT_OB, line_bytes, 0, bytes([3, 3, 3, 3, 0]*4))          # 16 pixels of 12 (3 << 2), 5 bytes per 4 pixels.
    fl = list(frames(parse(_record(DT_FS, 20, 0, short=True) + ob + ob
                           + b"".join(_record(DT_RAW10, line_bytes, 0) for _ in range(height))
                           + _record(DT_FS, 21, 0, short=True))[0], width, height))
    assert len(fl) == 1 and fl[0].ok and len(fl[0].ob_lines) == 2 and estimate_black(fl[0], width) == 12.0, fl
    assert estimate_black(Frame(1, 0), width) is None

    # 5c. Reference bilinear demosaic: a uniform colour is recovered exactly everywhere (edges included), all orders.
    for order, ((ry, rx), (g1y, g1x), (g2y, g2x), (by, bx)) in BAYER.items():
        scene = (100.0, 50.0, 10.0)
        mosaic = [[0.0]*8 for _ in range(6)]
        for y in range(6):
            for x in range(8):
                c = (y % 2, x % 2)
                mosaic[y][x] = scene[0] if c == (ry, rx) else scene[2] if c == (by, bx) else scene[1]
        out = demosaic_bilinear_py(mosaic, order)
        assert all(abs(px[i] - scene[i]) < 1e-9 for row in out for px in row for i in range(3)), order
    # A horizontal ramp in the red channel is interpolated linearly between two red sites.
    ramp = [[(10.0*x if (y % 2, x % 2) == (0, 0) else 0.0) for x in range(8)] for y in range(6)]
    out = demosaic_bilinear_py(ramp, "RGGB")
    assert abs(out[0][3][0] - (10.0*2 + 10.0*4)/2) < 1e-9 and abs(out[0][2][0] - 20.0) < 1e-9, out[0][:4]

    # 6. RAW10 unpacking: the reference, then numpy (when installed) against it.
    line = bytes(range(10, 30))                    # 20 bytes = 16 pixels.
    ref  = unpack_raw10_py(line)
    assert ref[0] == (10 << 2 | (14 & 3)) and ref[3] == (13 << 2 | (14 >> 6 & 3)) and len(ref) == 16, ref[:4]
    try:
        import numpy as np
    except ImportError:
        have_np = False
        print("numpy not installed: RAW10 numpy path not checked")
    else:
        have_np = True
        img = unpack_raw10([line, line[::-1]], 16)
        assert img.shape == (2, 16) and img.dtype == np.uint16
        assert list(img[0]) == ref and list(img[1]) == unpack_raw10_py(line[::-1])
        rgb = demosaic_half(np.arange(16*4, dtype=np.uint16).reshape(4, 16) * 16, "RGGB")
        assert rgb.shape == (2, 8, 3)
        # The numpy bilinear demosaic equals the reference, and a green-tinted scene comes out balanced.
        rng = np.random.RandomState(1)
        mosaic = rng.randint(0, 1024, size=(6, 8)).astype(np.float32)
        for order in BAYER:
            ref = demosaic_bilinear_py(mosaic.tolist(), order)
            got = demosaic_bilinear(mosaic, order)
            assert got.shape == (6, 8, 3) and np.allclose(got, np.array(ref, dtype=np.float32), atol=1e-3), order
        scene = np.zeros((64, 64), dtype=np.uint16)
        scene[0::2, 0::2], scene[0::2, 1::2], scene[1::2, 0::2], scene[1::2, 1::2] = 60 + 10, 200 + 10, 200 + 10, 50 + 10   # RGGB, black 10.
        for full in (False, True):
            out, info = develop(scene, "RGGB", 10.0, "gray", 2.2, full)
            m = out.reshape(-1, 3).mean(axis=0)
            assert out.dtype == np.uint8 and out.shape == ((64, 64, 3) if full else (32, 32, 3)), out.shape
            assert abs(m[0] - m[1]) < 3 and abs(m[2] - m[1]) < 3, (full, m)      # Gray world: balanced.
            assert abs(info["gains"][0] - 200/60) < 1e-3 and abs(info["gains"][2] - 200/50) < 1e-3, info
        out, info = develop(scene, "RGGB", 10.0, "none", 2.2, False)
        assert out[..., 1].mean() > 1.3 * out[..., 0].mean(), "no white balance keeps the green cast"
        write_png("/tmp/_camera_selftest.png", rgb)
        data = open("/tmp/_camera_selftest.png", "rb").read()
        assert data[:8] == b"\x89PNG\r\n\x1a\n" and data.endswith(b"\x00\x00\x00\x00IEND\xaeB`\x82"), data[-12:]
        os.remove("/tmp/_camera_selftest.png")
        print("numpy RAW10 / demosaic / PNG checks OK")

    # 7a. CRC of the lines: good, and a flipped bit.
    crc_lines = b"".join(_record(DT_RAW10, line_bytes, 0, bytes((l*37 + i) & 0xff for i in range(line_bytes)), bad_crc=(l == 2)) for l in range(4))
    fl = list(frames(parse(_record(DT_FS, 30, 0, short=True) + crc_lines + _record(DT_FS, 31, 0, short=True))[0], width, 4, check_crc=1))
    assert fl[0].crc_checked == 4 and fl[0].crc_bad == 1 and fl[0].ok, (fl[0].crc_checked, fl[0].crc_bad)
    fl = list(frames(parse(_record(DT_FS, 30, 0, short=True) + crc_lines + _record(DT_FS, 31, 0, short=True))[0], width, 4, check_crc=2))
    assert fl[0].crc_checked == 2 and fl[0].crc_bad == 1, (fl[0].crc_checked, fl[0].crc_bad)      # Lines 0 and 2.
    assert csi2_crc16(b"123456789") == 0x6f91
    d = bytes(range(100))
    assert csi2_crc16(d + csi2_crc16(d).to_bytes(2, "little")) == 0

    # 7b. Live pipeline without USB: chunks of odd sizes in, newest good frame out.
    ns = argparse.Namespace(bayer="RGGB", full=False, gamma=2.2, black=None, wb="gray")
    settings = Settings(ns)
    worker   = LiveWorker(settings, width, 4, max_width=8, jobs=2, check_crc=1)
    stream   = frame_stream(1, 0, n_lines=4) + frame_stream(2, 0, n_lines=4) + frame_stream(3, 0, n_lines=3)
    for i in range(0, len(stream), 37):
        worker.process(stream[i:i + 37])
    assert worker.stats["ok"] == 2 and worker.stats["bad"] == 1 and worker.latest.number == 2 and worker.stats["resync"] == 0, worker.stats
    assert "3 lines of 4" in worker.stats["problem"], worker.stats
    assert worker.stats["crc_lines"] == 4*2 + 3 and worker.stats["crc_bad"] == 0, worker.stats
    worker.drop_backlog()
    assert worker.stats["backlog_drops"] == 1 and not worker.buf and worker.builder.cur is None

    # 7c. Render pool with stubs: frames developed at the same time, an older frame finishing late is not shown,
    # a settings change develops the last frame again (also when locked), saving works from the shown image.
    real = (unpack_raw10, develop, downscale)
    calls = []
    def fake_develop(img, bayer, black, wb, gamma, full, white=None):
        calls.append((img, bayer, white))
        time.sleep({1: 0.4, 2: 0.15}.get(img, 0))
        return ("rgb%d" % img, {"black": 0.0, "gains": [1.0, 1.0, 1.0], "white": 99.0})
    globals().update(unpack_raw10=lambda lines, w: lines[0][0], develop=fake_develop, downscale=lambda rgb, max_width: rgb + "!")
    try:
        worker = LiveWorker(settings, width, 4, max_width=8, jobs=2)
        def frame(k):
            f = Frame(k, 0)
            f.lines = [bytes([k])]
            return f
        worker.latest = frame(1); assert worker.dispatch()
        worker.latest = frame(2); assert worker.dispatch()
        worker.latest = frame(3); assert not worker.dispatch()               # Two jobs running: the newest waits.
        assert worker.wait_idle() and worker.image == "rgb2!" and worker.pub[0] == 2 and worker.image_id == 1, (worker.image, worker.pub)
        assert worker.dispatch() and worker.wait_idle() and worker.image == "rgb3!" and worker.image_id == 2
        assert not worker.dispatch()                                         # Nothing new, settings unchanged.
        settings.bayer = "BGGR"; settings.changed()
        assert worker.dispatch() and worker.wait_idle() and calls[-1][1] == "BGGR" and calls[-1][0] == 3 and worker.image_id == 3
        settings.locked = ((1.0, 1.0, 1.0), 50.0); settings.changed()
        assert worker.dispatch() and worker.wait_idle() and calls[-1][2] == 50.0 and worker.pub == (3, settings.version)
        assert not worker.dispatch()
        worker.pool.shutdown()
    finally:
        globals().update(unpack_raw10=real[0], develop=real[1], downscale=real[2])
    if have_np:
        worker = LiveWorker(settings, width, 4, max_width=8, jobs=2)
        worker.process(frame_stream(1, 0, n_lines=4))
        worker.process(_record(DT_FS, 2, 0, short=True))
        assert worker.dispatch() and worker.wait_idle() and worker.error is None, worker.error
        assert worker.image.shape == (2, 8, 3) and worker.image.dtype == np.uint8 and worker.image_id == 1, worker.image
        settings.bayer = "BGGR"; settings.locked = None; settings.changed()
        assert worker.dispatch() and worker.wait_idle() and worker.image_id == 2 and worker.error is None, worker.error
        worker.pool.shutdown()
        # Averaging blocks for the display, and the lookup-table gamma against the direct formula.
        ramp = np.arange(4*6*3, dtype=np.uint8).reshape(4, 6, 3)
        ds = downscale(ramp, 3)
        assert ds.shape == (2, 3, 3) and int(ds[0, 0, 0]) == sum(int(ramp[y, x, 0]) for y in (0, 1) for x in (0, 1)) // 4
        assert downscale(ramp, 6) is ramp
        mosaic = (np.arange(64*64, dtype=np.uint32).reshape(64, 64) % 1024).astype(np.uint16)
        out, info = develop(mosaic, "RGGB", 0.0, "none", 2.2, False)
        f = mosaic.astype(np.float32)
        ref = np.stack([f[0::2, 0::2], (f[0::2, 1::2] + f[1::2, 0::2]) / 2, f[1::2, 1::2]], axis=-1)
        ref = np.clip(ref / info["white"], 0, 1) ** (1/2.2) * 255
        assert np.abs(out.astype(np.float32) - ref).max() <= 2.0, np.abs(out.astype(np.float32) - ref).max()
        print("live render checks OK (numpy: develop, downscale, pool)")
    else:
        print("live pipeline: parser, CRC and render pool checks OK (numpy not installed: develop not checked)")

    # 8. Browser backend: page, long-polled image, key forwarding, quit (stub encoder, no numpy needed).
    import threading, urllib.request
    class Stub: pass
    view = Stub()
    view.worker, view.stop, view.keys, view.title = Stub(), threading.Event(), [], "IMX585 live: 1.0 MB/s"
    view.worker.image, view.worker.image_id = None, 0
    view.key, view.report = view.keys.append, lambda: None
    port = []
    t = threading.Thread(target=ui_http, args=(view, 0, False, lambda a: b"PNG:" + a, port.append), daemon=True)
    t.start()
    for _ in range(100):
        if port:
            break
        time.sleep(0.02)
    base = f"http://127.0.0.1:{port[0]}"
    get = lambda path: urllib.request.urlopen(base + path, timeout=10)
    assert b"fetch('/frame?after='" in get("/").read()
    def publish():
        time.sleep(0.2)
        view.worker.image, view.worker.image_id = b"IMG1", 1
    threading.Thread(target=publish).start()
    r = get("/frame?after=0")                                            # Waits for the first image.
    assert r.status == 200 and r.read() == b"PNG:IMG1" and r.headers["X-Id"] == "1" and "IMX585" in r.headers["X-Stats"]
    assert get("/key?k=b").status == 204 and get("/key?k=%C3%A9").status == 204 and view.keys == ["b", "\u00e9"], view.keys
    view.stop.set()
    t.join(5)
    assert not t.is_alive()
    print("browser backend checks OK")

    # 9. Recording: file and index, numbering, frame gaps repeated by the video step (stubs: no numpy, no ffmpeg).
    import json, tempfile
    with tempfile.TemporaryDirectory() as tmp:
        settings = Settings(argparse.Namespace(bayer="RGGB", full=False, gamma=2.2, black=None, wb="gray", record=False))
        worker   = LiveWorker(settings, width, 4, max_width=8, jobs=1, preview=False, rec_prefix=tmp + "/rec", fps=25.0)
        settings.record = True
        worker.start_recording()
        worker.process(frame_stream(1, 0, n_lines=4) + frame_stream(2, 0, n_lines=4) + frame_stream(4, 0, n_lines=4) + frame_stream(5, 0, n_lines=3))
        worker.finish_recording()
        meta = json.load(open(tmp + "/rec_000.json"))
        fb   = 4 * line_bytes
        assert os.path.getsize(tmp + "/rec_000.raw10") == 3 * fb and meta["frame_bytes"] == fb and [f[0] for f in meta["frames"]] == [1, 2, 4], meta
        assert meta["recorder_dropped"] == 0 and meta["bad_frames"] == 1 and worker.last_recording["frames"] == 3, (meta, worker.last_recording)
        raw = open(tmp + "/rec_000.raw10", "rb").read()
        assert raw[:line_bytes] == bytes((0*37 + i) & 0xff for i in range(line_bytes)) and raw[fb:fb + line_bytes] == raw[:line_bytes]
        worker.start_recording()
        assert worker.recorder.prefix == tmp + "/rec_001"                      # Next free number.
        worker.finish_recording()
        # A frame that does not fit in the queue is dropped and counted.
        rec = Recorder(tmp + "/full", {"frame_bytes": 80}, queue_frames=1)
        fr = Frame(1, 0); fr.lines = [bytes(80)]
        for _ in range(200):
            rec.add(fr)
        rec.close()
        assert rec.frames + rec.dropped == 200 and rec.bytes == 80 * rec.frames, (rec.frames, rec.dropped)

        # video: 4 recorded frames numbered 1, 2, 4, 5: frame 3 is repeated; fixed gains for all frames.
        base = tmp + "/vid"
        open(base + ".raw10", "wb").write(b"".join(bytes([0x0a + k]) + bytes(79) for k in range(4)))
        json.dump({"width": 16, "height": 4, "frame_bytes": 80, "bayer": "BGGR", "nominal_fps": 25.0, "frames": [[1, 0.0], [2, 0.04], [4, 0.12], [5, 0.16]]},
                  open(base + ".json", "w"))
        class Img:
            shape = (2, 8, 3)
            def __init__(self, b): self.b = b
            def tobytes(self): return self.b
        seen = []
        def vdevelop(img, bayer, black, wb, gamma, full, white=None):
            seen.append((bayer, wb, white))
            return Img(img), {"gains": [1.0, 2.0, 3.0], "white": 7.0}
        real = (unpack_raw10_buf, develop, downscale)
        globals().update(unpack_raw10_buf=lambda buf, w, h: buf[:1], develop=vdevelop, downscale=lambda rgb, mw: rgb)
        try:
            vargs = argparse.Namespace(file=base + ".raw10", bayer="RGGB", bayer_given=False, fps=25.0, fps_given=False, wb="gray", black=50.0,
                                       gamma=2.2, full=False, max_width=None, out="frame", png=False, jobs=2)
            outfile = base + ".out"
            video(vargs, encoder=[sys.executable, "-c", "import sys; open(sys.argv[1], 'wb').write(sys.stdin.buffer.read())", outfile])
        finally:
            globals().update(unpack_raw10_buf=real[0], develop=real[1], downscale=real[2])
        assert open(outfile, "rb").read() == bytes([0x0a, 0x0b, 0x0b, 0x0c, 0x0d]), open(outfile, "rb").read()
        assert all(b == "BGGR" for b, _, _ in seen) and seen[-1][1:] == ((1.0, 2.0, 3.0), 7.0), seen[-1]
    print("recording checks OK")
    print("selftest OK")

# Main --------------------------------------------------------------------------------------------

def report(records, statuses, stats, frame_list, elapsed=None, nbytes=None, failures=0):
    if elapsed:
        print(f"Received {nbytes/1e6:.1f} MB in {elapsed:.2f} s = {nbytes/elapsed/1e6:.0f} MB/s"
              + (f", {failures} failed transfers" if failures else ""))
    by_dt = {}
    for r in records:
        by_dt[r.dt] = by_dt.get(r.dt, 0) + 1
    print(f"{len(records)} CSI-2 packets (" + ", ".join(("DT -: " if k is None else f"DT 0x{k:02x}: ") + str(v) for k, v in sorted(by_dt.items(), key=lambda x: (x[0] is None, x[0] or 0))) + f"), "
          f"{sum(not r.complete for r in records)} incomplete, {stats['resync']} resyncs, {len(statuses)} status records")
    bad = [(i, r) for i, r in enumerate(records) if not r.complete]
    for i, r in bad[:8]:
        dt   = lambda x: "-" if x is None else f"0x{x:02x}"
        prev = records[i-1].dt if i else None
        print(f"  incomplete packet #{i}: DT {dt(r.dt)} announced {r.n} bytes, {len(r.data)} arrived "
              f"({len(r.data)//8} of {(r.n + 7)//8} words), after DT {dt(prev)}")
    good = [f for f in frame_list if f.ok]
    no_fe = sum(not f.fe_seen for f in good)
    print(f"{len(frame_list)} frames seen, {len(good)} complete"
          + (f" ({no_fe} without a frame end packet: ended by the next frame start)" if no_fe else "")
          + "".join(f"\n  frame {f.number}: {f.problem}" for f in frame_list if not f.ok))
    if any(f.crc_checked for f in frame_list):
        checked, bad = sum(f.crc_checked for f in frame_list), sum(f.crc_bad for f in frame_list)
        print(f"CRC: {bad} of {checked} checked lines do not match their CRC"
              + (" (every line: the CRC definition of this script may not be the sensor's, or the whole link is bad)" if bad == checked else "")
              + "".join(f"\n  frame {f.number}: {f.crc_bad} of {f.crc_checked}" for f in frame_list if f.crc_bad)[:600])
    if statuses:
        from usb3_camera import decode, show
        show(decode(statuses[-1]))

def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("cmd", choices=["capture", "live", "record", "video", "parse", "develop", "selftest"])
    parser.add_argument("file", nargs="?", help="Stream file (parse), 10-bit frame .npy (develop) or recording (video).")
    parser.add_argument("--frames",   default=1, type=int, help="Frames to keep (capture).")
    parser.add_argument("--width",    default=3840, type=int)
    parser.add_argument("--height",   default=2160, type=int)
    parser.add_argument("--bayer",    default=None, choices=["RGGB", "BGGR", "GRBG", "GBRG"], help="Colour filter order of the preview (default RGGB; video: the one of the recording).")
    parser.add_argument("--full",     action="store_true", help="Full-resolution bilinear demosaic (default: half resolution, one RGB per 2x2 cell).")
    parser.add_argument("--wb",       default="gray", help="White balance: gray (gray world), none, or R,G,B gains.")
    parser.add_argument("--black",    default=50.0, type=lambda v: None if v == "auto" else float(v),
                        help="Black level in 10-bit counts (default 50 = the BLKLEVEL the init writes = 3200 in 16-bit counts as in the Pi 5 tuning; "
                             "auto: measured on the optical black lines of each frame).")
    parser.add_argument("--gamma",    default=2.2, type=float, help="Gamma of the preview.")
    parser.add_argument("--out",      default="frame", help="Output prefix (frame_000.png/_raw.png/.npy).")
    parser.add_argument("--save-raw", default=None, help="Also save the received stream.")
    parser.add_argument("--require-fe", action="store_true", help="Keep only frames that have their frame end packet.")
    parser.add_argument("--queue",    default=8, type=int, help="Queued USB transfers.")
    parser.add_argument("--max-width", default=None, type=int, help="Widest image of live (default 1280) or video (default: not reduced), averaged down above; saved frames are not.")
    parser.add_argument("--backend",  default="auto", choices=["auto", "http", "tk", "cv2", "mpl", "file"], help="Window of live: http (browser, default), tkinter, OpenCV, matplotlib, or PNG file.")
    parser.add_argument("--jobs",     default=3, type=int, help="Frames developed at the same time by live (numpy releases the GIL).")
    parser.add_argument("--check-crc", default=0, type=int, metavar="N", help="Compare the CRC of every N-th line with the one received (0: off, 1: all lines; 8 is cheap enough for live).")
    parser.add_argument("--seconds",  default=10.0, type=float, help="Length of the recording (record).")
    parser.add_argument("--fps",      default=None, type=float, help="Frame rate of the recording / video (default 25: bringup --fps 25).")
    parser.add_argument("--rec-prefix", default="rec", help="Recordings are <prefix>_000.raw10/.json, _001...")
    parser.add_argument("--record",   action="store_true", help="live: start recording at once (key r starts and stops it).")
    parser.add_argument("--png",      action="store_true", help="video: write numbered PNG files instead of calling ffmpeg.")
    parser.add_argument("--port",     default=8765, type=int, help="Port of the http live view (127.0.0.1).")
    parser.add_argument("--no-browser", action="store_true", help="Do not open the browser (http live view).")
    parser.add_argument("--timeout",  default=20.0, type=float, help="Seconds.")
    args = parser.parse_args()
    args.bayer_given, args.fps_given = args.bayer is not None, args.fps is not None
    args.bayer, args.fps = args.bayer or "RGGB", args.fps or 25.0

    if args.cmd == "selftest":
        selftest()
        return

    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    if args.cmd == "live":
        live(args)
        return
    if args.cmd == "record":
        record(args)
        return
    if args.cmd == "video":
        video(args)
        return
    if args.cmd == "develop":
        import numpy as np
        img  = np.load(args.file)
        wb   = args.wb if args.wb in ("gray", "none") else tuple(float(v) for v in args.wb.split(","))
        rgb, info = develop(img, args.bayer, args.black, wb, args.gamma, args.full)
        out  = os.path.splitext(args.file)[0] + "_dev.png"
        write_png(out, rgb)
        print(f"saved {out}: black level {info['black']:.1f}, gains R {info['gains'][0]:.2f} G {info['gains'][1]:.2f} B {info['gains'][2]:.2f}, "
              f"{'full' if args.full else 'half'} resolution, Bayer {args.bayer}")
        return
    if args.cmd == "capture":
        frame_bytes = (args.height + 22) * (args.width*10//8 + 6 + 8 + 4) + 128
        data, elapsed, failures = capture((args.frames + 2) * frame_bytes, queue=args.queue, timeout=args.timeout)
        if args.save_raw:
            open(args.save_raw, "wb").write(data)
    else:
        data, elapsed, failures = open(args.file, "rb").read(), None, 0

    records, statuses, used, stats = parse(data)
    frame_list = list(frames(records, args.width, args.height, require_fe=args.require_fe, check_crc=args.check_crc))
    report(records, statuses, stats, frame_list, elapsed, len(data), failures)
    kept = 0
    for f in frame_list:
        if f.ok and kept < args.frames:
            print(f"saved {args.out}_{kept:03d}.png (colour), _raw.png (Bayer as gray), .npy (10-bit):")
            save_frame(f, f"{args.out}_{kept:03d}", args.width, args)
            kept += 1
    if kept == 0 and args.cmd == "capture":
        print("No complete frame: see the packet counts above (lost packets: the host did not read fast enough).")

if __name__ == "__main__":
    main()
