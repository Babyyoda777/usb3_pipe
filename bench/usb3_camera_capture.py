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
  ./bench/usb3_camera_capture.py parse stream.bin   # Offline: parse a saved stream.
  ./bench/usb3_camera_capture.py selftest           # Parser and RAW10 unpacking checks, no hardware.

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

class Frame:
    def __init__(self, number, lost0):
        self.number, self.lost0, self.lines, self.ob = number, lost0, [], 0
        self.ok, self.lost1, self.problem, self.fe_seen = True, lost0, "", False

def frames(records, width=3840, height=2160, bits=10, require_fe=False):
    """Frames from the records: yields Frame (ok False with `problem` when something is missing).

    A frame ends with its frame end packet, or, when that one is missing, with the next frame start: the
    hard D-PHY block needs a reset at the start of each burst to find the sync byte again, and the frame end
    follows the last line so closely that it can be swallowed (frame.fe_seen False). The frame is kept when
    all its lines are there and the device loss counter did not move between its start and the next marker
    (require_fe: only frames with a frame end packet)."""
    line_bytes = width * bits // 8
    cur = None

    def finish(frame, lost, fe):
        frame.lost1, frame.fe_seen = lost, fe
        if lost != frame.lost0:
            frame.ok, frame.problem = False, frame.problem or f"{(lost - frame.lost0) & 0xffff} packets lost"
        if len(frame.lines) != height:
            frame.ok, frame.problem = False, frame.problem or f"{len(frame.lines)} lines of {height}"
        if require_fe and not fe:
            frame.ok, frame.problem = False, frame.problem or "no frame end"
        return frame

    for r in records:
        dt = r.dt
        if dt == DT_FS:
            if cur is not None:
                yield finish(cur, r.lost, False)
            cur = Frame(r.wc if r.wc is not None else 0, r.lost)
        elif cur is None:
            continue
        elif dt == DT_RAW10:
            if not r.complete or r.wc != line_bytes or len(r.data) != 4 + r.wc + 2:
                cur.ok = False
                cur.problem = cur.problem or (f"damaged line {len(cur.lines)}: {len(r.data)} of {r.n} bytes arrived"
                                              f" (word count {r.wc}, expected {line_bytes})")
            else:
                cur.lines.append(r.data[4:4 + r.wc])
        elif dt == DT_OB:
            cur.ob += 1
        elif dt == DT_FE:
            yield finish(cur, r.lost, True)
            cur = None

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

def unpack_raw10(lines, width):
    """List of packed lines -> numpy uint16 array (height, width)."""
    import numpy as np
    a  = np.frombuffer(b"".join(lines), dtype=np.uint8).reshape(len(lines), width//4, 5)
    lo = a[:, :, 4]
    px = np.empty((len(lines), width//4, 4), dtype=np.uint16)
    for k in range(4):
        px[:, :, k] = (a[:, :, k].astype(np.uint16) << 2) | ((lo >> (2*k)) & 3)
    return px.reshape(len(lines), width)

def demosaic_half(img, bayer="RGGB"):
    """Half-resolution RGB (uint8) from a Bayer array of 10-bit pixels: no interpolation, one RGB per 2x2 cell."""
    import numpy as np
    pos = {"RGGB": ((0, 0), (0, 1), (1, 0), (1, 1)), "BGGR": ((1, 1), (0, 1), (1, 0), (0, 0)),
           "GRBG": ((0, 1), (0, 0), (1, 1), (1, 0)), "GBRG": ((1, 0), (0, 0), (1, 1), (0, 1))}[bayer]
    cell = lambda p: img[p[0]::2, p[1]::2].astype(np.uint32)
    r, g1, g2, b = cell(pos[0]), cell(pos[1]), cell(pos[2]), cell(pos[3])
    rgb = np.stack([r, (g1 + g2)//2, b], axis=-1) >> 2
    return rgb.astype(np.uint8)

def write_png(path, arr):
    """8-bit grayscale (h, w) or RGB (h, w, 3) numpy array -> PNG."""
    import numpy as np
    h, w = arr.shape[:2]
    ch   = 1 if arr.ndim == 2 else arr.shape[2]
    raw  = np.zeros((h, w*ch + 1), dtype=np.uint8)
    raw[:, 1:] = arr.reshape(h, w*ch)
    def chunk(tag, data):
        c = struct.pack(">I", len(data)) + tag + data
        return c + struct.pack(">I", zlib.crc32(tag + data) & 0xffffffff)
    ihdr = struct.pack(">IIBBBBB", w, h, 8, 0 if ch == 1 else 2, 0, 0, 0)
    with open(path, "wb") as f:
        f.write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", zlib.compress(raw.tobytes(), 3)) + chunk(b"IEND", b""))

def save_frame(frame, prefix, width, bayer):
    import numpy as np
    img = unpack_raw10(frame.lines, width)
    np.save(f"{prefix}.npy", img)
    write_png(f"{prefix}_raw.png", (img >> 2).astype(np.uint8))
    write_png(f"{prefix}.png", demosaic_half(img, bayer))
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

# Self test ---------------------------------------------------------------------------------------

def _record(dt, wc, lost, payload=None, short=False, truncate=0):
    di = dt
    hdr = bytes([di, wc & 0xff, wc >> 8, di ^ (wc & 0xff) ^ (wc >> 8)])
    body = hdr if short else hdr + (payload if payload is not None else bytes(i & 0xff for i in range(wc))) + b"\xc1\xc2"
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

    # 6. RAW10 unpacking: the reference, then numpy (when installed) against it.
    line = bytes(range(10, 30))                    # 20 bytes = 16 pixels.
    ref  = unpack_raw10_py(line)
    assert ref[0] == (10 << 2 | (14 & 3)) and ref[3] == (13 << 2 | (14 >> 6 & 3)) and len(ref) == 16, ref[:4]
    try:
        import numpy as np
    except ImportError:
        print("numpy not installed: RAW10 numpy path not checked")
    else:
        img = unpack_raw10([line, line[::-1]], 16)
        assert img.shape == (2, 16) and img.dtype == np.uint16
        assert list(img[0]) == ref and list(img[1]) == unpack_raw10_py(line[::-1])
        rgb = demosaic_half(np.arange(16*4, dtype=np.uint16).reshape(4, 16) * 16, "RGGB")
        assert rgb.shape == (2, 8, 3)
        write_png("/tmp/_camera_selftest.png", rgb)
        data = open("/tmp/_camera_selftest.png", "rb").read()
        assert data[:8] == b"\x89PNG\r\n\x1a\n" and data.endswith(b"\x00\x00\x00\x00IEND\xaeB`\x82"), data[-12:]
        os.remove("/tmp/_camera_selftest.png")
        print("numpy RAW10 / demosaic / PNG checks OK")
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
    if statuses:
        from usb3_camera import decode, show
        show(decode(statuses[-1]))

def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("cmd", choices=["capture", "parse", "selftest"])
    parser.add_argument("file", nargs="?", help="Stream file (parse).")
    parser.add_argument("--frames",   default=1, type=int, help="Frames to keep (capture).")
    parser.add_argument("--width",    default=3840, type=int)
    parser.add_argument("--height",   default=2160, type=int)
    parser.add_argument("--bayer",    default="RGGB", choices=["RGGB", "BGGR", "GRBG", "GBRG"], help="Colour filter order of the preview.")
    parser.add_argument("--out",      default="frame", help="Output prefix (frame_000.png/_raw.png/.npy).")
    parser.add_argument("--save-raw", default=None, help="Also save the received stream.")
    parser.add_argument("--require-fe", action="store_true", help="Keep only frames that have their frame end packet.")
    parser.add_argument("--queue",    default=8, type=int, help="Queued USB transfers.")
    parser.add_argument("--timeout",  default=20.0, type=float, help="Seconds.")
    args = parser.parse_args()

    if args.cmd == "selftest":
        selftest()
        return

    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    if args.cmd == "capture":
        frame_bytes = (args.height + 22) * (args.width*10//8 + 6 + 8 + 4) + 128
        data, elapsed, failures = capture((args.frames + 2) * frame_bytes, queue=args.queue, timeout=args.timeout)
        if args.save_raw:
            open(args.save_raw, "wb").write(data)
    else:
        data, elapsed, failures = open(args.file, "rb").read(), None, 0

    records, statuses, used, stats = parse(data)
    frame_list = list(frames(records, args.width, args.height, require_fe=args.require_fe))
    report(records, statuses, stats, frame_list, elapsed, len(data), failures)
    kept = 0
    for f in frame_list:
        if f.ok and kept < args.frames:
            save_frame(f, f"{args.out}_{kept:03d}", args.width, args.bayer)
            print(f"saved {args.out}_{kept:03d}.png (half-resolution colour), _raw.png (Bayer as gray), .npy (10-bit)")
            kept += 1
    if kept == 0 and args.cmd == "capture":
        print("No complete frame: see the packet counts above (lost packets: the host did not read fast enough).")

if __name__ == "__main__":
    main()
