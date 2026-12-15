#!/usr/bin/env python3

#
# This file is part of USB3-PIPE project.
#
# SPDX-License-Identifier: BSD-2-Clause

"""Host side of the IMX585 / Gowin MIPI D-PHY bring-up logic (examples/rtl/imx585/camera_core.sv).

The Bulk OUT endpoint takes 64-bit command words, the Bulk IN endpoint returns 128-byte status
records (libusb through pyusb, like usb3_read.py).

  ./bench/usb3_camera.py status              # One status record, decoded.
  ./bench/usb3_camera.py read 0x3000         # I2C register read (0x01 = standby after power-up).
  ./bench/usb3_camera.py write 0x3000 0x01   # I2C register write.
  ./bench/usb3_camera.py init                # Write the 4K RAW10 register table (279 writes).
  ./bench/usb3_camera.py on | off            # Stream on / standby.
  ./bench/usb3_camera.py watch               # Status once a second (Ctrl-C to stop).
  ./bench/usb3_camera.py bringup [--fps 5]   # stand-by, init, (frame rate), stream on, 5 seconds of status.
  ./bench/usb3_camera.py mdrp-read 0x5f      # D-PHY register (mDRP), see Gowin UG296 table 6-2.
  ./bench/usb3_camera.py settle 20 | drain 100   # Lane timing, 200MHz cycles (reset after LP-00 / after LP-11).
  ./bench/usb3_camera.py fps 10              # Frame rate (HMAX, the line period), 4K RAW10 at 720 Mbps/lane: 30 at most.
  ./bench/usb3_camera.py stream 1 | 0        # Image stream on Bulk IN (usb3_camera_capture.py does it itself).
  ./bench/usb3_camera.py decode record.hex   # Decode a saved record (16 hex words, one per line).
  ./bench/usb3_camera.py selftest            # Record decoder check, no hardware.
"""

import sys
import time
import struct
import argparse

OP_I2C_WR, OP_I2C_RD, OP_INIT, OP_ON, OP_OFF = 0x01, 0x02, 0x03, 0x04, 0x05
OP_CLEAR, OP_SETTLE, OP_MDRP_WR, OP_MDRP_RD, OP_DRAIN, OP_REPORT, OP_STREAM = 0x10, 0x11, 0x12, 0x13, 0x14, 0x20, 0x30

RECORD_BYTES = 128
LP_NAMES     = {0b11: "LP-11", 0b01: "LP-01", 0b00: "LP-00", 0b10: "LP-10"}
LANE_NAMES   = ["D0", "D1", "D2", "D3", "CK"]

def command(op, addr=0, data=0, arg=0):
    """One 64-bit command word: {arg16[47:32], data[31:24], addr[23:8], op[7:0]}."""
    return struct.pack("<Q", (arg << 32) | (data << 24) | (addr << 8) | op)

def decode(raw, sys_clk=62.5e6):
    """Decodes a 128-byte status record into a dict."""
    if len(raw) != RECORD_BYTES:
        raise ValueError(f"status record is {RECORD_BYTES} bytes, got {len(raw)}")
    w = struct.unpack("<16Q", raw)
    if w[0] & 0xffffffff != 0x314d4143:
        raise ValueError(f"bad magic {w[0] & 0xffffffff:08x} (expected 'CAM1')")
    r = {"record": w[0] >> 32}

    f = w[1]
    r["usb_ready"]    = bool(f & 1)
    r["usb_u0"]       = bool(f >> 1 & 1)
    r["init_done"]    = bool(f >> 2 & 1)
    r["last_nack"]    = bool(f >> 3 & 1)
    r["i2c_busy"]     = bool(f >> 4 & 1)
    r["rx_clk_alive"] = bool(f >> 5 & 1)
    r["mdrp"]         = bool(f >> 6 & 1)
    r["mdrp_status_valid"] = bool(f >> 7 & 1)
    r["i2c_rdata"]    = f >> 8  & 0xff
    r["mdrp_rdata"]   = f >> 16 & 0xff
    r["nack_count"]   = f >> 24 & 0xffff
    r["init_index"]   = f >> 40 & 0x3ff
    r["settle"]       = f >> 50 & 0xff

    lanes = (w[3] & 0xffffffff) << 64 | w[2]
    r["lanes"] = {}
    for i, name in enumerate(LANE_NAMES):
        v = lanes >> (19*i) & 0x7ffff
        r["lanes"][name] = {"lp": LP_NAMES[v & 3], "active": bool(v >> 2 & 1), "bursts": v >> 3 & 0xffff}

    st = [w[4] & 0xff, w[4] >> 8 & 0xff, w[4] >> 16 & 0xff]  # mDRP 0x5e, 0x5f, 0x60.
    r["mdrp_status"] = st
    r["mdrp_sticky"] = [w[4] >> 32 & 0xff, w[4] >> 40 & 0xff, w[4] >> 48 & 0xff]  # OR-ed since the last clear.
    r["rx_fifo_wrfull"]  = bool(st[0] & 1)
    r["rx_fifo_rdempty"] = bool(st[0] >> 1 & 1)
    r["align"] = {}
    sticky_err = bool(r["mdrp_sticky"][0] & 3)
    for lane in range(4):
        byte  = st[1 + lane//2]
        nib   = byte >> (4*(lane % 2)) & 0xf
        sbyte = r["mdrp_sticky"][1 + lane//2]
        snib  = sbyte >> (4*(lane % 2)) & 0xf
        r["align"][f"D{lane}"] = {"wrfull": bool(nib & 1), "rdempty": bool(nib >> 1 & 1),
                                  "aligned": bool(nib >> 2 & 1), "deskew_err": bool(nib >> 3 & 1),
                                  "ever_aligned": bool(snib >> 2 & 1),
                                  "ever_wrfull": bool(snib & 1), "ever_rdempty": bool(snib >> 1 & 1),
                                  "ever_deskew_err": bool(snib >> 3 & 1)}
    r["fifo_error_ever"] = sticky_err

    p = (w[9] & 0xffffffff) << 256 | w[8] << 192 | w[7] << 128 | w[6] << 64 | w[5]
    r["rx_cycles"]   = p        & 0xffffffff
    r["bursts"]      = p >> 32  & 0xffffffff
    r["frame_start"] = p >> 64  & 0xffff
    r["frame_end"]   = p >> 80  & 0xffff
    r["lines"]       = p >> 96  & 0xffff
    r["other"]       = p >> 112 & 0xffff
    r["first_beat"]  = p >> 128 & ((1 << 64) - 1)
    r["last_wc"]     = p >> 192 & 0xffff
    r["last_beats"]  = p >> 208 & 0xffff
    r["skew"]        = p >> 224 & 0xffff
    r["known_a"]     = p >> 240 & 0xffff
    r["known_b"]     = p >> 256 & 0xffff
    r["pos_b"]       = bool(p >> 272 & 1)
    # First beat, lane 0..3: {high byte, low byte} of each 16-bit word.
    r["first_words"] = [r["first_beat"] >> (16*i) & 0xffff for i in range(4)]

    cut = w[3] >> 32 & 0xffffff                # Last packet cut by the hardware.
    r["cut"] = {"lanes_valid": cut >> 20 & 0xf, "dt": cut >> 14 & 0x3f, "word": cut & 0x3fff}
    r["stream_rx"]   = bool(w[1] >> 63 & 1)
    r["stream_en"]   = bool(w[1] >> 62 & 1)
    r["img_records"] = w[13] & 0xffffffff
    r["img_words"]   = w[13] >> 32
    r["img_dropped"] = w[14] & 0xffff           # Packets dropped at their start (FIFO nearly full).
    r["img_cut"]     = w[14] >> 16 & 0xffff     # Packets cut in the middle (FIFO full).
    r["img_short"]   = w[14] >> 32 & 0xffff     # Packets cut by the hardware.
    r["img_bad_sync"] = w[14] >> 48
    r["img_bad_hdr"] = w[15] & 0xffff
    r["img_fifo_hi"] = w[15] >> 16 & 0xffff     # Highest FIFO use (words).
    r["sent_words"]  = w[15] >> 34
    r["other_beat"]  = w[12]
    r["other_words"] = [w[12] >> (16*i) & 0xffff for i in range(4)]
    r["sys_cycles"]  = w[10]
    r["commands"]    = w[11] & 0xffffffff
    r["last_op"]     = w[11] >> 32 & 0xff
    r["drain"]       = w[11] >> 40 & 0xff
    r["sys_clk"]     = sys_clk
    return r

def header(words):
    """Packet header of a first beat (words = lane 0..3 16-bit words). The hard aligner leaves the 0xB8
    sync byte in the low byte of every lane: the header is then in the high bytes."""
    hi = all(x & 0xff == 0xb8 for x in words)
    b  = [(x >> 8 if hi else x) & 0xff for x in words]
    return {"di": b[0], "dt": b[0] & 0x3f, "vc": b[0] >> 6, "wc": b[2] << 8 | b[1], "ecc": b[3], "sync_kept": hi}

def rx_clk_mhz(prev, cur):
    """Byte clock estimate from two records (valid if the clock ran the whole interval)."""
    dsys = cur["sys_cycles"] - prev["sys_cycles"]
    drx  = cur["rx_cycles"] - prev["rx_cycles"]
    if dsys <= 0 or drx < 0:                  # (The counters were cleared in between.)
        return None
    return drx/dsys * cur["sys_clk"]/1e6

def show(r, prev=None):
    print(f"record {r['record']}: USB ready={int(r['usb_ready'])} U0={int(r['usb_u0'])}  "
          f"I2C: init_done={int(r['init_done'])} last_nack={int(r['last_nack'])} "
          f"nacks={r['nack_count']} read=0x{r['i2c_rdata']:02x}  settle={r['settle']}")
    print("  lanes: " + "  ".join(
        f"{n}:{v['lp']}{'*' if v['active'] else ' '}#{v['bursts']}" for n, v in r["lanes"].items())
        + "   (* = terminated, # = bursts mod 65536)")
    if r["mdrp_status_valid"]:
        al = "  ".join(f"{n}:{'aligned' if v['ever_aligned'] else 'NEVER-ALIGNED'}"
                       f"{' FIFO-FULL' if v['ever_wrfull'] else ''}{' FIFO-EMPTY' if v['ever_rdempty'] else ''}"
                       f"{' DESKEW-ERR' if v['ever_deskew_err'] else ''}" for n, v in r["align"].items())
        print(f"  D-PHY (mDRP 0x5e/0x5f/0x60, last {r['mdrp_status'][0]:02x} {r['mdrp_status'][1]:02x} "
              f"{r['mdrp_status'][2]:02x}, since clear {r['mdrp_sticky'][0]:02x} {r['mdrp_sticky'][1]:02x} "
              f"{r['mdrp_sticky'][2]:02x}): {al}")
    f = None if prev is None else rx_clk_mhz(prev, r)
    clk = "" if f is None else f"  byte clock ~{f:.2f} MHz (lane rate ~{16*f:.0f} Mbps)"
    print(f"  CSI-2: bursts={r['bursts']} FS={r['frame_start']} FE={r['frame_end']} "
          f"RAW10 lines={r['lines']} other={r['other']} last WC={r['last_wc']} "
          f"burst beats={r['last_beats']} skew={r['skew']} drain={r['drain']}{clk}")
    if r["stream_en"] or r["img_records"]:
        if r["img_short"]:
            c = r["cut"]
            print(f"  last packet cut by the hardware: DT 0x{c['dt']:02x} after {c['word']} words, lane valid flags {c['lanes_valid']:04b}")
        print(f"  image stream {'on' if r['stream_en'] else 'off'}: {r['img_records']} records, {r['img_words']} words, "
              f"dropped {r['img_dropped']} cut {r['img_cut']} hw-cut {r['img_short']} bad sync/header {r['img_bad_sync']}/{r['img_bad_hdr']}, "
              f"FIFO high-water {r['img_fifo_hi']} words, sent {r['sent_words']} words")
    h = header(r["first_words"])
    print("  first beat (lane words d0..d3): " + " ".join(f"{x:04x}" for x in r["first_words"])
          + f"  -> DT 0x{h['dt']:02x} VC {h['vc']} WC {h['wc']} ECC 0x{h['ecc']:02x}"
          + ("  (0xB8 sync byte kept in the low bytes)" if h["sync_kept"] else ""))
    if r["other"] or r["other_beat"]:
        o = header(r["other_words"])
        print("  last non-RAW10 packet:          " + " ".join(f"{x:04x}" for x in r["other_words"])
              + f"  -> DT 0x{o['dt']:02x} VC {o['vc']} WC {o['wc']}")

# Device access ------------------------------------------------------------------------------------

class Camera:
    def __init__(self, sys_clk=62.5e6, timeout=2000):
        import usb3_bulk as b
        self.b       = b
        self.dev     = b.open_device()
        self.sys_clk = sys_clk
        self.timeout = timeout

    def send(self, cmd):
        self.dev.write(self.b.EP_OUT, cmd, timeout=self.timeout)

    def record(self):
        self.send(command(OP_REPORT))
        data = bytes(self.dev.read(self.b.EP_IN, self.b.MAX_SIZE, timeout=self.timeout))
        return decode(data, self.sys_clk)

    def settled_record(self, delay=0.05):
        time.sleep(delay)
        return self.record()

def selftest():
    # Builds a record by the layout of camera_core.sv and decodes it back.
    lanes = 0
    for i, (lp, act, bursts) in enumerate([(0b11, 0, 0), (0b00, 1, 7), (0b00, 1, 7), (0b00, 1, 7), (0b11, 0, 1)]):
        lanes |= (bursts << 3 | act << 2 | lp) << (19*i)
    flags = (1 | 1 << 1 | 1 << 2 | 1 << 5 | 1 << 6 | 1 << 7 | 0x01 << 8 | 0x5a << 16 | 3 << 24 | 278 << 40 | 20 << 50)
    probe = (45_000_000 | 1000 << 32 | 1 << 64 | 1 << 80 | 998 << 96 | 0 << 112 | 0x1122334455667788 << 128
             | 4800 << 192 | 600 << 208 | 2 << 224 | 5 << 240 | 1000 << 256 | 1 << 272)
    mask64 = (1 << 64) - 1
    w = [0x314d4143 | 41 << 32, flags | 1 << 62, lanes & mask64, (lanes >> 64) | (0b0110 << 20 | 0x2b << 14 | 300) << 32, 0, 0, 0, 0, 0, 0, 62_500_000, 12 | 4 << 32 | 100 << 40,
         0x3cb8_12b8_c0b8_37b8, 2182 | 1_300_000 << 32, 3 | 2 << 16 | 5 << 32 | 7 << 48, 9 | 480 << 16 | 123456 << 34]
    w[4] = 0x00 | 0x44 << 8 | 0x44 << 16 | 0x02 << 32 | 0x44 << 40 | 0x4c << 48
    for i in range(5):
        w[5 + i] = probe >> (64*i) & mask64
    r = decode(struct.pack("<16Q", *w))
    assert r["record"] == 41 and r["usb_ready"] and r["init_done"] and not r["last_nack"]
    assert r["i2c_rdata"] == 0x01 and r["mdrp_rdata"] == 0x5a and r["nack_count"] == 3
    assert r["init_index"] == 278 and r["settle"] == 20
    assert r["lanes"]["D0"] == {"lp": "LP-11", "active": False, "bursts": 0}
    assert r["lanes"]["D2"] == {"lp": "LP-00", "active": True, "bursts": 7}
    assert r["lanes"]["CK"]["bursts"] == 1
    assert r["mdrp_status"] == [0x00, 0x44, 0x44]
    assert r["align"]["D0"]["aligned"] and r["align"]["D1"]["aligned"]
    assert r["align"]["D2"]["aligned"] and r["align"]["D3"]["aligned"]
    assert r["bursts"] == 1000 and r["frame_start"] == 1 and r["frame_end"] == 1 and r["lines"] == 998
    assert r["last_wc"] == 4800 and r["last_beats"] == 600 and r["skew"] == 2 and r["pos_b"]
    assert r["first_words"] == [0x7788, 0x5566, 0x3344, 0x1122]
    assert r["commands"] == 12 and r["last_op"] == 4 and r["drain"] == 100
    assert r["cut"] == {"lanes_valid": 0b0110, "dt": 0x2b, "word": 300}, r["cut"]
    assert r["stream_en"] and r["img_records"] == 2182 and r["img_words"] == 1_300_000
    assert (r["img_dropped"], r["img_cut"], r["img_short"], r["img_bad_sync"]) == (3, 2, 5, 7)
    assert (r["img_bad_hdr"], r["img_fifo_hi"], r["sent_words"]) == (9, 480, 123456)
    assert command(OP_STREAM, arg=1) == bytes([0x30, 0, 0, 0, 1, 0, 0, 0])
    assert r["mdrp_sticky"] == [0x02, 0x44, 0x4c] and r["fifo_error_ever"]
    assert r["align"]["D2"]["ever_aligned"] and r["align"]["D3"]["ever_aligned"] and r["align"]["D2"]["ever_deskew_err"] and not r["align"]["D3"]["ever_deskew_err"]
    h = header(r["other_words"])
    assert h == {"di": 0x37, "dt": 0x37, "vc": 0, "wc": 4800, "ecc": 0x3c, "sync_kept": True}, h
    h = header([0x2b, 0xc0, 0x12, 0x3c])
    assert h["dt"] == 0x2b and h["wc"] == 4800 and not h["sync_kept"]
    prev = dict(r, sys_cycles=0, rx_cycles=0)
    assert abs(rx_clk_mhz(prev, r) - 45.0) < 1e-9
    assert command(OP_I2C_RD, 0x3000) == bytes([0x02, 0x00, 0x30, 0, 0, 0, 0, 0])
    assert command(OP_I2C_WR, 0x1234, 0xab) == bytes([0x01, 0x34, 0x12, 0xab, 0, 0, 0, 0])
    assert command(OP_SETTLE, arg=20) == bytes([0x11, 0, 0, 0, 20, 0, 0, 0])
    show(r, prev)
    print("selftest OK")

def set_fps(cam, fps):
    """4K RAW10 at 720 Mbps/lane: 74.25MHz line clock, VMAX 2250 lines, HMAX 1100 at 30 fps. A lower frame rate through
    HMAX (the line period) spaces the lines out: the data rate the USB link has to sustain drops with it. (VMAX would
    only lengthen the blanking between frames: during readout the lines keep the full rate.) HMAX is two registers:
    write it in stand-by (before `on`), not while the sensor streams."""
    hmax = int(round(74_250_000 / (2250 * fps)))
    if not 1100 <= hmax <= 0xffff:
        raise SystemExit(f"{fps} fps: HMAX {hmax} out of range (1100 .. 65535: 30 fps at most, 1 fps at least).")
    for i in range(2):
        cam.send(command(OP_I2C_WR, 0x302c + i, hmax >> (8*i) & 0xff))
        time.sleep(0.02)
    r = cam.record()
    mbps = 4806 * 2182 * (74_250_000 / (hmax * 2250)) / 1e6
    print(f"HMAX {hmax}: {74_250_000/(hmax*2250):.2f} fps, about {mbps:.0f} MB/s on average" + ("  NACK!" if r["last_nack"] else ""))

def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("cmd", choices=["status", "read", "write", "init", "on", "off", "clear", "settle", "drain", "fps", "stream",
        "watch", "bringup", "mdrp-read", "mdrp-write", "decode", "selftest"])
    parser.add_argument("args", nargs="*", help="Address / value (decimal or 0x...).")
    parser.add_argument("--sys-clk", default=62.5e6, type=float, help="sys clock (Hz).")
    parser.add_argument("--fps", default=None, type=float, help="bringup: frame rate, 30 at most (see `fps`).")
    parser.add_argument("--wait", default=0.5, type=float, help="Seconds to wait after a command (I2C init takes about 0.1s at 100kHz).")
    args = parser.parse_args()

    if args.cmd == "selftest":
        selftest()
        return

    if args.cmd == "decode":
        words = [int(l, 16) for l in open(args.args[0]).read().split()]
        show(decode(struct.pack("<16Q", *words), args.sys_clk))
        return

    num = [int(a, 0) for a in args.args]
    cam = Camera(args.sys_clk)

    def do(op, addr=0, data=0, arg=0, wait=0.05):
        cam.send(command(op, addr, data, arg))
        time.sleep(wait)

    if args.cmd == "status":
        show(cam.record())
    elif args.cmd == "read":
        do(OP_I2C_RD, num[0])
        r = cam.record()
        print(f"I2C[0x{num[0]:04x}] = 0x{r['i2c_rdata']:02x}" + ("  (NACK: no answer from the sensor)" if r["last_nack"] else ""))
    elif args.cmd == "write":
        do(OP_I2C_WR, num[0], num[1])
        r = cam.record()
        print("write " + ("NACKed" if r["last_nack"] else "acknowledged"))
    elif args.cmd in ("init", "on", "off"):
        do({"init": OP_INIT, "on": OP_ON, "off": OP_OFF}[args.cmd], wait=args.wait if args.cmd == "init" else 0.1)
        r = cam.record()
        print(f"{args.cmd}: " + ("NACK (stopped at ROM word %d)" % r["init_index"] if r["last_nack"] else "done"
              + (" (init_done)" if r["init_done"] else "")))
    elif args.cmd == "clear":
        do(OP_CLEAR)
    elif args.cmd == "settle":
        do(OP_SETTLE, arg=num[0])
    elif args.cmd == "drain":
        do(OP_DRAIN, arg=num[0])
    elif args.cmd == "stream":
        do(OP_STREAM, arg=num[0])
    elif args.cmd == "fps":
        set_fps(cam, num[0])
    elif args.cmd == "watch":
        prev = cam.record()
        try:
            while True:
                time.sleep(1)
                cur = cam.record()
                show(cur, prev)
                prev = cur
        except KeyboardInterrupt:
            pass
    elif args.cmd == "bringup":
        show(cam.record())
        do(OP_OFF, wait=0.2)                       # Standby first: the sensor may still be streaming (FPGA reloaded).
        do(OP_CLEAR)
        do(OP_INIT, wait=args.wait)
        r = cam.record()
        print("init: " + ("NACK at ROM word %d" % r["init_index"] if r["last_nack"] else "ok"))
        if r["last_nack"]:
            sys.exit(1)
        if args.fps is not None:
            set_fps(cam, args.fps)
        do(OP_ON, wait=0.1)
        prev = cam.record()
        for _ in range(5):
            time.sleep(1)
            cur = cam.record()
            show(cur, prev)
            prev = cur

if __name__ == "__main__":
    main()
