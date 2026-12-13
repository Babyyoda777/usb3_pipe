#!/usr/bin/env python3
#
# Generates imx585_init_rom.sv (I2C register writes for the IMX585) from the Linux driver source.
#
# The register tables come from will127534/imx585-v4l2-driver (imx585.c, GPL-2.0): the generated file
# is derived from that code, keep that in mind before redistributing it under another license.
#
#   gh api repos/will127534/imx585-v4l2-driver/contents/imx585.c -H "Accept: application/vnd.github.raw" > imx585.c
#   ./gen_imx585_rom.py imx585.c --rate-mbps 720 -o imx585_init_rom.sv
#
# The sequence reproduces what imx585_enable_streams() writes before the final "streaming" write
# (4 lanes, RAW10, 4K all-pixel with window crop, SDR, colour, internal sync leader) followed by
# the control defaults that the V4L2 control handler applies (exposure, gain, VMAX, HMAX, flips...).
# The two writes that start the stream (XMSTA, MODE_SELECT) are NOT in the ROM: the host starts it.

import argparse
import re
import sys

# Link rate (Mbps/lane) -> (DATARATE_SEL register value, index in the driver's HMAX tables).
LINK = {
    594:  (0x07, 0),
    720:  (0x06, 1),
    891:  (0x05, 2),
    1188: (0x04, 3),
    1440: (0x03, 4),
    1782: (0x02, 5),
}

# External clock (Hz) -> INCK_SEL value (imx585_inck_table).
INCK = {74250000: 0x00, 37125000: 0x01, 72000000: 0x02, 27000000: 0x03, 24000000: 0x04}

PIXEL_CLOCK = 74250000  # IMX585_PIXEL_RATE
VMAX        = 2250      # IMX585_VMAX_DEFAULT
EXPOSURE    = 1000      # IMX585_EXPOSURE_DEFAULT
BLKLEVEL    = 50        # IMX585_BLKLEVEL_DEFAULT


def strip_comments(text):
    text = re.sub(r"/\*.*?\*/", " ", text, flags=re.S)
    return re.sub(r"//[^\n]*", " ", text)


def parse_defines(text):
    """Object-like #defines (with backslash continuations)."""
    defines = {}
    text = re.sub(r"\\\n", " ", text)
    for m in re.finditer(r"^[ \t]*#define[ \t]+(\w+)[ \t]+([^\n]+)$", text, flags=re.M):
        defines[m.group(1)] = m.group(2).strip()
    return defines


def expand(text, defines):
    for _ in range(10):
        new = re.sub(r"\b\w+\b", lambda m: defines.get(m.group(0), m.group(0)), text)
        if new == text:
            break
        text = new
    return text


ENTRY = re.compile(r"\{\s*CCI_REG(8|16_LE|24_LE)\(\s*(0x[0-9a-fA-F]+)\s*\)\s*,\s*([^{}]+?)\s*\}")


def parse_table(text, defines, name):
    m = re.search(r"static const struct cci_reg_sequence %s\[\]\s*=\s*\{(.*?)\n\};" % name, text, flags=re.S)
    if not m:
        sys.exit("table %s not found" % name)
    body = expand(m.group(1), defines)
    out = []
    for e in ENTRY.finditer(body):
        width = {"8": 1, "16_LE": 2, "24_LE": 3}[e.group(1)]
        out.append((int(e.group(2), 16), int(e.group(3), 0), width))
    if not out:
        sys.exit("table %s is empty" % name)
    return out


def parse_hmax_table(text, name):
    m = re.search(r"static const u16 %s\[\]\s*=\s*\{(.*?)\};" % name, text, flags=re.S)
    if not m:
        sys.exit("table %s not found" % name)
    body = strip_comments(m.group(1))
    return [int(v) for v in re.findall(r"=\s*(\d+)\s*,", body)]


def flatten(seq):
    """(addr, value, width) -> byte writes (CCI *_LE: least significant byte at the lowest address)."""
    out = []
    for addr, value, width in seq:
        for i in range(width):
            out.append((addr + i, (value >> (8*i)) & 0xff))
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("driver",       help="imx585.c")
    p.add_argument("-o", "--out",  default="imx585_init_rom.sv")
    p.add_argument("--rate-mbps",  type=int, default=720, choices=sorted(LINK), help="MIPI lane rate (default 720: minimum for 4K30 RAW10 on 4 lanes).")
    p.add_argument("--inck-hz",    type=int, default=24000000, choices=sorted(INCK), help="Sensor module oscillator (the overlay assumes 24MHz).")
    p.add_argument("--exposure",   type=int, default=EXPOSURE, help="Exposure in lines.")
    p.add_argument("--gain",       type=int, default=0, help="Analog gain register (0.3dB steps).")
    args = p.parse_args()

    raw     = open(args.driver).read()
    defines = parse_defines(strip_comments(raw))
    text    = strip_comments(raw)

    datarate, idx = LINK[args.rate_mbps]
    hmax_table    = parse_hmax_table(text, "HMAX_table_4lane_4K_10bit")
    hmax          = hmax_table[idx]
    vmax          = VMAX
    shr           = (vmax - args.exposure) & ~1  # SHR is a multiple of 2.
    fps           = PIXEL_CLOCK / (hmax * vmax)

    common = parse_table(text, defines, "common_regs")
    mode   = parse_table(text, defines, "mode_4k_regs_10bit")
    normal = parse_table(text, defines, "common_normal_mode")

    seq  = []
    seq += common
    seq += [(0x3014, INCK[args.inck_hz], 1)]   # INCK_SEL
    seq += [(0x30dc, BLKLEVEL, 2)]             # BLKLEVEL
    seq += [(0x3015, datarate, 1)]             # DATARATE_SEL
    seq += [(0x3040, 0x03, 1)]                 # LANEMODE: 4 lanes
    seq += [(0x3019, 0x00, 1)]                 # BIN_MODE: colour
    seq += [(0x30ce, 0x00, 1), (0x30a6, 0x00, 1), (0x30a4, 0x0a, 1)]  # Internal sync leader (EXTMODE, XXS_DRV, XXS_OUTSEL).
    seq += mode
    seq += normal
    seq += [(0x3458, 0x00, 1)]                 # Digital clamp off.
    # Control defaults (imx585_set_ctrl): VMAX, HMAX, SHR, gain, flips, HCG (LCG), test pattern off.
    seq += [(0x3028, vmax, 3), (0x302c, hmax, 2), (0x3050, shr, 3), (0x306c, args.gain, 2)]
    seq += [(0x3020, 0x00, 1), (0x3021, 0x00, 1), (0x3030, 0x00, 1)]
    seq += [(0x30e0, 0x00, 1), (0x5300, 0x02, 1)]

    writes = flatten(seq)
    n      = len(writes)

    with open(args.out, "w") as f:
        f.write("// Generated by gen_imx585_rom.py from the IMX585 Linux driver tables (GPL-2.0), do not edit.\n")
        f.write("// 4 lanes, RAW10 3840x2160, %d Mbps/lane, INCK %.3f MHz, HMAX=%d VMAX=%d -> %.2f fps, SHR=%d, gain=%d.\n" % (
            args.rate_mbps, args.inck_hz/1e6, hmax, vmax, fps, shr, args.gain))
        f.write("// Each word is {register address[15:0], value[7:0]}; the outputs are registered (1 cycle).\n\n")
        f.write("module imx585_init_rom (\n")
        f.write("    input  logic        clk,\n")
        f.write("    input  logic [9:0]  idx,\n")
        f.write("    output logic [23:0] data,\n")
        f.write("    output logic        last   // data is the last word of the table.\n")
        f.write(");\n\n")
        f.write("    localparam int N = %d;\n\n" % n)
        f.write("    (* syn_romstyle = \"logic\" *) logic [23:0] rom;\n")
        f.write("    always_comb begin\n")
        f.write("        case (idx)\n")
        for i, (a, v) in enumerate(writes):
            f.write("            10'd%d: rom = 24'h%04x_%02x;\n" % (i, a, v))
        f.write("            default: rom = 24'h0;\n")
        f.write("        endcase\n")
        f.write("    end\n\n")
        f.write("    always_ff @(posedge clk) begin\n")
        f.write("        data <= rom;\n")
        f.write("        last <= (idx == 10'd%d);\n" % (n - 1))
        f.write("    end\n\n")
        f.write("endmodule\n")

    print("%s: %d register writes, %d Mbps/lane, HMAX=%d VMAX=%d -> %.2f fps, rx_clk_o %.3f MHz (16-bit mode)" % (
        args.out, n, args.rate_mbps, hmax, vmax, fps, args.rate_mbps/16))
    assert n < 1024, "ROM index is 10 bits"


if __name__ == "__main__":
    main()
