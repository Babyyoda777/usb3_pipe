#!/usr/bin/env python3

#
# This file is part of USB3-PIPE project.
#
# SPDX-License-Identifier: BSD-2-Clause

"""USB3-PIPE on the Kestrel-15 carrier (custom SoM, Gowin GW5AT-15 MG132, GTR12 Q0 lane 0).

Direct USB-C connection (HD3SS3220 SuperSpeed mux), GTR12 reference clock: 125MHz oscillator on
REFCLK0 (PCIe_CLK0 net of the carrier), QPLL0 (hardware-validated settings of the GW5AT-15, see
doc/manual/09_boards.md). Gen 1x1 (5Gbps) only: the GW5AT-15 has a single GTR12 quad.

Derived from bench/sipeed_tang_mega_138k_pro.py. Clocking (slow fabric): the PIPE and the SerDes
datapath run on the GTR12 TX clock at 125MHz, the LTSSM/Link Layer/Core/SoC in sys at 62.5MHz on
64-bit Link Layer words. The sys clock comes from an external differential oscillator (200MHz
LVDS) through a PLL: it must be accurate (the sys/TX clock domain crossing assumes the 2:1
frequency ratio), the internal oscillator (+/-5%) is not suitable.

No bridge by default (UARTBone/JTAGBone need pins: --no-uartbone is the default here), so the
examples that only need libusb run as is: `loopback` with bench/usb3_bulk.py.

Own logic (SystemVerilog or Verilog): ./bench/kestrel_15.py --build --example bulk_user
--user-rtl examples/rtl/user_logic.sv connects the module `user_logic` (--user-top) to the Bulk IN
and Bulk OUT endpoint streams, see that file for the ports (DW parameter, valid/ready streams, sys
clock domain).

Camera bring-up (IMX585 on a 4-lane MIPI CSI-2 connector, Gowin hard D-PHY receiver, status and
commands over the Bulk endpoints): examples/rtl/imx585/, host tool bench/usb3_camera.py:
./bench/kestrel_15.py --build --example bulk_user --camera --cam-scl <ball> --cam-sda <ball>
--cam-dphy <ck_p,ck_n,d0_p,d0_n,d1_p,d1_n,d2_p,d2_n,d3_p,d3_n>. The balls are not guessed: the I2C
pair comes from the carrier schematic, the D-PHY pads are the dedicated MIPI pins of the device
(GW5AT-15 pin list) wired to the camera connector by the SoM.

Build: ./bench/kestrel_15.py --build [--example <name>]. Shared options: bench/usb3_soc.py.
The bitstream (.fs) is loaded with openFPGALoader (--load is not usable: it expects a .bit).

Check before the first build, the values marked EDIT below:
- the Gowin device name/part number (copy them from the .gprj of a working GUI project),
- the liteiclink `gtr12_primitives` and GW5APLL device name handling for the GW5AT-15,
- the pins (clock, LEDs).
"""

import os
import argparse

import common # Repository root on the path.

from migen import *

from litex.gen import *

from litex.build.generic_platform import Pins, Subsignal, IOStandard, Misc
from litex.build.gowin.platform   import GowinPlatform

from litex.soc.cores.clock.gowin_gw5a import GW5APLL

from usb3_pipe import GW5USB3SerDes

from usb3_soc import USB3BaseSoC, add_usb3_device, usb3_analyzer
from usb3_soc import usb3_soc_args, usb3_soc_argdict, usb3_soc_build

# Platform -----------------------------------------------------------------------------------------

# EDIT: copy both values from the <Device .../> line of the .gprj of a working GUI project.
GW5AT15_DEVICE     = "GW5AT-LV15MG132C1/I0" # Part number (pn of the .gprj).
GW5AT15_DEVICENAME = "GW5AT-15B"            # Device name/version (name of the .gprj).

CLK_FREQ = 200e6

_io = [
    # 200MHz differential oscillator (LVDS, 3.3V supply) on the IOL_CLK0 pair (dedicated SSPI pins:
    # "Use SSPI as regular IO" is enabled below). EDIT if the SoM routes it elsewhere.
    ("clk200", 0,
        Subsignal("p", Pins("H3")),
        Subsignal("n", Pins("H2")),
        IOStandard("LVDS25"),
        Misc("PULL_MODE=NONE"),
    ),

    # Leds (active high, pin -> 1k -> LED -> GND). Bank 1: VCCIO1 must be 3.3V (CN3 shunt).
    ("led", 0, Pins("M8"),  IOStandard("LVCMOS33"), Misc("DRIVE=8")), # IO_11A, red LED1.
    ("led", 1, Pins("J12"), IOStandard("LVCMOS33"), Misc("DRIVE=8")), # IO_31A, white LED2.
]

# Camera bring-up (IMX585) -------------------------------------------------------------------------

CAMERA_DIR   = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "examples", "rtl", "imx585")
CAMERA_FILES = ["camera_top.sv", "camera_core.sv", "imx585_ctrl.sv", "i2c_master.sv",
    "imx585_init_rom.sv", "dphy_lane_ctl.sv", "csi2_probe.sv", "csi2_stream.sv", "async_fifo.sv",
    "cdc_snapshot.sv", "mdrp_controller.v"]
CAMERA_DPHY_PADS = ["ck_p", "ck_n", "d0_p", "d0_n", "d1_p", "d1_n", "d2_p", "d2_n", "d3_p", "d3_n"]

def camera_io(scl, sda, dphy):
    """IO of the camera connector: I2C (external 2.2k pull-ups to 3.3V) and the hard D-PHY pads."""
    assert len(dphy) == len(CAMERA_DPHY_PADS), \
        f"--cam-dphy needs {len(CAMERA_DPHY_PADS)} balls: {','.join(CAMERA_DPHY_PADS)}."
    return [
        ("cam_i2c", 0,
            Subsignal("scl", Pins(scl)),
            Subsignal("sda", Pins(sda)),
            IOStandard("LVCMOS33"),
            Misc("PULL_MODE=NONE"),
            Misc("DRIVE=8"),
        ),
        ("cam_dphy", 0,
            *[Subsignal(name, Pins(ball)) for name, ball in zip(CAMERA_DPHY_PADS, dphy)],
        ),
    ]

class Platform(GowinPlatform):
    default_clk_name   = "clk200"
    default_clk_period = 1e9/CLK_FREQ

    def __init__(self, toolchain="gowin"):
        GowinPlatform.__init__(self, GW5AT15_DEVICE, _io, [], toolchain=toolchain,
            devicename=GW5AT15_DEVICENAME)
        # Dual-purpose pins used as regular IO (the oscillator is on SSPI pins, the PMOD on MSPI).
        # EDIT if the Gowin options have another name in your LiteX version.
        self.toolchain.options["use_sspi_as_gpio"] = 1
        self.toolchain.options["use_mspi_as_gpio"] = 1
        self.extra_sdc = []

    def build(self, *args, **kwargs):
        # Raw SDC lines (clocks on pins inside black boxes) appended to the generated .sdc.
        if self.extra_sdc:
            build_timing_constraints = self.toolchain.build_timing_constraints
            def build_with_extra_sdc(vns):
                result = build_timing_constraints(vns)
                with open(f"{self.toolchain._build_name}.sdc", "a") as f:
                    f.write("\n" + "\n".join(self.extra_sdc) + "\n")
                return result
            self.toolchain.build_timing_constraints = build_with_extra_sdc
        return GowinPlatform.build(self, *args, **kwargs)

# CRG ----------------------------------------------------------------------------------------------

class _CRG(LiteXModule):
    def __init__(self, platform, sys_clk_freq):
        self.rst    = Signal()
        self.cd_sys = ClockDomain()
        self.cd_por = ClockDomain()

        # # #

        # Differential oscillator input.
        clk_pads = platform.request("clk200")
        clk200   = Signal()
        self.specials += Instance("TLVDS_IBUF", i_I=clk_pads.p, i_IB=clk_pads.n, o_O=clk200)
        self.clk200 = clk200
        platform.add_period_constraint(clk_pads.p, 1e9/CLK_FREQ)

        # Power on reset (the GW5A PLLs need a long reset after power-up).
        por_count = Signal(16, reset=2**16-1)
        por_done  = Signal()
        self.comb += [
            self.cd_por.clk.eq(clk200),
            por_done.eq(por_count == 0),
        ]
        self.sync.por += If(~por_done, por_count.eq(por_count - 1))

        # PLL.
        self.pll = pll = GW5APLL(devicename=platform.devicename, device=platform.device, name="pll")
        pll.vco_freq_range = (700e6, 1400e6) # GW5AT-15 PLL VCO range (DS981), EDIT if rejected.
        self.comb += pll.reset.eq(~por_done | self.rst)
        pll.register_clkin(clk200, CLK_FREQ)
        # The generated clock constraint needs a source that has a clock: the buffered net
        # (crg_clk200) has none, the oscillator pad (create_clock on clk200_p) has.
        pll.clkin_source = clk_pads.p
        pll.create_clkout(self.cd_sys, sys_clk_freq)
        pll.add_generated_clock_constraints(platform) # Named PLL clocks (false paths).

# SoC ----------------------------------------------------------------------------------------------

class USB3SoC(USB3BaseSoC):
    def __init__(self, platform, sys_clk_freq=62.5e6, rx_idle_source="~astat5", with_upar=True,
        with_gtr12_debug=False, with_trace=False, with_analyzer=False, analyzer_group="link",
        analyzer_csv="analyzer.csv", usb3_kwargs={}, user_rtl=None, user_top="user_logic",
        camera=False, cam_fifo_aw=9, **kwargs):
        # USB3 PIPE/SerDes at 125MHz (Gen 1 32-bit words); with a lower sys_clk_freq, the PIPE runs
        # on the GTR12 TX fabric clock ("tx" clock domain: frequency-locked to the transmitted
        # words, no TX CDC FIFO underflow) and the LTSSM/Core/SoC in sys with 64-bit Link Layer
        # words (the Core doesn't reach 125MHz on the GW5A fabric).
        usb3_clk_freq = 125e6
        phy_cd        = None if sys_clk_freq == usb3_clk_freq else "tx"

        # CRG --------------------------------------------------------------------------------------
        self.crg = _CRG(platform, sys_clk_freq)

        # USB3BaseSoC ------------------------------------------------------------------------------
        USB3BaseSoC.__init__(self, platform, sys_clk_freq, **kwargs)

        # USB3 SerDes (GW5AT-15: Q0 lane 0, 125MHz REFCLK0, QPLL0 selected from the device name) ---
        usb3_serdes = GW5USB3SerDes(platform,
            sys_clk        = self.crg.cd_sys.clk,
            sys_clk_freq   = usb3_clk_freq,
            lane           = 0,
            rx_idle_source = rx_idle_source,
            with_upar      = with_upar,
            upar_clk       = self.crg.cd_sys.clk, # Quad AHB/UPAR clock running from the start.
            xcvr_cd        = "sys" if phy_cd is None else "gtr12",
            tx_cdc         = phy_cd != "tx", # SerDes logic on the GTR12 TX clock: no TX CDC.
            refclk         = "125M",
            xcvr_clk_freq  = sys_clk_freq if phy_cd is not None else None, # gtr12 = sys.
            gen2_capable   = False)
        if phy_cd is not None:
            # GTR12 control logic on sys (free-running), SerDes datapath on the GTR12 TX clock.
            self.cd_gtr12 = ClockDomain()
            self.comb += [
                self.cd_gtr12.clk.eq(self.crg.cd_sys.clk),
                self.cd_gtr12.rst.eq(self.crg.cd_sys.rst),
            ]
            usb3_serdes = ClockDomainsRenamer({"sys": phy_cd})(usb3_serdes)
            # Link Layer words: pairs (64-bit).
            link_words  = max(usb3_kwargs.get("link_words", 1), 2)
            usb3_kwargs = dict(usb3_kwargs,
                phy_cd       = phy_cd,
                phy_clk_freq = usb3_clk_freq,
                link_words   = link_words,
                with_profile = False,
                with_trace   = with_gtr12_debug or with_trace)

        # USB3 (PHY, Debug, Core, Leds) ------------------------------------------------------------
        add_usb3_device(self, usb3_serdes,
            leds          = [platform.request("led", i) for i in range(2)],
            leds_inverted = False,
            **usb3_kwargs)

        # GTR12 bring-up: lane status, SerDes registers access (UPAR).
        gtr12 = usb3_serdes.gtr12
        gtr12.add_status_csr()
        if with_upar and ((phy_cd is None) or with_gtr12_debug):
            gtr12.upar.add_csr()

        # User logic (Verilog/SystemVerilog) on the Bulk endpoints ---------------------------------
        if user_rtl is not None:
            assert hasattr(self, "usb3_core") and len(self.usb3_core.endpoints) == 2, \
                "--user-rtl requires a vendor Bulk example (--example bulk_user)."
            tx = self.usb3_core.endpoints[0].sink   # To the host (Bulk IN).
            rx = self.usb3_core.endpoints[1].source # From the host (Bulk OUT).
            platform.add_source(os.path.abspath(user_rtl))
            self.specials += Instance(user_top,
                p_DW         = len(tx.data),
                i_clk        = ClockSignal("sys"),
                i_rst        = ResetSignal("sys"),
                i_usb_ready  = self.usb3_phy.ready,
                i_usb_u0     = self.usb3_phy.u0,
                o_tx_valid   = tx.valid,
                i_tx_ready   = tx.ready,
                o_tx_data    = tx.data,
                o_tx_be      = tx.be,
                o_tx_last    = tx.last,
                i_rx_valid   = rx.valid,
                o_rx_ready   = rx.ready,
                i_rx_data    = rx.data,
                i_rx_be      = rx.be,
                i_rx_last    = rx.last,
            )

        # IMX585 / MIPI D-PHY bring-up logic on the Bulk endpoints (examples/rtl/imx585) -----------
        if camera:
            assert user_rtl is None, "--camera replaces --user-rtl."
            assert hasattr(self, "usb3_core") and len(self.usb3_core.endpoints) == 2, \
                "--camera requires a vendor Bulk example (--example bulk_user)."
            tx = self.usb3_core.endpoints[0].sink   # To the host (Bulk IN).
            rx = self.usb3_core.endpoints[1].source # From the host (Bulk OUT).
            assert len(tx.data) == 64, "camera_core needs 64-bit Bulk streams."
            for f in CAMERA_FILES:
                platform.add_source(os.path.join(CAMERA_DIR, f))
            i2c   = platform.request("cam_i2c")
            dphy  = platform.request("cam_dphy")
            # The D-PHY byte clock comes out of the hard block (RX_CLK_O, up to 93.75MHz): Gowin
            # names it camera_top/rx_clk but only creates it after the SDC is read, so it is
            # defined here (100MHz) on the same pin. It is asynchronous to sys and to the 200MHz
            # oscillator clock (lane control): the camera logic crosses only through the
            # toggle/acknowledge snapshots (cdc_snapshot.sv) and 2-flop synchronizers, which the
            # timing report would otherwise count as ordinary paths (20 setup, 432 hold violations).
            platform.extra_sdc += [
                "create_clock -name dphy_rx_clk -period 10.0 [get_pins {camera_top/mipi_dphy_inst/RX_CLK_O}]",
            ] + [
                f"set_false_path -from [get_clocks {{{a}}}] -to [get_clocks {{{b}}}]"
                for a in ("dphy_rx_clk", "sys_clk", "clk200_p")
                for b in ("dphy_rx_clk", "sys_clk", "clk200_p") if a != b
            ]
            self.specials += Instance("camera_top",
                p_DW         = len(tx.data),
                p_CLK_HZ     = int(sys_clk_freq),
                p_FIFO_AW    = cam_fifo_aw,
                i_clk        = ClockSignal("sys"),
                i_rst        = ResetSignal("sys"),
                i_clk_fast   = self.crg.clk200,
                i_usb_ready  = self.usb3_phy.ready,
                i_usb_u0     = self.usb3_phy.u0,
                o_tx_valid   = tx.valid,
                i_tx_ready   = tx.ready,
                o_tx_data    = tx.data,
                o_tx_be      = tx.be,
                o_tx_last    = tx.last,
                i_rx_valid   = rx.valid,
                o_rx_ready   = rx.ready,
                i_rx_data    = rx.data,
                i_rx_be      = rx.be,
                i_rx_last    = rx.last,
                io_i2c_scl   = i2c.scl,
                io_i2c_sda   = i2c.sda,
                io_ck_p      = dphy.ck_p, io_ck_n = dphy.ck_n,
                io_d0_p      = dphy.d0_p, io_d0_n = dphy.d0_n,
                io_d1_p      = dphy.d1_p, io_d1_n = dphy.d1_n,
                io_d2_p      = dphy.d2_p, io_d2_n = dphy.d2_n,
                io_d3_p      = dphy.d3_p, io_d3_n = dphy.d3_n,
            )

        # Analyzer ---------------------------------------------------------------------------------
        if with_analyzer:
            self.analyzer = usb3_analyzer(self, analyzer_group, analyzer_csv)

# Build --------------------------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(
        description="USB3-PIPE on the Kestrel-15 carrier (Gowin GW5AT-15 GTR12).")
    parser.add_argument("--sys-clk-freq",   default=62.5e6, type=float, help="System clock frequency (125MHz: PHY/Core/SoC in sys).")
    parser.add_argument("--rx-idle-source", default="~astat5", help="RX Electrical Idle indicator (~astat5, elecidle, [~]astat<n>).")
    parser.add_argument("--with-gtr12-debug", action="store_true", help="GTR12/PIPE bring-up debug (UPAR CSRs).")
    parser.add_argument("--user-rtl",       default=None, help="Verilog/SystemVerilog file with your logic (--example bulk_user), see examples/rtl/user_logic.sv.")
    parser.add_argument("--user-top",       default="user_logic", help="Module name of the user logic (default: user_logic).")
    parser.add_argument("--camera",         action="store_true", help="IMX585 / hard MIPI D-PHY bring-up logic (--example bulk_user), see examples/rtl/imx585/ and bench/usb3_camera.py.")
    parser.add_argument("--cam-scl",        default=None, help="Ball of the camera I2C SCL (--camera).")
    parser.add_argument("--cam-sda",        default=None, help="Ball of the camera I2C SDA (--camera).")
    parser.add_argument("--cam-dphy",       default=None, help="Comma separated balls of the D-PHY pads in the order ck_p,ck_n,d0_p,d0_n,d1_p,d1_n,d2_p,d2_n,d3_p,d3_n (--camera).")
    parser.add_argument("--cam-fifo-aw",    default=9, type=int, help="Camera image FIFO depth, log2 of the words of 72 bits (9: 4KB in 2 block RAMs; a 4K RAW10 line is 4806 bytes, 10 holds one) (--camera).")
    parser.add_argument("--place-option",   default=2, type=int, help="Gowin place algorithm.", choices=[0, 1, 2, 3, 4])
    parser.add_argument("--route-option",   default=1, type=int, help="Gowin route algorithm.", choices=[0, 1, 2])
    usb3_soc_args(parser, output_dir="build/kestrel_15")
    # No bridge pins on this target (see the header): UARTBone/JTAGBone off unless asked.
    parser.set_defaults(no_uartbone=True, with_jtagbone=False)
    args = parser.parse_args()

    platform = Platform(toolchain="gowin")
    if args.camera:
        if None in (args.cam_scl, args.cam_sda, args.cam_dphy):
            parser.error("--camera needs --cam-scl, --cam-sda and --cam-dphy.")
        platform.add_extension(camera_io(args.cam_scl, args.cam_sda, args.cam_dphy.split(",")))
        # The camera I2C pair can sit on dual-purpose configuration pins (CPU/SSPI group): release
        # them as regular IO (PR2017 "dedicated pin" otherwise). EDIT if the option has another name.
        platform.toolchain.options["use_cpu_as_gpio"] = 1
    platform.toolchain.options["place_option"]        = args.place_option
    platform.toolchain.options["route_option"]        = args.route_option
    platform.toolchain.options["replicate_resources"] = 1
    # GowinSynthesis parses every file as Verilog-2001 unless told otherwise: SystemVerilog user
    # files (logic, always_ff...) need the SystemVerilog standard (applies to all the sources).
    if args.camera or (args.user_rtl is not None and args.user_rtl.lower().endswith((".sv", ".svh"))):
        platform.toolchain.options["verilog_std"] = "sysv2017"
    soc = USB3SoC(platform,
        sys_clk_freq     = args.sys_clk_freq,
        rx_idle_source   = args.rx_idle_source,
        with_gtr12_debug = args.with_gtr12_debug,
        user_rtl         = args.user_rtl,
        user_top         = args.user_top,
        camera           = args.camera,
        cam_fifo_aw      = args.cam_fifo_aw,
        **usb3_soc_argdict(args))
    usb3_soc_build(parser, args, soc)

if __name__ == "__main__":
    main()
