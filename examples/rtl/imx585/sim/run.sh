#!/bin/sh
# Runs the simulations of the IMX585 / Gowin MIPI D-PHY bring-up logic with Verilator (5.x, --binary).
#
#   ./sim/run.sh            all testbenches
#   ./sim/run.sh mdrp       one of: i2c lane probe mdrp fifo stream core
#
# Run it from examples/rtl/imx585 (the paths are relative to it). `lint` runs verilator --lint-only -Wall.

set -e
cd "$(dirname "$0")/.."

OUT=${OUT:-/tmp/imx585_sim}
mkdir -p "$OUT"
VFLAGS="--binary --timing --timescale 1ns/1ps -Wno-fatal -Wno-INITIALDLY -Wno-DECLFILENAME -Wno-UNUSEDSIGNAL -Wno-UNUSEDPARAM -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC"

run() {  # top files...
    top=$1; shift
    rm -rf "$OUT/$top"
    verilator $VFLAGS --top-module "$top" --Mdir "$OUT/$top" "$@" > "$OUT/$top.log" 2>&1 \
        || { tail -30 "$OUT/$top.log"; exit 1; }
    "$OUT/$top/V$top" | grep -E "PASS|FAIL" || { echo "FAIL: $top printed no result"; exit 1; }
}

I2C="imx585_ctrl.sv i2c_master.sv imx585_init_rom.sv sim/imx585_model.sv"
what=${1:-all}

case "$what" in
    lint)
        verilator --lint-only -Wall -Wno-DECLFILENAME --top-module camera_core camera_core.sv $I2C \
            dphy_lane_ctl.sv csi2_probe.sv csi2_stream.sv async_fifo.sv cdc_snapshot.sv mdrp_controller.v
        exit 0;;
esac

[ "$what" = all -o "$what" = i2c   ] && run tb_imx585_ctrl   sim/tb_imx585_ctrl.sv $I2C
[ "$what" = all -o "$what" = lane  ] && run tb_dphy_lane_ctl sim/tb_dphy_lane_ctl.sv dphy_lane_ctl.sv
[ "$what" = all -o "$what" = probe ] && run tb_csi2_probe    sim/tb_csi2_probe.sv csi2_probe.sv cdc_snapshot.sv
[ "$what" = all -o "$what" = mdrp  ] && run tb_mdrp          sim/tb_mdrp.sv mdrp_controller.v
[ "$what" = all -o "$what" = fifo  ] && run tb_async_fifo       sim/tb_async_fifo.sv async_fifo.sv
[ "$what" = all -o "$what" = fifo  ] && run tb_async_fifo_flush sim/tb_async_fifo_flush.sv async_fifo.sv
[ "$what" = all -o "$what" = stream ] && run tb_csi2_stream     sim/tb_csi2_stream.sv csi2_stream.sv async_fifo.sv
[ "$what" = all -o "$what" = core  ] && run tb_camera_core   sim/tb_camera_core.sv camera_core.sv $I2C \
    dphy_lane_ctl.sv csi2_probe.sv csi2_stream.sv async_fifo.sv cdc_snapshot.sv mdrp_controller.v
exit 0
