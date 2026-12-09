#
# This file is part of USB3-PIPE project.
#
# SPDX-License-Identifier: BSD-2-Clause

"""USB3 CDC-ACM text source (the `cdc_hello` example): prints a line with a counter on the serial
port, to check that data of the FPGA's choice reaches the host.

    self.usb3_acm   = USB3CDCACM(usb3_phy, sys_clk_freq)
    self.usb3_hello = USB3Hello(self.usb3_acm, sys_clk_freq)

The same module feeds a vendor Bulk IN endpoint in the `bulk_hello` example (bench/usb3_read.py).
On the host: `screen /dev/cu.usbmodemXXXX` (macOS) or `/dev/ttyACM0` (Linux). The CDC-ACM function
drops the bytes while no terminal is connected (DTR set), so the counter starts counting messages
sent to nobody: the first line seen is not count 0.
"""

from migen import *

from litex.gen import *

# USB3 Hello ---------------------------------------------------------------------------------------

class USB3Hello(LiteXModule):
    """Sends "<prefix><count in 8 hex digits>\\r\\n" on acm.sink (8-bit stream) every `period`
    seconds, ignores the bytes received from the host when acm has a `source`. To print your own
    data, replace `count` (32-bit) by a signal of the design: it is sampled when a line starts."""
    def __init__(self, acm, sys_clk_freq, period=0.5,
        prefix="Hello from the GW5AT-15 over USB 3: count=0x"):
        self.count = count = Signal(32) # Value printed (here: number of lines sent).

        # # #

        prefix_bytes = [ord(c) for c in prefix]
        n            = len(prefix_bytes)
        length       = n + 8 + 2 # Prefix, 8 hex digits, CR, LF.

        # Value sampled at the start of a line (stable while the line is sent).
        value = Signal(32)

        # Hex digits.
        digits = []
        for i in range(8):
            nibble = value[4*(7 - i):4*(8 - i)] # Most significant digit first.
            digit  = Signal(8, name=f"digit{i}")
            self.comb += If(nibble < 10,
                digit.eq(ord("0") + nibble)
            ).Else(
                digit.eq(ord("A") - 10 + nibble)
            )
            digits.append(digit)

        # Byte selection.
        index = Signal(max=length)
        data  = Signal(8)
        cases = {}
        for i, c in enumerate(prefix_bytes):
            cases[i] = data.eq(c)
        for i in range(8):
            cases[n + i] = data.eq(digits[i])
        cases[n + 8] = data.eq(ord("\r"))
        cases[n + 9] = data.eq(ord("\n"))
        self.comb += Case(index, cases)

        # Line sender.
        timer = Signal(max=int(sys_clk_freq*period) + 1, reset=int(sys_clk_freq*period))
        self.fsm = fsm = FSM(reset_state="WAIT")
        fsm.act("WAIT",
            If(timer == 0,
                NextValue(value, count),
                NextValue(index, 0),
                NextState("SEND")
            ).Else(
                NextValue(timer, timer - 1)
            )
        )
        fsm.act("SEND",
            acm.sink.valid.eq(1),
            acm.sink.data.eq(data),
            If(acm.sink.ready,
                If(index == (length - 1),
                    NextValue(count, count + 1),
                    NextValue(timer, int(sys_clk_freq*period)),
                    NextState("WAIT")
                ).Else(
                    NextValue(index, index + 1)
                )
            )
        )

        # Bytes from the host: ignored.
        if hasattr(acm, "source"):
            self.comb += acm.source.ready.eq(1)
