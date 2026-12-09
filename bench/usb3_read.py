#!/usr/bin/env python3

#
# This file is part of USB3-PIPE project.
#
# SPDX-License-Identifier: BSD-2-Clause

"""Prints the text sent by the device on its Bulk IN endpoint (examples: bulk_hello), through
libusb (pyusb). Each Bulk IN packet is one line.

  ./bench/kestrel_15.py --build --example bulk_hello
  ./bench/usb3_read.py                 # Ctrl-C to stop.
"""

import sys
import argparse

import usb.core

import usb3_bulk as b

def main():
    parser = argparse.ArgumentParser(description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--timeout", default=2000, type=int, help="Read timeout (ms).")
    args = parser.parse_args()

    dev = b.open_device()
    b.info(dev)
    try:
        while True:
            try:
                data = bytes(dev.read(b.EP_IN, b.MAX_SIZE, timeout=args.timeout))
            except usb.core.USBTimeoutError:
                continue
            sys.stdout.write(data.decode("ascii", errors="replace"))
            sys.stdout.flush()
    except KeyboardInterrupt:
        pass

if __name__ == "__main__":
    main()
