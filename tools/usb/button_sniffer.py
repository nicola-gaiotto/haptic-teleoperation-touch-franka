#!/usr/bin/env python3
"""Find where the Touch reports its two stylus buttons in the USB state packet.

The driver reads only the six encoders (bytes 9..20 of the 0x0B report). This tool sends
zero motor current, reads the reports and prints every change of a byte that was constant
while nobody touched the buttons.

Usage (touch_raw_driver must NOT be running, it holds the USB device):
    python3 button_sniffer.py [--seconds 40] [--out buttons_raw.npy]

Procedure:
  1. Leave the stylus in the inkwell and do not touch it for the first 5 s (baseline).
  2. Then press and release button 1 (the dark one, nearer the gimbal) 3 times, slowly.
  3. Wait 3 s, then press and release button 2 three times.
The printed lines show which byte/bit follows each button. All reports are saved to --out.
"""
import argparse
import struct
import time

import numpy as np
import usb.core
import usb.util

VID, PID = 0x2988, 0x0304
EP_OUT, EP_IN = 0x02, 0x81
ZERO = 0x0800
FLAGS = 0x03
ENCODER_BYTES = range(9, 21)   # six int16 encoders/potentiometers, ignored here
BASELINE_S = 5.0


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--seconds', type=float, default=40.0)
    ap.add_argument('--out', default='buttons_raw.npy')
    args = ap.parse_args()

    dev = usb.core.find(idVendor=VID, idProduct=PID)
    if dev is None:
        raise SystemExit('Touch not found (cable, power supply, lsusb).')
    try:
        if dev.is_kernel_driver_active(0):
            dev.detach_kernel_driver(0)
    except (usb.core.USBError, NotImplementedError):
        pass
    usb.util.claim_interface(dev, 0)

    reports, times = [], []
    counter = 0
    t0 = time.monotonic()
    print('Baseline: do not touch the stylus for %.0f s ...' % BASELINE_S)
    candidates = None
    last = None
    try:
        while time.monotonic() - t0 < args.seconds:
            # Zero current on all motors: the Touch only reports while it is commanded.
            pkt = struct.pack('<BIHHHB', 0x0A, counter & 0xFFFFFFFF, ZERO, ZERO, ZERO, FLAGS)
            dev.write(EP_OUT, pkt, timeout=100)
            counter += 1
            try:
                data = bytes(dev.read(EP_IN, 64, timeout=20))
            except usb.core.USBTimeoutError:
                continue
            if not data or data[0] != 0x0B:
                continue
            t = time.monotonic() - t0
            reports.append(np.frombuffer(data.ljust(64, b'\0'), dtype=np.uint8).copy())
            times.append(t)

            if t < BASELINE_S:
                continue
            if candidates is None:
                base = np.array(reports)
                const = np.all(base == base[0], axis=0)
                candidates = [i for i in range(64) if const[i] and i not in ENCODER_BYTES]
                last = base[-1].copy()
                print('Constant bytes during baseline: %s' % candidates)
                print('Now press button 1 three times, wait 3 s, then button 2 three times.')
            cur = reports[-1]
            for i in candidates:
                if cur[i] != last[i]:
                    print('t=%6.2f s  byte %2d: 0x%02x -> 0x%02x  (changed bits 0x%02x)'
                          % (t, i, last[i], cur[i], last[i] ^ cur[i]))
            last = cur.copy()
            time.sleep(0.005)
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(20):
            try:
                dev.write(EP_OUT, struct.pack('<BIHHHB', 0x0A, counter & 0xFFFFFFFF,
                                              ZERO, ZERO, ZERO, FLAGS), timeout=100)
                counter += 1
            except usb.core.USBError:
                break
        usb.util.release_interface(dev, 0)

    np.save(args.out, np.column_stack([np.array(times), np.array(reports)]))
    print('Saved %d reports to %s' % (len(reports), args.out))


if __name__ == '__main__':
    main()
