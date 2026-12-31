#!/usr/bin/env python3
"""Make an RTL-SDR stop sending samples while it stays plugged in, as a wedged
dongle does, to test how Trunk Recorder handles a stalled source (Linux).

    utils/rtlsdr-wedge.py                      list the RTL-SDRs and their USB ports
    utils/rtlsdr-wedge.py PORT                 wedge the dongle at PORT (e.g. 1-5.4) once
    utils/rtlsdr-wedge.py PORT --for 30        wedge it again every --every seconds for 30 s
    utils/rtlsdr-wedge.py PORT --release       let it stream again

It holds the chip's bulk endpoint in reset (register USB_EPA_CTL = 0x1002), the request a
driver sends to stop the stream, sent beside the driver that has the dongle open. A driver
that opens the dongle again clears it; a real wedge often needs a USB reset.
"""
import argparse
import ctypes
import fcntl
import os
import sys
import time

SYSFS = "/sys/bus/usb/devices"
RTLSDR_IDS = {
    (0x0413, 0x6680), (0x0413, 0x6f0f), (0x0458, 0x707f), (0x0bda, 0x2832), (0x0bda, 0x2838),
    (0x0ccd, 0x00a9), (0x0ccd, 0x00b3), (0x0ccd, 0x00b4), (0x0ccd, 0x00b5), (0x0ccd, 0x00b7),
    (0x0ccd, 0x00b8), (0x0ccd, 0x00b9), (0x0ccd, 0x00c0), (0x0ccd, 0x00c6), (0x0ccd, 0x00d3),
    (0x0ccd, 0x00d7), (0x0ccd, 0x00e0), (0x1554, 0x5020), (0x15f4, 0x0131), (0x15f4, 0x0133),
    (0x185b, 0x0620), (0x185b, 0x0650), (0x185b, 0x0680), (0x1b80, 0xd393), (0x1b80, 0xd394),
    (0x1b80, 0xd395), (0x1b80, 0xd397), (0x1b80, 0xd398), (0x1b80, 0xd39d), (0x1b80, 0xd3a4),
    (0x1b80, 0xd3a8), (0x1b80, 0xd3af), (0x1b80, 0xd3b0), (0x1d19, 0x1101), (0x1d19, 0x1102),
    (0x1d19, 0x1103), (0x1d19, 0x1104), (0x1f4d, 0xa803), (0x1f4d, 0xb803), (0x1f4d, 0xc803),
    (0x1f4d, 0xd286), (0x1f4d, 0xd803),
}
USB_EPA_CTL = 0x2148
USB_BLOCK = 1


class CtrlTransfer(ctypes.Structure):
    _fields_ = [("bRequestType", ctypes.c_uint8), ("bRequest", ctypes.c_uint8), ("wValue", ctypes.c_uint16),
                ("wIndex", ctypes.c_uint16), ("wLength", ctypes.c_uint16), ("timeout", ctypes.c_uint32),
                ("data", ctypes.c_void_p)]


# _IOWR('U', 0, struct usbdevfs_ctrltransfer)
USBDEVFS_CONTROL = (3 << 30) | (ctypes.sizeof(CtrlTransfer) << 16) | (ord("U") << 8) | 0


def read(path, name):
    try:
        with open(os.path.join(path, name)) as fh:
            return fh.read().strip()
    except OSError:
        return ""


def dongles():
    for port in sorted(os.listdir(SYSFS)):
        path = os.path.join(SYSFS, port)
        vid, pid = read(path, "idVendor"), read(path, "idProduct")
        if vid and pid and (int(vid, 16), int(pid, 16)) in RTLSDR_IDS:
            yield port, f"{vid}:{pid}", read(path, "product"), read(path, "serial")


def write_epa(port, value):
    path = os.path.join(SYSFS, port)
    node = "/dev/bus/usb/%03d/%03d" % (int(read(path, "busnum")), int(read(path, "devnum")))
    data = (ctypes.c_uint8 * 2)(value >> 8, value & 0xff)
    req = CtrlTransfer(0x40, 0, USB_EPA_CTL, (USB_BLOCK << 8) | 0x10, 2, 1000, ctypes.cast(data, ctypes.c_void_p))
    fd = os.open(node, os.O_RDWR)
    try:
        fcntl.ioctl(fd, USBDEVFS_CONTROL, req)
    finally:
        os.close(fd)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("port", nargs="?", help="the dongle's USB port, e.g. 1-5.4 (run with none to list them)")
    ap.add_argument("--for", dest="seconds", type=float, default=0, help="keep it wedged this long")
    ap.add_argument("--every", type=float, default=0.5, help="seconds between wedges with --for")
    ap.add_argument("--release", action="store_true", help="let it stream again")
    args = ap.parse_args()

    if not args.port:
        for port, ids, product, serial in dongles():
            print(f"{port:12} {ids}  {product:16} serial {serial}")
        return 0
    if args.port not in {d[0] for d in dongles()}:
        print(f"{args.port}: no RTL-SDR there (run with no port to list them)", file=sys.stderr)
        return 1
    if args.release:
        write_epa(args.port, 0x0000)
        print(f"{args.port}: released")
        return 0
    end = time.monotonic() + args.seconds
    count = 0
    while True:
        try:
            write_epa(args.port, 0x1002)
            count += 1
        except OSError as e:
            print(f"{args.port}: {e}", file=sys.stderr)
        if time.monotonic() >= end:
            break
        time.sleep(args.every)
    print(f"{args.port}: wedged ({count} time(s))")
    return 0


if __name__ == "__main__":
    sys.exit(main())
