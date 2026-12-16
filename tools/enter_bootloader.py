#!/usr/bin/env python3
"""Reboot an 8BitDo SN30 Pro (V2.07 application) into its USB bootloader (2DC8:5750) with a HID report.

Usage: enter_bootloader.py [HIDRAW_PATH] [--mode auto|dinput|ds4|switch] [--wait SECONDS] [--dry-run]
The packets are the "jump boot" commands of the official 8BitDo updater (Hid.DinputHid, Hid.DS4, Hid.Switch).
The firmware handles them in the vendor command handler: byte 1 = 0x50 sets event bit 31, then FUN_080096bc
writes 0x5a5aa5a5 to 0x20004ff0 and resets. XInput mode has no HID interface; switch to another mode first.
Needs write access to the hidraw node (sudo).
"""

import argparse
import fcntl
import os
import re
import struct
import sys
import time
from pathlib import Path

VENDOR = 0x2DC8
BOOTLOADER_PRODUCT = 0x5750
HIDIOCGRDESCSIZE = 0x80044801
HIDIOCGRDESC = 0x90044802

PACKETS = {
    "dinput": bytes([0x05, 0x00, 0x50, 0x01, 0x00, 0x00, 0x00, 0x00]),
    "ds4": bytes([0x05, 0x66, 0xAA, 0x00, 0x50, 0x01, 0x00, 0x00]),
    "switch": bytes([0x01, 0x66, 0xAA, 0x00, 0x50, 0x01, 0x00, 0x00]),
}


def hid_ids(node: Path) -> tuple[int, int] | None:
    uevent = Path("/sys/class/hidraw") / node.name / "device" / "uevent"
    try:
        text = uevent.read_text()
    except OSError:
        return None
    match = re.search(r"HID_ID=[0-9A-Fa-f]+:([0-9A-Fa-f]+):([0-9A-Fa-f]+)", text)
    if match is None:
        return None
    return int(match.group(1), 16), int(match.group(2), 16)


def find_nodes() -> list[Path]:
    nodes = []
    for node in sorted(Path("/dev").glob("hidraw*")):
        ids = hid_ids(node)
        if ids is not None and ids[0] == VENDOR:
            nodes.append(node)
    return nodes


def read_descriptor(fd: int) -> bytes:
    size_buffer = bytearray(4)
    fcntl.ioctl(fd, HIDIOCGRDESCSIZE, size_buffer, True)
    size = struct.unpack("<i", size_buffer)[0]
    buffer = bytearray(struct.pack("<I", size) + bytes(4096))
    fcntl.ioctl(fd, HIDIOCGRDESC, buffer, True)
    return bytes(buffer[4 : 4 + size])


def detect_mode(descriptor: bytes) -> str | None:
    if b"\x85\x30" in descriptor:
        return "switch"
    if descriptor.startswith(bytes.fromhex("05010905a1018503")):
        return "dinput"
    if b"\x85\x05" in descriptor and b"\x85\x02" in descriptor:
        return "ds4"
    return None


def bootloader_present() -> bool:
    for path in Path("/sys/bus/usb/devices").glob("*/idVendor"):
        try:
            vendor = int(path.read_text(), 16)
            product = int((path.parent / "idProduct").read_text(), 16)
        except (OSError, ValueError):
            continue
        if vendor == VENDOR and product == BOOTLOADER_PRODUCT:
            return True
    return False


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("hidraw", nargs="?", type=Path)
    parser.add_argument("--mode", choices=("auto", *PACKETS), default="auto")
    parser.add_argument("--wait", type=float, default=8.0)
    parser.add_argument("--dry-run", action="store_true", help="print the packet and stop")
    arguments = parser.parse_args()

    if arguments.hidraw is not None:
        nodes = [arguments.hidraw]
    else:
        nodes = find_nodes()
    if not nodes:
        sys.stderr.write("no 8BitDo hidraw node found (is the controller plugged in and in D-input, macOS or Switch mode?)\n")
        return 1

    for node in nodes:
        try:
            fd = os.open(node, os.O_RDWR)
        except OSError as error:
            sys.stderr.write(f"{node}: {error}\n")
            continue
        try:
            mode = arguments.mode
            if mode == "auto":
                detected = detect_mode(read_descriptor(fd))
                if detected is None:
                    sys.stderr.write(f"{node}: unknown report descriptor, use --mode\n")
                    continue
                mode = detected
            packet = PACKETS[mode]
            sys.stdout.write(f"{node}: mode {mode}, packet {packet.hex(' ')}\n")
            if arguments.dry_run:
                return 0
            written = os.write(fd, packet)
            sys.stdout.write(f"wrote {written} bytes\n")
        except OSError as error:
            sys.stderr.write(f"{node}: {error}\n")
            continue
        finally:
            os.close(fd)
        deadline = time.monotonic() + arguments.wait
        while time.monotonic() < deadline:
            if bootloader_present():
                sys.stdout.write("bootloader is up (2dc8:5750)\n")
                return 0
            time.sleep(0.2)
        sys.stderr.write("no bootloader device within the wait time; the command may not apply in this mode\n")
        return 2
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
