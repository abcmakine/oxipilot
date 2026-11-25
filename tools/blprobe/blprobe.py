# SPDX-License-Identifier: BSD-3-Clause
"""Read-only identify of a PX4/ArduPilot-style USB bootloader (ADR-0033 BC7e).

Usage: python blprobe.py COMn   (needs pyserial)

Start it, then plug the board in: within the bootloader's wait after
power-up it sends GET_SYNC until the bootloader answers, then GET_DEVICE
for the protocol revision, board id, board revision and application flash
size, and GET_CHIP / GET_CHIP_DES on revision 5 and later. It sends no
erase, program, CRC or BOOT command, so it writes nothing to the board.

Once it has answered, the bootloader stays in its command loop: unplug
and plug the board in again to let it start its firmware.

Protocol facts (behaviour only): a command byte, its argument, EOC 0x20;
replies end with INSYNC 0x12 then OK 0x10 (FAILED 0x11, INVALID 0x13).
"""

import struct
import sys
import time

import serial  # pyserial

GET_SYNC, GET_DEVICE, GET_CHIP, GET_CHIP_DES = 0x21, 0x22, 0x2C, 0x2E
EOC, INSYNC, OK = 0x20, 0x12, 0x10
INFO = {1: "bootloader revision", 2: "board id", 3: "board revision", 4: "flash for the application, bytes"}


def sync(port):
    reply = port.read(2)
    if len(reply) != 2 or reply[0] != INSYNC or reply[1] != OK:
        raise IOError(f"no INSYNC/OK: {reply.hex()}")


def word(port, cmd, arg=b""):
    port.write(bytes([cmd]) + arg + bytes([EOC]))
    data = port.read(4)
    if len(data) != 4:
        raise IOError(f"short reply to {cmd:#04x}")
    sync(port)
    return struct.unpack("<I", data)[0]


def open_when_present(name, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        try:
            return serial.Serial(name, 115200, timeout=0.5)
        except serial.SerialException:
            time.sleep(0.05)
    raise SystemExit(f"{name}: did not appear within {seconds} s (plug the board in)")


def main():
    if len(sys.argv) != 2:
        raise SystemExit(__doc__)
    port = open_when_present(sys.argv[1], 60)
    end = time.monotonic() + 6
    while True:
        port.reset_input_buffer()
        port.write(bytes([GET_SYNC, EOC]))
        try:
            sync(port)
            break
        except IOError:
            if time.monotonic() > end:
                raise SystemExit("no bootloader answer (the firmware may already run: unplug, start this, plug in)")
    values = {k: word(port, GET_DEVICE, bytes([k])) for k in INFO}
    for k, name in INFO.items():
        print(f"{name}: {values[k]} ({values[k]:#x})")
    if values[1] >= 5:
        print(f"chip id: {word(port, GET_CHIP):#010x}")
        port.write(bytes([GET_CHIP_DES, EOC]))
        n = struct.unpack("<I", port.read(4))[0]
        text = port.read(n)
        sync(port)
        print(f"chip: {text.decode('latin-1')}")
    port.close()


if __name__ == "__main__":
    main()
