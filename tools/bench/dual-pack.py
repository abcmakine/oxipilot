# SPDX-License-Identifier: BSD-3-Clause
#
# Bench packer for a two-core MCU behind the ArduPilot bootloader (ADR-0031
# P8, the Cube Orange+): the second image goes into the same upload as the
# first, at its own flash address, the gap filled with 0xFF. The CRC is the
# one the bootloader computes (reflected 0xEDB88320, init 0, no final xor,
# over the whole application area padded with 0xFF).
#
#     python tools/bench/dual-pack.py LOAD.image.bin M4.bin [--app 0x08020000]
#         [--at 0x08100000] [--app-len 1966080]
#
# LOAD.image.bin (from cube-pack.pl) is extended in place; its .crc file
# beside it is rewritten. Stand-in until fwstamp packs both images.
import argparse

ap = argparse.ArgumentParser()
ap.add_argument('image')
ap.add_argument('second')
ap.add_argument('--app', type=lambda s: int(s, 0), default=0x08020000)
ap.add_argument('--at', type=lambda s: int(s, 0), default=0x08100000)
ap.add_argument('--app-len', type=int, default=1966080)
a = ap.parse_args()

first = open(a.image, 'rb').read()
second = open(a.second, 'rb').read()
off = a.at - a.app
if len(first) > off:
    raise SystemExit(f'dual-pack: the first image ({len(first)} B) reaches past {a.at:#x}')
img = first + b'\xff' * (off - len(first)) + second
img += b'\xff' * (-len(img) % 4)
if len(img) > a.app_len:
    raise SystemExit(f'dual-pack: {len(img)} B do not fit the {a.app_len} B application area')

table = []
for i in range(256):
    c = i
    for _ in range(8):
        c = (0xEDB88320 ^ (c >> 1)) if c & 1 else c >> 1
    table.append(c)
crc = 0
for x in img:
    crc = table[(crc ^ x) & 0xFF] ^ (crc >> 8)
for _ in range(a.app_len - len(img)):
    crc = table[(crc ^ 0xFF) & 0xFF] ^ (crc >> 8)

open(a.image, 'wb').write(img)
open(a.image.replace('.image.bin', '.crc'), 'w').write(str(crc))
print(f'{a.image}: {len(img)} B (first {len(first)} B, second {len(second)} B at {a.at:#x}), crc {crc:#010x}')
