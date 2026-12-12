#!/usr/bin/env python3
"""Make a full-flash UF2 (MCUboot + signed app) for the XIAO's UF2 bootloader.

    make_uf2.py out.uf2 mcuboot.hex app.signed.hex

Also writes 0xFF over the last sector of slot 0, where MCUboot keeps its
update state, so a USB flash always starts from a clean state. (Slot 1's last
sector is above 0xEA000, where the UF2 bootloader refuses to write; nothing
but MCUboot ever writes there.)
"""
import struct
import sys

FAMILY_NRF52840 = 0xADA52840
BLOCK = 256
# Last 4 KB of slot 0 (see boards/flash_layout.dtsi).
CLEAR = [(0x8F000, 0x1000)]
# The UF2 bootloader only writes below this; a block above it fails the copy.
UF2_WRITABLE_END = 0xEA000


def read_hex(path):
    mem, base = {}, 0
    for line in open(path):
        line = line.strip()
        if not line.startswith(":"):
            continue
        raw = bytes.fromhex(line[1:])
        n, addr, kind, data = raw[0], (raw[1] << 8) | raw[2], raw[3], raw[4:4 + raw[0]]
        if kind == 0:
            for i, b in enumerate(data):
                mem[base + addr + i] = b
        elif kind == 2:
            base = int.from_bytes(data, "big") << 4
        elif kind == 4:
            base = int.from_bytes(data, "big") << 16
    return mem


def main(dst, *srcs):
    mem = {}
    for src in srcs:
        mem.update(read_hex(src))
    for start, size in CLEAR:
        for a in range(start, start + size):
            mem.setdefault(a, 0xFF)
    pages = sorted({a & ~(BLOCK - 1) for a in mem})
    if pages[-1] + BLOCK > UF2_WRITABLE_END:
        sys.exit(f"image reaches 0x{pages[-1] + BLOCK:x}, past 0x{UF2_WRITABLE_END:x}")
    out = bytearray()
    for n, page in enumerate(pages):
        data = bytes(mem.get(page + i, 0xFF) for i in range(BLOCK))
        out += struct.pack("<IIIIIIII", 0x0A324655, 0x9E5D5157, 0x2000, page,
                           BLOCK, n, len(pages), FAMILY_NRF52840)
        out += data + bytes(476 - BLOCK) + struct.pack("<I", 0x0AB16F30)
    open(dst, "wb").write(out)
    print(f"{dst}: {len(pages)} blocks, 0x{pages[0]:x}-0x{pages[-1] + BLOCK:x}")


if __name__ == "__main__":
    main(*sys.argv[1:])
