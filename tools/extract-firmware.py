#!/usr/bin/env python3
"""Extract the LME2510C bridge firmware from a Windows LME BDA driver (.sys).

Tested with LME_DTV.sys from "MVB3885_driver_v10beta" (32-bit). The image is
written in the layout lme2510_dtmb expects: 500-byte USB descriptor block
followed by the 8051 code.

usage: extract-firmware.py LME_DTV.sys [output.fw]
"""
import re
import struct
import sys

COLD_DESC = bytes.fromhex("12010002000000404433")


def sections(pe):
    off = struct.unpack_from("<I", pe, 0x3C)[0]
    if pe[off:off + 4] != b"PE\0\0":
        raise SystemExit("not a PE file")
    nsec = struct.unpack_from("<H", pe, off + 6)[0]
    optsz = struct.unpack_from("<H", pe, off + 20)[0]
    base = struct.unpack_from("<I", pe, off + 24 + 28)[0]  # PE32 ImageBase
    tab = off + 24 + optsz
    out = []
    for i in range(nsec):
        s = tab + 40 * i
        vsize, va, rawsz, raw = struct.unpack_from("<IIII", pe, s + 8)
        out.append((base + va, max(vsize, rawsz), raw))
    return out


def va_to_off(secs, va):
    for start, size, raw in secs:
        if start <= va < start + size:
            return raw + (va - start)
    return None


def getters(pe):
    """Find 'cmp eax,LEN ; jb ; ... ; mov cl,[eax+ADDR]' byte getters."""
    for m in re.finditer(rb"\x3d(....)\x72\x04\x33\xc0\xeb.\x8a\x88(....)", pe, re.S):
        length = struct.unpack("<I", m.group(1))[0]
        addr = struct.unpack("<I", m.group(2))[0]
        yield length, addr


def main():
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    pe = open(sys.argv[1], "rb").read()
    out = sys.argv[2] if len(sys.argv) > 2 else "dvb-usb-lme2510c-mvb3885.fw"
    secs = sections(pe)
    desc = code = None
    for length, addr in getters(pe):
        off = va_to_off(secs, addr)
        if off is None:
            continue
        blob = pe[off:off + length]
        if blob.startswith(COLD_DESC):
            desc = blob
        elif length > 1024 and blob[:1] == b"\x02":   # 8051 LJMP reset vector
            code = blob
    if not desc or not code:
        raise SystemExit("firmware getters not found; unsupported driver build")
    if desc[500:512] != bytes(len(desc[500:512])):
        raise SystemExit("unexpected descriptor block layout")
    image = desc[:500] + code
    with open(out, "wb") as f:
        f.write(image)
    print(f"wrote {out}: {len(image)} bytes (descriptors 500 + code {len(code)})")


if __name__ == "__main__":
    main()
