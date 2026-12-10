#!/usr/bin/env python3
"""ESP32-C3 image utilities: verify Direct Boot binaries and pack/verify 0xE9 images."""

from __future__ import annotations

import argparse
import hashlib
import pathlib
import struct
import sys

DIRECT_BOOT_MAGIC = 0xAEDB041D
ESP_IMAGE_MAGIC = 0xE9
ESP32C3_CHIP_ID = 0x0005

FLASH_MODES = {"qio": 0, "qout": 1, "dio": 2, "dout": 3}
FLASH_FREQS = {"40m": 0x0, "26m": 0x1, "20m": 0x2, "80m": 0xF}
FLASH_SIZES = {"1MB": 0x0, "2MB": 0x1, "4MB": 0x2, "8MB": 0x3, "16MB": 0x4}

# ELF32 constants
ELF_MAGIC = b"\x7fELF"
PT_LOAD = 1
SHT_NOBITS = 8


def verify_direct_boot_bin(bin_path: str, max_size: int = 4 * 1024 * 1024) -> list[str]:
    """Verify an ESP32-C3 Rev 3+ Direct Boot flat binary (0xaedb041d x2 at offset 0)."""
    errs: list[str] = []
    data = pathlib.Path(bin_path).read_bytes()
    if len(data) < 16:
        return [f"direct-boot binary too small ({len(data)} B)"]
    if len(data) > max_size:
        errs.append(f"direct-boot binary size {len(data)} B exceeds limit {max_size} B")
    m0, m1 = struct.unpack_from("<II", data, 0)
    if m0 != DIRECT_BOOT_MAGIC or m1 != DIRECT_BOOT_MAGIC:
        errs.append(
            f"missing Direct Boot magic at offset 0: got (0x{m0:08x}, 0x{m1:08x}), "
            f"expected (0x{DIRECT_BOOT_MAGIC:08x}, 0x{DIRECT_BOOT_MAGIC:08x})"
        )
    return errs


def _read_elf32_segments(elf_bytes: bytes) -> tuple[int, list[tuple[int, bytes]]]:
    """Parse an ELF32 little-endian executable and return (entry_addr, [(vaddr, data), ...])."""
    if len(elf_bytes) < 52 or elf_bytes[:4] != ELF_MAGIC:
        raise ValueError("Not an ELF file")
    if elf_bytes[4] != 1 or elf_bytes[5] != 1:
        raise ValueError("Expected 32-bit little-endian ELF")
    (e_entry, e_phoff, _e_shoff, _e_flags, _e_ehsize, e_phentsize, e_phnum) = struct.unpack_from(
        "<IIIIHHH", elf_bytes, 24
    )
    segs: list[tuple[int, bytes]] = []
    for i in range(e_phnum):
        off = e_phoff + i * e_phentsize
        p_type, p_offset, p_vaddr, _p_paddr, p_filesz, _p_memsz, _p_flags, _p_align = (
            struct.unpack_from("<IIIIIIII", elf_bytes, off)
        )
        if p_type != PT_LOAD or p_filesz == 0:
            continue
        payload = elf_bytes[p_offset : p_offset + p_filesz]
        # ESP image segments must be 4-byte aligned in length.
        pad = (-len(payload)) & 3
        if pad:
            payload += b"\x00" * pad
        segs.append((p_vaddr, payload))
    segs.sort(key=lambda s: s[0])
    return e_entry, segs


def pack_e9_image(
    elf_path: str,
    out_path: str,
    flash_mode: str = "dio",
    flash_freq: str = "40m",
    flash_size: str = "4MB",
    append_sha256: bool = True,
) -> int:
    """Convert an ELF32 RISC-V executable into an Espressif ESP32-C3 0xE9 image."""
    elf_bytes = pathlib.Path(elf_path).read_bytes()
    entry, segs = _read_elf32_segments(elf_bytes)
    if not segs or len(segs) > 16:
        raise ValueError(f"Unsupported PT_LOAD segment count: {len(segs)}")

    spi_mode = FLASH_MODES[flash_mode]
    spi_speed_size = (FLASH_SIZES[flash_size] << 4) | FLASH_FREQS[flash_freq]

    # 8-byte esp_image_header_t + 16-byte extended header (24 bytes total).
    hdr = struct.pack("<BBBBI", ESP_IMAGE_MAGIC, len(segs), spi_mode, spi_speed_size, entry)
    ext = struct.pack(
        "<B3sHB8sB",
        0xEE,  # wp_pin disabled
        b"\x00\x00\x00",  # spi_pin_drv
        ESP32C3_CHIP_ID,
        0,  # min_chip_rev (legacy byte)
        b"\x00" * 8,  # min/max chip rev full (4 B) + reserved (4 B)
        1 if append_sha256 else 0,
    )
    assert len(hdr) + len(ext) == 24
    out = bytearray(hdr + ext)

    checksum = 0xEF
    for load_addr, data in segs:
        out += struct.pack("<II", load_addr, len(data))
        out += data
        for b in data:
            checksum ^= b

    # Pad to 16-byte boundary with the last byte being the XOR checksum.
    pad_len = (16 - ((len(out) + 1) % 16)) % 16
    out += b"\x00" * pad_len
    out.append(checksum & 0xFF)

    if append_sha256:
        out += hashlib.sha256(out).digest()

    pathlib.Path(out_path).write_bytes(out)
    return len(out)


def verify_e9_image(bin_path: str) -> list[str]:
    """Validate an Espressif ESP32-C3 0xE9 firmware image (header, segments, checksum, SHA-256)."""
    errs: list[str] = []
    data = pathlib.Path(bin_path).read_bytes()
    if len(data) < 32:
        return [f"ESP image too small ({len(data)} B)"]
    magic, seg_count, _spi_mode, _spi_sf, _entry = struct.unpack_from("<BBBBI", data, 0)
    if magic != ESP_IMAGE_MAGIC:
        errs.append(f"bad ESP image magic 0x{magic:02x} (expected 0x{ESP_IMAGE_MAGIC:02x})")
    chip_id = struct.unpack_from("<H", data, 12)[0]
    if chip_id != ESP32C3_CHIP_ID:
        errs.append(f"unexpected chip_id 0x{chip_id:04x} (expected 0x{ESP32C3_CHIP_ID:04x})")
    hash_appended = data[23]

    pos = 24
    checksum = 0xEF
    for idx in range(seg_count):
        if pos + 8 > len(data):
            errs.append(f"truncated segment header {idx}")
            return errs
        _load_addr, seg_len = struct.unpack_from("<II", data, pos)
        pos += 8
        if (seg_len & 3) != 0:
            errs.append(f"segment {idx} length {seg_len} is not 4-byte aligned")
        if pos + seg_len > len(data):
            errs.append(f"truncated segment {idx} data")
            return errs
        for b in data[pos : pos + seg_len]:
            checksum ^= b
        pos += seg_len

    # Advance to the end of the 16-byte padded checksum block.
    checksum_off = ((pos + 16) // 16) * 16 - 1
    if checksum_off >= len(data):
        errs.append("truncated checksum byte")
        return errs
    if data[checksum_off] != (checksum & 0xFF):
        errs.append(
            f"XOR checksum mismatch: got 0x{data[checksum_off]:02x}, want 0x{checksum & 0xFF:02x}"
        )

    expected_len = checksum_off + 1 + (32 if hash_appended else 0)
    if len(data) != expected_len:
        errs.append(f"image length {len(data)} != expected {expected_len}")
    elif hash_appended:
        want_sha = hashlib.sha256(data[: checksum_off + 1]).digest()
        got_sha = data[checksum_off + 1 :]
        if got_sha != want_sha:
            errs.append("SHA-256 digest mismatch")
    return errs


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    sub = ap.add_subparsers(dest="cmd", required=True)

    p_vd = sub.add_parser("verify-direct", help="Verify an ESP32-C3 Direct Boot binary")
    p_vd.add_argument("bin")
    p_vd.add_argument("--max-size", type=int, default=4 * 1024 * 1024)

    p_pack = sub.add_parser("pack", help="Pack an ELF32 executable into an ESP32-C3 0xE9 image")
    p_pack.add_argument("elf")
    p_pack.add_argument("-o", "--output", required=True)
    p_pack.add_argument("--flash-mode", default="dio", choices=sorted(FLASH_MODES))
    p_pack.add_argument("--flash-freq", default="40m", choices=sorted(FLASH_FREQS))
    p_pack.add_argument("--flash-size", default="4MB", choices=sorted(FLASH_SIZES))
    p_pack.add_argument("--no-sha256", action="store_true")

    p_ve = sub.add_parser("verify-e9", help="Verify an ESP32-C3 0xE9 image")
    p_ve.add_argument("bin")

    args = ap.parse_args()
    if args.cmd == "verify-direct":
        errs = verify_direct_boot_bin(args.bin, args.max_size)
    elif args.cmd == "pack":
        pack_e9_image(
            args.elf,
            args.output,
            flash_mode=args.flash_mode,
            flash_freq=args.flash_freq,
            flash_size=args.flash_size,
            append_sha256=not args.no_sha256,
        )
        errs = verify_e9_image(args.output)
    else:
        errs = verify_e9_image(args.bin)

    if errs:
        for e in errs:
            print(f"ERROR: {e}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
