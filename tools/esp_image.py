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
ESP_IMAGE_MAX_SEGMENTS = 16

# ESP32-C3 flash cache (MMU) windows and 64 KiB page alignment.
MMU_PAGE_SIZE = 0x10000
ESP32C3_DROM_START = 0x3C000000
ESP32C3_DROM_END = 0x3C800000
ESP32C3_IROM_START = 0x42000000
ESP32C3_IROM_END = 0x42800000

FLASH_MODES = {"qio": 0, "qout": 1, "dio": 2, "dout": 3}
FLASH_FREQS = {"40m": 0x0, "26m": 0x1, "20m": 0x2, "80m": 0xF}
FLASH_SIZES = {"1MB": 0x0, "2MB": 0x1, "4MB": 0x2, "8MB": 0x3, "16MB": 0x4}

# ELF32 constants
ELF_MAGIC = b"\x7fELF"
PT_LOAD = 1
SHT_NOBITS = 8


def is_flash_mapped(load_addr: int) -> bool:
    """Return True if load_addr resides in ESP32-C3 DROM or IROM flash cache windows."""
    return (ESP32C3_DROM_START <= load_addr < ESP32C3_DROM_END) or (
        ESP32C3_IROM_START <= load_addr < ESP32C3_IROM_END
    )


def _flash_window_end(load_addr: int) -> int:
    if ESP32C3_DROM_START <= load_addr < ESP32C3_DROM_END:
        return ESP32C3_DROM_END
    return ESP32C3_IROM_END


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


def _read_elf32_segments(elf_bytes: bytes) -> tuple[int, list[tuple[int, int, bytes]]]:
    """Parse an ELF32 little-endian executable and return (entry_addr, [(vaddr, paddr, data), ...])."""
    if len(elf_bytes) < 52 or elf_bytes[:4] != ELF_MAGIC:
        raise ValueError("Not an ELF file")
    if elf_bytes[4] != 1 or elf_bytes[5] != 1:
        raise ValueError("Expected 32-bit little-endian ELF")
    (e_entry, e_phoff, _e_shoff, _e_flags, _e_ehsize, e_phentsize, e_phnum) = struct.unpack_from(
        "<IIIIHHH", elf_bytes, 24
    )
    segs: list[tuple[int, int, bytes]] = []
    for i in range(e_phnum):
        off = e_phoff + i * e_phentsize
        p_type, p_offset, p_vaddr, p_paddr, p_filesz, _p_memsz, _p_flags, _p_align = (
            struct.unpack_from("<IIIIIIII", elf_bytes, off)
        )
        if p_type != PT_LOAD or p_filesz == 0:
            continue
        payload = elf_bytes[p_offset : p_offset + p_filesz]
        # ESP image segments must be 4-byte aligned in length.
        pad = (-len(payload)) & 3
        if pad:
            payload += b"\x00" * pad
        segs.append((p_vaddr, p_paddr, payload))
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
    """Convert an ELF32 RISC-V executable into an Espressif ESP32-C3 0xE9 image.

    Rejects ESP32-C3 Direct Boot ELFs (0xaedb041d header at 0x42000000) and any
    RAM segment with a relocated flash LMA (p_paddr != p_vaddr), since the 0xE9
    loader populates RAM segments directly and does not preserve flat-image
    DROM copy sources expected by Direct Boot startup code.
    """
    elf_bytes = pathlib.Path(elf_path).read_bytes()
    entry, segs = _read_elf32_segments(elf_bytes)
    if not segs:
        raise ValueError("ELF contains no loadable segments")

    ram_segs: list[tuple[int, bytes]] = []
    flash_segs: list[tuple[int, bytes]] = []
    for vaddr, paddr, data in segs:
        if vaddr == ESP32C3_IROM_START and len(data) >= 8:
            m0, m1 = struct.unpack_from("<II", data, 0)
            if m0 == DIRECT_BOOT_MAGIC and m1 == DIRECT_BOOT_MAGIC:
                raise ValueError(
                    "ELF is linked for ESP32-C3 Direct Boot (0xaedb041d magic at 0x42000000); "
                    "flash the flat .bin from objcopy -O binary at offset 0x0 instead of packing 0xE9"
                )
        if is_flash_mapped(vaddr):
            flash_segs.append((vaddr, data))
        else:
            if paddr != vaddr:
                raise ValueError(
                    f"RAM segment 0x{vaddr:08x} has relocated LMA 0x{paddr:08x}; "
                    "0xE9 packing requires RAM segments linked with p_paddr == p_vaddr"
                )
            ram_segs.append((vaddr, data))

    packed_segs: list[tuple[int, bytes]] = []
    cur_pos = 24  # 8-byte esp_image_header_t + 16-byte extended header
    for load_addr, data in ram_segs:
        packed_segs.append((load_addr, data))
        cur_pos += 8 + len(data)

    for load_addr, data in flash_segs:
        if (load_addr & 3) != 0:
            raise ValueError(f"Flash-mapped segment 0x{load_addr:08x} is not 4-byte aligned")
        win_end = _flash_window_end(load_addr)
        if load_addr + len(data) > win_end:
            raise ValueError(
                f"Flash-mapped segment 0x{load_addr:08x}+{len(data)} exceeds window end 0x{win_end:08x}"
            )
        data_pos = cur_pos + 8
        if (data_pos % MMU_PAGE_SIZE) != (load_addr % MMU_PAGE_SIZE):
            pad_len = (load_addr - (cur_pos + 16)) % MMU_PAGE_SIZE
            packed_segs.append((0, b"\x00" * pad_len))
            cur_pos += 8 + pad_len
            data_pos = cur_pos + 8
        assert (data_pos % MMU_PAGE_SIZE) == (load_addr % MMU_PAGE_SIZE)
        packed_segs.append((load_addr, data))
        cur_pos += 8 + len(data)

    if len(packed_segs) > ESP_IMAGE_MAX_SEGMENTS:
        raise ValueError(
            f"Unsupported segment count after MMU alignment padding: {len(packed_segs)} "
            f"(max {ESP_IMAGE_MAX_SEGMENTS})"
        )

    spi_mode = FLASH_MODES[flash_mode]
    spi_speed_size = (FLASH_SIZES[flash_size] << 4) | FLASH_FREQS[flash_freq]

    # 8-byte esp_image_header_t + 16-byte extended header (24 bytes total).
    hdr = struct.pack("<BBBBI", ESP_IMAGE_MAGIC, len(packed_segs), spi_mode, spi_speed_size, entry)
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
    for load_addr, data in packed_segs:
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
    """Validate an Espressif ESP32-C3 0xE9 firmware image (header, segments, MMU alignment, checksum, SHA-256)."""
    errs: list[str] = []
    data = pathlib.Path(bin_path).read_bytes()
    if len(data) < 32:
        return [f"ESP image too small ({len(data)} B)"]
    magic, seg_count, _spi_mode, _spi_sf, _entry = struct.unpack_from("<BBBBI", data, 0)
    if magic != ESP_IMAGE_MAGIC:
        errs.append(f"bad ESP image magic 0x{magic:02x} (expected 0x{ESP_IMAGE_MAGIC:02x})")
    if seg_count == 0 or seg_count > ESP_IMAGE_MAX_SEGMENTS:
        errs.append(f"invalid segment count {seg_count} (expected 1..{ESP_IMAGE_MAX_SEGMENTS})")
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
        load_addr, seg_len = struct.unpack_from("<II", data, pos)
        pos += 8
        if (seg_len & 3) != 0:
            errs.append(f"segment {idx} length {seg_len} is not 4-byte aligned")
        if pos + seg_len > len(data):
            errs.append(f"truncated segment {idx} data")
            return errs
        if is_flash_mapped(load_addr):
            if (load_addr & 3) != 0:
                errs.append(f"flash-mapped segment {idx} (0x{load_addr:08x}) is not 4-byte aligned")
            elif (pos % MMU_PAGE_SIZE) != (load_addr % MMU_PAGE_SIZE):
                errs.append(
                    f"flash-mapped segment {idx} (0x{load_addr:08x}) payload at file offset 0x{pos:x} "
                    f"is not MMU-aligned (offset mod 0x10000 = 0x{pos % MMU_PAGE_SIZE:x}, "
                    f"expected 0x{load_addr % MMU_PAGE_SIZE:x})"
                )
            win_end = _flash_window_end(load_addr)
            if load_addr + seg_len > win_end:
                errs.append(
                    f"flash-mapped segment {idx} (0x{load_addr:08x}+{seg_len}) exceeds window end 0x{win_end:08x}"
                )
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
        try:
            pack_e9_image(
                args.elf,
                args.output,
                flash_mode=args.flash_mode,
                flash_freq=args.flash_freq,
                flash_size=args.flash_size,
                append_sha256=not args.no_sha256,
            )
        except ValueError as exc:
            print(f"ERROR: {exc}", file=sys.stderr)
            return 1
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
