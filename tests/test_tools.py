"""Unit tests for µcore verification and image-packaging Python tools."""

from __future__ import annotations

import importlib.util
import struct
import subprocess
import sys
import tempfile
import unittest
import zlib
from pathlib import Path

MUCORE_ROOT = Path(__file__).resolve().parent.parent
TOOLS_DIR = MUCORE_ROOT / "tools"


def _load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


check_firmware = _load_module("check_firmware", TOOLS_DIR / "check_firmware.py")
check_float_only = _load_module("check_float_only", TOOLS_DIR / "check_float_only.py")
esp_image = _load_module("esp_image", TOOLS_DIR / "esp_image.py")


class CheckFirmwareExprTest(unittest.TestCase):
    def test_eval_ld_expr_arithmetic_and_units(self) -> None:
        ev = check_firmware.eval_ld_expr
        self.assertEqual(ev("0x08002800"), 0x08002800)
        self.assertEqual(ev("50K"), 50 * 1024)
        self.assertEqual(ev("1M"), 1024 * 1024)
        self.assertEqual(ev("64 * 1024 - 10 * 1024 - 4K"), 50 * 1024)
        self.assertEqual(ev("0x20000000 + (0 ? 256 : 0) + 256"), 0x20000100)
        self.assertEqual(ev("(1 ? 0x100 : 0x200) | 0x0F"), 0x10F)
        self.assertEqual(ev("(1 << 10) * 16U"), 16384)
        self.assertEqual(ev("((2 == 2) && (3 > 1)) ? 100 : 200"), 100)
        with self.assertRaises(ValueError):
            ev("invalid_ident")

    def test_parse_memory_ld(self) -> None:
        sample = """
        /* Generated linker memory map */
        MEMORY
        {
            FLASH        (rx) : ORIGIN = (0x08000000 + (10 * 1024)), LENGTH = (64 * 1024 - (10 * 1024) - 4K)
            CONFIG_FLASH (r)  : ORIGIN = 0x0800F000, LENGTH = 4K
            RAM          (rw) : ORIGIN = (0x20000000 + (0 ? 256 : 0) + 256), LENGTH = (16K - 256)
        }
        """
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "memory.ld"
            p.write_text(sample, encoding="utf-8")
            regions = check_firmware.parse_memory_ld(str(p))
            self.assertEqual(regions["FLASH"], (0x08002800, 50 * 1024))
            self.assertEqual(regions["CONFIG_FLASH"], (0x0800F000, 4 * 1024))
            self.assertEqual(regions["RAM"], (0x20000100, 16 * 1024 - 256))

        h7_sample = """
        MEMORY
        {
            FLASH (rx) : ORIGIN = 0x08020000, LENGTH = 896K
            DTCM (rwx) : ORIGIN = 0x20000000 + 256, LENGTH = 128K - 256
            AXI (rwx)  : ORIGIN = 0x24000000, LENGTH = 320K
        }
        """
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "h7.ld"
            p.write_text(h7_sample, encoding="utf-8")
            regions = check_firmware.parse_memory_ld(str(p))
            self.assertEqual(regions["FLASH"], (0x08020000, 896 * 1024))
            self.assertEqual(regions["DTCM"], (0x20000100, 128 * 1024 - 256))

    def test_check_stamped_bin_valid_and_corrupt(self) -> None:
        flash_origin = 0x08002800
        flash_end = flash_origin + 50 * 1024
        ram_origin = 0x20000100
        ram_end = 0x20004000
        board_id = 3025

        # Construct a minimal 128-byte image with vector table + descriptor at offset 64.
        img = bytearray(b"\x00" * 128)
        struct.pack_into("<II", img, 0, ram_end, flash_origin + 101)  # SP + Thumb reset
        img[64:72] = check_firmware.AP_DESC_MAGIC
        struct.pack_into("<IIBBH", img, 80, len(img), 0x12345678, 1, 0, board_id)
        crc1 = (~zlib.crc32(img[:72], 0xFFFFFFFF)) & 0xFFFFFFFF
        crc2 = (~zlib.crc32(img[88:], 0xFFFFFFFF)) & 0xFFFFFFFF
        struct.pack_into("<II", img, 72, crc1, crc2)

        with tempfile.TemporaryDirectory() as tmp:
            bpath = Path(tmp) / "app.bin"
            bpath.write_bytes(img)
            self.assertEqual(
                check_firmware.check_stamped_bin(
                    str(bpath), flash_origin, flash_end, ram_origin, ram_end, board_id
                ),
                [],
            )

            # Wrong board ID fails.
            errs = check_firmware.check_stamped_bin(
                str(bpath), flash_origin, flash_end, ram_origin, ram_end, board_id + 1
            )
            self.assertTrue(any("board_id" in e for e in errs))

            # Bit flip after descriptor fails CRC check.
            bad = bytearray(img)
            bad[-1] ^= 0x01
            bpath.write_bytes(bad)
            errs = check_firmware.check_stamped_bin(
                str(bpath), flash_origin, flash_end, ram_origin, ram_end, board_id
            )
            self.assertTrue(any("CRC mismatch" in e for e in errs))


class CombineImagesTest(unittest.TestCase):
    def test_combine_padding_and_overflow_rejection(self) -> None:
        script = TOOLS_DIR / "combine_images.py"
        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            bl = t / "bl.bin"
            app = t / "app.bin"
            out = t / "combined.bin"
            bl.write_bytes(b"\xAA" * 16)
            app.write_bytes(b"\xBB" * 8)

            subprocess.run(
                [
                    sys.executable,
                    str(script),
                    "--bootloader",
                    str(bl),
                    "--app",
                    str(app),
                    "--app-offset",
                    "32",
                    "--output",
                    str(out),
                ],
                check=True,
            )
            data = out.read_bytes()
            self.assertEqual(len(data), 40)
            self.assertEqual(data[:16], b"\xAA" * 16)
            self.assertEqual(data[16:32], b"\xFF" * 16)
            self.assertEqual(data[32:], b"\xBB" * 8)

            # Bootloader larger than app-offset must fail.
            bl.write_bytes(b"\xAA" * 40)
            res = subprocess.run(
                [
                    sys.executable,
                    str(script),
                    "--bootloader",
                    str(bl),
                    "--app",
                    str(app),
                    "--app-offset",
                    "32",
                    "--output",
                    str(out),
                ],
                capture_output=True,
                text=True,
            )
            self.assertNotEqual(res.returncode, 0)


class Esp32c3ToolsTest(unittest.TestCase):
    def test_parse_esp32c3_memory_ld(self) -> None:
        sample = """
        MEMORY
        {
            IROM     (rx)  : ORIGIN = 0x42000000, LENGTH = 3968K
            DROM     (r)   : ORIGIN = 0x3C000000, LENGTH = 3968K
            IRAM     (rwx) : ORIGIN = 0x40380000, LENGTH = 64K
            DRAM     (rw)  : ORIGIN = 0x3FC80000 + 64K, LENGTH = 0x5C000 - 64K
            RTC_FAST (rw)  : ORIGIN = 0x50000000, LENGTH = 8K
        }
        _min_stack = (12 * 1024);
        """
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "esp32c3.ld"
            p.write_text(sample, encoding="utf-8")
            regions = check_firmware.parse_memory_ld(str(p))
            self.assertEqual(regions["IROM"], (0x42000000, 3968 * 1024))
            self.assertEqual(regions["IRAM"], (0x40380000, 64 * 1024))
            self.assertEqual(regions["DRAM"], (0x3FC90000, 0x5C000 - 64 * 1024))
            self.assertEqual(regions["RTC_FAST"], (0x50000000, 8 * 1024))
            self.assertEqual(check_firmware.parse_min_stack_ld(str(p)), 12 * 1024)

    def test_esp_image_direct_and_e9(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            direct = t / "direct.bin"
            # Valid Direct Boot header: 0xaedb041d twice + dummy code.
            direct.write_bytes(struct.pack("<II", 0xAEDB041D, 0xAEDB041D) + b"\x13\x00\x00\x00" * 4)
            self.assertEqual(esp_image.verify_direct_boot_bin(str(direct)), [])

            # Corrupt magic must fail.
            bad_direct = t / "bad_direct.bin"
            bad_direct.write_bytes(struct.pack("<II", 0xDEADBEEF, 0xAEDB041D) + b"\x00" * 16)
            self.assertTrue(esp_image.verify_direct_boot_bin(str(bad_direct)))

            # Build a minimal valid ELF32-LE executable with 1 PT_LOAD segment.
            seg_data = b"\x13\x00\x00\x00" * 8  # 32 bytes
            e_ehsize = 52
            e_phentsize = 32
            p_offset = e_ehsize + e_phentsize
            ehdr = struct.pack(
                "<4sBBBBB7sHHIIIIIHHHHHH",
                b"\x7fELF", 1, 1, 1, 0, 0, b"\x00" * 7,
                2, 243, 1, 0x42000008, e_ehsize, 0, 0,
                e_ehsize, e_phentsize, 1, 0, 0, 0,
            )
            phdr = struct.pack(
                "<IIIIIIII",
                1, p_offset, 0x40380000, 0x40380000, len(seg_data), len(seg_data), 5, 4,
            )
            elf = t / "mini.elf"
            elf.write_bytes(ehdr + phdr + seg_data)

            e9 = t / "mini_e9.bin"
            esp_image.pack_e9_image(str(elf), str(e9))
            self.assertEqual(esp_image.verify_e9_image(str(e9)), [])

            # Flip a payload byte -> checksum & SHA-256 must fail.
            bad_e9 = bytearray(e9.read_bytes())
            bad_e9[34] ^= 0x01
            (t / "bad_e9.bin").write_bytes(bad_e9)
            errs = esp_image.verify_e9_image(str(t / "bad_e9.bin"))
            self.assertTrue(any("checksum" in e.lower() for e in errs))
            self.assertTrue(any("sha-256" in e.lower() for e in errs))

    @staticmethod
    def _build_elf32(
        entry: int,
        segs: list[tuple[int, bytes]] | list[tuple[int, int, bytes]],
    ) -> bytes:
        e_ehsize = 52
        e_phentsize = 32
        ehdr = struct.pack(
            "<4sBBBBB7sHHIIIIIHHHHHH",
            b"\x7fELF", 1, 1, 1, 0, 0, b"\x00" * 7,
            2, 243, 1, entry, e_ehsize, 0, 0,
            e_ehsize, e_phentsize, len(segs), 0, 0, 0,
        )
        phdrs = bytearray()
        payloads = bytearray()
        data_off = e_ehsize + e_phentsize * len(segs)
        for seg in segs:
            if len(seg) == 2:
                vaddr, data = seg
                paddr = vaddr
            else:
                vaddr, paddr, data = seg
            phdrs += struct.pack(
                "<IIIIIIII",
                1, data_off + len(payloads), vaddr, paddr, len(data), len(data), 5, 4,
            )
            payloads += data
        return bytes(ehdr + phdrs + payloads)

    @staticmethod
    def _parse_e9_segments(img: bytes) -> list[tuple[int, int, int]]:
        """Return list of (load_addr, data_offset, data_len) for each segment."""
        seg_count = img[1]
        pos = 24
        out: list[tuple[int, int, int]] = []
        for _ in range(seg_count):
            load_addr, seg_len = struct.unpack_from("<II", img, pos)
            pos += 8
            out.append((load_addr, pos, seg_len))
            pos += seg_len
        return out

    def test_esp_image_e9_mmu_alignment(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            dummy = b"\x13\x00\x00\x00" * 8

            # 1. Single IROM segment at 0x42000000 requires padding to 0x10000.
            elf_00 = t / "irom_00.elf"
            elf_00.write_bytes(self._build_elf32(0x42000008, [(0x42000000, dummy)]))
            e9_00 = t / "irom_00.bin"
            esp_image.pack_e9_image(str(elf_00), str(e9_00))
            self.assertEqual(esp_image.verify_e9_image(str(e9_00)), [])
            parsed = self._parse_e9_segments(e9_00.read_bytes())
            self.assertEqual(len(parsed), 2)
            self.assertEqual(parsed[0][0], 0)  # padding segment
            self.assertEqual(parsed[1][0], 0x42000000)
            self.assertEqual(parsed[1][1], 0x10000)

            # 2. Segment already aligned at 0x42000020 needs no padding segment.
            elf_20 = t / "irom_20.elf"
            elf_20.write_bytes(self._build_elf32(0x42000020, [(0x42000020, dummy)]))
            e9_20 = t / "irom_20.bin"
            esp_image.pack_e9_image(str(elf_20), str(e9_20))
            self.assertEqual(esp_image.verify_e9_image(str(e9_20)), [])
            parsed_20 = self._parse_e9_segments(e9_20.read_bytes())
            self.assertEqual(len(parsed_20), 1)
            self.assertEqual(parsed_20[0][1], 0x20)

            # 3. Tight offsets 0x42000024 (wraps to 0x10024) and 0x42000028 (0-byte pad -> 0x28).
            for vaddr, want_off in ((0x42000024, 0x10024), (0x42000028, 0x28)):
                elf_p = t / f"irom_{vaddr:x}.elf"
                elf_p.write_bytes(self._build_elf32(vaddr, [(vaddr, dummy)]))
                e9_p = t / f"irom_{vaddr:x}.bin"
                esp_image.pack_e9_image(str(elf_p), str(e9_p))
                self.assertEqual(esp_image.verify_e9_image(str(e9_p)), [])
                segs_p = self._parse_e9_segments(e9_p.read_bytes())
                self.assertEqual(segs_p[-1][0], vaddr)
                self.assertEqual(segs_p[-1][1], want_off)

            # 4. Mixed RAM + DROM + IROM ELF aligns every flash-mapped segment.
            elf_mix = t / "mixed.elf"
            elf_mix.write_bytes(
                self._build_elf32(
                    0x42000008,
                    [
                        (0x3FC88000, b"\xAA" * 64),
                        (0x40380000, b"\xBB" * 128),
                        (0x3C004A00, b"\xCC" * 96),
                        (0x42000000, b"\xDD" * 160),
                    ],
                )
            )
            e9_mix = t / "mixed.bin"
            esp_image.pack_e9_image(str(elf_mix), str(e9_mix))
            self.assertEqual(esp_image.verify_e9_image(str(e9_mix)), [])
            for load_addr, data_off, _seg_len in self._parse_e9_segments(e9_mix.read_bytes()):
                if esp_image.is_flash_mapped(load_addr):
                    self.assertEqual(data_off % 0x10000, load_addr % 0x10000)

            # 5. Manually construct an unaligned E9 image with valid checksum + SHA-256:
            # verify_e9_image() must reject it.
            import hashlib

            hdr = struct.pack("<BBBBI", 0xE9, 1, 2, 0x20, 0x42000008)
            ext = struct.pack("<B3sHB8sB", 0xEE, b"\x00\x00\x00", 0x0005, 0, b"\x00" * 8, 1)
            raw = bytearray(hdr + ext + struct.pack("<II", 0x42000000, len(dummy)) + dummy)
            csum = 0xEF
            for b in dummy:
                csum ^= b
            pad = (16 - ((len(raw) + 1) % 16)) % 16
            raw += b"\x00" * pad
            raw.append(csum & 0xFF)
            raw += hashlib.sha256(raw).digest()
            unaligned = t / "unaligned.bin"
            unaligned.write_bytes(raw)
            errs = esp_image.verify_e9_image(str(unaligned))
            self.assertTrue(any("mmu-aligned" in e.lower() for e in errs), msg=f"got {errs}")

            # 6. Direct Boot ELF (0xaedb041d x2 at 0x42000000) and RAM segment
            # with relocated flash LMA (p_paddr != p_vaddr) must be rejected.
            db_payload = struct.pack("<II", 0xAEDB041D, 0xAEDB041D) + dummy
            elf_db = t / "direct_boot.elf"
            elf_db.write_bytes(self._build_elf32(0x42000008, [(0x42000000, 0x42000000, db_payload)]))
            with self.assertRaises(ValueError):
                esp_image.pack_e9_image(str(elf_db), str(t / "db_out.bin"))

            elf_lma = t / "reloc_ram.elf"
            elf_lma.write_bytes(
                self._build_elf32(
                    0x40380000,
                    [(0x40380000, 0x42004000, dummy)],
                )
            )
            with self.assertRaises(ValueError):
                esp_image.pack_e9_image(str(elf_lma), str(t / "lma_out.bin"))

    def test_riscv_double_regex(self) -> None:
        rx = check_float_only.DOUBLE_INSN
        self.assertIsNotNone(rx.search("  42001000:  fadd.d fa0,fa0,fa1"))
        self.assertIsNotNone(rx.search("  42001004:  jal ra,42010000 <__divdf3>"))
        self.assertIsNotNone(rx.search("  42001008:  call <__floatsidf>"))
        self.assertIsNone(rx.search("  4200100c:  fadd.s fa0,fa0,fa1"))
        self.assertIsNone(rx.search("  42001010:  jal ra,42010000 <__divsf3>"))


if __name__ == "__main__":
    unittest.main()
