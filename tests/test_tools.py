"""Unit tests for µcore verification and image-packaging Python tools."""

from __future__ import annotations

import importlib.util
import shutil
import struct
import subprocess
import sys
import tempfile
import unittest
import zlib
from pathlib import Path
from unittest import mock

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

    def test_free_stack_excludes_noinit(self) -> None:
        ram, flash = 0x20000000, 0x08000000
        syms = {"_sidata": flash + 0x1000, "_sdata": ram, "_edata": ram + 0x100, "_sbss": ram + 0x100,
                "_ebss": ram + 0x800, "_estack": ram + 0x1000, "Reset_Handler": flash + 0x41}

        def check(symbols: dict[str, int]) -> list[str]:
            with mock.patch.object(check_firmware, "load_symbols", return_value=symbols):
                return check_firmware.check_elf_boundaries(
                    "nm", "app.elf", flash, flash + 0x4000, ram, ram + 0x1000, 0x800)

        self.assertEqual(check(syms), [])
        # 64 bytes of retained fault record above .bss come out of the stack.
        self.assertEqual(check({**syms, "_end_ram": ram + 0x840}),
                         [f"free stack {0x7C0} B < min_stack {0x800} B"])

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

    def test_check_stamped_bin_riscv64_header(self) -> None:
        # SG2002: µBL image header has 16-byte-aligned SP and even entry,
        # followed immediately by the application descriptor at offset 8.
        flash_origin = 0x0C008000
        flash_end = flash_origin + 160 * 1024
        ram_origin = 0x0C030100
        ram_end = 0x0C03F000
        board_id = 2002

        def image(sp: int, entry: int) -> bytearray:
            img = bytearray(b"\x00" * 128)
            struct.pack_into("<II", img, 0, sp, entry)
            img[8:16] = check_firmware.AP_DESC_MAGIC
            struct.pack_into("<IIBBH", img, 24, len(img), 0x12345678, 1, 0, board_id)
            crc1 = (~zlib.crc32(img[:16], 0xFFFFFFFF)) & 0xFFFFFFFF
            crc2 = (~zlib.crc32(img[32:], 0xFFFFFFFF)) & 0xFFFFFFFF
            struct.pack_into("<II", img, 16, crc1, crc2)
            return img

        with tempfile.TemporaryDirectory() as tmp:
            bpath = Path(tmp) / "app.bin"

            def check(img: bytearray, arch: str) -> list[str]:
                bpath.write_bytes(img)
                return check_firmware.check_stamped_bin(
                    str(bpath), flash_origin, flash_end, ram_origin, ram_end, board_id, arch
                )

            self.assertEqual(check(image(ram_end, flash_origin + 0x40), "riscv64"), [])
            # Cortex-M validation rejects the same image because entry lacks Thumb bit 0.
            self.assertTrue(any("Thumb" in e for e in check(image(ram_end, flash_origin + 0x40), "cortex_m")))
            # Odd entry, out-of-image entry, and non-16-byte-aligned SP must fail.
            self.assertTrue(any("entry" in e for e in check(image(ram_end, flash_origin + 0x41), "riscv64")))
            self.assertTrue(any("entry" in e for e in check(image(ram_end, flash_origin + 0x400), "riscv64")))
            self.assertTrue(any("SP" in e for e in check(image(ram_end - 8, flash_origin + 0x40), "riscv64")))


class CombineImagesTest(unittest.TestCase):
    def test_offset_must_match_linked_reservation(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "bl.bin").write_bytes(b"BL")
            (root / "app.bin").write_bytes(b"APP")
            (root / "mubl.ld").write_text("FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 3 * 16\n")
            output = root / "image.bin"
            command = [sys.executable, str(TOOLS_DIR / "combine_images.py"), "--bootloader", "bl.bin",
                       "--app", "app.bin", "--bootloader-layout", "mubl.ld", "--output", str(output)]
            result = subprocess.run([*command, "--app-offset", "32"], cwd=root, capture_output=True, text=True)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("conflicts with the linked µBL reservation", result.stderr)
            self.assertFalse(output.exists())
            subprocess.run([*command, "--app-offset", "48"], cwd=root, check=True)
            self.assertEqual(output.read_bytes(), b"BL".ljust(48, b"\xff") + b"APP")

    def test_offset_from_application_layout(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "bl.bin").write_bytes(b"BL")
            (root / "app.bin").write_bytes(b"APP")
            (root / "memory.ld").write_text(
                "MEMORY\n{\n    FLASH (rx) : ORIGIN = (0x08000000 + (3 * 16)), LENGTH = 64\n}\n")
            output = root / "image.bin"
            command = [sys.executable, str(TOOLS_DIR / "combine_images.py"), "--bootloader", "bl.bin",
                       "--app", "app.bin", "--app-layout", "memory.ld", "--output", str(output)]
            result = subprocess.run([*command, "--app-offset", "32"], cwd=root, capture_output=True, text=True)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("conflicts with the application linked at 0x30", result.stderr)
            self.assertFalse(output.exists())
            subprocess.run(command, cwd=root, check=True)
            self.assertEqual(output.read_bytes(), b"BL".ljust(48, b"\xff") + b"APP")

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


class CheckFloatOnlyTest(unittest.TestCase):
    def test_regex_catches_all_double_helpers_and_vfp_f64(self) -> None:
        pat = check_float_only.DOUBLE_INSN
        must_match = [
            "   10: ee30 0b01   vadd.f64 d0, d0, d1",
            "   14: eeb7 0bc0   vcvt.f64.f32 d0, s0",
            "   18: eeb7 0bc0   vcvt.f32.f64 s0, d0",
            "   1c: eebd 0bc0   vcvt.s32.f64 s0, d0",
            "   20: f7ff fffe   bl 0 <__aeabi_dadd>",
            "   24: R_ARM_THM_CALL __aeabi_f2d",
            "   28: R_ARM_THM_CALL __aeabi_i2d",
            "   2c: R_ARM_THM_CALL __aeabi_ui2d",
            "   30: R_ARM_THM_CALL __aeabi_l2d",
            "   34: R_ARM_THM_CALL __aeabi_ul2d",
            "   38: R_ARM_THM_CALL __aeabi_d2f",
            "   3c: R_ARM_THM_CALL __aeabi_d2iz",
            "   40: R_ARM_THM_CALL __aeabi_cdcmpeq",
            "   44: R_ARM_THM_CALL __aeabi_cdcmple",
            "   48: R_ARM_THM_CALL __aeabi_cdrcmple",
        ]
        for line in must_match:
            self.assertIsNotNone(pat.search(line), f"expected match on: {line}")

        must_not_match = [
            "   10: ee30 0a01   vadd.f32 s0, s0, s1",
            "   14: eeb8 0ac0   vcvt.f32.s32 s0, s0",
            "   18: R_ARM_THM_CALL __aeabi_fadd",
            "   1c: R_ARM_THM_CALL __aeabi_i2f",
            "   20: R_ARM_THM_CALL __aeabi_cfcmpeq",
            "   24: R_ARM_THM_CALL __aeabi_cfcmple",
            "   28: R_ARM_THM_CALL __aeabi_cfrcmple",
        ]
        for line in must_not_match:
            self.assertIsNone(pat.search(line), f"unexpected match on: {line}")

    def test_unlinked_arm_objects_detected_via_relocations(self) -> None:
        gcc = shutil.which("arm-none-eabi-gcc")
        objdump = shutil.which("arm-none-eabi-objdump")
        if not gcc or not objdump:
            self.skipTest("arm-none-eabi-gcc/objdump not on PATH")

        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            # Single-precision object passes.
            ok_c = t / "ok.c"
            ok_o = t / "ok.o"
            ok_c.write_text("float f(float x, int n) { return x * 1.5f + (float)n; }\n", encoding="utf-8")
            subprocess.run(
                [gcc, "-mcpu=cortex-m4", "-mthumb", "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard", "-O2", "-c", str(ok_c), "-o", str(ok_o)],
                check=True,
            )
            self.assertEqual(check_float_only.check_file(objdump, str(ok_o)), [])

            # Unlinked object that only converts float->double (__aeabi_f2d) MUST fail!
            bad_c = t / "bad_conv.c"
            bad_o = t / "bad_conv.o"
            bad_c.write_text("void sink(double); void g(float x) { sink((double)x); }\n", encoding="utf-8")
            subprocess.run(
                [gcc, "-mcpu=cortex-m4", "-mthumb", "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard", "-O2", "-c", str(bad_c), "-o", str(bad_o)],
                check=True,
            )
            hits = check_float_only.check_file(objdump, str(bad_o))
            self.assertTrue(len(hits) > 0, "check_float_only missed __aeabi_f2d relocation in unlinked .o")
            self.assertTrue(any("__aeabi_f2d" in line for _, line in hits), f"unexpected hits: {hits}")

            # Cortex-M7 FPv5-D16 object emitting vcvt.f64.f32 / vadd.f64 MUST fail!
            m7_c = t / "bad_m7.c"
            m7_o = t / "bad_m7.o"
            m7_c.write_text("double h(float x) { return (double)x + 1.0; }\n", encoding="utf-8")
            subprocess.run(
                [gcc, "-mcpu=cortex-m7", "-mthumb", "-mfpu=fpv5-d16", "-mfloat-abi=hard", "-O2", "-c", str(m7_c), "-o", str(m7_o)],
                check=True,
            )
            m7_hits = check_float_only.check_file(objdump, str(m7_o))
            self.assertTrue(len(m7_hits) > 0, "check_float_only missed FPv5 .f64 instruction")

            # Cortex-M4 Thumb object referencing RTABI32 double comparison
            # helpers (__aeabi_cdcmpeq, __aeabi_cdcmple, __aeabi_cdrcmple) MUST
            # fail for every helper!
            for helper in ("__aeabi_cdcmpeq", "__aeabi_cdcmple", "__aeabi_cdrcmple"):
                cmp_s = t / f"{helper}.s"
                cmp_o = t / f"{helper}.o"
                cmp_s.write_text(
                    f".syntax unified\n.thumb\n.global f_{helper}\n"
                    f".type f_{helper}, %function\n"
                    f"f_{helper}:\n  bl {helper}\n  bx lr\n",
                    encoding="utf-8",
                )
                subprocess.run(
                    [gcc, "-mcpu=cortex-m4", "-mthumb", "-c", str(cmp_s), "-o", str(cmp_o)],
                    check=True,
                )
                chits = check_float_only.check_file(objdump, str(cmp_o))
                self.assertTrue(
                    any(helper in line for _, line in chits),
                    f"check_float_only missed {helper} in Thumb object: {chits}",
                )


class CheckIhexForbiddenRangesTest(unittest.TestCase):
    @staticmethod
    def _ihex_line(addr16: int, rtype: int, data: bytes) -> str:
        rec = bytes([len(data), (addr16 >> 8) & 0xFF, addr16 & 0xFF, rtype]) + data
        cksum = (-sum(rec)) & 0xFF
        return ":" + (rec + bytes([cksum])).hex().upper()

    def test_sparse_split_hex_skips_reserved_config_sectors(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            good_hex = t / "good.hex"
            good_hex.write_text(
                "\n".join([
                    self._ihex_line(0x0000, 0x04, bytes([0x08, 0x00])),
                    self._ihex_line(0x0000, 0x00, b"\x00\x00\x02\x20"),  # 0x08000000
                    self._ihex_line(0xC000, 0x00, b"\x01\x02\x03\x04"),  # 0x0800C000
                    self._ihex_line(0x0000, 0x01, b""),
                ]) + "\n",
                encoding="utf-8",
            )
            self.assertEqual(
                check_firmware.check_ihex_forbidden_ranges(
                    str(good_hex), [(0x08004000, 0x0800C000)]
                ),
                [],
            )

            bad_hex = t / "bad.hex"
            bad_hex.write_text(
                "\n".join([
                    self._ihex_line(0x0000, 0x04, bytes([0x08, 0x00])),
                    self._ihex_line(0x0000, 0x00, b"\x00\x00\x02\x20"),
                    self._ihex_line(0x4000, 0x00, b"\xFF\xFF\xFF\xFF"),  # overlaps Sector 1!
                    self._ihex_line(0xC000, 0x00, b"\x01\x02\x03\x04"),
                    self._ihex_line(0x0000, 0x01, b""),
                ]) + "\n",
                encoding="utf-8",
            )
            errs = check_firmware.check_ihex_forbidden_ranges(
                str(bad_hex), [(0x08004000, 0x0800C000)]
            )
            self.assertTrue(len(errs) > 0 and "forbidden reserved range" in errs[0])


class CheckNoloadSectionsTest(unittest.TestCase):
    def test_noload_axi_bss_initializer_and_reloc_detection(self) -> None:
        gcc = shutil.which("arm-none-eabi-gcc")
        objdump = shutil.which("arm-none-eabi-objdump")
        if not gcc or not objdump:
            self.skipTest("arm-none-eabi-gcc/objdump not on PATH")

        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            # Zeroed .axi_bss passes.
            ok_c = t / "ok_axi.c"
            ok_o = t / "ok_axi.o"
            ok_c.write_text('__attribute__((section(".axi_bss.buf"))) unsigned char buf[64];\n', encoding="utf-8")
            subprocess.run([gcc, "-mcpu=cortex-m7", "-mthumb", "-O2", "-c", str(ok_c), "-o", str(ok_o)], check=True)
            self.assertEqual(check_firmware.check_noload_sections(objdump, str(ok_o), check_relocs=True), [])

            # Non-zero static initializer in .axi_bss MUST fail!
            nz_c = t / "nz_axi.c"
            nz_o = t / "nz_axi.o"
            nz_c.write_text('__attribute__((section(".axi_bss.bad"))) unsigned int bad = 1U;\n', encoding="utf-8")
            subprocess.run([gcc, "-mcpu=cortex-m7", "-mthumb", "-O2", "-c", str(nz_c), "-o", str(nz_o)], check=True)
            errs = check_firmware.check_noload_sections(objdump, str(nz_o), check_relocs=True)
            self.assertTrue(any("non-zero" in e for e in errs), f"expected non-zero error, got: {errs}")

            # Static pointer relocation in .axi_bss MUST fail!
            rel_c = t / "rel_axi.c"
            rel_o = t / "rel_axi.o"
            rel_c.write_text('extern int x; __attribute__((section(".axi_bss.ptr"))) int* p = &x;\n', encoding="utf-8")
            subprocess.run([gcc, "-mcpu=cortex-m7", "-mthumb", "-O2", "-c", str(rel_c), "-o", str(rel_o)], check=True)
            rerrs = check_firmware.check_noload_sections(objdump, str(rel_o), check_relocs=True)
            self.assertTrue(any("relocations" in e for e in rerrs), f"expected relocations error, got: {rerrs}")


if __name__ == "__main__":
    unittest.main()
