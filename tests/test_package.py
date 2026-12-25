# SPDX-License-Identifier: MPL-2.0
"""The signed package's declaration (with a throwaway key) and the notices
being current."""

import os
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
MGR_DIR = Path(os.environ.get("NBT_MGR_DIR", ROOT.parent / "manager"))


class NoticeTest(unittest.TestCase):
    def test_notice_is_current(self):
        if not (ROOT.parent / "sdk/tools/third_party_notices.py").exists() and "NBT_SDK_DIR" not in os.environ:
            self.skipTest("no SDK checkout for its notices")
        check = subprocess.run([sys.executable, str(ROOT / "tools/make_notice.py"), "--check"],
                               capture_output=True, text=True)
        if check.returncode and "no picolibc notices" in check.stderr:
            self.skipTest("no NBT toolchain for its notices")
        self.assertEqual(check.returncode, 0, check.stderr)


class PackageTest(unittest.TestCase):
    def test_the_package_declares_its_bridge_and_settings(self):
        verify = MGR_DIR / "build" / "nbt-verify"
        if not (MGR_DIR / "tools/package.py").exists() or not verify.exists():
            self.skipTest("the manager's tools/package.py or build/nbt-verify is missing")
        if not shutil.which("openssl"):
            self.skipTest("openssl is missing")
        with tempfile.TemporaryDirectory() as tmp:
            tmp = Path(tmp)
            key, public = tmp / "app.key", tmp / "app.pub"
            subprocess.run(["openssl", "genrsa", "-out", key, "3072"], check=True, capture_output=True)
            subprocess.run(["openssl", "rsa", "-in", key, "-pubout", "-out", public], check=True,
                           capture_output=True)
            # A stand-in for the module: an ARM ELF header and the SDK's NBT
            # ABI note, as the packer wants with `runner`.
            note = struct.pack("<III", 4, 12, 1) + b"NBT\0" + struct.pack("<III", 1, 1, 1)
            elf = bytearray(52)
            elf[:7] = b"\x7fELF\x01\x01\x01"
            struct.pack_into("<HHI", elf, 16, 3, 40, 1)
            struct.pack_into("<I", elf, 28, 52)
            struct.pack_into("<HHH", elf, 40, 52, 32, 1)
            phdr = struct.pack("<IIIIIIII", 4, 84, 0, 0, len(note), len(note), 4, 4)
            binary = tmp / "stand-in.so"
            binary.write_bytes(bytes(elf) + phdr + note)
            subprocess.run(["make", "-s", "-C", str(ROOT), "package", f"BUILD_DIR={tmp}",
                            f"PACKAGE_INPUT={binary}", f"APP_KEY={key}", f"NBT_MGR_DIR={MGR_DIR}",
                            "APP_VERSION=0.1.0", "APP_SEQ=1000"], check=True, capture_output=True)
            out = subprocess.run([str(verify), str(tmp / "gauges-0.1.0.nbt"), str(public), "gauges",
                                  "nbt_6.5_armv7"], check=True, capture_output=True, text=True).stdout
            self.assertIn("app=gauges\n", out)
            self.assertIn("bridge=1.26\n", out)
            self.assertIn("bridge-diag=12:read,13:read,18:read,19:read,29:read\n", out)
            self.assertIn("bridge-uses=show,controller,runner\n", out)
            self.assertIn("bridge-files=csv|1|4\n", out)
            self.assertIn("bridge-optional=status,live-settings,car-data,files,diag,touch,companion,hud,number-keys\n", out)
            # The car-data names are those src/sources.cpp reads.
            sources = (ROOT / "src/sources.cpp").read_text()
            line = [l for l in out.splitlines() if l.startswith("bridge-cds=")][0]
            for name in line.split("=", 1)[1].split(","):
                self.assertIn(f'"{name}"', sources)


if __name__ == "__main__":
    unittest.main()
