#!/usr/bin/env python3
# SPDX-License-Identifier: MPL-2.0
"""Writes legal/NOTICE.txt: the notices this application's package carries.

Ours (MPL-2.0); the fonts of our texts' Chinese and Japanese characters and
of the large figures (src/fonts: Noto Sans CJK and Montserrat, SIL OFL 1.1);
then the NBT App SDK's third-party notices (NBT_SDK_DIR, default ../sdk),
with its UI kit's: LVGL and the kit's fonts; and picolibc, which the NBT
toolchain's runtime links statically (NBT_TOOLCHAIN, default the SDK's
installed release). Every text is read from the pinned sources. Run again when
a dependency, the SDK or the toolchain changes; `make test` fails when the file
is out of date (tests/test_package.py).
"""
import os
import subprocess
import sys
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[1]
SDK = Path(os.environ.get("NBT_SDK_DIR", ROOT.parent / "sdk"))
FONTS = ROOT / "src/fonts"
RULE = "\n" + "=" * 72 + "\n\n"

HEADER = """NBTFoundry

NBTFoundry nf-gauges
Copyright (c) 2026 Fabien Poussin
Original software: MPL-2.0. You may redistribute and modify it under that license.
This software comes WITHOUT ANY WARRANTY, to the extent permitted by law.
Original NBTFoundry artwork: MPL-2.0. Trademark rights are separate.
Source: https://github.com/NBTFoundry/nf-gauges
When redistributing binaries, include applicable notices and provide the source required by the component licenses.
"""


def toolchain() -> Path:
    if os.environ.get("NBT_TOOLCHAIN"):
        return Path(os.environ["NBT_TOOLCHAIN"])
    version = re.search(r"^NBT_TOOLCHAIN_VERSION := (\S+)", (SDK / "module/flags.mk").read_text(), re.M)
    return SDK / "toolchain" / f"nbt-toolchain-{version.group(1)}"


def main():
    runtime = toolchain() / "share/licenses/picolibc"
    if not runtime.is_dir():
        sys.exit(f"no picolibc notices in {runtime}: run make toolchain in the SDK or set NBT_TOOLCHAIN")
    sdk = subprocess.run([sys.executable, str(SDK / "tools/third_party_notices.py")], check=True,
                         capture_output=True, text=True).stdout
    parts = [
        HEADER,
        "Head-unit risk and disclaimer\n\n" + (ROOT / "DISCLAIMER.md").read_text().split("\n", 1)[1],
        "MPL-2.0\n\n" + (ROOT / "LICENSES/MPL-2.0.txt").read_text(),
        "The fonts of our texts' Chinese and Japanese characters and of the large figures (src/fonts), made by\n"
        "the SDK's tools/make_ui_fonts.py from Noto Sans CJK and Montserrat Medium (LVGL's copy, in the SDK):\n"
        "Modified Versions of that Font Software under the SIL Open Font License 1.1\n\n"
        + (FONTS / "OFL-NotoSansCJK.txt").read_text() + RULE.lstrip("\n") + (FONTS / "OFL-Montserrat.txt").read_text(),
        sdk,
        "picolibc, the C library of the NBT toolchain's runtime, linked statically "
        "(https://github.com/picolibc/picolibc)\n\n"
        + (runtime / "COPYING.picolibc").read_text() + RULE.lstrip("\n")
        + "picolibc's newlib-derived parts\n\n" + (runtime / "COPYING.NEWLIB").read_text(),
    ]
    text = "\n\n" + RULE.join(p.rstrip("\n") + "\n" for p in parts)
    out = ROOT / "legal/NOTICE.txt"
    if "--check" in sys.argv:
        if not out.exists() or out.read_text() != text:
            sys.exit("legal/NOTICE.txt is out of date: run make notice")
        return
    out.parent.mkdir(exist_ok=True)
    out.write_text(text)
    print("legal/NOTICE.txt: %d sections" % len(parts))


if __name__ == "__main__":
    main()
