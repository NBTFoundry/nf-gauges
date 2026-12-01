#!/usr/bin/env python3
# SPDX-License-Identifier: MPL-2.0
"""Prints the "first frame <digest>" line of the desktop build's health check
(NBT_LAUNCH=check, as NBT Manager runs it after an install): make vm-test
expects the car's build to print the same in the QNX 6.5 VM.

    tools/first_frame.py build/<the desktop build>
"""
import os
import re
import select
import subprocess
import sys
import tempfile
import time


def main(app):
    with tempfile.TemporaryDirectory() as data:
        lease = os.open(os.path.join(data, "lease"), os.O_CREAT | os.O_RDWR, 0o600)
        ready_read, ready_write = os.pipe()
        env = {"NBT_LAUNCH": "check", "NBT_DATA_DIR": data, "PATH": os.environ.get("PATH", "")}
        proc = subprocess.Popen([app, "--ready-fd", str(ready_write), "--lease-fd", str(lease)],
                                env=env, pass_fds=(ready_write, lease), stdout=subprocess.DEVNULL,
                                stderr=subprocess.PIPE)
        os.close(ready_write)
        seen, found = b"", None
        deadline = time.monotonic() + 20
        try:
            while found is None and time.monotonic() < deadline:
                readable, _, _ = select.select([proc.stderr], [], [], 1.0)
                if not readable:
                    continue
                chunk = os.read(proc.stderr.fileno(), 4096)
                if not chunk:
                    break
                seen += chunk
                match = re.search(rb"first frame [0-9a-f]{8}", seen)
                if match:
                    found = match.group(0).decode()
        finally:
            proc.terminate()
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
            os.close(ready_read)
            os.close(lease)
    if found is None:
        sys.stderr.write(seen.decode(errors="replace")[-2000:])
        sys.exit("first_frame: no first frame line from " + app)
    print(found)


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit("usage: first_frame.py <app>")
    main(sys.argv[1])
