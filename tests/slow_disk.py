# SPDX-License-Identifier: MPL-2.0
"""A disk that stands still while the application saves, and the heartbeat as NBT Manager sees it:
it ends an application that is silent for 3 s."""
import os
import subprocess
import threading
import time
from pathlib import Path

SOURCE = r"""
#define _GNU_SOURCE
#include <dlfcn.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
int rename(const char *from, const char *to) {
    static int (*real)(const char *, const char *);
    if (!real) real = (int (*)(const char *, const char *))dlsym(RTLD_NEXT, "rename");
    const char *ms = getenv("SLOW_RENAME_MS");
    if (ms) usleep((useconds_t)atoi(ms) * 1000);
    return real(from, to);
}
"""


def slow_rename(folder, ms):
    """The environment under which each rename() takes `ms`."""
    source, library = Path(folder) / "slow.c", Path(folder) / "slow.so"
    source.write_text(SOURCE)
    subprocess.run([os.environ.get("CC", "cc"), "-shared", "-fPIC", "-o", library, source, "-ldl"], check=True)
    return {"LD_PRELOAD": str(library), "SLOW_RENAME_MS": str(ms)}


class Heartbeat(threading.Thread):
    """The application's ready pipe: `args` and `fds` for its start, `longest` its longest silence."""

    def __init__(self, folder):
        super().__init__(daemon=True)
        self.read_fd, self.write_fd = os.pipe()
        self.lease = os.open(Path(folder) / "lease", os.O_RDWR | os.O_CREAT, 0o600)
        self.args = ("--ready-fd", str(self.write_fd), "--lease-fd", str(self.lease))
        self.fds = (self.write_fd, self.lease)
        self.last, self.longest = None, 0.0

    def started(self):
        for fd in self.fds:
            os.close(fd)
        self.start()
        return self

    def run(self):
        while os.read(self.read_fd, 64):
            now = time.monotonic()
            if self.last is not None:
                self.longest = max(self.longest, now - self.last)
            self.last = now
        os.close(self.read_fd)
