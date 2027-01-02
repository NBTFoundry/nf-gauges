# SPDX-License-Identifier: MPL-2.0
"""The desktop build as NBT Manager starts it: the health check without a
window, then user launches under Xvfb reading a fake gateway (fake_gateway.py):
the search, the identification, the standard values, batched reading,
definition files, the alive check, a refused tester address; NBT Manager's
diagnostics (bridge 1.8 `diag`) in place of the gateway, its MOST tunnel; a
window made anew; and the demo."""

import ctypes
import ctypes.util
import os
from pathlib import Path
import re
import select
import shutil
import signal
import socket
import struct
import subprocess
import threading
import tempfile
import time
import unittest

from fake_gateway import DME, FakeGateway
from slow_disk import Heartbeat, slow_rename

ROOT = Path(__file__).resolve().parents[1]
APP = Path(os.environ.get("NBT_GAUGES_APP", ROOT / "build/nbt-gauges-host"))


def read_page(path):
    """The phone page, as NBT Manager's worker reads it: until two reads agree. The
    application rewrites it in place, so one read may catch it halfway."""
    last = None
    while True:
        now = path.read_bytes()
        if now == last:
            return now.decode()
        last = now


def resize_windows(display, width, height):
    """Resizes every top-level window on `display` (the application's, under
    Xvfb without a window manager), as a desktop's window manager would;
    returns how many (libX11 through ctypes)."""
    x11 = ctypes.CDLL(ctypes.util.find_library("X11") or "libX11.so.6")
    ulong, ptr = ctypes.c_ulong, ctypes.c_void_p
    x11.XOpenDisplay.restype, x11.XOpenDisplay.argtypes = ptr, [ctypes.c_char_p]
    x11.XDefaultRootWindow.restype, x11.XDefaultRootWindow.argtypes = ulong, [ptr]
    x11.XQueryTree.argtypes = [ptr, ulong, ctypes.POINTER(ulong), ctypes.POINTER(ulong),
                               ctypes.POINTER(ctypes.POINTER(ulong)), ctypes.POINTER(ctypes.c_uint)]
    x11.XResizeWindow.argtypes = [ptr, ulong, ctypes.c_uint, ctypes.c_uint]
    x11.XSync.argtypes = [ptr, ctypes.c_int]
    x11.XFree.argtypes = [ptr]
    x11.XCloseDisplay.argtypes = [ptr]
    dpy = x11.XOpenDisplay(display.encode())
    if not dpy:
        return 0
    root, parent, count = ulong(), ulong(), ctypes.c_uint()
    children = ctypes.POINTER(ulong)()
    x11.XQueryTree(dpy, x11.XDefaultRootWindow(dpy), ctypes.byref(root), ctypes.byref(parent),
                   ctypes.byref(children), ctypes.byref(count))
    for i in range(count.value):
        x11.XResizeWindow(dpy, children[i], width, height)
    x11.XSync(dpy, 0)
    if children:
        x11.XFree(ctypes.cast(children, ptr))
    x11.XCloseDisplay(dpy)
    return count.value


def xvfb():
    r, w = os.pipe()
    proc = subprocess.Popen(
        ["Xvfb", "-displayfd", str(w), "-screen", "0", "1280x480x24", "-nolisten", "tcp"],
        pass_fds=(w,), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    os.close(w)
    number = b""
    while not number.endswith(b"\n"):
        ready, _, _ = select.select([r], [], [], 10)
        chunk = os.read(r, 1) if ready else b""
        if not chunk:
            break
        number += chunk
    os.close(r)
    return proc, ":" + number.decode().strip()


class Dde7Gateway(FakeGateway):
    """The fake gateway's `edc17` 335d, taking definitions (2C 01) at F303 and no other identifier, as
    BMW's files for it define (issue 29). `adds=False`: a second one takes the place of the first."""

    def __init__(self, adds=True, **kw):
        self.adds = adds
        super().__init__(**kw)

    def answer(self, target, uds):
        if target != DME or uds[:2] != b"\x2c\x01":
            return super().answer(target, uds)
        if uds[2:4] != b"\xf3\x03":
            return b"\x7f\x2c\x31"
        held = self.dynamic.get(0xF303, [])
        answer = super().answer(target, uds)
        if self.adds and answer[0] == 0x6C:
            self.dynamic[0xF303] = held + self.dynamic[0xF303]
        return answer


class App:
    """The application, its log (standard error) read by line."""

    def __init__(self, env, args=(), pass_fds=(), diag_fd=None, page=None, hud_fd=None):
        full = {k: v for k, v in os.environ.items() if not k.startswith("NBT_")}
        full.update(env)
        command = [str(APP), *args]
        if diag_fd is not None:  # as descriptor 10, as the manager gives it
            if diag_fd != 10:
                command = ["bash", "-c", f'exec "$0" "$@" 10<&{diag_fd} {diag_fd}<&-', *command]
            pass_fds = (*pass_fds, diag_fd)
        if hud_fd is not None:  # as descriptor 21
            command = ["bash", "-c", f'exec "$0" "$@" 21<&{hud_fd} {hud_fd}<&-', *command]
            pass_fds = (*pass_fds, hud_fd)
        if page is not None:  # the phone page's file as descriptor 11
            full["NBT_TEST_PAGE"] = str(page)
            command = ["bash", "-c", 'exec "$0" "$@" 11<>"$NBT_TEST_PAGE"', *command]
        self.proc = subprocess.Popen(command, stdout=subprocess.DEVNULL,
                                     stderr=subprocess.PIPE, env=full, pass_fds=pass_fds)
        self.lines, self.seen, self.buf = [], [], b""

    def wait(self, pattern, timeout=20.0):
        regex, deadline = re.compile(pattern), time.monotonic() + timeout
        while True:
            while b"\n" in self.buf:
                raw, self.buf = self.buf.split(b"\n", 1)
                line = raw.decode(errors="replace")
                self.lines.append(line)
                self.seen.append(line)
            for i, line in enumerate(self.lines):
                if regex.search(line):
                    del self.lines[: i + 1]
                    return line
            fd = self.proc.stderr.fileno()
            left = deadline - time.monotonic()
            ready, _, _ = select.select([fd], [], [], max(0.0, left)) if left > 0 else ([], [], [])
            chunk = os.read(fd, 4096) if ready else b""
            if not chunk:
                raise AssertionError(f"no line matching {pattern!r}; saw {self.seen[-30:]!r}")
            self.buf += chunk

    def stop(self):
        if self.proc.poll() is None:
            self.proc.send_signal(signal.SIGTERM)
        _, err = self.proc.communicate(timeout=20)
        self.buf += err
        return self.proc.returncode


@unittest.skipUnless(os.access(APP, os.X_OK), f"{APP} not built")
class HealthCheckTest(unittest.TestCase):
    def test_reports_ready_without_a_window(self):
        """As NBT Manager runs it after an install: the screens are built
        off screen, ready on --ready-fd, then SIGTERM ends it with status 0."""
        with tempfile.TemporaryDirectory() as data:
            lease_fd = os.open(Path(data) / "lease", os.O_CREAT | os.O_RDWR, 0o600)
            rfd, wfd = os.pipe()
            env = {"NBT_LAUNCH": "check", "NBT_DATA_DIR": data}
            app = App(env, ["--ready-fd", str(wfd), "--lease-fd", str(lease_fd)], (wfd, lease_fd))
            os.close(wfd)
            try:
                readable, _, _ = select.select([rfd], [], [], 15.0)
                first = os.read(rfd, 16) if readable else b""
                self.assertTrue(first.startswith(b"R"), f"expected R (ready), got {first!r}")
                app.wait(r"first frame [0-9a-f]{8}")  # make vm-test: the car's must equal it
                app.wait(r"screens ready, 1280x480")
                self.assertEqual(app.stop(), 0, app.seen[-20:])
            finally:
                if app.proc.poll() is None:
                    app.proc.kill()
                os.close(rfd)
                os.close(lease_fd)


@unittest.skipUnless(os.access(APP, os.X_OK), f"{APP} not built")
@unittest.skipUnless(shutil.which("Xvfb"), "Xvfb not installed")
class GatewayTest(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp(prefix="nbt-gauges-"))
        self.files, self.data = self.tmp / "files", self.tmp / "data"
        self.files.mkdir()
        self.data.mkdir()
        self.x, self.display = xvfb()

    def tearDown(self):
        self.x.terminate()
        self.x.wait(timeout=5)
        shutil.rmtree(self.tmp, ignore_errors=True)

    def start(self, gateway, discover=True, known=False, **settings):
        env = {"NBT_LAUNCH": "user", "DISPLAY": self.display, "LIBGL_ALWAYS_SOFTWARE": "1",
               "NBT_DATA_DIR": str(self.data), "NBT_FILES_DIR": str(self.files),
               "NBT_GAUGES_KNOWN_GATEWAY": ""}
        if known:
            env["NBT_GAUGES_KNOWN_GATEWAY"] = "127.0.0.1"
            env["NBT_GAUGES_DIAG_PORT"] = str(gateway.port)
        elif discover:
            env["NBT_GAUGES_DISCOVERY"] = f"127.0.0.1:{gateway.ident_port}"
            env["NBT_GAUGES_DIAG_PORT"] = str(gateway.port)
        else:
            env["NBT_GAUGES_GATEWAY"] = f"127.0.0.1:{gateway.port}"
        env.update({"NBT_SETTING_" + k.upper(): v for k, v in settings.items()})
        app = App(env)
        self.addCleanup(lambda: app.proc.poll() is None and app.proc.kill())
        app.wait(r"screens ready")
        return app

    def gateway(self, **kw):
        gw = (Dde7Gateway if kw.get("edc17") else FakeGateway)(**kw)
        self.addCleanup(gw.close)
        return gw

    def test_graph_mode_survives_restart(self):
        (self.data / "page").write_text("4\n")
        graph = self.data / "graph"
        for initial, key, saved in [("RPM", 1 << 9, "1"), ("60s", 1 << 8, "0")]:
            sender, reader = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
            self.addCleanup(sender.close)
            self.addCleanup(reader.close)
            app = App({"NBT_LAUNCH": "user", "NBT_SETTING_SOURCE": "demo", "DISPLAY": self.display,
                       "LIBGL_ALWAYS_SOFTWARE": "1", "NBT_DATA_DIR": str(self.data),
                       "NBT_BRIDGE_CAPS": "show,controller", "NBT_CONTROLLER_FD": str(reader.fileno())},
                      pass_fds=(reader.fileno(),))
            self.addCleanup(lambda app=app: app.proc.poll() is None and app.proc.kill())
            app.wait(f"page 4, graph {initial}")
            app.wait("screens ready")
            for sequence, keys in enumerate((0, key, 0), 1):
                sender.send(struct.pack("<BBBBIII", 67, 1, 1, 0, sequence, keys, 0))
                time.sleep(0.08)
            deadline = time.monotonic() + 5
            while (not graph.exists() or graph.read_text().strip() != saved) and time.monotonic() < deadline:
                time.sleep(0.02)
            self.assertEqual(graph.read_text().strip(), saved)
            self.assertEqual(app.stop(), 0)

    def test_touch_drag_and_tap_turn_one_page(self):
        sender, reader = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.addCleanup(sender.close)
        self.addCleanup(reader.close)
        app = App({"NBT_LAUNCH": "user", "NBT_SETTING_SOURCE": "demo", "DISPLAY": self.display,
                   "LIBGL_ALWAYS_SOFTWARE": "1", "NBT_DATA_DIR": str(self.data),
                   "NBT_BRIDGE_CAPS": "show,touch", "NBT_TOUCH_FD": str(reader.fileno())},
                  pass_fds=(reader.fileno(),))
        self.addCleanup(lambda: app.proc.poll() is None and app.proc.kill())
        app.wait(r"screens ready")
        page = self.data / "page"

        def touch(seq, points, shown):
            # A finger: down, moved, lifted (the SDK's touch protocol).
            for i, (phase, x, y) in enumerate(points):
                sender.send(struct.pack("<BBBBIHHBBHH", 84, 1, 1, 0, seq + i, 1280, 480, 0, phase, x, y))
            deadline = time.monotonic() + 5
            while (not page.exists() or page.read_text().strip() != shown) and time.monotonic() < deadline:
                time.sleep(0.02)
            self.assertEqual(page.read_text().strip(), shown)

        # Dragged up a quarter of the screen's height: the next page.
        touch(0, ((1, 640, 400), (2, 640, 330), (2, 640, 260), (3, 640, 260)), "1")
        # A tap on the right third: the next one again.
        touch(4, ((1, 1100, 240), (3, 1100, 240)), "2")
        self.assertEqual(app.stop(), 0)
        # The pages were built once and changed in place since.
        self.assertNotIn(b"screens built again", app.buf)
        self.assertFalse([line for line in app.seen if "screens built again" in line])

    def test_finds_the_gateway_and_reads_the_standard_values_batched(self):
        gw = self.gateway()
        app = self.start(gw)
        app.wait(r"dme: gateway found \(address 10\)")
        app.wait(r"dme: diagnostic index 00 00 2b 01")
        line = app.wait(r"dme: standard values: ")
        self.assertIn("05 0b 0c 0e 23 33 34 46 5c", line)
        app.wait(r"dme: 12 f40b answers: c8")
        app.wait(r"dme: 12 f405 answers: 82")
        app.wait(r"dme: 5 fast values in one read \(f300, 10 bytes\)")
        time.sleep(1.0)
        self.assertEqual(app.stop(), 0)
        # The alive check was answered with our tester address.
        self.assertIn(b"\x00\xf4", gw.alive_replies)
        # Only read services, the dynamic identifier cleared when done.
        services = {uds[0] for _, _, uds in gw.requests}
        self.assertLessEqual(services, {0x22, 0x2C})
        self.assertEqual(gw.requests[-1][2], b"\x2c\x03\xf3\x00")
        batched = sum(1 for _, _, uds in gw.requests if uds == b"\x22\xf3\x00")
        self.assertGreater(batched, 10)

    def test_the_known_gateway_address_before_the_broadcast(self):
        # The car blocks the UDP broadcast on the gateway link: the usual
        # address is tried on its TCP port first (here 127.0.0.1).
        gw = self.gateway()
        app = self.start(gw, discover=False, known=True)
        app.wait(r"dme: gateway answered on diagnostic port")
        app.wait(r"dme: 12 f40b answers: c8")
        self.assertEqual(app.stop(), 0)

    def test_the_gateway_other_tools_are_set_to_comes_first(self):
        # /var/opt/hmi/data/ID5/gateway-ip.txt, which other diagnostic tools
        # on the head unit read, names the gateway when it is set.
        gw = self.gateway()
        shared = self.tmp / "gateway-ip.txt"
        shared.write_text(f"127.0.0.1:{gw.port}\n")
        env = {"NBT_LAUNCH": "user", "DISPLAY": self.display, "LIBGL_ALWAYS_SOFTWARE": "1",
               "NBT_DATA_DIR": str(self.data), "NBT_FILES_DIR": str(self.files),
               "NBT_GAUGES_KNOWN_GATEWAY": "", "NBT_GAUGES_GATEWAY_FILE": str(shared)}
        app = App(env)
        self.addCleanup(lambda: app.proc.poll() is None and app.proc.kill())
        app.wait(r"dme: gateway answered on diagnostic port")
        app.wait(r"dme: 12 f40b answers: c8")
        self.assertEqual(app.stop(), 0)

    def test_reads_one_value_per_request_when_batching_is_refused(self):
        gw = self.gateway(batch=False)
        app = self.start(gw, discover=False)
        app.wait(r"dme: 12 f40c answers")
        app.wait(r"dme: no batched reading \(2c 01 f300: request out of range\); one request per "
                 r"value, again in 2 s")
        # Asked again later, each time after a longer wait.
        app.wait(r"dme: no batched reading \(2c 01 f300: request out of range\); one request per "
                 r"value, again in 4 s", timeout=5)
        self.assertEqual(app.stop(), 0)
        singles = {uds for _, _, uds in gw.requests if uds[:2] == b"\x22\xf4"}
        self.assertIn(b"\x22\xf4\x0c", singles)
        defined = [uds for _, _, uds in gw.requests if uds[:2] == b"\x2c\x01"]
        self.assertEqual(len(defined), 2)

    def test_a_batch_the_dme_forgets_is_defined_again(self):
        # The DME forgets its dynamically defined identifiers (as after a
        # reset): the values are read one by one, then batched again.
        gw = self.gateway(forget_after=10)
        app = self.start(gw, discover=False)
        app.wait(r"dme: 5 fast values in one read \(f300, 10 bytes\)")
        app.wait(r"dme: batched read failed \(f300: request out of range, 0 bytes\): one "
                 r"request per value, again in 2 s")
        app.wait(r"dme: 5 fast values in one read \(f300, 10 bytes\)", timeout=5)
        time.sleep(1.0)
        self.assertEqual(app.stop(), 0)
        reads = [uds for _, _, uds in gw.requests if uds[:1] == b"\x22"]
        forgot = len(reads) - reads[::-1].index(b"\x22\xf4\x0c")  # the last single read
        self.assertGreater(reads[forgot:].count(b"\x22\xf3\x00"), 5)
        self.assertGreater(sum(1 for uds in reads if uds == b"\x22\xf4\x0c"), 2)

    def test_definition_file_values_and_refusals(self):
        (self.files / "dme.csv").write_text(
            "id,label,unit,ecu,did,pos,type,mul,div,add,min,max,rate\n"
            "corr1,,,12,4A10,1,s8,0.375,1,0,,\n"
            "wastegate,Wastegate,%,12,5A20,3,u16,100,65535,0,0,100,fast\n"
            "corr2,,,12,4A11,1,s8,0.375,1,0,,\n"
            "broken line\n"
            "flap,Flap,%,12,5A20,1,u8,100,255,0,0,100\n")
        gw = self.gateway()
        app = self.start(gw, discover=False)
        app.wait(r"definitions: dme\.csv: 4 values")
        app.wait(r"definitions: dme\.csv line 5: expected")
        app.wait(r"dme: 12 4a11 refused \(request out of range\): left out")
        app.wait(r"dme: 7 fast values in one read \(f300, 13 bytes\)")
        time.sleep(1.0)
        self.assertEqual(app.stop(), 0)
        # The fast definitions that answer joined the batch at their positions;
        # a custom value without a rate is read in turn, not every cycle.
        defined = [uds for _, _, uds in gw.requests if uds[:2] == b"\x2c\x01"][-1]
        self.assertIn(b"\x4a\x10\x01\x01", defined)
        self.assertIn(b"\x5a\x20\x03\x02", defined)
        self.assertNotIn(b"\x5a\x20\x01\x01", defined)
        self.assertNotIn(b"\x4a\x11", defined)
        batched = sum(1 for _, _, uds in gw.requests if uds == b"\x22\xf3\x00")
        in_turn = sum(1 for _, _, uds in gw.requests if uds == b"\x22\x5a\x20")
        self.assertGreater(in_turn, 1)  # the first reading, then in turn
        self.assertLess(in_turn * 2, batched)

    def test_boost_target_from_an_absolute_pressure(self):
        # boost_target_abs: the DME's 180 kPa absolute, less its barometric
        # pressure (100 kPa): 0.80 bar on FUEL & AIR.
        (self.files / "dme.csv").write_text("boost_target_abs,,,12,5A30,1,u16,1,100,0,,\n")
        gw = self.gateway()
        page = self.tmp / "phone"
        page.write_bytes(b"")
        (self.data / "page").write_text("1\n")  # FUEL & AIR
        env = {"NBT_LAUNCH": "user", "DISPLAY": self.display, "LIBGL_ALWAYS_SOFTWARE": "1",
               "NBT_DATA_DIR": str(self.data), "NBT_FILES_DIR": str(self.files),
               "NBT_GAUGES_KNOWN_GATEWAY": "", "NBT_GAUGES_GATEWAY": f"127.0.0.1:{gw.port}",
               "NBT_BRIDGE_CAPS": "show,companion", "NBT_COMPANION_FD": "11",
               "NBT_COMPANION_EVENTS": str(self.tmp / "events")}
        app = App(env, page=page)
        self.addCleanup(lambda: app.proc.poll() is None and app.proc.kill())
        app.wait(r"definitions: dme\.csv: 1 values")
        app.wait(r"dme: 12 5a30 answers: 46 50")
        deadline = time.monotonic() + 10
        while "text\tBOOST TARGET: 0.80 bar\n" not in read_page(page):
            if time.monotonic() > deadline:
                raise AssertionError(read_page(page))
            time.sleep(0.05)
        self.assertEqual(app.stop(), 0)
        # Read every cycle, in the batch.
        defined = [uds for _, _, uds in gw.requests if uds[:2] == b"\x2c\x01"][-1]
        self.assertIn(b"\x5a\x30\x01\x02", defined)

    def test_battery_charge_fuel_and_range_on_more(self):
        # battery_soc: no PID gives it; a definition file's value on MORE.
        # The fuel left and the range: iDrive's car data, after it.
        (self.files / "dme.csv").write_text("battery_soc,,,12,5A40,1,u8,1,1,0,,\n")
        cds = self.tmp / "cds"
        cds.mkdir()
        (cds / "nbt-bridge1-cds-sensors.fuel").write_text(
            '1 {"fuel":{"range":522,"reserve":0,"tanklevel":41}}\n')
        gw = self.gateway()
        page = self.tmp / "phone"
        page.write_bytes(b"")
        (self.data / "page").write_text("5\n")  # MORE
        env = {"NBT_LAUNCH": "user", "DISPLAY": self.display, "LIBGL_ALWAYS_SOFTWARE": "1",
               "NBT_DATA_DIR": str(self.data), "NBT_FILES_DIR": str(self.files),
               "NBT_GAUGES_KNOWN_GATEWAY": "", "NBT_GAUGES_GATEWAY": f"127.0.0.1:{gw.port}",
               "NBT_CDS_DIR": str(cds),
               "NBT_BRIDGE_CAPS": "show,companion", "NBT_COMPANION_FD": "11",
               "NBT_COMPANION_EVENTS": str(self.tmp / "events")}
        app = App(env, page=page)
        self.addCleanup(lambda: app.proc.poll() is None and app.proc.kill())
        app.wait(r"definitions: dme\.csv: 1 values")
        deadline = time.monotonic() + 10
        wanted = ("text\tBATTERY CHARGE: 82 %\ntext\tFUEL LEVEL: 41 l\ntext\tRANGE: 522 km\n",)
        while not all(w in read_page(page) for w in wanted):
            if time.monotonic() > deadline:
                raise AssertionError(read_page(page))
            time.sleep(0.05)
        self.assertEqual(app.stop(), 0)

    def test_wheel_speeds_from_another_ecu_and_one_that_never_answers(self):
        (self.files / "chassis.csv").write_text(
            "id,label,unit,ecu,did,pos,type,mul,div,add,min,max\n"
            "wheel_fl,,,29,4D10,1,u16,1,100,0,,\n"
            "wheel_fr,,,29,4D10,3,u16,1,100,0,,\n"
            "wheel_rl,,,29,4D10,5,u16,1,100,0,,\n"
            "wheel_rr,,,29,4D10,7,u16,1,100,0,,\n"
            "front_share,,,19,4D20,1,u8,100,255,0,,\n")
        gw = self.gateway()
        app = self.start(gw, discover=False)
        app.wait(r"definitions: chassis\.csv: 5 values")
        app.wait(r"dme: 29 4d10 answers: 13 88 13 88 15 7c 15 7c")
        app.wait(r"dme: 5 fast values in one read")
        app.wait(r"dme: 19 4d20: no answer: left out")
        time.sleep(1.0)
        self.assertEqual(app.stop(), 0)
        self.assertEqual(sum(1 for l in app.seen if "29 4d10 answers" in l), 1)
        # The four speeds in one request each cycle (the file's: the built-in
        # DBE4 never asked); the absent ECU asked three times, then left
        # alone; the batch only for the DME.
        dsc = [uds for _, target, uds in gw.requests if target == 0x29]
        self.assertGreater(len(dsc), 5)
        self.assertEqual(set(dsc), {b"\x22\x4d\x10"})
        self.assertEqual(sum(1 for _, target, _ in gw.requests if target == 0x19), 3)
        self.assertTrue(all(target == 0x12 for _, target, uds in gw.requests if uds[0] == 0x2C))

    def test_built_in_wheel_speeds_and_the_gear_with_the_dme_alone(self):
        # Data source "dme", no definition file: the DSC's wheel speeds
        # (built in) and iDrive's gear, drive mode and steering on
        # TRANSMISSION; iDrive's torque left out (the DME's engine values only).
        gw = self.gateway(wheels=True)
        cds = self.tmp / "cds"
        cds.mkdir()
        for name, value in (("driving.gear", '{"gear":7}'), ("driving.mode", '{"mode":2}'),
                            ("driving.steeringWheel", '{"steeringWheel":{"angle":-12.0,"speed":0.0,"error":0}}'),
                            ("engine.torque", '{"torque":250}')):
            (cds / f"nbt-bridge1-cds-{name}").write_text(f"1 {value}\n")
        page = self.tmp / "phone"
        page.write_bytes(b"")
        (self.data / "page").write_text("4\n")  # TRANSMISSION
        env = {"NBT_LAUNCH": "user", "DISPLAY": self.display, "LIBGL_ALWAYS_SOFTWARE": "1",
               "NBT_DATA_DIR": str(self.data), "NBT_FILES_DIR": str(self.files),
               "NBT_GAUGES_KNOWN_GATEWAY": "", "NBT_GAUGES_GATEWAY": f"127.0.0.1:{gw.port}",
               "NBT_SETTING_SOURCE": "dme", "NBT_CDS_DIR": str(cds),
               "NBT_BRIDGE_CAPS": "show,companion", "NBT_COMPANION_FD": "11",
               "NBT_COMPANION_EVENTS": str(self.tmp / "events")}
        app = App(env, page=page)
        self.addCleanup(lambda: app.proc.poll() is None and app.proc.kill())
        app.wait(r"dme: 29 dbe4 answers: 13 88 13 88 15 7c 15 7c")
        deadline = time.monotonic() + 10
        wanted = ("text\tGEAR: D3\n", "text\tDRIVE MODE: COMFORT\n", "text\tFRONT LEFT: 50 km/h\n",
                  "text\tREAR RIGHT: 55 km/h\n", "text\tSTEERING: -12")
        while not all(w in read_page(page) for w in wanted):
            if time.monotonic() > deadline:
                raise AssertionError(read_page(page))
            time.sleep(0.05)
        self.assertNotIn("TORQUE", read_page(page))
        self.assertIn("text\tValues from: DME ", read_page(page))
        time.sleep(1.0)
        self.assertEqual(app.stop(), 0)
        # The four speeds in one request each cycle.
        dsc = [uds for _, target, uds in gw.requests if target == 0x29]
        self.assertGreater(len(dsc), 5)
        self.assertEqual(set(dsc), {b"\x22\xdb\xe4"})

    def test_built_in_wheel_speeds_a_dsc_that_refuses(self):
        # The DSC refuses DBE4 (the built-in wheel speeds): asked once, left
        # out, the DME read on.
        gw = self.gateway()
        app = self.start(gw, discover=False)
        app.wait(r"dme: 29 dbe4 refused \(request out of range\): left out")
        app.wait(r"dme: 18 da27 refused \(request out of range\): left out")
        app.wait(r"dme: 18 4423 refused \(request out of range\): left out")
        app.wait(r"dme: 18 da12 refused \(request out of range\): left out")
        app.wait(r"dme: 5 fast values in one read \(f300, 10 bytes\)")
        time.sleep(1.0)
        self.assertEqual(app.stop(), 0)
        self.assertEqual(sum(1 for _, target, _ in gw.requests if target == 0x29), 1)
        self.assertEqual(sum(1 for _, target, _ in gw.requests if target == 0x18), 3)
        self.assertGreater(sum(1 for _, _, uds in gw.requests if uds == b"\x22\xf3\x00"), 10)

    def transmission(self, gw, mode, first="4"):
        """Gauges on TRANSMISSION (or page `first`) with iDrive's gear 3 and drive mode `mode`,
        its phone page's file."""
        cds = self.tmp / "cds"
        cds.mkdir()
        for name, value in (("driving.gear", '{"gear":7}'), ("driving.mode", f'{{"mode":{mode}}}')):
            (cds / f"nbt-bridge1-cds-{name}").write_text(f"1 {value}\n")
        page = self.tmp / "phone"
        page.write_bytes(b"")
        (self.data / "page").write_text(first + "\n")  # 4: TRANSMISSION
        env = {"NBT_LAUNCH": "user", "DISPLAY": self.display, "LIBGL_ALWAYS_SOFTWARE": "1",
               "NBT_DATA_DIR": str(self.data), "NBT_FILES_DIR": str(self.files),
               "NBT_GAUGES_KNOWN_GATEWAY": "", "NBT_GAUGES_GATEWAY": f"127.0.0.1:{gw.port}",
               "NBT_CDS_DIR": str(cds), "NBT_BRIDGE_CAPS": "show,companion",
               "NBT_COMPANION_FD": "11", "NBT_COMPANION_EVENTS": str(self.tmp / "events")}
        app = App(env, page=page)
        self.addCleanup(lambda: app.proc.poll() is None and app.proc.kill())
        return app, page

    def choose(self, sequence, name):
        (self.tmp / "events.new").write_text(f"{sequence}\tpage\t{name}\n")
        os.rename(self.tmp / "events.new", self.tmp / "events")

    def wait_text(self, page, text, timeout=10.0):
        deadline = time.monotonic() + timeout
        while text not in read_page(page):
            if time.monotonic() > deadline:
                raise AssertionError(f"{text!r} not in:\n{read_page(page)}")
            time.sleep(0.05)

    def test_built_in_gearbox_tells_m_and_s_from_d(self):
        # An 8HP's selector lever (DA27) and shift program (4423), read in
        # turn: M in the M/S gate without a sport program, S with one, D with
        # the lever in its middle, whatever iDrive's drive mode (SPORT) says.
        gw = self.gateway(gearbox=(6, 0, 84))
        app, page = self.transmission(gw, mode=4)
        app.wait(r"dme: 18 da27 answers: 00 04 00 06 00 00")
        self.wait_text(page, "text\tGEAR: M3\n")
        gw.gearbox = (6, 2, 84)
        self.wait_text(page, "text\tGEAR: S3\n")
        gw.gearbox = (0, 0, 84)
        self.wait_text(page, "text\tGEAR: D3\n")
        gw.gearbox = (5, 0, 84)  # M+ tapped: still M
        self.wait_text(page, "text\tGEAR: M3\n")
        self.assertEqual(app.stop(), 0)
        # In turn with the slow values: fewer reads than the DME's batch.
        gearbox = [uds for _, target, uds in gw.requests if target == 0x18]
        self.assertEqual(set(gearbox), {b"\x22\xda\x27", b"\x22\x44\x23", b"\x22\xda\x12"})
        self.assertLess(len(gearbox), sum(1 for _, _, uds in gw.requests if uds == b"\x22\xf3\x00"))

    def test_sport_program_is_s_with_the_lever_at_m(self):
        # A G01's lever says 7 (M) in the whole M/S gate: the program tells S, which was shown as M.
        gw = self.gateway(gearbox=(7, 2, 84))
        app, page = self.transmission(gw, mode=0)
        self.wait_text(page, "text\tGEAR: S3\n")
        gw.gearbox = (7, 0, 84)
        self.wait_text(page, "text\tGEAR: M3\n")
        gw.gearbox = (0, 0, 84)
        self.wait_text(page, "text\tGEAR: D3\n")
        self.assertEqual(app.stop(), 0)

    def test_built_in_gearbox_oil(self):
        # An 8HP's oil temperature (DA12, less 48), followed as it warms up; an
        # owner's own line takes its place, the lever and program stay.
        gw = self.gateway(gearbox=(0, 0, 84))
        app, page = self.transmission(gw, mode=4)
        app.wait(r"dme: 18 da12 answers: 00 84")
        self.wait_text(page, "text\tGEARBOX OIL: 84 \u00b0C\n")
        gw.gearbox = (0, 0, 101)
        self.wait_text(page, "text\tGEARBOX OIL: 101 \u00b0C\n")
        self.assertEqual(app.stop(), 0)

    def test_built_in_gearbox_of_another_layout_is_left_out(self):
        # Another gearbox gives DA27, 4423 and DA12 other layouts: left out, the
        # gear from iDrive's drive mode as without a gearbox.
        gw = self.gateway(gearbox="other")
        app, page = self.transmission(gw, mode=4)
        app.wait(r"dme: 18 da27: length 2, not 6: left out")
        app.wait(r"dme: 18 4423: length 1, not 2: left out")
        app.wait(r"dme: 18 da12: length 1, not 2: left out")
        self.wait_text(page, "text\tGEAR: S3\n")
        self.assertNotIn("GEARBOX OIL", read_page(page))
        time.sleep(1.0)
        self.assertEqual(app.stop(), 0)
        self.assertEqual(sum(1 for _, target, _ in gw.requests if target == 0x18), 3)

    def test_through_the_managers_diagnostics_when_granted(self):
        # The manager's side of NBT_DIAG_FD=10: requests to the ECUs of the
        # package's policy answered (from the fake car), others refused.
        (self.files / "chassis.csv").write_text(
            "id,label,unit,ecu,did,pos,type,mul,div,add,min,max\n"
            "wheel_fl,,,29,4D10,1,u16,1,100,0,,\n"
            "front_share,,,19,4D20,1,u8,100,255,0,,\n")
        gw = self.gateway()
        ours, theirs = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.addCleanup(ours.close)
        asked = []

        def manager():
            while True:
                try:
                    data = ours.recv(2048)
                except OSError:
                    return
                if not data:
                    return
                ecu, uds = data[1], data[6:]
                asked.append((ecu, uds))
                answer = gw.answer(ecu, uds) if ecu in (0x12, 0x29) else None
                status = 0 if answer else 2 if ecu not in (0x12, 0x29) else 1
                ours.send(b"\x81" + bytes([ecu]) + data[2:4] + bytes([status, 1]) +
                          (answer or b""))

        threading.Thread(target=manager, daemon=True).start()
        env = {"NBT_LAUNCH": "user", "DISPLAY": self.display, "LIBGL_ALWAYS_SOFTWARE": "1",
               "NBT_DATA_DIR": str(self.data), "NBT_FILES_DIR": str(self.files),
               "NBT_GAUGES_KNOWN_GATEWAY": "", "NBT_DIAG_FD": "10"}
        app = App(env, diag_fd=theirs.fileno())
        theirs.close()
        self.addCleanup(lambda: app.proc.poll() is None and app.proc.kill())
        app.wait(r"dme: through NBT Manager's diagnostics")
        app.wait(r"dme: NBT Manager answers through the car's gateway")
        app.wait(r"dme: diagnostic index 00 00 2b 01")
        app.wait(r"dme: 12 f40b answers: c8")
        app.wait(r"dme: 29 4d10 answers: 13 88")
        app.wait(r"dme: 19 4d20: not in this package's diagnostics policy: left out")
        app.wait(r"dme: \d+ fast values in one read")
        self.assertEqual(app.stop(), 0)
        # Nothing of our own on the gateway; a refused ECU asked once.
        self.assertEqual(gw.requests, [])
        self.assertEqual(sum(1 for ecu, _ in asked if ecu == 0x19), 1)
        self.assertEqual(asked[-1], (0x12, b"\x2c\x03\xf3\x00"))

    def test_through_the_managers_most_tunnel(self):
        # The manager without a gateway (its MOST tunnel): the DME answers, a
        # unit the tunnel does not reach and requests over 16 bytes get no
        # route. That unit is left out; the DME's reading goes on, its fast
        # values batched three to an identifier (a 16-byte definition).
        (self.files / "chassis.csv").write_text(
            "id,label,unit,ecu,did,pos,type,mul,div,add,min,max\n"
            "front_share,,,19,4D20,1,u8,100,255,0,,\n")
        gw = self.gateway()
        ours, theirs = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.addCleanup(ours.close)
        asked = []

        def manager():
            while True:
                try:
                    data = ours.recv(2048)
                except OSError:
                    return
                if not data:
                    return
                ecu, uds = data[1], data[6:]
                asked.append((ecu, uds))
                answer = gw.answer(ecu, uds) if ecu == 0x12 and len(uds) <= 16 else None
                status = 0 if answer else 1 if ecu == 0x12 and len(uds) <= 16 else 3
                ours.send(b"\x81" + bytes([ecu]) + data[2:4] + bytes([status, 2]) +
                          (answer or b""))

        threading.Thread(target=manager, daemon=True).start()
        env = {"NBT_LAUNCH": "user", "DISPLAY": self.display, "LIBGL_ALWAYS_SOFTWARE": "1",
               "NBT_DATA_DIR": str(self.data), "NBT_FILES_DIR": str(self.files),
               "NBT_GAUGES_KNOWN_GATEWAY": "", "NBT_DIAG_FD": "10"}
        app = App(env, diag_fd=theirs.fileno())
        theirs.close()
        self.addCleanup(lambda: app.proc.poll() is None and app.proc.kill())
        app.wait(r"dme: through NBT Manager's diagnostics")
        app.wait(r"dme: NBT Manager answers through the MOST link")
        app.wait(r"dme: 19 4d20: NBT Manager has no route to this ECU: left out")
        app.wait(r"dme: 3 fast values in one read \(f300, \d+ bytes\)")
        app.wait(r"dme: 2 fast values in one read \(f301, \d+ bytes\)")
        time.sleep(1.0)
        reads = sum(1 for ecu, uds in asked if ecu == 0x12 and uds[:1] == b"\x22")
        time.sleep(1.0)
        self.assertGreater(sum(1 for ecu, uds in asked if ecu == 0x12 and uds[:1] == b"\x22"), reads)
        self.assertEqual(app.stop(), 0)
        # One session: the unit without a route ended neither it nor the reading.
        self.assertEqual(sum(1 for line in app.seen if "through NBT Manager's diagnostics" in line), 1)
        self.assertFalse([line for line in app.seen if "no batched reading" in line])
        self.assertEqual(sum(1 for ecu, _ in asked if ecu == 0x19), 1)
        self.assertEqual(gw.requests, [])
        # Nothing longer than the tunnel carries; both identifiers read every
        # cycle and cleared when done.
        self.assertTrue(all(len(uds) <= 16 for _, uds in asked), max(len(uds) for _, uds in asked))
        self.assertGreater(sum(1 for _, uds in asked if uds == b"\x22\xf3\x00"), 5)
        self.assertGreater(sum(1 for _, uds in asked if uds == b"\x22\xf3\x01"), 5)
        self.assertEqual(asked[-2:], [(0x12, b"\x2c\x03\xf3\x00"), (0x12, b"\x2c\x03\xf3\x01")])

    def test_batches_planned_again_when_the_manager_moves_to_its_most_tunnel(self):
        # The gateway answers at first, then goes away: NBT Manager carries on
        # through its MOST tunnel (16 bytes a request at most), and the
        # batches are planned again for it.
        gw = self.gateway()
        ours, theirs = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.addCleanup(ours.close)
        asked, most = [], threading.Event()

        def manager():
            while True:
                try:
                    data = ours.recv(2048)
                except OSError:
                    return
                if not data:
                    return
                ecu, uds = data[1], data[6:]
                via = 2 if most.is_set() else 1
                asked.append((via, uds))
                fits = via == 1 or len(uds) <= 16
                answer = gw.answer(ecu, uds) if ecu == 0x12 and fits else None
                status = 0 if answer else 1 if fits else 3
                ours.send(b"\x81" + bytes([ecu]) + data[2:4] + bytes([status, via]) +
                          (answer or b""))

        threading.Thread(target=manager, daemon=True).start()
        env = {"NBT_LAUNCH": "user", "DISPLAY": self.display, "LIBGL_ALWAYS_SOFTWARE": "1",
               "NBT_DATA_DIR": str(self.data), "NBT_FILES_DIR": str(self.files),
               "NBT_GAUGES_KNOWN_GATEWAY": "", "NBT_DIAG_FD": "10"}
        app = App(env, diag_fd=theirs.fileno())
        theirs.close()
        self.addCleanup(lambda: app.proc.poll() is None and app.proc.kill())
        app.wait(r"dme: NBT Manager answers through the car's gateway")
        app.wait(r"dme: 5 fast values in one read \(f300, 10 bytes\)")
        most.set()
        app.wait(r"dme: NBT Manager answers through the MOST link")
        app.wait(r"dme: the way to the DME changed: batches planned again")
        app.wait(r"dme: 3 fast values in one read \(f300, \d+ bytes\)")
        app.wait(r"dme: 2 fast values in one read \(f301, \d+ bytes\)")
        time.sleep(0.5)
        self.assertEqual(app.stop(), 0)
        self.assertTrue(all(len(uds) <= 16 for via, uds in asked if via == 2))
        self.assertGreater(sum(1 for via, uds in asked if via == 2 and uds == b"\x22\xf3\x01"), 2)

    def test_obd_mode01_when_the_dme_has_no_standard_identifiers(self):
        gw = self.gateway(uds_obd=False)
        app = self.start(gw, discover=False)
        app.wait(r"dme: no standard values \(22 f400: request out of range\)")
        line = app.wait(r"dme: standard values \(OBD mode 01\): ")
        self.assertIn("05 0b 0c 0e 23 33 34 46 5c", line)
        app.wait(r"dme: 12 01 0b answers: c8")
        app.wait(r"dme: reading")
        time.sleep(1.0)
        self.assertEqual(app.stop(), 0)
        services = {uds[0] for _, _, uds in gw.requests}
        self.assertLessEqual(services, {0x01, 0x22, 0x2C})
        # The fast values several to a request, never more than six.
        multi = [uds for _, _, uds in gw.requests if uds[0] == 0x01 and len(uds) > 2]
        self.assertGreater(len(multi), 10)
        self.assertTrue(all(len(uds) <= 7 for uds in multi))
        # The values read in turn too (coolant 05, ambient 46, oil 5c): a turn
        # is a cycle or two, not one cycle per value (car, 0.6.0: 3 s a turn,
        # each value shown for 2 s and "--" for 1 s).
        slow = [uds for uds in multi if 0x05 in uds[1:]]
        self.assertGreater(len(slow), 3)
        self.assertTrue(all(0x46 in uds[1:] and 0x5C in uds[1:] for uds in slow), slow[:3])
        # No dynamic identifier built from identifiers it does not have.
        self.assertFalse(any(uds[:2] == b"\x2c\x01" for _, _, uds in gw.requests))

    def test_one_pid_per_request_when_the_dme_answers_only_the_first(self):
        gw = self.gateway(uds_obd=False, multi=False)
        app = self.start(gw, discover=False)
        app.wait(r"dme: one OBD value per request \(01 [0-9a-f ]+: 1 of \d answered\)")
        time.sleep(0.5)
        singles = sum(1 for _, _, uds in gw.requests if uds == b"\x01\x0c")
        time.sleep(1.0)
        self.assertGreater(sum(1 for _, _, uds in gw.requests if uds == b"\x01\x0c"), singles + 3)
        self.assertEqual(app.stop(), 0)
        self.assertEqual(sum(1 for line in app.seen if "one OBD value per request" in line), 1)

    def test_obd_mode01_diesel_reads_what_its_bitmaps_list(self):
        # The 520d (B47) answers only mode 01: the PIDs its support bitmaps
        # list are read, those another one gives better are left out, the
        # engine speed, boost and speed share one request every cycle.
        gw = self.gateway(uds_obd=False, diesel01=True, omit=(0x7C,))
        # With the phone page on TEMPERATURES, to see the values arrive.
        page, events = self.tmp / "phone", self.tmp / "events"
        page.write_bytes(b"")
        (self.data / "page").write_text("2\n")
        env = {"NBT_LAUNCH": "user", "DISPLAY": self.display, "LIBGL_ALWAYS_SOFTWARE": "1",
               "NBT_DATA_DIR": str(self.data), "NBT_FILES_DIR": str(self.files),
               "NBT_GAUGES_KNOWN_GATEWAY": "", "NBT_GAUGES_GATEWAY": f"127.0.0.1:{gw.port}",
               "NBT_BRIDGE_CAPS": "show,companion", "NBT_COMPANION_FD": "11",
               "NBT_COMPANION_EVENTS": str(events)}
        app = App(env, page=page)
        self.addCleanup(lambda: app.proc.poll() is None and app.proc.kill())

        def shows(text, timeout=10.0):
            deadline = time.monotonic() + timeout
            while text not in read_page(page):
                if time.monotonic() > deadline:
                    raise AssertionError(f"{text!r} not on the page:\n{read_page(page)}")
                time.sleep(0.05)

        def choose(sequence, name):
            (self.tmp / "events.new").write_text(f"{sequence}\tpage\t{name}\n")
            os.rename(self.tmp / "events.new", events)

        bitmaps = app.wait(r"dme: support bitmaps \(OBD mode 01\): ")
        self.assertTrue(bitmaps.endswith(
            "00 183b8001 20 00002001 40 44800009 60 00810151 80 20200000"), bitmaps)
        line = app.wait(r"dme: standard values \(OBD mode 01\): ")
        self.assertIn("04 05 0b 0c 0d 0f 10 11 33 42 46 49 5d 69 70 78 7a 7c 83 8b", line)
        app.wait(r"dme: 12 01 70 answers: 02 00 00 09 63 00 00 00 00 00")
        app.wait(r"dme: 12 01 0b: gives nothing of its own: left out")
        app.wait(r"dme: 12 01 69: gives nothing of its own: left out")
        app.wait(r"dme: standard values read every cycle: 0c 70 0d 11 49 5d; "
                 r"in turn: 33 05 0f 46 78 04 10 42 83 8b 7a 7c")
        app.wait(r"dme: 12 01 7c: not in the DME's answers: left out")
        # No catalyst temperature: the exhaust gas's in its place.
        shows("text\tEXHAUST: 450 \u00b0C")
        self.assertNotIn("CATALYST", read_page(page))
        choose(1, "More")
        shows("text\tNOX: 200 ppm\n")
        self.assertNotIn("EGR", read_page(page))  # 0x69 had nothing
        choose(2, "Engine")
        shows("text\tTIMING: 5.5 \u00b0\n")  # the injection's, 0x5D
        shows("text\tBOOST: -0.24 bar")         # 75.1 kPa absolute, 99 outside
        time.sleep(1.0)
        self.assertEqual(app.stop(), 0)
        self.assertTrue([line for line in app.seen if "ui: a diesel: DPF in place of" in line])
        self.assertFalse([line for line in app.seen if "one OBD value per request" in line])
        asked = [uds for _, _, uds in gw.requests if uds[0] == 0x01]
        listed = set(gw.engine.standard())
        # Only the support bitmaps and what they list; six at most a request.
        for uds in asked:
            self.assertLessEqual(len(uds), 7)
            for pid in uds[1:]:
                self.assertTrue(pid in listed or pid & 0x1F == 0, uds.hex())
        # The fast values together, every cycle.
        fast = [uds for uds in asked if uds == b"\x01\x0c\x70\x0d\x11\x49\x5d"]
        self.assertGreater(len(fast), 10)
        # 0b and 69 once (the first reading), 7c no more once left out.
        first = asked.index(b"\x01\x0c\x70\x0d\x11\x49\x5d")
        later = [pid for uds in asked[first:] for pid in uds[1:]]
        self.assertNotIn(0x0B, later)
        self.assertNotIn(0x69, later)
        self.assertEqual(sum(1 for uds in asked if len(uds) > 2 and 0x7C in uds[1:]), 3)

    def test_a_dde_s_own_boost_target_and_filter_values(self):
        # A G31 525d's DDE 8 (its index): no commanded boost in 0x70, no filter
        # temperatures or average distance in 0x7C and 0x8B. Its own
        # identifiers give them, its third exhaust gas sensor the outlet.
        dde = {0x42C8: struct.pack(">H", 19661),  # 1800 hPa absolute
               0x44EF: struct.pack(">H", 13586),  # 375 C
               0x44BF: struct.pack(">I", 212400), 0x44C7: struct.pack(">H", 431)}
        gw = self.gateway(uds_obd=False, diesel01b=True, dde=dde, gearbox=(0, 0, 84))
        app, page = self.transmission(gw, mode=4, first="3")
        app.wait(r"dme: a DDE whose own boost target and filter values are known")
        app.wait(r"dme: 12 42c8 answers: 4c cd")
        self.wait_text(page, "text\tFILTER INLET: 375 \u00b0C\n")
        self.wait_text(page, "text\tFILTER OUTLET: 316 \u00b0C\n")
        self.wait_text(page, "text\tSINCE REGEN: 212 km\n")
        self.wait_text(page, "text\tREGEN EVERY: 431 km\n")
        self.choose(1, "Fuel & air")
        self.wait_text(page, "text\tBOOST TARGET: 0.81 bar\n")  # less 99 kPa
        # No charge air temperature: the gearbox's oil in its place.
        self.choose(2, "Temperatures")
        self.wait_text(page, "text\tGEARBOX OIL: 84 \u00b0C\n")
        self.assertNotIn("CHARGE AIR", read_page(page))
        time.sleep(0.5)
        self.assertEqual(app.stop(), 0)
        # The target every cycle, the others in turn.
        asked = [uds for _, _, uds in gw.requests]
        self.assertGreater(asked.count(b"\x22\x42\xc8"), 2 * asked.count(b"\x22\x44\xbf"))

    def test_a_diesel_known_by_its_index_and_lambda_beyond_its_scale(self):
        # A 335d (issue 29): no fuel type, no filter values. Its index says
        # diesel; its lambda (0x24) ends just below 2 and idles beyond that.
        gw = self.gateway(uds_obd=False, edc17=True)
        app, page = self.transmission(gw, mode=4, first="0")
        app.wait(r"ui: a diesel: DPF in place of IGNITION")
        self.wait_text(page, "text\tLAMBDA: 2.00+\n")
        gw.engine.lambda24 = struct.pack(">HH", 40960, 0x1200)  # accelerating
        self.wait_text(page, "text\tLAMBDA: 1.25\n")
        gw.engine.lambda24 = struct.pack(">HH", 0x7FBD, 0)  # a cold sensor's 1.00
        self.wait_text(page, "text\tLAMBDA: --\n")
        # No timing: the third gauge is the oil's, not an empty TIMING.
        self.assertNotIn("TIMING", read_page(page))
        # Refused alone and in a defined identifier: left out.
        app.wait(r"dme: 12 42c8: not in a defined identifier either \(2c 01 f303: request out of range\)")
        app.wait(r"dme: 12 42c8 refused \(request out of range\): left out")
        self.assertEqual(app.stop(), 0)
        asked = [uds for _, _, uds in gw.requests]
        self.assertEqual(asked.count(b"\x22\x42\xc8"), 1)
        # Without the debug log, the transfer case is not asked.
        self.assertFalse([1 for _, target, _ in gw.requests if target == 0x19])

    def test_a_value_refused_alone_is_read_in_a_defined_identifier(self):
        # The same DDE, giving its boost target and a file's value (made up)
        # only through 2C 01 F303: read that way, defined again once forgotten.
        (self.files / "own.csv").write_text(
            "id,label,unit,ecu,did,pos,type,mul,div,add,min,max\n"
            "rail,,,12,4A70,3,u16,10,1,0,,\n")
        gw = self.gateway(uds_obd=False, edc17=True,
                          hidden={0x42C8: struct.pack(">H", 19661),  # 1800 hPa absolute
                                  0x4A70: b"\xaa\xaa" + struct.pack(">H", 3000)})
        app, page = self.transmission(gw, mode=4, first="1")
        app.wait(r"dme: 12 4a70: refused alone, read in a defined identifier \(f303\)")
        app.wait(r"dme: 12 42c8: refused alone, read in a defined identifier \(f303\)")
        # The others this DDE has not leave these two.
        app.wait(r"dme: 12 44c7 refused \(request out of range\): left out")
        self.wait_text(page, "text\tBOOST TARGET: 0.79 bar\n")  # less 101 kPa
        self.wait_text(page, "text\tRAIL PRESSURE: 300 bar\n")
        gw.dynamic = {}
        app.wait(r"dme: f303: request out of range: defined again")
        gw.hidden[0x4A70] = b"\xaa\xaa" + struct.pack(">H", 5000)
        self.wait_text(page, "RAIL PRESSURE: 500 bar")
        self.assertEqual(app.stop(), 0)
        asked = [uds for _, _, uds in gw.requests]
        # Cleared when it ends; no other identifier was ever tried.
        self.assertEqual(asked[-1], b"\x2c\x03\xf3\x03")
        self.assertEqual({uds[2:4] for uds in asked if uds[0] == 0x2C}, {b"\xf3\x03"})
        # Both values in one read.
        self.assertIn(b"\x22\xf3\x03", asked)

    def test_a_dde_that_holds_one_definition_at_a_time(self):
        # It does not add to an identifier it has: all of them in one request.
        records = {0x42C8: struct.pack(">H", 19661), 0x44EF: struct.pack(">H", 10550),
                   0x44BF: struct.pack(">I", 212000), 0x44C7: struct.pack(">H", 431)}
        gw = self.gateway(uds_obd=False, edc17=True, hidden=records, adds=False)
        app, page = self.transmission(gw, mode=4, first="1")
        app.wait(r"dme: f303: another length: defined again")
        self.wait_text(page, "text\tBOOST TARGET: 0.79 bar\n")
        self.choose(3, "DPF")
        self.wait_text(page, "text\tSINCE REGEN: 212 km\n")
        self.wait_text(page, "text\tREGEN EVERY: 431 km\n")
        self.assertEqual(app.stop(), 0)
        asked = [uds for _, _, uds in gw.requests]
        self.assertEqual(asked.count(b"\x2c\x01\xf3\x03\x42\xc8\x01\x02\x44\xef\x01\x02\x44\xbf\x01\x04\x44\xc7\x01\x02"), 1)

    def through_most_tunnel(self, gw):
        """Gauges reading `gw` through NBT Manager's MOST tunnel (the DME alone, 16 bytes a request):
        the application, the requests it makes, and the manager's end."""
        ours, theirs = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
        asked = []

        def manager():
            while True:
                try:
                    data = ours.recv(2048)
                except OSError:
                    return
                if not data:
                    return
                ecu, uds = data[1], data[6:]
                asked.append((ecu, uds))
                answer = gw.answer(ecu, uds) if ecu == 0x12 and len(uds) <= 16 else None
                ours.send(b"\x81" + bytes([ecu]) + data[2:4] + bytes([0 if answer else 3, 2]) + (answer or b""))

        threading.Thread(target=manager, daemon=True).start()
        app = App({"NBT_LAUNCH": "user", "DISPLAY": self.display, "LIBGL_ALWAYS_SOFTWARE": "1",
                   "NBT_DATA_DIR": str(self.data), "NBT_FILES_DIR": str(self.files),
                   "NBT_GAUGES_KNOWN_GATEWAY": "", "NBT_DIAG_FD": "10"}, diag_fd=theirs.fileno())
        theirs.close()
        self.addCleanup(lambda: app.proc.poll() is None and app.proc.kill())
        return app, asked, ours

    def test_a_dde_s_own_oil_temperature_in_place_of_idrive_s(self):
        # A 335d (issue 29): no standard oil temperature, iDrive's reads high.
        gw = self.gateway(uds_obd=False, edc17=True, hidden={0x4517: b"\x00\x00"})  # no reading yet
        app, page = self.transmission(gw, mode=4, first="2")
        (self.tmp / "cds" / "nbt-bridge1-cds-engine.temperature").write_text('1 {"engine":90,"oil":100}\n')
        app.wait(r"dme: 12 4517: refused alone, read in a defined identifier \(f303\)")
        self.wait_text(page, "text\tOIL: 100 \u00b0C\n")
        gw.hidden[0x4517] = struct.pack(">H", 18500)
        self.wait_text(page, "text\tOIL: 85 \u00b0C\n")
        # Its own stays: iDrive's does not come back between two readings.
        for _ in range(40):
            self.assertIn("text\tOIL: 85 \u00b0C\n", read_page(page))
            time.sleep(0.05)
        self.assertEqual(app.stop(), 0)

    def test_idrive_s_oil_temperature_stays_when_the_dde_refuses_its_own(self):
        gw = self.gateway(uds_obd=False, edc17=True)
        app, page = self.transmission(gw, mode=4, first="2")
        (self.tmp / "cds" / "nbt-bridge1-cds-engine.temperature").write_text('1 {"engine":90,"oil":100}\n')
        app.wait(r"dme: 12 4517 refused \(request out of range\): left out")
        self.wait_text(page, "text\tOIL: 100 \u00b0C\n")
        self.assertEqual(app.stop(), 0)

    def test_a_dde_8_s_own_oil_temperature(self):
        # Another identifier and scale than a DDE 7's, read alone.
        gw = self.gateway(uds_obd=False, diesel01b=True, dde={0x428E: struct.pack(">H", 35075)})
        app, page = self.transmission(gw, mode=4, first="2")
        app.wait(r"dme: 12 428e answers: 89 03")
        self.wait_text(page, "text\tOIL: 90 \u00b0C\n")
        self.assertEqual(app.stop(), 0)
        self.assertNotIn(b"\x22\x45\x17", [uds for _, _, uds in gw.requests])

    def test_the_oil_temperature_is_one_of_three_values_through_the_tunnel(self):
        # A DDE that holds one definition: the oil, the boost target and the
        # filter's inlet stay, the distances are left out.
        records = {0x4517: struct.pack(">H", 18500), 0x42C8: struct.pack(">H", 19661), 0x44EF: struct.pack(">H", 10550),
                   0x44BF: struct.pack(">I", 212000), 0x44C7: struct.pack(">H", 431)}
        gw = self.gateway(uds_obd=False, edc17=True, hidden=records, adds=False)
        app, asked, ours = self.through_most_tunnel(gw)
        app.wait(r"dme: f303: another length: defined again")
        app.wait(r"dme: 12 44bf refused")
        app.wait(r"dme: 12 44c7 refused")
        app.wait(r"dme: 12 4517 answers: 48 44")
        app.wait(r"dme: 12 42c8 answers: 4c cd")
        app.wait(r"dme: 12 44ef answers: 29 36")
        self.assertEqual(app.stop(), 0)
        ours.close()
        self.assertTrue(all(len(uds) <= 16 for _, uds in asked))

    def test_a_dde_s_values_through_the_managers_most_tunnel(self):
        # The 335d's own way (issue 29): 16 bytes a request, three values. All
        # four on a DDE that adds to its identifier; else the fourth is left out.
        records = {0x42C8: struct.pack(">H", 19661), 0x44EF: struct.pack(">H", 10550),
                   0x44BF: struct.pack(">I", 212000), 0x44C7: struct.pack(">H", 431)}
        for adds in (True, False):
            with self.subTest(adds=adds):
                gw = self.gateway(uds_obd=False, edc17=True, hidden=records, adds=adds)
                app, asked, ours = self.through_most_tunnel(gw)
                app.wait(r"dme: NBT Manager answers through the MOST link")
                if not adds:
                    app.wait(r"dme: f303: another length: defined again")
                    app.wait(r"dme: 12 44c7 refused")
                app.wait(r"dme: 12 42c8 answers: 4c cd")
                app.wait(r"dme: 12 44ef answers: 29 36")
                app.wait(r"dme: 12 44bf answers: 00 03 3c 20")
                if adds:
                    app.wait(r"dme: 12 44c7 answers: 01 af")
                time.sleep(1.0)
                self.assertEqual(app.stop(), 0)
                ours.close()
                self.assertTrue(all(len(uds) <= 16 for _, uds in asked))
                self.assertGreater(asked.count((0x12, b"\x22\xf3\x03")), 5)

    def test_the_debug_log_names_the_transfer_case(self):
        gw = self.gateway(uds_obd=False, edc17=True, transfer=b"\x0a\x0b\x0c")  # made up
        app = self.start(gw, discover=False, debug_log="on")
        app.wait(r"dme: transfer case \(19\) diagnostic index 0a 0b 0c")
        self.assertEqual(app.stop(), 0)
        # None in the car: the reading goes on.
        gw = self.gateway(uds_obd=False, edc17=True)
        app = self.start(gw, discover=False, debug_log="on")
        app.wait(r"dme: transfer case \(19\) diagnostic index \(no answer\)")
        app.wait(r"dme: reading")
        app.wait(r"dme: 12 <- 01 0c 0b 0d 11 49 24 -> 41 0c")
        self.assertEqual(app.stop(), 0)

    def test_the_log_tells_why_the_hud_shows_nothing(self):
        # NBT Manager without a display profile offers nothing; with one, the
        # RPM goes out (the fake manager's side of NBT_HUD_FD).
        gw = self.gateway(uds_obd=False, edc17=True)
        ours, theirs = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.addCleanup(ours.close)
        os.set_blocking(theirs.fileno(), False)
        app = App({"NBT_LAUNCH": "user", "DISPLAY": self.display, "LIBGL_ALWAYS_SOFTWARE": "1",
                   "NBT_DATA_DIR": str(self.data), "NBT_FILES_DIR": str(self.files),
                   "NBT_GAUGES_KNOWN_GATEWAY": "", "NBT_GAUGES_GATEWAY": f"127.0.0.1:{gw.port}",
                   "NBT_SETTING_HUD": "on", "NBT_BRIDGE_CAPS": "show,hud",
                   "NBT_HUD_FD": "21"}, hud_fd=theirs.fileno())
        theirs.close()
        self.addCleanup(lambda: app.proc.poll() is None and app.proc.kill())
        app.wait(r"hud: NBT Manager offers no display for RPM and gear \(features 0\)")

        def offer():
            now = int(time.monotonic() * 1000)
            return struct.pack("<BBBBQI97x", 1, 5, 7, 0, now, 0)

        done = threading.Event()
        self.addCleanup(done.set)
        threading.Thread(target=lambda: [ours.send(offer()) for _ in iter(lambda: done.wait(0.2), True)],
                         daemon=True).start()
        app.wait(r"hud: sending RPM and gear to NBT Manager \(features 7\)")
        ours.settimeout(5)
        frame = ours.recv(256)
        self.assertEqual((frame[1], struct.unpack_from("<I", frame, 12)[0]), (2, 680))  # 0a 9e / 4, rounded
        done.set()
        self.assertEqual(app.stop(), 0)

    def test_an_unknown_dme_is_not_asked_a_dde_s_values(self):
        gw = self.gateway(uds_obd=False, diesel01b=True)
        app = self.start(gw, discover=False)
        app.wait(r"dme: standard values read every cycle")
        self.assertEqual(app.stop(), 0)
        asked = {uds for _, _, uds in gw.requests}
        self.assertFalse(asked & {b"\x22\x42\xc8", b"\x22\x44\xef", b"\x22\x44\xbf", b"\x22\x44\xc7"})

    def test_obd_mode01_rail_lambda_and_a_nox_sensor_not_ready(self):
        # Another 520d's DDE (B47): rail pressure only from 0x6D, lambda only
        # from 0x8C; its NOx sensor answers 0xFFFF while not ready. 0x83 is
        # not left out: it stays in the turn and its value shows once there.
        gw = self.gateway(uds_obd=False, diesel01b=True, nox_cold=4)
        page, events = self.tmp / "phone", self.tmp / "events"
        page.write_bytes(b"")
        (self.data / "page").write_text("1\n")  # FUEL & AIR
        env = {"NBT_LAUNCH": "user", "DISPLAY": self.display, "LIBGL_ALWAYS_SOFTWARE": "1",
               "NBT_DATA_DIR": str(self.data), "NBT_FILES_DIR": str(self.files),
               "NBT_GAUGES_KNOWN_GATEWAY": "", "NBT_GAUGES_GATEWAY": f"127.0.0.1:{gw.port}",
               "NBT_BRIDGE_CAPS": "show,companion", "NBT_COMPANION_FD": "11",
               "NBT_COMPANION_EVENTS": str(events)}
        app = App(env, page=page)
        self.addCleanup(lambda: app.proc.poll() is None and app.proc.kill())

        def shows(text, timeout=10.0):
            deadline = time.monotonic() + timeout
            while text not in read_page(page):
                if time.monotonic() > deadline:
                    raise AssertionError(f"{text!r} not on the page:\n{read_page(page)}")
                time.sleep(0.05)

        def choose(sequence, name):
            (self.tmp / "events.new").write_text(f"{sequence}\tpage\t{name}\n")
            os.rename(self.tmp / "events.new", events)

        bitmaps = app.wait(r"dme: support bitmaps \(OBD mode 01\): ")
        self.assertTrue(bitmaps.endswith(
            "00 981b8013 20 8001a001 40 ccc00001 60 00890141 80 21300000"), bitmaps)
        line = app.wait(r"dme: standard values \(OBD mode 01\): ")
        self.assertIn("01 04 05 0c 0d 0f 10 11 1c 1f 21 30 31 33 41 42 45 46 49 4a 69 6d 70 78 "
                      "7a 83 88 8b 8c", line)
        app.wait(r"dme: 12 01 83 answers: 03 ff ff ff ff 00 00 00 00")
        app.wait(r"dme: standard values read every cycle: 0c 70 0d 11 49 6d 8c; "
                 r"in turn: 33 05 0f 46 78 04 10 42 69 83 8b 7a")
        shows("text\tRAIL PRESSURE: 299 bar\n")  # 0x6D's rail A
        choose(1, "Engine")
        shows("text\tLAMBDA: 2.50\n")  # 0x8C's bank 1 sensor 1
        # No injection timing: the particulate filter's load in its place.
        shows("text\tSOOT LOAD: ")
        self.assertNotIn("TIMING", read_page(page))
        app.wait(r"ui: ENGINE's third gauge: SOOT LOAD")
        choose(2, "More")
        shows("text\tNOX: 150 ppm\n")  # once the sensor is ready
        self.assertEqual(gw.nox_cold, 0)
        time.sleep(0.5)
        self.assertEqual(app.stop(), 0)
        self.assertFalse([line for line in app.seen if "01 83" in line and "left out" in line])
        asked = [uds for _, _, uds in gw.requests if uds[0] == 0x01]
        # 0x83 asked on after its four answers without a value, in turn with
        # the slow values, not every cycle.
        nox = [uds for uds in asked if 0x83 in uds[1:]]
        self.assertGreater(len(nox), 4)
        self.assertTrue(all(0x69 in uds[1:] for uds in nox if len(uds) > 2), nox[:3])
        fast = [uds for uds in asked if uds == b"\x01\x0c\x70\x0d\x11\x49\x6d"]
        self.assertGreater(len(fast), len(nox))

    def test_an_older_manager_that_does_not_pass_mode01_on(self):
        # NBT Manager before bridge 1.12 refuses 0x01 as outside the policy:
        # the page says to update it.
        gw = self.gateway(uds_obd=False)
        ours, theirs = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.addCleanup(ours.close)

        def manager():
            while True:
                try:
                    data = ours.recv(2048)
                except OSError:
                    return
                if not data:
                    return
                ecu, uds = data[1], data[6:]
                answer = gw.answer(ecu, uds) if uds[0] != 0x01 else None
                status = 0 if answer else 2
                ours.send(b"\x81" + bytes([ecu]) + data[2:4] + bytes([status, 1]) +
                          (answer or b""))

        threading.Thread(target=manager, daemon=True).start()
        env = {"NBT_LAUNCH": "user", "DISPLAY": self.display, "LIBGL_ALWAYS_SOFTWARE": "1",
               "NBT_DATA_DIR": str(self.data), "NBT_FILES_DIR": str(self.files),
               "NBT_GAUGES_KNOWN_GATEWAY": "", "NBT_DIAG_FD": "10"}
        app = App(env, diag_fd=theirs.fileno())
        theirs.close()
        self.addCleanup(lambda: app.proc.poll() is None and app.proc.kill())
        app.wait(r"dme: no OBD mode 01 either \(01 00: not in this package's diagnostics policy\)")
        app.wait(r"dme: standard values: none")
        app.wait(r"nothing to read: no definition file; this DME's standard values need a newer "
                 r"NBT Manager \(OBD mode 01\)")
        self.assertEqual(app.stop(), 0)

    def test_closing_does_not_hang_on_a_silent_diag_channel(self):
        # A diagnostic request in flight can block in the manager for several
        # seconds; closing must finish well inside the 3 s heartbeat deadline.
        ours, theirs = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
        ours.settimeout(5)
        self.addCleanup(ours.close)
        env = {"NBT_LAUNCH": "user", "DISPLAY": self.display, "LIBGL_ALWAYS_SOFTWARE": "1",
               "NBT_DATA_DIR": str(self.data), "NBT_FILES_DIR": str(self.files),
               "NBT_GAUGES_KNOWN_GATEWAY": "", "NBT_DIAG_FD": "10"}
        app = App(env, diag_fd=theirs.fileno())
        theirs.close()
        self.addCleanup(lambda: app.proc.poll() is None and app.proc.kill())
        app.wait(r"stage: running")
        self.assertTrue(ours.recv(2048))  # DME thread is now blocked waiting for a reply
        started = time.monotonic()
        self.assertEqual(app.stop(), 0)
        self.assertLess(time.monotonic() - started, 1.5)
        self.assertNotIn(b"still busy while closing", app.buf)

    def test_a_diesel_shows_dpf(self):
        gw = self.gateway(diesel=True)
        app = self.start(gw, discover=False)
        line = app.wait(r"dme: standard values: ")
        self.assertIn("51", line)
        self.assertIn("7a 7c", line)
        self.assertIn("8b", line)
        app.wait(r"ui: a diesel: DPF in place of IGNITION")
        app.wait(r"dme: 12 f48b answers: 73 00 e0 01 90 01 a4")
        self.assertEqual(app.stop(), 0)

    def test_another_tester_address_when_the_gateway_refuses_ours(self):
        gw = self.gateway(refuse_tester=0xF4)
        app = self.start(gw, discover=False)
        app.wait(r"gateway refused the request \(control 0x0040\)")
        app.wait(r"dme: connected to the gateway, tester f5")
        app.wait(r"dme: standard values: ")
        self.assertEqual(app.stop(), 0)
        self.assertEqual(gw.testers[:2], [0xF4, 0xF5])

    def test_screens_built_again_keep_the_torque_and_power_curves(self):
        # The demo drive's pull fills the curves; a window made anew (resized
        # here) builds the screens again, the curves stay.
        app = App({"NBT_LAUNCH": "user", "NBT_SETTING_SOURCE": "demo", "DISPLAY": self.display,
                   "LIBGL_ALWAYS_SOFTWARE": "1", "NBT_DATA_DIR": str(self.data)})
        self.addCleanup(lambda: app.proc.poll() is None and app.proc.kill())
        app.wait(r"screens ready")
        time.sleep(8.0)  # idle 4 s, then the pull
        self.assertGreater(resize_windows(self.display, 1000, 400), 0)
        line = app.wait(r"ui: torque and power curves kept \((\d+) speeds\)")
        self.assertGreater(int(re.search(r"\((\d+) speeds", line).group(1)), 5)
        app.wait(r"screens built again, 1000x400")
        self.assertEqual(app.stop(), 0)

    def test_demo_and_dme_off(self):
        gw = self.gateway()
        app = self.start(gw, source="demo", drivetrain="rwd")
        app.wait(r"dme: off")
        time.sleep(1.0)
        self.assertEqual(app.stop(), 0)
        self.assertEqual(gw.connections, 0)


class HeadUnitLibraryTest(unittest.TestCase):
    def test_nothing_flushes_the_null_stream(self):
        # The desktop's C library takes fflush(NULL), the head unit's crashes on it: closing while
        # the engine data was still read ended with SIGSEGV up to 0.26.0.
        for path in sorted((ROOT / "src").rglob("*.cpp")):
            code = re.sub(r"//.*", "", path.read_text())
            self.assertNotRegex(code, r"fflush\(\s*(NULL|nullptr|0)\s*\)", path.name)


@unittest.skipUnless(os.access(APP, os.X_OK), f"{APP} not built")
@unittest.skipUnless(shutil.which("Xvfb"), "Xvfb not installed")
class PhonePageTest(unittest.TestCase):
    """The page in the phone app (capability `companion`), with the demo drive:
    the values of the car's page, the page chosen from the phone, Reset peaks."""

    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp(prefix="nbt-gauges-phone-"))
        self.data = self.tmp / "data"
        self.data.mkdir()
        self.page_path, self.events = self.tmp / "page", self.tmp / "events"
        self.page_path.write_bytes(b"")
        self.sequence, self.lines = 0, []
        self.x, self.display = xvfb()

    def tearDown(self):
        self.x.terminate()
        self.x.wait(timeout=5)
        shutil.rmtree(self.tmp, ignore_errors=True)

    def page(self):
        return read_page(self.page_path)

    def wait_page(self, text, timeout=10.0):
        deadline = time.monotonic() + timeout
        while text not in self.page():
            if time.monotonic() > deadline:
                raise AssertionError(f"{text!r} not on the page:\n{self.page()}")
            time.sleep(0.05)

    def tap(self, widget, value=""):
        """The phone's tap, as NBT Manager's worker writes it."""
        self.sequence += 1
        self.lines = (self.lines + [f"{self.sequence}\t{widget}\t{value}\n"])[-16:]
        (self.tmp / "events.new").write_text("".join(self.lines))
        os.rename(self.tmp / "events.new", self.events)

    def start(self, companion=True, extra=None, args=(), fds=()):
        env = {"NBT_LAUNCH": "user", "NBT_SETTING_SOURCE": "demo", "DISPLAY": self.display,
               "LIBGL_ALWAYS_SOFTWARE": "1", "NBT_DATA_DIR": str(self.data),
               "NBT_BRIDGE_CAPS": "show,companion" if companion else "show"}
        if companion:  # as the host gives it to a package that declares it
            env.update({"NBT_COMPANION_FD": "11", "NBT_COMPANION_EVENTS": str(self.events)})
        env.update(extra or {})
        app = App(env, args, fds, page=self.page_path)
        self.addCleanup(lambda: app.proc.poll() is None and app.proc.kill())
        return app

    def test_values_page_choice_and_reset_from_the_phone(self):
        app = self.start()
        app.wait(r"phone page on")
        self.wait_page("title\tGauges\n")
        page = self.page()
        self.assertIn("text\tValues from: Demo\n", page)
        self.assertIn("choice\tpage\tPage on the car\tEngine\tEngine,Fuel & air,Temperatures,"
                      "Ignition,Transmission,More,Connection\n", page)
        self.assertRegex(page, r"text\tBOOST: -?\d+\.\d\d bar")
        self.assertIn("button\treset\tReset peaks\n", page)

        self.tap("page", "Temperatures")
        app.wait(r"phone: page Temperatures")
        self.wait_page("Page on the car\tTemperatures\t")
        self.assertIn("text\tCOOLANT: ", self.page())
        self.assertEqual((self.data / "page").read_text().strip(), "2")  # kept for the next start

        self.tap("page", "Connection")
        self.wait_page("text\tDME: off\n")
        self.assertIn("text\tiDrive car data: not granted\n", self.page())

        self.tap("reset")
        app.wait(r"peaks reset")
        self.tap("page", "Nowhere")  # not a page: left as it is
        app.wait(r"phone: page Nowhere")
        time.sleep(1.2)
        self.assertIn("Page on the car\tConnection\t", self.page())
        self.assertEqual(app.stop(), 0, app.seen[-20:])

    def test_a_page_turned_on_a_slow_disk_keeps_gauges_open(self):
        beat = Heartbeat(self.tmp)
        app = self.start(extra=slow_rename(self.tmp, 3500), args=beat.args, fds=beat.fds)
        beat.started()
        app.wait(r"phone page on")
        self.wait_page("title\tGauges\n")
        self.tap("page", "Temperatures")
        self.wait_page("Page on the car\tTemperatures\t")
        self.assertEqual((self.data / "page").read_text().strip(), "2")
        self.assertEqual(app.stop(), 0, app.seen[-20:])
        beat.join(5)
        self.assertLess(beat.longest, 2.0)

    def test_no_page_without_the_capability(self):
        app = self.start(companion=False)
        app.wait(r"phone page off")
        time.sleep(1.0)
        self.assertEqual(self.page(), "")
        self.assertEqual(app.stop(), 0, app.seen[-20:])


if __name__ == "__main__":
    unittest.main()
