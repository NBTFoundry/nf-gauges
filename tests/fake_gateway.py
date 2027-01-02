# SPDX-License-Identifier: MPL-2.0
"""A fake BMW vehicle gateway for the tests: answers vehicle identification on
UDP (as on 6811) and diagnostic requests on TCP (as on 6801) the way the car's
gateway and a DME do: an acknowledgement echoing each request, then the ECU's
answer; an alive check after connecting; dynamically defined identifiers
(2C 01/03 F300-F3FF; `forget_after` reads of them, the DME forgets them once,
as after a reset); OBD mode 01 (01 PID..., up to six); negative answers for what
it does not know. `uds_obd=False` is a DME without the standard identifiers
22 F4xx; `multi=False` one that answers only the first PID of a mode 01
request; `omit` PIDs it answers alone but leaves out of several-PID answers;
`diesel01` the PIDs a G31 520d (B47 diesel) answers in mode 01, with its
answers, and a few more; `diesel01b` those another 520d's DDE lists (rail
pressure from 0x6D, lambda from 0x8C), its NOx sensor not ready for the
first `nox_cold` answers of 0x83. The DSC refuses DBE4 (the wheel speeds
read without a definition file) unless `wheels`; the gearbox DA27, 4423 and
DA12 (its selector lever, shift program and oil temperature) unless `gearbox`
(lever, program, degrees Celsius), an 8HP's codes, which a test may change
while it runs, or "other": another gearbox's layouts (2 bytes, 1 byte, 1 byte). `dde`: the diagnostic index of a
G31 525d's DDE 8, with its own identifiers' records (identifier -> bytes).
`edc17`: an N57 335d's DDE 7 (index 0F1F70, issue 29): its standard values in
mode 01, no fuel type, no filter, lambda in 0x24 alone with `lambda24` as its
data; `hidden` identifiers it refuses alone (22) but takes in a defined one
(2C 01), F303 and no other, as BMW's files for it define (`adds=False`: a second
definition takes the place of the first). `transfer`: the transfer case's (19) diagnostic index.

Run alone (`python3 tests/fake_gateway.py`) it serves on 127.0.0.1:16801 and
16811 with a slowly changing engine, for trying the desktop build:
  NBT_GAUGES_DISCOVERY=127.0.0.1:16811 NBT_GAUGES_DIAG_PORT=16801 build/nbt-gauges-host
"""

import math
import socket
import struct
import threading
import time

TESTER = 0xF4
DME = 0x12
DSC = 0x29  # answers one identifier with the four wheel speeds (made up for the tests)
GEARBOX = 0x18
TRANSFER_CASE = 0x19
VIN = b"WBA8E1C50GK000042"


def frame(control: int, payload: bytes) -> bytes:
    return struct.pack(">IH", len(payload), control) + payload


def support_bits(pids, base):
    """The 4 bytes of a support identifier (F400, F420...) for `pids`."""
    value = 0
    for pid in pids:
        if base < pid <= base + 32:
            value |= 1 << (32 - (pid - base))
    if any(pid > base + 32 for pid in pids):
        value |= 1  # the next block exists
    return struct.pack(">I", value)


class Engine:
    """Standard values (PID -> data bytes) and DME-specific identifiers; a
    diesel adds its fuel type and particulate filter."""

    def __init__(self, diesel=False, diesel01=False, diesel01b=False, edc17=False):
        self.t0 = time.monotonic()
        self.edc17 = edc17
        self.lambda24 = bytes([0xFF, 0xFF, 0x21, 0x4A])  # idle: beyond the scale
        self.diesel = diesel
        self.diesel01 = diesel01
        self.diesel01b = diesel01b

    def standard(self):
        t = time.monotonic() - self.t0
        rpm = 2500 + 500 * math.sin(t)
        if self.edc17:  # as its log has them, idling
            return {
                0x01: bytes(4), 0x04: bytes([0x38]), 0x05: bytes([0x7F]), 0x0B: bytes([0x6A]),
                0x0C: bytes([0x0A, 0x9E]), 0x0D: bytes([0]), 0x0F: bytes([0x3D]),
                0x10: bytes([0x06, 0xE9]), 0x11: bytes([0xD8]), 0x24: self.lambda24,
                0x2C: bytes([0]), 0x33: bytes([0x65]), 0x3C: bytes([0x07, 0x78]),
                0x42: bytes([0x36, 0x4C]), 0x46: bytes([0x32]), 0x49: bytes([0x25]),
            }
        if self.diesel01b:
            # Its support bitmaps: 00 981b8013 20 8001a001 40 ccc00001 60
            # 00890141 80 21300000, exactly these PIDs.
            return {
                0x01: bytes([0x00, 0x07, 0x65, 0x00]),        # monitor status (not read)
                0x04: bytes([0x66]),                          # load 40 %
                0x05: bytes([0x7F]),                          # coolant 87 C
                0x0C: struct.pack(">H", int(rpm * 4)),        # rpm
                0x0D: bytes([4]),                             # 4 km/h
                0x0F: bytes([0x2C]),                          # intake 4 C
                0x10: bytes([0x03, 0x8C]),                    # 9.08 g/s
                0x11: bytes([0xC8]),                          # throttle 78 %
                0x1C: bytes([0x06]),                          # OBD standard (not read)
                0x1F: bytes([0x00, 0x3C]),                    # run time (not read)
                0x21: bytes([0x00, 0x00]),                    # distance with MIL (not read)
                0x30: bytes([0x20]),                          # warm-ups (not read)
                0x31: bytes([0x10, 0x00]),                    # distance (not read)
                0x33: bytes([0x63]),                          # baro 99 kPa
                0x41: bytes([0x00, 0x07, 0x65, 0x00]),        # this cycle (not read)
                0x42: bytes([0x38, 0x90]),                    # 14.48 V
                0x45: bytes([0x00]),                          # relative throttle (not read)
                0x46: bytes([0x27]),                          # ambient -1 C
                0x49: bytes([0x26]),                          # pedal 15 %
                0x4A: bytes([0x13]),                          # pedal E (not read)
                0x69: bytes([0x03, 0x80, 0x66, 0x80, 0, 0, 0]),  # EGR 40 %
                # Rail A: commanded 300 bar, 299 bar, 40 C.
                0x6D: bytes([0x07, 0x0B, 0xB8, 0x0B, 0xAE, 0x50, 0, 0, 0, 0, 0]),
                0x70: bytes([0x02, 0, 0, 0x09, 0x63, 0, 0, 0, 0, 0]),  # sensor A: 75.1 kPa
                # Exhaust 450 C, before the filter 375 C, after it 316 C.
                0x78: bytes([0x07, 0x13, 0x24, 0x10, 0x36, 0x0D, 0xE8, 0, 0]),
                0x7A: bytes([0x01, 0x00, 0x78, 0, 0, 0, 0]),           # drop 1.2 kPa
                0x83: bytes([0x03, 0x00, 0x96, 0x00, 0x0A, 0, 0, 0, 0]),  # NOx 150 ppm (warm)
                0x88: bytes(13),                                       # SCR (not read)
                0x8B: bytes([0x1F, 0x08, 0xFF, 0, 0, 0, 0]),           # not regenerating
                # Bank 1 sensor 1: 20 % O2, lambda 2.5 (0x5000 / 8192).
                0x8C: bytes([0x11, 0x33, 0x33, 0, 0, 0, 0, 0, 0, 0x50, 0x00, 0, 0, 0, 0, 0, 0]),
            }
        if self.diesel01:
            return {
                # As the 520d answered (its debug log).
                0x04: bytes([0x66]),                          # load 40 %
                0x05: bytes([0x7F]),                          # coolant 87 C
                0x0C: struct.pack(">H", int(rpm * 4)),        # rpm
                0x0D: bytes([4]),                             # 4 km/h
                0x0F: bytes([0x2C]),                          # intake 4 C
                0x10: bytes([0x03, 0x8C]),                    # 9.08 g/s
                0x11: bytes([0xC8]),                          # throttle 78 %
                0x33: bytes([0x63]),                          # baro 99 kPa
                0x42: bytes([0x38, 0x90]),                    # 14.48 V
                0x46: bytes([0x27]),                          # ambient -1 C
                0x49: bytes([0x26]),                          # pedal 15 %
                0x70: bytes([0x02, 0, 0, 0x09, 0x63, 0, 0, 0, 0, 0]),  # sensor A: 75.1 kPa
                0x7A: bytes([0x01, 0x00, 0x78, 0, 0, 0, 0]),  # drop 1.2 kPa
                0x8B: bytes([0x1F, 0x08, 0xFF, 0, 0, 0, 0]),  # not regenerating, 100 %
                # Made up: what the gauges also read when a DME has it.
                0x0B: bytes([75]),                                     # 0x70 gives it better
                0x5D: struct.pack(">H", int((5.5 + 210) * 128)),       # injection 5.5 deg
                0x69: bytes([0, 0, 0, 0, 0, 0, 0]),                    # listed, has nothing
                0x78: bytes([0x01, 0x13, 0x24, 0, 0, 0, 0, 0, 0]),     # exhaust 450 C
                0x7C: bytes([0x03, 0x19, 0x00, 0x19, 0xC8, 0, 0, 0, 0]),  # 600 / 620 C
                0x83: bytes([0x01, 0x00, 0xC8, 0, 0, 0, 0, 0, 0]),     # NOx 200 ppm
            }
        return {
            0x05: bytes([90 + 40]),                    # coolant 90 C
            0x0B: bytes([200]),                        # manifold 200 kPa
            0x0C: struct.pack(">H", int(rpm * 4)),     # rpm
            0x0E: bytes([int((20 + 64) * 2)]),         # timing 20 deg
            0x23: struct.pack(">H", 1500),             # rail 15000 kPa
            0x33: bytes([100]),                        # baro 100 kPa
            0x34: struct.pack(">HH", 26214, 0x8000),   # lambda 0.80
            0x46: bytes([20 + 40]),                    # ambient 20 C
            0x5C: bytes([105 + 40]),                   # oil 105 C
        } | ({
            0x51: bytes([4]),                                         # diesel
            0x7A: bytes([0x01, 0x04, 0xE2, 0, 0, 0, 0]),              # drop 12.5 kPa
            0x7C: bytes([0x03, 0x19, 0x00, 0x19, 0xC8, 0, 0, 0, 0]),  # 600 / 620 C
            0x8B: bytes([0x73, 0x00, 0xE0, 0x01, 0x90, 0x01, 0xA4]),  # 88%, 400 min, 420 km
        } if self.diesel else {})

    def defined(self):
        return {0x4A10: bytes([0xFC]), 0x5A20: bytes([0, 0, 0x80, 0x00]),
                0x5A30: struct.pack(">H", 18000),  # boost target, 180.00 kPa absolute
                0x5A40: bytes([82])}  # the battery's charge, 82 %


class FakeGateway:
    # 0x83 as the second 520d answered it with the engine off.
    NOX_COLD = bytes([0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00])

    def __init__(self, port=0, ident_port=0, refuse_tester=None, batch=True, diesel=False,
                 uds_obd=True, multi=True, omit=(), diesel01=False, diesel01b=False, nox_cold=0,
                 forget_after=None, wheels=False, gearbox=None, dde=None, edc17=False, hidden=None, adds=True,
                 transfer=None):
        self.engine = Engine(diesel, diesel01, diesel01b, edc17)
        self.edc17 = edc17
        self.hidden = hidden or {}
        self.adds = adds
        self.transfer = transfer
        self.wheels = wheels
        self.gearbox = gearbox
        self.dde = dde
        self.nox_cold = nox_cold  # 0x83's answers before its sensor is ready
        self.refuse_tester = refuse_tester
        self.batch = batch
        self.uds_obd, self.multi, self.omit = uds_obd, multi, set(omit)
        self.lock = threading.Lock()
        self.requests = []          # (tester, target, uds bytes)
        self.alive_replies = []     # payloads of 0x13 frames
        self.testers = []           # tester addresses seen per connection
        self.dynamic = {}           # F3xx -> [(did, pos, size)]
        self.forget_after = forget_after  # reads of them before they are forgotten (once)
        self.connections = 0
        self.tcp = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.tcp.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.tcp.bind(("127.0.0.1", port))
        self.tcp.listen(4)
        self.port = self.tcp.getsockname()[1]
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp.bind(("127.0.0.1", ident_port))
        self.ident_port = self.udp.getsockname()[1]
        self.closing = False
        for target in (self._accept, self._ident):
            threading.Thread(target=target, daemon=True).start()

    def close(self):
        self.closing = True
        for s in (self.tcp, self.udp):
            try:
                s.close()
            except OSError:
                pass

    def _ident(self):
        while not self.closing:
            try:
                data, peer = self.udp.recvfrom(64)
            except OSError:
                return
            if data == b"\0\0\0\0\0\x11":
                body = b"DIAGADR10BMWMAC001A37AABBCCBMWVIN" + VIN
                self.udp.sendto(frame(0x11, body), peer)

    def _accept(self):
        while not self.closing:
            try:
                conn, _ = self.tcp.accept()
            except OSError:
                return
            with self.lock:
                self.connections += 1
            threading.Thread(target=self._serve, args=(conn,), daemon=True).start()

    def _serve(self, conn):
        conn.settimeout(0.2)
        buf = b""
        sent_alive = False
        seen_tester = None
        while not self.closing:
            try:
                chunk = conn.recv(4096)
            except socket.timeout:
                chunk = None
            except OSError:
                break
            if chunk == b"":
                break
            if chunk:
                buf += chunk
            while len(buf) >= 6:
                length, control = struct.unpack(">IH", buf[:6])
                if len(buf) < 6 + length:
                    break
                payload, buf = buf[6 : 6 + length], buf[6 + length :]
                if control == 0x13:
                    with self.lock:
                        self.alive_replies.append(payload)
                    continue
                if control != 0x01 or len(payload) < 3:
                    continue
                tester, target, uds = payload[0], payload[1], payload[2:]
                if seen_tester is None:
                    seen_tester = tester
                    with self.lock:
                        self.testers.append(tester)
                if self.refuse_tester is not None and tester == self.refuse_tester:
                    conn.sendall(frame(0x40, bytes([tester, target])))
                    continue
                with self.lock:
                    self.requests.append((tester, target, uds))
                conn.sendall(frame(0x02, payload))  # the gateway's acknowledgement
                answer = self.answer(target, uds)
                if answer is not None:
                    conn.sendall(frame(0x01, bytes([target, tester]) + answer))
                if not sent_alive:
                    sent_alive = True
                    conn.sendall(frame(0x12, b""))
        conn.close()

    def answer(self, target, uds):
        if target == DSC:
            if uds == b"\x22\x4d\x10":  # FL, FR, RL, RR in 1/100 km/h
                return b"\x62\x4d\x10" + struct.pack(">HHHH", 5000, 5000, 5500, 5500)
            if uds == b"\x22\xdb\xe4" and self.wheels:  # the same, signed
                return b"\x62\xdb\xe4" + struct.pack(">hhhh", 5000, 5000, 5500, 5500)
            return bytes([0x7F, uds[0], 0x31])
        if target == GEARBOX:
            if self.gearbox == "other":
                if uds == b"\x22\xda\x27":
                    return b"\x62\xda\x27\x00\x03"
                if uds == b"\x22\x44\x23":
                    return b"\x62\x44\x23\x7a"
                if uds == b"\x22\xda\x12":
                    return b"\x62\xda\x12\x84"
            elif self.gearbox is not None:
                lever, program, oil = self.gearbox
                if uds == b"\x22\xda\x27":  # display D, the lever, P button off
                    return b"\x62\xda\x27" + struct.pack(">HHH", 4, lever, 0)
                if uds == b"\x22\x44\x23":
                    return b"\x62\x44\x23" + struct.pack(">H", program)
                if uds == b"\x22\xda\x12":
                    return b"\x62\xda\x12" + struct.pack(">H", oil + 48)
            return bytes([0x7F, uds[0], 0x31])
        if target == TRANSFER_CASE and self.transfer:
            return b"\x62\xf1\x50" + self.transfer if uds == b"\x22\xf1\x50" else bytes([0x7F, uds[0], 0x31])
        if target != DME:
            return None  # no such ECU in this car: nobody answers
        sid = uds[0]
        if sid == 0x2C and len(uds) >= 4 and uds[2] == 0xF3:
            did = uds[2] << 8 | uds[3]
            if not self.batch:
                return bytes([0x7F, 0x2C, 0x31])
            if uds[1] == 0x03:
                self.dynamic.pop(did, None)
                return b"\x6c\x03" + uds[2:4]
            if uds[1] == 0x01:
                entries = uds[4:]
                dynamic = [struct.unpack(">HBB", entries[i : i + 4]) for i in range(0, len(entries), 4)]
                if self.edc17 and did != 0xF303:
                    return bytes([0x7F, 0x2C, 0x31])
                if any(self.record(src) is None and src not in self.hidden for src, _, _ in dynamic):
                    return bytes([0x7F, 0x2C, 0x31])
                self.dynamic[did] = (self.dynamic.get(did, []) if self.adds else []) + dynamic
                return b"\x6c\x01" + uds[2:4]
        if sid == 0x01 and 2 <= len(uds) <= 7:
            out = b""
            for pid in uds[1:]:
                data = self.pid(pid)
                if data is not None and not (len(uds) > 2 and pid in self.omit):
                    out += bytes([pid]) + data
                if not self.multi:
                    break
            return b"\x41" + out if out else bytes([0x7F, 0x01, 0x12])
        if sid != 0x22 or len(uds) != 3:
            return bytes([0x7F, sid, 0x11])
        did = uds[1] << 8 | uds[2]
        record = self.record(did)
        if record is None:
            return bytes([0x7F, 0x22, 0x31])
        return b"\x62" + uds[1:3] + record

    def pid(self, pid):
        """A standard value's data bytes (support bitmaps at 0x00, 0x20...)."""
        standard = self.engine.standard()
        if pid & 0x1F == 0:
            return support_bits(sorted(standard), pid)
        if pid == 0x83 and pid in standard and self.nox_cold > 0:
            self.nox_cold -= 1
            return self.NOX_COLD
        return standard.get(pid)

    def record(self, did):
        if did == 0xF150 and self.edc17:
            return b"\x0f\x1f\x70"
        if did == 0xF150:
            return b"\x0f\x1f\xe8" if self.dde is not None else b"\x00\x00\x2b\x01"
        if self.dde and did in self.dde:
            return self.dde[did]
        if did >> 8 == 0xF4:
            return self.pid(did & 0xFF) if self.uds_obd else None
        if did in self.engine.defined():
            return self.engine.defined()[did]
        if did in self.dynamic:
            if self.forget_after is not None:
                self.forget_after -= 1
                if self.forget_after < 0:
                    self.forget_after = None
                    self.dynamic = {}
                    return None
            out = b""
            for src, pos, size in self.dynamic[did]:
                rec = self.record(src) or self.hidden.get(src, b"")
                out += rec[pos - 1 : pos - 1 + size].ljust(size, b"\0")
            return out
        return None


if __name__ == "__main__":
    gw = FakeGateway(16801, 16811)
    print(f"fake gateway on 127.0.0.1:{gw.port}, identification on UDP {gw.ident_port}")
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        gw.close()
