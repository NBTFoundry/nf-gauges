// SPDX-License-Identifier: MPL-2.0
// Unit tests: HSFZ framing and identification, the OBD formulas and plan,
// definition files, the DME's batches, units, the store's source priority,
// iDrive's JSON, wheel slip, the particulate filter's values, a diesel's
// gauges.
#include <math.h>
#include <sys/socket.h>
#include <fcntl.h>
#include "hud.hpp"
#include "nbt/app/clock.hpp"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "plot.hpp"
#include "car_art.hpp"
#include "channels.hpp"
#include "defs.hpp"
#include "dme.hpp"
#include "dyno.hpp"
#include "hsfz.hpp"
#include "hsfz_link.hpp"
#include "obd.hpp"
#include "names.hpp"
#include "nbt/app/car_data.hpp"
#include "nbt/ui/text.hpp"
#include "phone_page.hpp"
#include "sources.hpp"
#include "ui.hpp"
#include "units.hpp"

using namespace gauges;

namespace {

int g_failures = 0, g_checks = 0;

#define CHECK(cond)                                                                                \
    do {                                                                                           \
        ++g_checks;                                                                                \
        if (!(cond)) {                                                                             \
            ++g_failures;                                                                          \
            fprintf(stderr, "%s:%d: CHECK(%s) failed\n", __FILE__, __LINE__, #cond);               \
        }                                                                                          \
    } while (0)
#define CHECK_NEAR(a, b, eps) CHECK(fabs(static_cast<double>(a) - static_cast<double>(b)) <= (eps))

void test_hsfz_frames() {
    uint8_t out[64];
    const uint8_t req[3] = {0x22, 0xF4, 0x0C};
    const size_t n = hsfz_diag(0xF4, 0x12, req, sizeof(req), out, sizeof(out));
    const uint8_t want[] = {0, 0, 0, 5, 0, 1, 0xF4, 0x12, 0x22, 0xF4, 0x0C};
    CHECK(n == sizeof(want) && !memcmp(out, want, n));
    CHECK(hsfz_diag(0xF4, 0x12, req, sizeof(req), out, 8) == 0);
    const size_t a = hsfz_alive_reply(0xF4, out, sizeof(out));
    const uint8_t alive[] = {0, 0, 0, 2, 0, 0x13, 0x00, 0xF4};
    CHECK(a == sizeof(alive) && !memcmp(out, alive, a));

    // A stream split anywhere: ack, then the answer.
    const uint8_t stream[] = {0, 0, 0, 5, 0, 2, 0xF4, 0x12, 0x22, 0xF4, 0x0C,
                              0, 0, 0, 7, 0, 1, 0x12, 0xF4, 0x62, 0xF4, 0x0C, 0x0D, 0x28};
    for (size_t cut = 0; cut <= sizeof(stream); ++cut) {
        HsfzReader r;
        HsfzFrame f;
        r.feed(stream, cut);
        int frames = 0;
        uint16_t controls[2] = {0, 0};
        while (r.next(&f)) {
            controls[frames++ & 1] = f.control;
        }
        r.feed(stream + cut, sizeof(stream) - cut);
        while (r.next(&f)) {
            if (frames < 2) {
                controls[frames] = f.control;
            }
            ++frames;
            if (f.control == kHsfzDiag) {
                CHECK(f.size == 7 && f.payload[0] == 0x12 && f.payload[5] == 0x0D);
            }
        }
        CHECK(frames == 2 && controls[0] == kHsfzAck && controls[1] == kHsfzDiag);
    }
    // An absurd length marks the stream bad.
    HsfzReader bad;
    const uint8_t huge[] = {0x7F, 0, 0, 0, 0, 1};
    HsfzFrame f;
    bad.feed(huge, sizeof(huge));
    CHECK(!bad.next(&f) && bad.bad());
}

void test_hsfz_ident() {
    const char body[] = "DIAGADR10BMWMAC001A37AABBCCBMWVINWBA3B5C50FF000001";
    uint8_t frame[128];
    const size_t n = hsfz_frame(kHsfzIdent, reinterpret_cast<const uint8_t *>(body), strlen(body),
                                frame, sizeof(frame));
    HsfzIdent id;
    CHECK(hsfz_parse_ident(frame, n, &id));
    CHECK(id.address == 0x10);
    CHECK(!strcmp(id.mac, "001A37AABBCC"));
    CHECK(!strcmp(id.vin, "WBA3B5C50FF000001"));
    frame[5] = 0x01;
    CHECK(!hsfz_parse_ident(frame, n, &id));
    frame[5] = 0x11;
    CHECK(!hsfz_parse_ident(frame, n - 1, &id)); // length mismatch
}

void test_addresses() {
    Gateway gw;
    CHECK(parse_address("169.254.10.20", &gw) && gw.port == kHsfzDiagPort);
    char ip[16];
    format_ip(gw.ip, ip, sizeof(ip));
    CHECK(!strcmp(ip, "169.254.10.20"));
    CHECK(parse_address("127.0.0.1:16801", &gw) && gw.port == 16801);
    CHECK(!parse_address("127.0.0.1:0", &gw));
    CHECK(!parse_address("300.0.0.1", &gw));
    CHECK(!parse_address("1.2.3", &gw));
    CHECK(!parse_address("1.2.3.4:5x", &gw));
}

void test_uds() {
    const uint8_t nrc[] = {0x7F, 0x22, 0x31};
    uint8_t service = 0, code = 0;
    CHECK(uds_negative(nrc, sizeof(nrc), &service, &code) && service == 0x22 && code == 0x31);
    const uint8_t pos[] = {0x62, 0xF4, 0x0C, 0, 0};
    CHECK(!uds_negative(pos, sizeof(pos), &service, &code));
    CHECK(!strcmp(uds_nrc_text(0x31), "request out of range"));
}

float decode1(uint8_t pid, const uint8_t *d, size_t n, int channel) {
    ObdValue v[kObdMaxValues];
    const int k = obd_decode(pid, d, n, v, kObdMaxValues);
    for (int i = 0; i < k; ++i) {
        if (v[i].channel == channel) {
            return v[i].value;
        }
    }
    return NAN;
}

void test_obd() {
    const uint8_t rpm[] = {0x0D, 0x28};
    CHECK_NEAR(decode1(0x0C, rpm, 2, kRpm), 842.0, 1e-3);
    const uint8_t timing[] = {0x90};
    CHECK_NEAR(decode1(0x0E, timing, 1, kTiming), 8.0, 1e-3);
    const uint8_t coolant[] = {0x7B};
    CHECK_NEAR(decode1(0x05, coolant, 1, kCoolant), 83.0, 1e-3);
    const uint8_t lambda34[] = {0x80, 0x00, 0x80, 0x00};
    CHECK_NEAR(decode1(0x34, lambda34, 4, kLambda), 1.0, 1e-4);
    const uint8_t lambda24[] = {0x80, 0x00, 0x00, 0x00};
    CHECK_NEAR(decode1(0x24, lambda24, 4, kLambda), 1.0, 1e-4);
    const uint8_t rail[] = {0x03, 0xE8};
    CHECK_NEAR(decode1(0x23, rail, 2, kRail), 10000.0, 1e-2);
    // 0x87: sensor A present, 200 kPa = 6400/32.
    const uint8_t map87[] = {0x01, 0x19, 0x00, 0x00, 0x00};
    CHECK_NEAR(decode1(0x87, map87, 5, kMap), 200.0, 1e-3);
    // 0x70: commanded and actual A present.
    const uint8_t boost70[] = {0x03, 0x19, 0x00, 0x16, 0x80, 0, 0, 0, 0, 0};
    CHECK_NEAR(decode1(0x70, boost70, 10, kBoostTarget), 200.0, 1e-3);
    CHECK_NEAR(decode1(0x70, boost70, 10, kMap), 180.0, 1e-3);
    const uint8_t only_target[] = {0x01, 0x19, 0x00, 0x16, 0x80, 0, 0, 0, 0, 0};
    CHECK(isnan(decode1(0x70, only_target, 10, kMap)));
    // Too short.
    CHECK(isnan(decode1(0x0C, rpm, 1, kRpm)));
    CHECK(obd_find(0x99) == NULL);

    // Support bitmaps: F400 says 0x01-0x20, its last bit that 0x20 block exists.
    uint8_t supported[32];
    memset(supported, 0, sizeof(supported));
    const uint8_t bits00[] = {0x18, 0x3B, 0x80, 0x11}; // 04 05 0b 0c 0d 0f 10 11 ... 20
    obd_support_set(supported, 0x00, bits00);
    CHECK(obd_supported(supported, 0x04) && obd_supported(supported, 0x05));
    CHECK(obd_supported(supported, 0x0B) && obd_supported(supported, 0x0C));
    CHECK(!obd_supported(supported, 0x0E));
    CHECK(obd_supported(supported, 0x20));
    const uint8_t bits80[] = {0x00, 0x00, 0x00, 0x00};
    obd_support_set(supported, 0x80, bits80);
    // 0x87 then 0x0B both give the manifold, but 0x87's first byte says
    // whether it has it: both are planned, the first answers decide.
    const uint8_t with87[] = {0x02, 0x00, 0x00, 0x00}; // 0x87
    obd_support_set(supported, 0x80, with87);
    CHECK(obd_supported(supported, 0x87));
    uint8_t pids[96];
    const int n = obd_plan(supported, pids, 96);
    bool has87 = false, has0b = false;
    for (int i = 0; i < n; ++i) {
        has87 = has87 || pids[i] == 0x87;
        has0b = has0b || pids[i] == 0x0B;
    }
    CHECK(has87 && has0b);

    // Mode 01 answers: PID, data, PID, data..., in any order; a PID of
    // unknown size ends the split.
    const uint8_t multi[] = {0x0C, 0x1F, 0x40, 0x05, 0x82, 0x00, 0xBE, 0x1F, 0xA8, 0x13};
    const uint8_t asked[] = {0x05, 0x0C, 0x0B, 0x00};
    int offset[4];
    CHECK(obd_split(multi, sizeof(multi), asked, 4, offset) == 3);
    CHECK(offset[0] == 4 && offset[1] == 1 && offset[2] == -1 && offset[3] == 6);
    const uint8_t unknown[] = {0x0C, 0x1F, 0x40, 0x99, 0x01, 0x05, 0x82};
    CHECK(obd_split(unknown, sizeof(unknown), asked, 4, offset) == 1 && offset[0] == -1);
    const uint8_t cut[] = {0x0C, 0x1F};
    CHECK(obd_split(cut, sizeof(cut), asked, 4, offset) == 0 && offset[1] == -1);
}

// The PIDs planned for a support set, as a string ("0c 70 0d").
void plan_text(const uint8_t *supported, char *out, size_t size) {
    uint8_t pids[96];
    const int n = obd_plan(supported, pids, 96);
    size_t used = 0;
    out[0] = '\0';
    for (int i = 0; i < n && used + 4 < size; ++i) {
        used += static_cast<size_t>(snprintf(out + used, size - used, "%s%02x", i ? " " : "", pids[i]));
    }
}

void support_of(uint8_t *supported, const uint8_t *pids, size_t count) {
    memset(supported, 0, 32);
    for (size_t i = 0; i < count; ++i) {
        supported[pids[i] / 8] |= static_cast<uint8_t>(1u << (pids[i] % 8));
    }
}

// The bitmaps of mode 01 (01 00, 20, ... C0) keep the plan to what the
// engine has; alternatives that give a channel for sure leave the others out.
void test_obd_plan() {
    // A G31 520d (B47 diesel): what its DME was asked in mode 01.
    const uint8_t b47[] = {0x70, 0x0C, 0x11, 0x49, 0x05, 0x0F, 0x46,
                           0x04, 0x10, 0x42, 0x8B, 0x7A, 0x33, 0x0D};
    uint8_t supported[32];
    support_of(supported, b47, sizeof(b47));
    char text[256];
    plan_text(supported, text, sizeof(text));
    CHECK(!strcmp(text, "0c 70 0d 11 49 33 05 0f 46 04 10 42 8b 7a"));
    // The bitmaps as the DME sends them (bit 7 of 01 00's first byte: PID
    // 01); the last bit of each block says the next one exists.
    uint8_t bits[32];
    memset(bits, 0, sizeof(bits));
    const uint8_t b00[] = {0x18, 0x3F, 0x80, 0x01}; // 04 05 0b 0c 0d 0e 0f 10 11 20
    const uint8_t b20[] = {0x60, 0x00, 0x20, 0x01}; // 22 23 33 40
    const uint8_t b40[] = {0x44, 0x81, 0x00, 0x89}; // 42 46 49 50 59 5d 60
    const uint8_t b60[] = {0x62, 0x00, 0x00, 0xB1}; // 62 63 67 79 7b 7c 80
    const uint8_t b80[] = {0x00, 0x20, 0x00, 0x00}; // 8b
    obd_support_set(bits, 0x00, b00);
    obd_support_set(bits, 0x20, b20);
    obd_support_set(bits, 0x40, b40);
    obd_support_set(bits, 0x60, b60);
    obd_support_set(bits, 0x80, b80);
    plan_text(bits, text, sizeof(text));
    // 23 gives the rail for sure (59 and 22 left out), 0e the timing (5d
    // left out); 0b stays after the masked 87, 79 and 7b are masked: their
    // first answers decide. 50, 67: not the gauges'.
    CHECK(!strcmp(text, "0c 62 0b 0d 11 49 23 0e 33 05 0f 46 79 04 10 42 63 8b 7b 7c"));
    CHECK(!obd_supported(bits, 0x01) && obd_supported(bits, 0x20) && obd_supported(bits, 0x80));
    CHECK(!obd_supported(bits, 0x87) && obd_supported(bits, 0x8B));
    // Lambda: sensor 1 with current before the one with voltage; a petrol
    // engine's spark timing before the injection timing.
    const uint8_t both[] = {0x24, 0x34, 0x35, 0x0E, 0x5D, 0x44, 0x59};
    support_of(supported, both, sizeof(both));
    plan_text(supported, text, sizeof(text));
    CHECK(!strcmp(text, "59 34 44 0e"));
    // Another G31 520d (B47): its bitmaps 00 981b8013 20 8001a001 40
    // ccc00001 60 00890141 80 21300000, no 0x23-0x59 nor 0x24-0x3B: 0x6D
    // gives the rail, 0x8C the lambda, both every cycle.
    const uint8_t c00[] = {0x98, 0x1B, 0x80, 0x13}, c20[] = {0x80, 0x01, 0xA0, 0x01};
    const uint8_t c40[] = {0xCC, 0xC0, 0x00, 0x01}, c60[] = {0x00, 0x89, 0x01, 0x41};
    const uint8_t c80[] = {0x21, 0x30, 0x00, 0x00};
    memset(bits, 0, sizeof(bits));
    obd_support_set(bits, 0x00, c00);
    obd_support_set(bits, 0x20, c20);
    obd_support_set(bits, 0x40, c40);
    obd_support_set(bits, 0x60, c60);
    obd_support_set(bits, 0x80, c80);
    CHECK(obd_supported(bits, 0x6D) && obd_supported(bits, 0x83) && obd_supported(bits, 0x8C));
    CHECK(obd_supported(bits, 0x88) && !obd_supported(bits, 0x5D) && !obd_supported(bits, 0x7C));
    plan_text(bits, text, sizeof(text));
    CHECK(!strcmp(text, "0c 70 0d 11 49 6d 8c 33 05 0f 46 78 04 10 42 69 83 8b 7a"));
    // Where 0x23 gives the rail and 0x34 the lambda for sure, 0x6D and 0x8C
    // are not read; without them they come before the relative rail pressure
    // and the other lambda sensors (masked: their first answers decide).
    const uint8_t rail_lambda[] = {0x23, 0x6D, 0x22, 0x34, 0x8C, 0x35};
    support_of(supported, rail_lambda, sizeof(rail_lambda));
    plan_text(supported, text, sizeof(text));
    CHECK(!strcmp(text, "23 34"));
    const uint8_t without[] = {0x6D, 0x22, 0x8C, 0x35};
    support_of(supported, without, sizeof(without));
    plan_text(supported, text, sizeof(text));
    CHECK(!strcmp(text, "6d 22 8c 35"));
    // Nothing supported, nothing read.
    memset(supported, 0, sizeof(supported));
    plan_text(supported, text, sizeof(text));
    CHECK(!strcmp(text, ""));
}

// SAE J1979's data sizes: a wrong one breaks the split of a several-PID answer.
void test_obd_sizes() {
    const uint8_t pid[] = {0x22, 0x23, 0x24, 0x2B, 0x2C, 0x34, 0x3B, 0x3C, 0x3F, 0x44, 0x59, 0x5C,
                           0x5D, 0x62, 0x63, 0x69, 0x6B, 0x6D, 0x70, 0x77, 0x78, 0x79, 0x7A, 0x7B,
                           0x7C, 0x83, 0x87, 0x8B, 0x8C};
    const uint8_t size[] = {2, 2, 4, 4, 1, 4, 4, 2, 2, 2, 2, 1, 2, 1, 2, 7, 5, 11, 10, 5, 9, 9,
                            7, 7, 9, 9, 5, 7, 17};
    for (size_t i = 0; i < sizeof(pid); ++i) {
        const ObdPid *p = obd_find(pid[i]);
        CHECK(p && p->size == size[i]);
    }
    // Every value a PID decodes to is one of the channels it can give, and
    // the table has each PID once.
    for (size_t i = 0; i < obd_pid_count(); ++i) {
        const ObdPid &p = obd_pid(i);
        CHECK(obd_find(p.pid) == &p);
        int channels[kObdMaxValues];
        const int k = obd_channels(p.pid, channels, kObdMaxValues);
        CHECK(k > 0 || p.pid == 0x63);
        for (int first = 0; first < 256; first += 17) {
            uint8_t d[17];
            memset(d, 0x21, sizeof(d));
            d[0] = static_cast<uint8_t>(first);
            ObdValue v[kObdMaxValues];
            const int got = obd_decode(p.pid, d, p.size, v, kObdMaxValues);
            for (int j = 0; j < got; ++j) {
                bool listed = false;
                for (int c = 0; c < k; ++c) {
                    listed = listed || channels[c] == v[j].channel;
                }
                CHECK(listed);
            }
        }
    }
}

// The diesel's values, decoded from raw bytes (the G31 520d's answers where
// it gave them).
void test_obd_diesel() {
    // 01 70 0c 11 49 -> 41 70 02 00 00 09 63 00 00 00 00 00 0c 0c 24 11 c8 49 26:
    // 0x70 has boost sensor A only (bit 1): 0x0963 / 32 = 75.1 kPa absolute.
    const uint8_t a1[] = {0x70, 0x02, 0x00, 0x00, 0x09, 0x63, 0x00, 0x00, 0x00, 0x00, 0x00,
                          0x0C, 0x0C, 0x24, 0x11, 0xC8, 0x49, 0x26};
    const uint8_t q1[] = {0x70, 0x0C, 0x11, 0x49};
    int off[6];
    CHECK(obd_split(a1, sizeof(a1), q1, 4, off) == 4);
    CHECK(off[0] == 1 && off[1] == 12 && off[2] == 15 && off[3] == 17);
    CHECK_NEAR(decode1(0x70, a1 + off[0], 10, kMap), 75.09375, 1e-4);
    CHECK(isnan(decode1(0x70, a1 + off[0], 10, kBoostTarget)));
    CHECK_NEAR(decode1(0x0C, a1 + off[1], 2, kRpm), 777.0, 1e-3);
    CHECK_NEAR(decode1(0x11, a1 + off[2], 1, kThrottle), 78.431, 1e-2);
    CHECK_NEAR(decode1(0x49, a1 + off[3], 1, kPedal), 14.902, 1e-2);
    // 01 05 0f 46 04 10 42 -> 41 05 7f 0f 2c 46 27 04 66 10 03 8c 42 38 90.
    const uint8_t a2[] = {0x05, 0x7F, 0x0F, 0x2C, 0x46, 0x27, 0x04, 0x66,
                          0x10, 0x03, 0x8C, 0x42, 0x38, 0x90};
    const uint8_t q2[] = {0x05, 0x0F, 0x46, 0x04, 0x10, 0x42};
    CHECK(obd_split(a2, sizeof(a2), q2, 6, off) == 6);
    CHECK_NEAR(decode1(0x05, a2 + off[0], 1, kCoolant), 87.0, 1e-3);
    CHECK_NEAR(decode1(0x0F, a2 + off[1], 1, kIntakeAir), 4.0, 1e-3);
    CHECK_NEAR(decode1(0x46, a2 + off[2], 1, kAmbient), -1.0, 1e-3);
    CHECK_NEAR(decode1(0x04, a2 + off[3], 1, kLoad), 40.0, 1e-3);
    CHECK_NEAR(decode1(0x10, a2 + off[4], 2, kMaf), 9.08, 1e-3);
    CHECK_NEAR(decode1(0x42, a2 + off[5], 2, kVoltage), 14.48, 1e-3);
    // 01 8b 7a 33 0d 05 0f -> 41 8b 1f 08 ff 00 00 00 00 7a 01 00 78 00 00 00
    // 00 33 63 0d 04 05 7f 0f 2c: not regenerating, trigger 100 %, no
    // averages; 1.2 kPa across the filter; 99 kPa outside; 4 km/h.
    const uint8_t a3[] = {0x8B, 0x1F, 0x08, 0xFF, 0x00, 0x00, 0x00, 0x00, 0x7A, 0x01,
                          0x00, 0x78, 0x00, 0x00, 0x00, 0x00, 0x33, 0x63, 0x0D, 0x04,
                          0x05, 0x7F, 0x0F, 0x2C};
    const uint8_t q3[] = {0x8B, 0x7A, 0x33, 0x0D, 0x05, 0x0F};
    CHECK(obd_split(a3, sizeof(a3), q3, 6, off) == 6);
    CHECK_NEAR(decode1(0x8B, a3 + off[0], 7, kDpfRegen), kRegenOff, 1e-6);
    CHECK_NEAR(decode1(0x8B, a3 + off[0], 7, kDpfLoad), 100.0, 1e-3);
    CHECK(isnan(decode1(0x8B, a3 + off[0], 7, kDpfAvgTime)));
    CHECK(isnan(decode1(0x8B, a3 + off[0], 7, kDpfAvgDistance)));
    CHECK_NEAR(decode1(0x7A, a3 + off[1], 7, kDpfDelta), 1.2, 1e-4);
    CHECK_NEAR(decode1(0x33, a3 + off[2], 1, kBaro), 99.0, 1e-3);
    CHECK_NEAR(decode1(0x0D, a3 + off[3], 1, kSpeed), 4.0, 1e-3);

    // 0x70: commanded and sensor B when A has neither (second turbo).
    const uint8_t boost_b[] = {0x18, 0, 0, 0, 0, 0x19, 0x00, 0x16, 0x80, 0};
    CHECK_NEAR(decode1(0x70, boost_b, 10, kBoostTarget), 200.0, 1e-3);
    CHECK_NEAR(decode1(0x70, boost_b, 10, kMap), 180.0, 1e-3);
    // A has them: A's, B's ignored.
    const uint8_t boost_ab[] = {0x1B, 0x19, 0x00, 0x16, 0x80, 0x00, 0x20, 0x00, 0x20, 0};
    CHECK_NEAR(decode1(0x70, boost_ab, 10, kBoostTarget), 200.0, 1e-3);
    CHECK_NEAR(decode1(0x70, boost_ab, 10, kMap), 180.0, 1e-3);
    // 0x87: sensor B only.
    const uint8_t map_b[] = {0x02, 0x00, 0x00, 0x0C, 0x80};
    CHECK_NEAR(decode1(0x87, map_b, 5, kMap), 100.0, 1e-3);
    // Rail: 0x59 absolute, 10 kPa a bit (2000 -> 200 bar); 0x22 relative to
    // the manifold, 0.079 kPa a bit (5063 -> 4 bar).
    const uint8_t rail59[] = {0x07, 0xD0};
    CHECK_NEAR(decode1(0x59, rail59, 2, kRail), 20000.0, 1e-2);
    const uint8_t rail22[] = {0x13, 0xC7};
    CHECK_NEAR(decode1(0x22, rail22, 2, kRail), 399.977, 1e-2);
    // Lambda of other sensors and the commanded ratio, 2/65536 a bit.
    const uint8_t ratio[] = {0x90, 0x00, 0x80, 0x00};
    CHECK_NEAR(decode1(0x35, ratio, 4, kLambda), 1.125, 1e-4);
    CHECK_NEAR(decode1(0x2B, ratio, 4, kLambda), 1.125, 1e-4);
    CHECK_NEAR(decode1(0x44, ratio, 2, kLambdaTarget), 1.125, 1e-4);
    // 0x5D: the main injection 5.5 degrees before top dead centre:
    // (5.5 + 210) x 128 = 27584.
    const uint8_t inj[] = {0x6B, 0xC0};
    CHECK_NEAR(decode1(0x5D, inj, 2, kTiming), 5.5, 1e-3);
    const uint8_t inj_after[] = {0x68, 0x00}; // 26624 / 128 - 210 = -2.0
    CHECK_NEAR(decode1(0x5D, inj_after, 2, kTiming), -2.0, 1e-3);
    // 0x77: bank 1 sensor 1, else the first sensor there.
    const uint8_t cact[] = {0x01, 0x50, 0x00, 0x00, 0x00};
    CHECK_NEAR(decode1(0x77, cact, 5, kChargeAir), 40.0, 1e-3);
    const uint8_t cact2[] = {0x02, 0x00, 0x46, 0x00, 0x00};
    CHECK_NEAR(decode1(0x77, cact2, 5, kChargeAir), 30.0, 1e-3);
    const uint8_t none[] = {0x00, 0x50, 0x46, 0x00, 0x00};
    CHECK(isnan(decode1(0x77, none, 5, kChargeAir)));
    // 0x78/0x79: 1/10 degree - 40: 4900 -> 450 C; sensor 3 alone.
    const uint8_t egt[] = {0x01, 0x13, 0x24, 0, 0, 0, 0, 0, 0};
    CHECK_NEAR(decode1(0x78, egt, 9, kExhaust), 450.0, 1e-3);
    const uint8_t egt3[] = {0x04, 0, 0, 0, 0, 0x0F, 0xA0, 0, 0}; // 4000 -> 360
    CHECK_NEAR(decode1(0x79, egt3, 9, kExhaust), 360.0, 1e-3);
    // Catalyst bank 1 sensor 2.
    const uint8_t cat[] = {0x1C, 0x84}; // 7300 -> 690
    CHECK_NEAR(decode1(0x3E, cat, 2, kCatalyst), 690.0, 1e-3);
    // 0x7B: bank 2's filter; 0x7C: bank 2's temperatures without bank 1's.
    const uint8_t drop2[] = {0x01, 0x00, 0xC8, 0, 0, 0, 0};
    CHECK_NEAR(decode1(0x7B, drop2, 7, kDpfDelta), 2.0, 1e-4);
    const uint8_t temps2[] = {0x0C, 0, 0, 0, 0, 0x19, 0x00, 0x19, 0xC8};
    CHECK_NEAR(decode1(0x7C, temps2, 9, kDpfInTemp), 600.0, 1e-3);
    CHECK_NEAR(decode1(0x7C, temps2, 9, kDpfOutTemp), 620.0, 1e-3);
    // 0x69: the actual opening (C), else the commanded one (B).
    const uint8_t egr[] = {0x07, 0x80, 0x66, 0x80, 0, 0, 0};
    CHECK_NEAR(decode1(0x69, egr, 7, kEgr), 40.0, 1e-3);
    const uint8_t egr_cmd[] = {0x01, 0x80, 0x66, 0x80, 0, 0, 0};
    CHECK_NEAR(decode1(0x69, egr_cmd, 7, kEgr), 50.196, 1e-2);
    const uint8_t egr2c[] = {0x33};
    CHECK_NEAR(decode1(0x2C, egr2c, 1, kEgr), 20.0, 1e-3);
    // 0x6B: sensor A, A - 40; a wide range one is left out.
    const uint8_t egrt[] = {0x01, 0x96, 0, 0, 0};
    CHECK_NEAR(decode1(0x6B, egrt, 5, kEgrTemp), 110.0, 1e-3);
    const uint8_t egrt_wide[] = {0x11, 0x96, 0, 0, 0};
    CHECK(isnan(decode1(0x6B, egrt_wide, 5, kEgrTemp)));
    // 0x83: bank 1 sensor 1, ppm; none while it has no result or reads 0xFFFF.
    const uint8_t nox[] = {0x03, 0x00, 0xC8, 0x00, 0x14, 0, 0, 0, 0};
    CHECK_NEAR(decode1(0x83, nox, 9, kNox), 200.0, 1e-3);
    const uint8_t nox_wait[] = {0x13, 0x00, 0xC8, 0x00, 0x14, 0, 0, 0, 0};
    CHECK(isnan(decode1(0x83, nox_wait, 9, kNox)));
    const uint8_t nox_ff[] = {0x01, 0xFF, 0xFF, 0, 0, 0, 0, 0, 0};
    CHECK(isnan(decode1(0x83, nox_ff, 9, kNox)));
    // Oil, torque.
    const uint8_t oil[] = {0x8C};
    CHECK_NEAR(decode1(0x5C, oil, 1, kOil), 100.0, 1e-3);
    const uint8_t torque[] = {0xAF};
    CHECK_NEAR(decode1(0x62, torque, 1, kTorque), 50.0, 1e-3);
    // Every bit set: no value.
    const uint8_t ff[] = {0xFF, 0xFF, 0xFF, 0xFF};
    CHECK(obd_no_value(0x0D, ff, 1) && obd_no_value(0x36, ff, 4) && obd_no_value(0x44, ff, 2));
    const uint8_t slow[] = {0x04};
    CHECK(!obd_no_value(0x0C, ff, 2) && !obd_no_value(0x0D, slow, 1));

    // Which PID gives each channel: the first whose answer had it.
    ObdOwners owners;
    const uint8_t map87[] = {0x01, 0x19, 0x00, 0x00, 0x00};
    ObdValue v[kObdMaxValues];
    int k = obd_decode(0x87, map87, 5, v, kObdMaxValues);
    CHECK(owners.keep(0x87, v, k) == 1 && owners.owner(kMap) == 0x87);
    const uint8_t boost70[] = {0x03, 0x19, 0x00, 0x16, 0x80, 0, 0, 0, 0, 0};
    k = obd_decode(0x70, boost70, 10, v, kObdMaxValues);
    CHECK(k == 2);
    // 0x70 keeps its target, not the manifold 0x87 gives.
    CHECK(owners.keep(0x70, v, k) == 1 && v[0].channel == kBoostTarget);
    const uint8_t map0b[] = {0xC8};
    k = obd_decode(0x0B, map0b, 1, v, kObdMaxValues);
    CHECK(owners.keep(0x0B, v, k) == 0); // nothing of its own: not read again
    k = obd_decode(0x87, map87, 5, v, kObdMaxValues);
    CHECK(owners.keep(0x87, v, k) == 1); // the next answers too
    owners.clear();
    CHECK(owners.owner(kMap) == 0);
    // Without 0x87 (or its sensor A), 0x70 gives both.
    k = obd_decode(0x70, boost70, 10, v, kObdMaxValues);
    CHECK(owners.keep(0x70, v, k) == 2 && owners.owner(kMap) == 0x70);
}

// Whether `pid`'s answer gives `channel` (with a value, or NaN: a sensor not
// ready yet).
bool gives(uint8_t pid, const uint8_t *d, size_t n, int channel) {
    ObdValue v[kObdMaxValues];
    const int k = obd_decode(pid, d, n, v, kObdMaxValues);
    for (int i = 0; i < k; ++i) {
        if (v[i].channel == channel) {
            return true;
        }
    }
    return false;
}

// SAE J1979 0x6D (fuel pressure control), 0x8C (wide range O2 sensors) and a
// sensor not ready yet (0x83's NOx while cold): its channel without a value,
// so the PID stays read.
void test_obd_rail_lambda_nox() {
    // 0x6D: A bits 0-2 commanded rail A, rail A, temperature A; D-E the rail,
    // 10 kPa a bit: 2990 -> 29900 kPa (299 bar); the commanded 300 bar and
    // 40 C have no channel.
    const uint8_t rail[] = {0x07, 0x0B, 0xB8, 0x0B, 0xAE, 0x50, 0, 0, 0, 0, 0};
    CHECK_NEAR(decode1(0x6D, rail, 11, kRail), 29900.0, 1e-2);
    ObdValue v[kObdMaxValues];
    CHECK(obd_decode(0x6D, rail, 11, v, kObdMaxValues) == 1);
    // System B's (bits 3-5, G-K) when A has no rail pressure.
    const uint8_t rail_b[] = {0x18, 0, 0, 0, 0, 0, 0x07, 0xD0, 0x07, 0xC6, 0};
    CHECK_NEAR(decode1(0x6D, rail_b, 11, kRail), 19900.0, 1e-2);
    // Only the commanded pressure: no rail value (the commanded is not the rail).
    const uint8_t commanded[] = {0x09, 0x0B, 0xB8, 0x0B, 0xAE, 0x50, 0x07, 0xD0, 0x07, 0xC6, 0};
    CHECK(!gives(0x6D, commanded, 11, kRail));
    CHECK(isnan(decode1(0x6D, rail, 10, kRail))); // short
    // 0x8C: A bits 0-3 the O2 concentrations, 4-7 the lambdas of bank 1
    // sensor 1, 2, bank 2 sensor 1, 2; J-Q the lambdas, 1/8192 a bit:
    // 0x5000 -> 2.5 (a diesel's lean mixture, beyond 0x34's 2).
    const uint8_t wide[] = {0x11, 0x33, 0x33, 0, 0, 0, 0, 0, 0, 0x50, 0x00, 0, 0, 0, 0, 0, 0};
    CHECK_NEAR(decode1(0x8C, wide, 17, kLambda), 2.5, 1e-4);
    CHECK(obd_decode(0x8C, wide, 17, v, kObdMaxValues) == 1);
    // Bank 2 sensor 1 alone (bit 6, N-O): 0x2000 -> 1.0.
    const uint8_t wide21[] = {0x40, 0,    0,    0,    0,    0,    0, 0, 0,
                              0x7F, 0xFF, 0x7F, 0xFF, 0x20, 0x00, 0, 0};
    CHECK_NEAR(decode1(0x8C, wide21, 17, kLambda), 1.0, 1e-4);
    // Concentrations only: no lambda.
    const uint8_t conc[] = {0x0F, 0x33, 0x33, 0x33, 0x33, 0x33, 0x33, 0x33, 0x33,
                            0x20, 0x00, 0x20, 0x00, 0x20, 0x00, 0x20, 0x00};
    CHECK(!gives(0x8C, conc, 17, kLambda));
    // Every bit set: the sensor is there, no value now.
    const uint8_t wide_ff[] = {0x10, 0, 0, 0, 0, 0, 0, 0, 0, 0xFF, 0xFF, 0, 0, 0, 0, 0, 0};
    CHECK(gives(0x8C, wide_ff, 17, kLambda) && isnan(decode1(0x8C, wide_ff, 17, kLambda)));
    // A mode 01 answer with both: 41 0c 0c 24 6d <11> 8c <17> 0d 04.
    uint8_t answer[3 + 1 + 11 + 1 + 17 + 2] = {0x0C, 0x0C, 0x24, 0x6D};
    memcpy(answer + 4, rail, 11);
    answer[15] = 0x8C;
    memcpy(answer + 16, wide, 17);
    answer[33] = 0x0D;
    answer[34] = 0x04;
    const uint8_t asked[] = {0x0C, 0x6D, 0x8C, 0x0D};
    int off[4];
    CHECK(obd_split(answer, sizeof(answer), asked, 4, off) == 4);
    CHECK(off[0] == 1 && off[1] == 4 && off[2] == 16 && off[3] == 34);
    CHECK_NEAR(decode1(0x6D, answer + off[1], 11, kRail), 29900.0, 1e-2);
    CHECK_NEAR(decode1(0x8C, answer + off[2], 17, kLambda), 2.5, 1e-4);

    // 0x83 as a B47 answered with the engine off: sensors 1 and 2 of bank 1,
    // both 0xFFFF. The NOx channel without a value: read on.
    const uint8_t cold[] = {0x03, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00};
    CHECK(gives(0x83, cold, 9, kNox) && isnan(decode1(0x83, cold, 9, kNox)));
    const uint8_t no_result[] = {0x13, 0x00, 0xC8, 0x00, 0x14, 0, 0, 0, 0};
    CHECK(gives(0x83, no_result, 9, kNox) && isnan(decode1(0x83, no_result, 9, kNox)));
    const uint8_t warm[] = {0x03, 0x00, 0x96, 0x00, 0x0A, 0, 0, 0, 0};
    CHECK_NEAR(decode1(0x83, warm, 9, kNox), 150.0, 1e-3);
    // No sensor at all: nothing (left out after the first reading).
    const uint8_t no_sensor[] = {0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0, 0, 0, 0};
    CHECK(!gives(0x83, no_sensor, 9, kNox));
    // A sensor not ready is the PID's own: its first answer keeps it read.
    ObdOwners owners;
    int k = obd_decode(0x83, cold, 9, v, kObdMaxValues);
    CHECK(owners.keep(0x83, v, k) == 1 && owners.owner(kNox) == 0x83);
    k = obd_decode(0x83, warm, 9, v, kObdMaxValues);
    CHECK(owners.keep(0x83, v, k) == 1 && v[0].value == 150.0f);
    // A lambda not ready on 0x8C keeps it before a later sensor's PID.
    k = obd_decode(0x8C, wide_ff, 17, v, kObdMaxValues);
    CHECK(owners.keep(0x8C, v, k) == 1 && owners.owner(kLambda) == 0x8C);
    const uint8_t ratio[] = {0x90, 0x00, 0x80, 0x00};
    k = obd_decode(0x35, ratio, 4, v, kObdMaxValues);
    CHECK(owners.keep(0x35, v, k) == 0);
    // 0x6D after 0x23: the rail is 0x23's, 0x6D gives nothing of its own.
    const uint8_t rail23[] = {0x03, 0xE8};
    k = obd_decode(0x23, rail23, 2, v, kObdMaxValues);
    CHECK(owners.keep(0x23, v, k) == 1);
    k = obd_decode(0x6D, rail, 11, v, kObdMaxValues);
    CHECK(owners.keep(0x6D, v, k) == 0);
}

void test_definitions() {
    DefinitionSet *set = new DefinitionSet;
    definitions_clear(set);
    const char text[] = "\xEF\xBB\xBF# a comment\r\n"
                        "id,label,unit,ecu,did,pos,type,mul,div,add,min,max\r\n"
                        "\r\n"
                        "corr1,,,12,0x4A10,1,s8,0.375,1,0,,\r\n"
                        "map,,,12,4B20,1,u16,1,100,0,,\n"
                        "wastegate,Wastegate,%,12,5A20,3,u16,100,65535,0,0,100\n"
                        "bad id,,,12,1,1,u8,1\n"
                        "corr1,,,12,4A11,1,s8,1\n"
                        "x,,,12,1234,1,u24,1\n"
                        "y,,,12,1234,1,u8,1,0\n";
    const int added = definitions_parse(set, "test.csv", text, strlen(text));
    CHECK(added == 3);
    CHECK(set->count == 3);
    CHECK(set->error_count == 4);
    CHECK(set->defs[0].channel == kCorr1 && set->defs[0].did == 0x4A10 && set->defs[0].is_signed);
    CHECK(set->defs[1].channel == kMap && set->defs[1].size == 2);
    const int wg = channel_by_key("wastegate");
    CHECK(wg == kCustom1 && custom_used(wg));
    CHECK(!strcmp(channel_info(wg).label, "WASTEGATE") && !strcmp(custom_unit(wg), "%"));
    CHECK(set->defs[2].channel == wg && set->defs[2].pos == 3);
    // Without a rate: a built-in value's own (both fast here), a custom one
    // in turn.
    CHECK(set->defs[0].fast && set->defs[1].fast && !set->defs[2].fast && !channel_info(wg).fast);
    CHECK(!set->defs[0].minus_baro && !set->defs[1].minus_baro);

    float v = 0;
    const uint8_t corr[] = {0xFC}; // -4 * 0.375
    CHECK(definition_value(set->defs[0], corr, 1, &v));
    CHECK_NEAR(v, -1.5, 1e-6);
    const uint8_t map[] = {0x32, 0xB9}; // 12985 / 100 = 129.85 kPa
    CHECK(definition_value(set->defs[1], map, 2, &v));
    CHECK_NEAR(v, 129.85, 1e-3);
    const uint8_t wgrec[] = {0, 0, 0x80, 0x00};
    CHECK(definition_value(set->defs[2], wgrec, 4, &v));
    CHECK_NEAR(v, 50.0, 0.01);
    CHECK(!definition_value(set->defs[2], wgrec, 3, &v));
    const uint8_t s32[] = {0xFF, 0xFF, 0xFF, 0xFE};
    Definition d = set->defs[0];
    d.size = 4;
    d.mul = 1;
    CHECK(definition_value(d, s32, 4, &v));
    CHECK_NEAR(v, -2.0, 1e-6);
    definitions_clear(set);
    CHECK(!custom_used(kCustom1) && channel_by_key("wastegate") == -1);

    // The rate column (13th, optional) and the boost target as an absolute
    // pressure.
    const char rated[] = "id,label,unit,ecu,did,pos,type,mul,div,add,min,max,rate\n"
                         "boost_target_abs,,,12,5A30,1,u16,1,100,0,,\n"
                         "timing,,,12,4C01,1,s8,0.5,1,0,,,slow\n"
                         "knock,Knock,,12,4C02,1,u8,1,1,0,0,10,fast\n"
                         "egt,EGT,C,12,4C03,1,u16,1,10,-40,0,1000\n"
                         "duty,Duty,%,12,4C07,1,u8,1,1,0,0,100,slow\n"
                         "x2,,,12,4C04,1,u8,1,1,0,0,1,sometimes\n"
                         "boost_target,,,12,4C05,1,u16,1,100,0,,\n"
                         "y2,,,12,4C06,1,u8,1,1,0,0,1,fast,more\n";
    CHECK(definitions_parse(set, "rated.csv", rated, strlen(rated)) == 5);
    CHECK(set->error_count == 3);
    CHECK(strstr(set->errors[0], "line 7: rate: fast, slow or empty") != NULL);
    CHECK(strstr(set->errors[1], "line 8: id defined twice") != NULL);
    CHECK(strstr(set->errors[2], "line 9: expected") != NULL);
    CHECK(set->defs[0].channel == kBoostTarget && set->defs[0].minus_baro && set->defs[0].fast);
    CHECK(set->defs[1].channel == kTiming && !set->defs[1].fast && !set->defs[1].minus_baro);
    const int knock = channel_by_key("knock"), egt = channel_by_key("egt");
    const int duty = channel_by_key("duty");
    CHECK(set->defs[2].channel == knock && set->defs[2].fast && channel_info(knock).fast);
    CHECK(set->defs[3].channel == egt && !set->defs[3].fast && !channel_info(egt).fast);
    CHECK(set->defs[4].channel == duty && !set->defs[4].fast);
    CHECK(channel_by_key("boost_target_abs") == -1); // not a channel of its own
    const uint8_t abs_rec[] = {0x46, 0x50}; // 18000 / 100 = 180 kPa absolute
    CHECK(definition_value(set->defs[0], abs_rec, 2, &v));
    CHECK_NEAR(v, 180.0, 1e-3); // the DME takes the outside air's off (dme.cpp)
    definitions_clear(set);
    delete set;
}

void test_batches() {
    int batch[32];
    // Through the gateway: one identifier for the lot.
    const uint8_t five[] = {1, 2, 1, 2, 4};
    CHECK(dme_batches(five, 5, 0, batch) == 1);
    CHECK(batch[0] == 0 && batch[1] == 0 && batch[2] == 0 && batch[3] == 0 && batch[4] == 0);
    // Through NBT Manager's MOST tunnel (16 bytes a request): three values a
    // definition, 2c 01 f3xx and four bytes each.
    CHECK(dme_batches(five, 5, kDmeTunnelRequest, batch) == 2);
    CHECK(batch[0] == 0 && batch[1] == 0 && batch[2] == 0 && batch[3] == 1 && batch[4] == 1);
    // One left alone is read on its own.
    const uint8_t seven[] = {1, 1, 1, 1, 1, 1, 1};
    CHECK(dme_batches(seven, 7, kDmeTunnelRequest, batch) == 2);
    CHECK(batch[5] == 1 && batch[6] == -1);
    // 64 bytes at most each: a value goes to the first with room; one alone
    // in its identifier is read on its own and the others renumbered.
    const uint8_t large[] = {40, 30, 20, 4};
    CHECK(dme_batches(large, 4, 0, batch) == 1);
    CHECK(batch[0] == 0 && batch[1] == -1 && batch[2] == 0 && batch[3] == 0);
    const uint8_t spread[] = {60, 60, 2, 2, 3};
    CHECK(dme_batches(spread, 5, 0, batch) == 2);
    CHECK(batch[0] == 0 && batch[1] == 1 && batch[2] == 0 && batch[3] == 0 && batch[4] == 1);
    // Too short for two values: none.
    CHECK(dme_batches(five, 5, 11, batch) == 0);
    CHECK(batch[0] == -1 && batch[4] == -1);
    // Twenty values an identifier, eight identifiers at most.
    uint8_t ones[32];
    memset(ones, 1, sizeof(ones));
    CHECK(dme_batches(ones, 25, 0, batch) == 2);
    CHECK(batch[19] == 0 && batch[20] == 1 && batch[24] == 1);
    CHECK(dme_batches(ones, 30, kDmeTunnelRequest, batch) == kDmeMaxBatches);
    CHECK(batch[23] == kDmeMaxBatches - 1 && batch[24] == -1 && batch[29] == -1);
    CHECK(dme_batches(ones, 0, 0, batch) == 0);
}

void test_diesel_gauges() {
    Sample samples[kChannelCount];
    memset(samples, 0, sizeof(samples));
    // ENGINE's third gauge: the timing, on a diesel without one the
    // particulate filter's load, else the oil.
    CHECK(engine_third(samples, false) == kTiming);
    CHECK(engine_third(samples, true) == kOil);
    samples[kDpfLoad].valid = true;
    CHECK(engine_third(samples, true) == kDpfLoad);
    CHECK(engine_third(samples, false) == kTiming);
    samples[kTiming].valid = true; // a DDE with injection timing (0x5D)
    CHECK(engine_third(samples, true) == kTiming);
    // Lambda's range: a diesel runs lean.
    float lo = 0, hi = 0;
    channel_range(kLambda, false, &lo, &hi);
    CHECK_NEAR(lo, 0.7, 1e-6);
    CHECK_NEAR(hi, 1.3, 1e-6);
    channel_range(kLambda, true, &lo, &hi);
    CHECK(lo == 1.0f && hi == 10.0f);
    channel_range(kLambdaTarget, true, &lo, &hi);
    CHECK(lo == 1.0f && hi == 10.0f);
    channel_range(kBoost, true, &lo, &hi);
    CHECK(lo == channel_info(kBoost).min && hi == channel_info(kBoost).max);
}

void test_units() {
    Units metric = {false, false}, imperial = {true, true};
    char text[16];
    format_value(text, sizeof(text), kBoost, 123.0f, true, metric);
    CHECK(!strcmp(text, "1.23"));
    format_value(text, sizeof(text), kBoost, 100.0f, true, imperial);
    CHECK(!strcmp(text, "14.5"));
    format_value(text, sizeof(text), kBoost, -0.2f, true, metric);
    CHECK(!strcmp(text, "0.00"));
    format_value(text, sizeof(text), kCoolant, 100.0f, true, imperial);
    CHECK(!strcmp(text, "212"));
    format_value(text, sizeof(text), kLambda, 1.0f, true, imperial);
    CHECK(!strcmp(text, "14.7"));
    format_value(text, sizeof(text), kLambda, 0.85f, true, metric);
    CHECK(!strcmp(text, "0.85"));
    format_value(text, sizeof(text), kRail, 15000.0f, true, metric);
    CHECK(!strcmp(text, "150"));
    format_value(text, sizeof(text), kTiming, 12.5f, false, metric);
    CHECK(!strcmp(text, "--"));
    CHECK(!strcmp(unit_text(kBoost, imperial), "psi"));
    CHECK(!strcmp(unit_text(kLambda, metric), ""));
    CHECK(!strcmp(unit_text(kLambda, imperial), "AFR"));
    // The fuel left: litres, or US gallons; the range: km or miles.
    format_value(text, sizeof(text), kFuelLevel, 41.0f, true, metric);
    CHECK(!strcmp(text, "41") && !strcmp(unit_text(kFuelLevel, metric), "l"));
    format_value(text, sizeof(text), kFuelLevel, 41.0f, true, imperial);
    CHECK(!strcmp(text, "10.8") && !strcmp(unit_text(kFuelLevel, imperial), "gal"));
    format_value(text, sizeof(text), kRange, 522.0f, true, imperial);
    CHECK(!strcmp(text, "324") && !strcmp(unit_text(kRange, imperial), "mi"));
    CHECK(!strcmp(unit_text(kRange, metric), "km"));
}

// iDrive's oil temperature reads higher than the engine's own (issue 29): its
// peak goes once the engine gives one, and its later ones do not count. The same
// for the coolant: every temperature has a sensor or model per source.
void test_temperature_peak(int channel) {
    Store *s = new Store;
    s->set(channel, 98, kCarData, 1000);
    s->set(channel, 100, kCarData, 1100);
    CHECK(s->get(channel).max == 100 && s->get(channel).min == 98);
    s->set(channel, 85, kDme, 1200);
    s->set(channel, 87, kDme, 1300);
    CHECK(s->get(channel).value == 87 && s->get(channel).max == 87 && s->get(channel).min == 85);
    const uint64_t stale = 1300 + Store::kStaleMs + 1;
    s->set(channel, 102, kCarData, stale);
    CHECK(s->get(channel).value == 102 && s->get(channel).max == 87);
    s->reset_peaks(); // as shown
    s->set(channel, 104, kCarData, stale + 1);
    CHECK(s->get(channel).max == 104 && s->get(channel).min == 102);
    s->set(channel, 88, kDme, stale + 2);
    CHECK(s->get(channel).max == 88);
    s->drop(kDme); // without the engine's, iDrive's again
    s->set(channel, 101, kCarData, stale + 3);
    s->set(channel, 103, kCarData, stale + 4);
    CHECK(s->get(channel).value == 103 && s->get(channel).max == 103 && s->get(channel).min == 101);
    delete s;
}

void test_store() {
    test_temperature_peak(kOil);
    test_temperature_peak(kCoolant);
    Store *s = new Store;
    Sample all[kChannelCount];
    s->set(kRpm, 800, kCarData, 1000);
    s->set(kRpm, 850, kDme, 1100);
    s->set(kRpm, 900, kCarData, 1200); // the DME's is current: ignored
    s->snapshot(all);
    CHECK(all[kRpm].value == 850 && all[kRpm].source == kDme);
    s->set(kRpm, 950, kCarData, 1100 + Store::kStaleMs + 1); // the DME's is stale
    s->snapshot(all);
    CHECK(all[kRpm].value == 950 && all[kRpm].source == kCarData);
    CHECK(all[kRpm].max == 950 && all[kRpm].min == 800);
    s->reset_peaks();
    s->snapshot(all);
    CHECK(all[kRpm].max == 950 && all[kRpm].min == 950);
    s->set(kRpm, NAN, kDme, 5000);
    s->snapshot(all);
    CHECK(all[kRpm].value == 950);
    CHECK(fresh(all[kRpm], 4000) && !fresh(all[kRpm], 1100 + 2 * Store::kStaleMs + 2));
    s->drop(kCarData);
    s->snapshot(all);
    CHECK(!all[kRpm].valid);
    // A value its source reads in turn with others stays current for a turn
    // (car, 0.6.0: a 3 s turn, shown 2 s and "--" for 1 s), and a lower
    // source does not replace it meanwhile.
    s->set(kCoolant, 90, kDme, 10000, 7000);
    s->set(kCoolant, 20, kCarData, 15000);
    s->snapshot(all);
    CHECK(all[kCoolant].value == 90 && fresh(all[kCoolant], 16999) && !fresh(all[kCoolant], 17000));
    CHECK(fresh(all[kCoolant], 19000, 10000)); // a longer limit asked for still counts
    s->set(kCoolant, 20, kCarData, 17000);
    s->set(kCoolant, 91, kDme, 18000, 100); // never under kStaleMs
    s->snapshot(all);
    CHECK(all[kCoolant].value == 91 && fresh(all[kCoolant], 18000 + Store::kStaleMs - 1) &&
          !fresh(all[kCoolant], 18000 + Store::kStaleMs));
    delete s;
}

void test_json() {
    double v = 0;
    CHECK(json_number("{\"temperature\":{\"engine\":92,\"oil\":104}}", "oil", &v) && v == 104);
    CHECK(json_number("{\"temperature\":{\"engine\":92,\"oil\":104}}", "engine", &v) && v == 92);
    CHECK(json_number("{\"RPMSpeed\":812}", "RPMSpeed", &v) && v == 812);
    CHECK(json_number("{\"temperatureExterior\":-3.5}", "temperatureExterior", &v) && v == -3.5);
    CHECK(!json_number("{\"RPMSpeed\":812}", "RPM", &v));
    // The battery's charge from car data: % only, 255 is "not available".
    float soc = 0;
    CHECK(json_number("{\"battery\":82}", "battery", &v) && car_data_value(kBatterySoc, v, &soc) &&
          soc == 82);
    CHECK(!car_data_value(kBatterySoc, 255, &soc) && !car_data_value(kBatterySoc, 65535, &soc));
    // The fuel left and the range: 0 until the car gives them.
    const char *fuel = "{\"fuel\":{\"range\":522,\"reserve\":0,\"tanklevel\":41}}";
    float litres = 0, km = 0;
    CHECK(json_number(fuel, "tanklevel", &v) && car_data_value(kFuelLevel, v, &litres) && litres == 41);
    CHECK(json_number(fuel, "range", &v) && car_data_value(kRange, v, &km) && km == 522);
    CHECK(!car_data_value(kFuelLevel, 0, &litres) && !car_data_value(kRange, 0, &km));
    CHECK(!car_data_value(kFuelLevel, 65535, &litres) && !car_data_value(kRange, 65535, &km));
    CHECK(!json_number("{\"a\":\"x\"}", "a", &v));
}

void test_dpf() {
    // 0x8B: all there; regenerating, active; trigger 50% (0x80 = 50.2%);
    // 400 minutes, 420 km between regenerations.
    const uint8_t after[] = {0x73, 0x03, 0x80, 0x01, 0x90, 0x01, 0xA4};
    CHECK_NEAR(decode1(0x8B, after, 7, kDpfRegen), kRegenActive, 1e-6);
    CHECK_NEAR(decode1(0x8B, after, 7, kDpfLoad), 50.196, 1e-2);
    CHECK_NEAR(decode1(0x8B, after, 7, kDpfAvgTime), 400.0, 1e-3);
    CHECK_NEAR(decode1(0x8B, after, 7, kDpfAvgDistance), 420.0, 1e-3);
    const uint8_t passive[] = {0x03, 0x01, 0, 0, 0, 0, 0};
    CHECK_NEAR(decode1(0x8B, passive, 7, kDpfRegen), kRegenPassive, 1e-6);
    CHECK(isnan(decode1(0x8B, passive, 7, kDpfLoad)));
    const uint8_t untyped[] = {0x01, 0x01, 0, 0, 0, 0, 0}; // type not given
    CHECK_NEAR(decode1(0x8B, untyped, 7, kDpfRegen), kRegenOn, 1e-6);
    const uint8_t idle[] = {0x03, 0x00, 0, 0, 0, 0, 0};
    CHECK_NEAR(decode1(0x8B, idle, 7, kDpfRegen), kRegenOff, 1e-6);
    // 0x7A: the drop, signed, 1/100 kPa: 12.5 kPa; then -0.5 kPa.
    const uint8_t drop[] = {0x01, 0x04, 0xE2, 0, 0, 0, 0};
    CHECK_NEAR(decode1(0x7A, drop, 7, kDpfDelta), 12.5, 1e-3);
    const uint8_t negative[] = {0x01, 0xFF, 0xCE, 0, 0, 0, 0};
    CHECK_NEAR(decode1(0x7A, negative, 7, kDpfDelta), -0.5, 1e-3);
    // 0x7C: inlet 600.0 C ((6400)/10 - 40), outlet 620.0 C.
    const uint8_t temps[] = {0x03, 0x19, 0x00, 0x19, 0xC8, 0, 0, 0, 0};
    CHECK_NEAR(decode1(0x7C, temps, 9, kDpfInTemp), 600.0, 1e-3);
    CHECK_NEAR(decode1(0x7C, temps, 9, kDpfOutTemp), 620.0, 1e-3);
    const uint8_t diesel[] = {4};
    CHECK_NEAR(decode1(0x51, diesel, 1, kFuelType), 4.0, 1e-6);
    CHECK(diesel_fuel(4) && diesel_fuel(19) && diesel_fuel(23) && !diesel_fuel(1));
    Units metric = {false, false}, imperial = {true, false};
    char text[32];
    format_value(text, sizeof(text), kDpfRegen, kRegenActive, true, metric);
    CHECK(!strcmp(text, "ACTIVE"));
    format_value(text, sizeof(text), kDpfDelta, 12.5f, true, metric);
    CHECK(!strcmp(text, "125") && !strcmp(unit_text(kDpfDelta, metric), "mbar"));
    format_value(text, sizeof(text), kDpfDelta, 6.894757f, true, imperial);
    CHECK(!strcmp(text, "1.00") && !strcmp(unit_text(kDpfDelta, imperial), "psi"));
    format_value(text, sizeof(text), kDpfAvgDistance, 160.9344f, true, imperial);
    CHECK(!strcmp(text, "100") && !strcmp(unit_text(kDpfAvgDistance, imperial), "mi"));
}

void test_wheels() {
    // The rear wheels spin 10% faster than the fronts.
    const float spin[4] = {100, 100, 110, 110};
    float slip[4];
    slip_of(spin, false, slip);
    CHECK_NEAR(slip[0], 0, 1e-4);
    CHECK_NEAR(slip[2], 10, 1e-4);
    // A bend: the outer (right) wheels faster, no slip.
    const float bend[4] = {96, 104, 96, 104};
    slip_of(bend, false, slip);
    CHECK(slip[0] == 0 && slip[1] == 0 && slip[2] == 0 && slip[3] == 0);
    // One wheel locks under braking: it alone is negative.
    const float lock[4] = {60, 100, 100, 100};
    slip_of(lock, true, slip);
    CHECK_NEAR(slip[0], -40, 1e-3);
    CHECK(slip[1] == 0 && slip[2] == 0 && slip[3] == 0);
    // Below 5 km/h: none.
    const float crawl[4] = {1, 4, 2, 3};
    slip_of(crawl, false, slip);
    CHECK(slip[0] == 0 && slip[1] == 0);
    // From the store: only with all four wheels current.
    Store store;
    store.set(kWheelFL, 50, kDme, 1000);
    store.set(kWheelFR, 50, kDme, 1000);
    store.set(kWheelRL, 55, kDme, 1000);
    CHECK(!derive_slip(&store, kDme, 1000));
    store.set(kWheelRR, 55, kDme, 1000);
    CHECK(derive_slip(&store, kDme, 1000));
    CHECK_NEAR(store.get(kSlipRR).value, 10, 1e-3);
    // Braking: against the faster wheel, the fronts lose 9%.
    store.set(kAccelLong, -5.0f, kCarData, 1000);
    CHECK(derive_slip(&store, kDme, 1000));
    CHECK_NEAR(store.get(kSlipFL).value, -9.0909, 1e-3);
    CHECK_NEAR(store.get(kSlipRR).value, 0, 1e-4);
    CHECK(store.get(kSlipRR).source == kDme);
    CHECK(!derive_slip(&store, kDme, 1000 + Store::kStaleMs));
    // Slip is not a definition file's: the speeds are.
    clear_custom();
    DefinitionSet *set = new DefinitionSet;
    memset(set, 0, sizeof(*set));
    const char csv[] = "wheel_fl,,,29,4D10,1,s16,1,100,0,,\nslip_fl,,,29,4D10,1,s16,1,100,0,,\n";
    CHECK(definitions_parse(set, "dsc.csv", csv, sizeof(csv) - 1) == 1);
    CHECK(set->count == 1 && set->defs[0].channel == kWheelFL && set->defs[0].ecu == 0x29);
    CHECK(set->error_count == 1 && strstr(set->errors[0], "wheel speeds"));
    // A file's wheel speed: no built-in ones (all four replaced); the
    // gearbox's still.
    CHECK(definitions_add_built_in(set) == 3 && set->count == 4);
    CHECK(set->defs[1].channel == kGearLever && set->defs[2].channel == kShiftProgram);
    CHECK(set->defs[3].channel == kGearboxTemp);
    // Without: the DSC's DBE4, after the file's other values, signed, in
    // 1/100 km/h, read every cycle.
    memset(set, 0, sizeof(*set));
    const char other[] = "corr1,,,12,4A10,1,s8,0.375,1,0,,\n";
    CHECK(definitions_parse(set, "dme.csv", other, sizeof(other) - 1) == 1);
    CHECK(definitions_add_built_in(set) == 7 && set->count == 8);
    CHECK(!set->defs[0].built_in);
    for (int i = 0; i < 4; ++i) {
        const Definition &w = set->defs[1 + i];
        CHECK(w.channel == kWheelFL + i && w.ecu == 0x29 && w.did == 0xDBE4 && w.pos == 1 + 2 * i);
        CHECK(w.size == 2 && w.is_signed && w.fast && w.built_in && !w.minus_baro && !w.length);
    }
    // The gearbox's lever (DA27, bytes 3-4 of exactly 6) and shift program
    // (4423, exactly 2), unsigned, in turn.
    const Definition &lever = set->defs[5], &program = set->defs[6];
    CHECK(lever.channel == kGearLever && lever.ecu == 0x18 && lever.did == 0xDA27 && lever.pos == 3);
    CHECK(lever.size == 2 && lever.length == 6 && !lever.is_signed && !lever.fast && lever.built_in);
    CHECK(program.channel == kShiftProgram && program.ecu == 0x18 && program.did == 0x4423);
    CHECK(program.pos == 1 && program.size == 2 && program.length == 2 && !program.fast);
    const uint8_t da27[] = {0x00, 0x04, 0x00, 0x06, 0x00, 0x00}; // an F36 in M
    float g = 0;
    CHECK(definition_value(lever, da27, sizeof(da27), &g) && g == 6);
    CHECK(!definition_value(lever, da27, 4, &g));                // another layout
    const uint8_t da27_long[] = {0x00, 0x04, 0x00, 0x06, 0x00, 0x00, 0x00};
    CHECK(!definition_value(lever, da27_long, sizeof(da27_long), &g));
    const uint8_t s4423[] = {0x00, 0x02};
    CHECK(definition_value(program, s4423, sizeof(s4423), &g) && g == 2);
    CHECK(!definition_value(program, s4423, 1, &g));
    // Its oil temperature (DA12, exactly 2), raw - 48 degrees Celsius, in turn;
    // the ends of a byte are no reading.
    const Definition oil = set->defs[7];
    CHECK(oil.channel == kGearboxTemp && oil.ecu == 0x18 && oil.did == 0xDA12 && oil.pos == 1);
    CHECK(oil.size == 2 && oil.length == 2 && !oil.fast && oil.built_in);
    const uint8_t warm[] = {0x00, 0x84}, frost[] = {0x00, 0x14}, zero[] = {0x00, 0x00}, full[] = {0x00, 0xFF},
                  none[] = {0xFF, 0xFF};
    CHECK(definition_value(oil, warm, sizeof(warm), &g) && g == 84);
    CHECK(definition_value(oil, frost, sizeof(frost), &g) && g == -28);
    g = 1;
    CHECK(!definition_value(oil, zero, sizeof(zero), &g) && !definition_value(oil, full, sizeof(full), &g));
    CHECK(!definition_value(oil, none, sizeof(none), &g) && !definition_value(oil, warm, 1, &g) && g == 1);
    // A file's own: it alone, as the file says; the lever and program stay.
    memset(set, 0, sizeof(*set));
    const char own_oil[] = "gearbox_temp,,,18,DA99,1,u8,1,1,-40,,\n";
    CHECK(definitions_parse(set, "oil.csv", own_oil, sizeof(own_oil) - 1) == 1);
    CHECK(definitions_add_built_in(set) == 6 && set->count == 7 && set->defs[6].channel == kShiftProgram);
    const uint8_t zero_raw[] = {0x00};
    CHECK(definition_value(set->defs[0], zero_raw, 1, &g) && g == -40); // no limits
    // A DDE known by its diagnostic index: its own boost target (absolute, less
    // the outside air's), filter inlet, distance since and between
    // regenerations; what a file gives left out.
    const uint8_t g31[] = {0x0F, 0x1F, 0xE8}, f10[] = {0x0F, 0x17, 0xB8}, b58[] = {0x0F, 0x24, 0x28};
    memset(set, 0, sizeof(*set));
    CHECK(definitions_add_dde(set, b58, 3) == 0 && definitions_add_dde(set, g31, 2) == 0 && !set->count);
    CHECK(dde_outlet_sensor(g31, 3) && !dde_outlet_sensor(f10, 3) && !dde_outlet_sensor(b58, 3));
    CHECK(definitions_add_dde(set, f10, 3) == 4);
    CHECK(dde_known(f10, 3) && dde_known(g31, 3) && !dde_known(b58, 3) && !dde_known(g31, 2));
    memset(set, 0, sizeof(*set));
    const char own_target[] = "boost_target_abs,,,12,4AB0,1,u16,1,256,0,,\n";
    CHECK(definitions_parse(set, "dde.csv", own_target, sizeof(own_target) - 1) == 1);
    CHECK(definitions_add_dde(set, g31, 3) == 3 && set->count == 4 && set->defs[1].channel == kDpfInTemp);
    memset(set, 0, sizeof(*set));
    CHECK(definitions_add_dde(set, g31, 3) == 4);
    const uint8_t target[] = {0x4C, 0xCD}, off[] = {0x00, 0x00}, inlet[] = {0x35, 0x12};
    const uint8_t since[] = {0x00, 0x03, 0x3D, 0xB0}, between[] = {0x01, 0xAF};
    CHECK(set->defs[0].minus_baro && set->defs[0].fast && set->defs[0].built_in && set->defs[0].ecu == 0x12);
    CHECK(definition_value(set->defs[0], target, 2, &g) && fabsf(g - 180.0f) < 0.01f);
    CHECK(!definition_value(set->defs[0], off, 2, &g));
    CHECK(definition_value(set->defs[1], inlet, 2, &g) && fabsf(g - 375.0f) < 0.1f);
    CHECK(!definition_value(set->defs[1], off, 2, &g)); // the scale's end: no sensor
    CHECK(definition_value(set->defs[2], since, 4, &g) && fabsf(g - 212.4f) < 0.01f);
    CHECK(definition_value(set->defs[3], between, 2, &g) && g == 431);
    CHECK(!definition_value(set->defs[3], off, 2, &g)); // none yet
    // Their oil temperature: a DDE 7's and a DDE 8's own identifier and scale.
    memset(set, 0, sizeof(*set));
    CHECK(definitions_add_dde_oil(set, b58, 3) == 0 && definitions_add_dde_oil(set, f10, 2) == 0 && !set->count);
    const uint8_t oil7[] = {0x48, 0x44}, oil8[] = {0x89, 0x03};
    CHECK(definitions_add_dde_oil(set, f10, 3) == 1 && set->defs[0].did == 0x4517 && set->defs[0].channel == kOil);
    CHECK(definition_value(set->defs[0], oil7, 2, &g) && fabsf(g - 85.0f) < 0.01f);
    CHECK(!definition_value(set->defs[0], off, 2, &g)); // none: iDrive's stays
    CHECK(definitions_add_dde(set, f10, 3) == 4 && definitions_add_dde_oil(set, f10, 3) == 0);
    memset(set, 0, sizeof(*set));
    CHECK(definitions_add_dde_oil(set, g31, 3) == 1 && set->defs[0].did == 0x428E);
    CHECK(definition_value(set->defs[0], oil8, 2, &g) && fabsf(g - 90.0f) < 0.01f);
    memset(set, 0, sizeof(*set));
    const char engine_oil[] = "oil,,,12,4AB1,1,u16,1,10,0,,\n";
    CHECK(definitions_parse(set, "dde.csv", engine_oil, sizeof(engine_oil) - 1) == 1);
    CHECK(definitions_add_dde_oil(set, f10, 3) == 0 && set->count == 1);
    // A file's shift program: the gearbox's two left out, the wheels and oil added.
    memset(set, 0, sizeof(*set));
    const char gearbox[] = "shift_program,,,18,4423,1,u16,1,1,0,,\n";
    CHECK(definitions_parse(set, "egs.csv", gearbox, sizeof(gearbox) - 1) == 1);
    CHECK(definitions_add_built_in(set) == 5 && set->count == 6 && set->defs[4].channel == kWheelRR);
    CHECK(set->defs[5].channel == kGearboxTemp);
    const uint8_t speeds[] = {0x13, 0x88, 0x13, 0x92, 0xEC, 0x78, 0x00, 0x00}; // 50, 50.1, -50, 0
    float v = 0;
    CHECK(definition_value(set->defs[1], speeds, sizeof(speeds), &v) && fabsf(v - 50.0f) < 1e-3f);
    CHECK(definition_value(set->defs[2], speeds, sizeof(speeds), &v) && fabsf(v - 50.1f) < 1e-3f);
    CHECK(definition_value(set->defs[3], speeds, sizeof(speeds), &v) && fabsf(v + 50.0f) < 1e-3f);
    CHECK(!definition_value(set->defs[4], speeds, 7, &v)); // a shorter record: none
    // No room for the wheels: the gearbox alone; for neither: none.
    memset(set, 0, sizeof(*set));
    set->count = DefinitionSet::kMax - 3;
    CHECK(definitions_add_built_in(set) == 3 && set->count == DefinitionSet::kMax);
    CHECK(set->defs[DefinitionSet::kMax - 3].channel == kGearLever);
    CHECK(definitions_add_built_in(set) == 0 && set->count == DefinitionSet::kMax);
    delete set;
    // Acceleration in g.
    Units metric = {false, false};
    char text[16];
    format_value(text, sizeof(text), kAccelLat, 4.903325f, true, metric);
    CHECK(!strcmp(text, "0.50") && !strcmp(unit_text(kAccelLat, metric), "g"));
}

void test_transmission() {
    // iDrive's gear codes, the drive mode, the gear as shown.
    float gear = 99;
    CHECK(car_data_gear(1, &gear) && gear == 0);
    CHECK(car_data_gear(2, &gear) && gear == -1);
    CHECK(car_data_gear(3, &gear) && gear == -2);
    CHECK(car_data_gear(5, &gear) && gear == 1);
    CHECK(car_data_gear(12, &gear) && gear == 8);
    CHECK(!car_data_gear(0, &gear) && !car_data_gear(4, &gear) && !car_data_gear(17, &gear));
    char text[8];
    gear_text(text, sizeof(text), 3, 5); // Sport+
    CHECK(!strcmp(text, "S3"));
    gear_text(text, sizeof(text), 3, 2); // Comfort
    CHECK(!strcmp(text, "D3"));
    gear_text(text, sizeof(text), 4, -1); // no mode: the gear alone
    CHECK(!strcmp(text, "4"));
    gear_text(text, sizeof(text), -1, 5);
    CHECK(!strcmp(text, "R"));
    // The gearbox's letter before the drive mode's; P, R and N as they are.
    gear_text(text, sizeof(text), 3, 4, 'M');
    CHECK(!strcmp(text, "M3"));
    gear_text(text, sizeof(text), 3, 2, 'S');
    CHECK(!strcmp(text, "S3"));
    gear_text(text, sizeof(text), 3, -1, 'D');
    CHECK(!strcmp(text, "D3"));
    gear_text(text, sizeof(text), 0, 4, 'M');
    CHECK(!strcmp(text, "N"));
    // An 8HP's codes, as an F36 gives them: lever 6 (the M/S gate) with
    // program 0 (XE) in M, 2 (S) in S; lever 0 (its middle) in D.
    CHECK(gearbox_letter(6, 0) == 'M' && gearbox_letter(6, 2) == 'S' && gearbox_letter(0, 0) == 'D');
    CHECK(gearbox_letter(0, 2) == 'D' && gearbox_letter(3, 0) == 'D');      // D, sport program
    CHECK(gearbox_letter(5, 0) == 'M' && gearbox_letter(4, 0) == 'M');      // M+, M- tapped
    CHECK(gearbox_letter(6, 3) == 'S' && gearbox_letter(6, 8) == 'M');      // XS, STEPTR
    // A G01 (B47, 8HP) gives 7 in the gate, with program 0 in M and 2 in S.
    CHECK(gearbox_letter(7, 0) == 'M' && gearbox_letter(7, 2) == 'S');
    CHECK(!gearbox_letter(6, 1) && !gearbox_letter(6, 0x0F));               // E, ACC: unknown
    CHECK(!gearbox_letter(1, 0) && !gearbox_letter(2, 0));                  // R, N
    CHECK(!gearbox_letter(0x0A, 0) && !gearbox_letter(0xFF, 0));            // pushed, invalid
    CHECK(!gearbox_letter(0, 0xFF) && !gearbox_letter(6, 0x7A));            // not a program
    // Both current, or none.
    Sample samples[kChannelCount];
    memset(samples, 0, sizeof(samples));
    samples[kGearLever] = {6.0f, 6.0f, 6.0f, 1000, 3000, kDme, true};
    CHECK(!gearbox_letter(samples, 2000, 5000));
    samples[kShiftProgram] = {0.0f, 0.0f, 0.0f, 1000, 3000, kDme, true};
    CHECK(gearbox_letter(samples, 2000, 5000) == 'M');
    CHECK(!gearbox_letter(samples, 7000, 5000));
    CHECK(!strcmp(state_text(kDriveMode, 5), "SPORT+") && !strcmp(state_text(kDriveMode, 7), "ECO PRO"));
    float v = 0;
    CHECK(car_data_value(kGear, 7, &v) && v == 3);
    CHECK(!car_data_value(kAccelLong, 65535.0, &v));
    CHECK(car_data_value(kAccelLat, -2.5, &v) && v == -2.5f);
    // Engine off (G31): not-available values are left out.
    CHECK(!car_data_value(kRpm, 65535.0, &v) && !car_data_value(kTorque, 1024.0, &v));
    CHECK(!car_data_value(kPedal, 4095.0, &v) && !car_data_value(kSteering, 65535.0, &v));
    CHECK(!car_data_value(kSpeed, 65535.0, &v) && !car_data_value(kCoolant, 255.0, &v));
    CHECK(car_data_value(kRpm, 780.0, &v) && v == 780.0f);
    CHECK(car_data_value(kTorque, -45.0, &v) && v == -45.0f);
    CHECK(car_data_value(kPedal, 100.0, &v) && car_data_value(kSteering, -540.0, &v));
    // The data source "dme": from iDrive only what the DME never gives (the
    // gear, the drive mode...), not its engine values.
    {
        const char *tmp = getenv("TMPDIR");
        char dir[256], path[384];
        snprintf(dir, sizeof(dir), "%s/gauges-cds-XXXXXX", tmp && *tmp ? tmp : "/tmp");
        CHECK(mkdtemp(dir) != NULL);
        static const char *const kFiles[][2] = {
            {"driving.gear", "1 {\"gear\":7}\n"},
            {"driving.mode", "1 {\"mode\":5}\n"},
            {"engine.RPMSpeed", "1 {\"RPMSpeed\":3000}\n"},
            {"engine.torque", "1 {\"torque\":250}\n"},
            {"sensors.fuel", "1 {\"fuel\":{\"range\":522,\"reserve\":0,\"tanklevel\":41}}\n"},
        };
        for (size_t i = 0; i < sizeof(kFiles) / sizeof(kFiles[0]); ++i) {
            snprintf(path, sizeof(path), "%s/nbt-bridge1-cds-%s", dir, kFiles[i][0]);
            FILE *f = fopen(path, "w");
            CHECK(f != NULL);
            if (f) {
                fputs(kFiles[i][1], f);
                fclose(f);
            }
        }
        setenv("NBT_CDS_DIR", dir, 1);
        nbt::app::CarData car;
        CHECK(car.init());
        Store store;
        CHECK(poll_car_data(car, &store, 1000, false) == 4);
        CHECK(store.get(kGear).valid && store.get(kGear).value == 3 && store.get(kGear).source == kCarData);
        CHECK(store.get(kDriveMode).valid && store.get(kDriveMode).value == 5);
        CHECK(store.get(kFuelLevel).valid && store.get(kFuelLevel).value == 41 &&
              store.get(kRange).value == 522);
        CHECK(!store.get(kRpm).valid && !store.get(kTorque).valid);
        poll_car_data(car, &store, 1200, true);
        CHECK(store.get(kRpm).valid && store.get(kRpm).value == 3000 && store.get(kTorque).value == 250);
        unsetenv("NBT_CDS_DIR");
        for (size_t i = 0; i < sizeof(kFiles) / sizeof(kFiles[0]); ++i) {
            snprintf(path, sizeof(path), "%s/nbt-bridge1-cds-%s", dir, kFiles[i][0]);
            unlink(path);
        }
        rmdir(dir);
    }
    // The car's image: opaque paint in the middle, clear in the corners, the
    // wheels' and gearbox's places within it.
    const CarGeometry geo = car_geometry(405);
    CHECK(geo.width > 150 && geo.width < 220 && geo.height > 405 && geo.height < 440);
    CHECK(geo.front_axle < geo.gearbox_top && geo.gearbox_bottom < geo.rear_axle);
    CHECK(geo.rear_tyre_width >= geo.front_tyre_width && geo.track < geo.width / 2);
    const int stride = geo.width * 4;
    uint8_t *img = new uint8_t[static_cast<size_t>(stride) * static_cast<size_t>(geo.height)];
    memset(img, 0x55, static_cast<size_t>(stride) * static_cast<size_t>(geo.height));
    car_draw(geo, img, stride);
    const uint8_t *corner = img;
    CHECK(corner[3] == 0);
    const uint8_t *bonnet = img + static_cast<size_t>(geo.top + 100) * stride + static_cast<size_t>(geo.mid_x) * 4;
    CHECK(bonnet[3] == 255);
    const uint8_t *beside = img + static_cast<size_t>(geo.height / 2) * stride + 2 * 4;
    CHECK(beside[3] == 0);
    delete[] img;
}

// A tuned B58 at full load (the owner's X3 M40i): 645 Nm to 4600 rpm, then
// 422 PS to the limiter.
float b58_torque(float rpm) {
    return rpm <= 4600.0f ? 645.0f : 422.0f * 7023.5f / rpm;
}

// A third-gear pull, 3000 to 6500 rpm in 3.5 s, rpm read every 40 ms; the
// torque every `torque_every` ms, held as the DME holds a value read in turn.
DynoPeaks pull(Dyno *dyno, uint64_t torque_every, uint32_t torque_hold) {
    Store store;
    dyno->reset();
    for (uint64_t ms = 0; ms <= 3500; ms += 40) {
        const uint64_t now = 100000 + ms;
        const float rpm = 3000.0f + static_cast<float>(ms);
        store.set(kRpm, rpm, kDme, now);
        if (ms % torque_every == 0) {
            store.set(kTorque, b58_torque(rpm), kDme, now, torque_hold);
        }
        dyno->record(store.get(kRpm), store.get(kTorque), now);
    }
    return dyno->peaks(false);
}

void test_dyno() {
    // Nm x rpm / 7023.5 (PS), / 7120.9 (mechanical hp).
    CHECK_NEAR(engine_power(1000.0f, 7023.5f, false), 1000.0f, 0.5f);
    CHECK_NEAR(engine_power(1000.0f, 7120.9f, true), 1000.0f, 0.5f);
    // The report: 645 Nm read at the pull's start, still current at 5880 rpm.
    CHECK_NEAR(engine_power(645.0f, 5880.0f, false), 540.0f, 0.5f);
    // The torque is read every cycle, as the rpm (and the speed, the boost).
    CHECK(channel_info(kTorque).fast && channel_info(kSpeed).fast && channel_info(kMap).fast);
    // Both every cycle: the curve is the engine's, the peaks its own.
    Dyno dyno;
    DynoPeaks p = pull(&dyno, 40, Store::kStaleMs);
    CHECK_NEAR(p.torque, 645.0f, 0.5f);
    CHECK(p.torque_rpm >= 3000 && p.torque_rpm <= 4600);
    CHECK_NEAR(p.power, 422.0f, 2.0f);
    CHECK(p.power_rpm >= 4500);
    CHECK_NEAR(dyno.torque((6000 - kDynoFrom) / kDynoStep), b58_torque(6000), 1.0f);
    // The torque read in turn (every 1.6 s, held 7 s): never paired with the
    // rpm reached since, so never 645 Nm at 5900 rpm (542 PS, the report's
    // 540 hp); what was not read together is not drawn.
    p = pull(&dyno, 1600, 7000);
    CHECK(p.power < 423.0f);
    CHECK(dyno.torque((5900 - kDynoFrom) / kDynoStep) < 0);
    // Now: the torque with the rpm read with it, not a later one.
    Store store;
    store.set(kRpm, 4500, kDme, 1000);
    store.set(kTorque, 645, kDme, 1000, 7000);
    float nm = 0, rpm = 0;
    CHECK(engine_now(store.get(kRpm), store.get(kTorque), 1000, &nm, &rpm) && nm == 645 && rpm == 4500);
    store.set(kRpm, 5880, kDme, 2400);
    CHECK(!engine_now(store.get(kRpm), store.get(kTorque), 2400, &nm, &rpm));
    // Read together a cycle apart (two sources): still a pair.
    store.set(kTorque, 500, kCarData, 2500);
    store.set(kTorque, 520, kDme, 2600);
    store.set(kRpm, 5900, kDme, 2400 + kDynoPairMs);
    CHECK(engine_now(store.get(kRpm), store.get(kTorque), 2700, &nm, &rpm) && nm == 520);
    // A step in the torque (a shift) is not joined; the peak power is the
    // highest of each speed's torque times that speed.
    dyno.reset();
    Sample r = store.get(kRpm), q = store.get(kTorque);
    r.at_ms = q.at_ms = 10000;
    r.value = 3000;
    q.value = 600;
    CHECK(dyno.record(r, q, 10000));
    r.at_ms = q.at_ms = 10040;
    r.value = 3200;
    CHECK(dyno.record(r, q, 10040)); // 3000-3200 at 600 Nm
    r.at_ms = q.at_ms = 10080;
    r.value = 6000;
    q.value = 300;
    CHECK(dyno.record(r, q, 10080)); // halved: not joined
    r.at_ms = q.at_ms = 10120;
    r.value = 6100;
    CHECK(dyno.record(r, q, 10120)); // 6000-6100 at 300 Nm
    CHECK(dyno.torque((5000 - kDynoFrom) / kDynoStep) < 0);
    p = dyno.peaks(false);
    CHECK(p.torque == 600 && p.torque_rpm == 3000);
    CHECK_NEAR(p.power, engine_power(600, 3200, false), 0.01f);
    CHECK(p.power_rpm == 3200);
    // The same reading again adds nothing; reset forgets.
    CHECK(!dyno.record(r, q, 10140));
    dyno.reset();
    CHECK(dyno.peaks(false).torque_rpm == 0 && dyno.torque(0) < 0);
    // Sparse samples, including an odd hundred, and a steady engine.
    r.at_ms = q.at_ms = 12000;
    r.value = 1403;
    CHECK(dyno.record(r, q, 12000));
    r.at_ms = q.at_ms = 13000;
    r.value = 1470;
    CHECK(dyno.record(r, q, 13000));
    CHECK(dyno.torque(4) == 300 && dyno.torque(5) == 300 && dyno.torque(6) < 0);
    r.at_ms = q.at_ms = 13100;
    q.value = 310;
    CHECK(dyno.record(r, q, 13100) && dyno.torque(5) == 310);
    CHECK_NEAR(dyno.peaks(false).power, engine_power(310, 1470, false), 0.01f);
    CHECK(dyno.peaks(false).power_rpm == 1470);
    r.at_ms = q.at_ms = 15000;
    r.value = 1500;
    q.value = 200;
    CHECK(dyno.record(r, q, 15000) && dyno.torque(5) == 200);
    CHECK(dyno.peaks(false).torque == 310 && dyno.peaks(false).power_rpm == 1470);
}

void test_torque_history() {
    // A little overrun should not reserve half the plot for a full minute.
    CHECK_NEAR(history_depth(-12, -4, 400, 100), 0.2, 1e-6);
    CHECK_NEAR(history_depth(-12, -32, 400, 100), 0.4, 1e-6);
    CHECK_NEAR(history_depth(-330, -10, 400, 100), 1, 1e-6);
    CHECK_NEAR(history_depth(0, 0, 400, 100), 0, 1e-6);
    TorqueHistory history = {};
    Sample rpm = {}, torque = {};
    rpm.valid = torque.valid = true;
    rpm.value = 2300;
    torque.value = -12;
    rpm.at_ms = torque.at_ms = 1000;
    history.record(rpm, torque, 1000);
    const TorquePoint *sample = history.at(1000 / kHistoryStepMs);
    CHECK(sample && sample->nm == -12 && sample->rpm == 2300);

    // A later RPM read must not overwrite the RPM paired with an old torque.
    rpm.at_ms = 1100;
    rpm.value = 3400;
    history.record(rpm, torque, 1100);
    CHECK(sample && sample->rpm == 2300);
    // Keep the latest complete pair in the same bucket, including zero torque.
    rpm.at_ms = torque.at_ms = 1200;
    torque.value = 0;
    history.record(rpm, torque, 1200);
    CHECK(sample && sample->at_ms == 1200 && sample->nm == 0 && sample->rpm == 3400);

    rpm.at_ms = 1300;
    torque.at_ms = 1600;
    history.record(rpm, torque, 1600);
    CHECK(!history.at(1600 / kHistoryStepMs));
    rpm.at_ms = 1600;
    history.record(rpm, torque, 2300);
    CHECK(!history.at(1600 / kHistoryStepMs));
    // After wrap, the slot belongs to the new timestamp only.
    rpm.at_ms = torque.at_ms = 1000 + kHistorySlots * kHistoryStepMs;
    history.record(rpm, torque, torque.at_ms);
    CHECK(!history.at(1000 / kHistoryStepMs));
    CHECK(history.at(torque.at_ms / kHistoryStepMs));
}

void test_channel_table() {
    for (int c = 0; c < kCustom1; ++c) {
        const ChannelInfo &info = channel_info(c);
        CHECK(info.key && *info.key && info.label && *info.label);
        CHECK(info.max > info.min);
        CHECK(channel_by_key(info.key) == c);
    }
}

} // namespace

void test_plot() {
    enum { kW = 24, kH = 16 };
    uint8_t image[kW * kH * 4];
    gauges::plot_clear(image, kH, kW * 4);
    // A level line three pixels wide: full on its row and the two beside it,
    // nothing two rows away; its colour as given (B, G, R).
    const float x[] = {2, 12, 21}, y[] = {8, 8, 8};
    CHECK(gauges::plot_line(image, kW, kH, kW * 4, x, y, 3, 3.0f, 0x2EC5FF));
    const uint8_t *on = image + (8 * kW + 10) * 4, *beside = image + (9 * kW + 10) * 4;
    CHECK(on[3] == 255 && on[0] == 0xFF && on[1] == 0xC5 && on[2] == 0x2E);
    CHECK(beside[3] == 255 && image[(10 * kW + 10) * 4 + 3] == 0 && image[(8 * kW + 23) * 4 + 3] == 0);
    // Half a pixel lower: the rows above and below share it.
    gauges::plot_clear(image, kH, kW * 4);
    const float lower[] = {8.5f, 8.5f, 8.5f};
    CHECK(gauges::plot_line(image, kW, kH, kW * 4, x, lower, 3, 1.0f, 0xFFFFFF));
    CHECK_NEAR(image[(8 * kW + 10) * 4 + 3], 128, 2);
    CHECK_NEAR(image[(9 * kW + 10) * 4 + 3], 128, 2);
    // Between two points the curve stays between them, and a second line goes over the first.
    gauges::plot_clear(image, kH, kW * 4);
    const float step_y[] = {12, 12, 4};
    CHECK(gauges::plot_line(image, kW, kH, kW * 4, x, step_y, 3, 1.0f, 0xFFFFFF));
    for (int row = 13; row < kH; ++row) {
        for (int col = 0; col < kW; ++col) {
            CHECK(image[(row * kW + col) * 4 + 3] < 128 || row == 13);
        }
    }
    CHECK(gauges::plot_line(image, kW, kH, kW * 4, x, y, 3, 3.0f, 0xFF0000));
    CHECK(image[(8 * kW + 5) * 4 + 2] == 0xFF && image[(8 * kW + 5) * 4 + 0] == 0);
    // One point is a dot.
    gauges::plot_clear(image, kH, kW * 4);
    CHECK(gauges::plot_line(image, kW, kH, kW * 4, x, y, 1, 3.0f, 0xFFFFFF));
    CHECK(image[(8 * kW + 2) * 4 + 3] == 255 && image[(8 * kW + 6) * 4 + 3] == 0);
    // Samples on either side of a dropout are visible without a connecting stroke.
    gauges::plot_clear(image, kH, kW * 4);
    const bool joins[] = {false, true, false};
    CHECK(gauges::plot_line(image, kW, kH, kW * 4, x, y, 3, 1.0f, 0xFFFFFF, joins));
    CHECK(image[(8 * kW + 10) * 4 + 3] && image[(8 * kW + 21) * 4 + 3]);
    CHECK(!image[(8 * kW + 16) * 4 + 3]);
}

void test_phone_page() {
    Sample samples[kChannelCount];
    memset(samples, 0, sizeof(samples));
    int out[16];
    // The page's own values always, cylinders only with a value.
    CHECK(page_channels(Ui::kEngine, false, samples, out, 16) == 5 && out[0] == kBoost &&
          out[4] == kTiming);
    // A diesel without timing: the oil, the filter's load once it has one.
    CHECK(page_channels(Ui::kEngine, true, samples, out, 16) == 5 && out[4] == kOil);
    samples[kDpfLoad].valid = true;
    CHECK(page_channels(Ui::kEngine, true, samples, out, 16) == 5 && out[4] == kDpfLoad);
    samples[kDpfLoad].valid = false;
    CHECK(page_channels(Ui::kIgnition, false, samples, out, 16) == 1 && out[0] == kTiming);
    samples[kCorr1 + 2].valid = true;
    CHECK(page_channels(Ui::kIgnition, false, samples, out, 16) == 2 && out[1] == kCorr1 + 2);
    CHECK(page_channels(Ui::kIgnition, true, samples, out, 16) == 8 && out[0] == kDpfLoad);
    CHECK(page_channels(Ui::kTransmission, false, samples, out, 16) == 2);
    samples[kFrontShare].valid = true;
    CHECK(page_channels(Ui::kTransmission, false, samples, out, 16) == 3 && out[2] == kFrontShare);
    CHECK(page_channels(Ui::kConnection, false, samples, out, 16) == 0);
    CHECK(page_channels(Ui::kTemperatures, false, samples, out, 3) == 3);
    samples[kVoltage].valid = true;
    CHECK(page_channels(Ui::kMore, false, samples, out, 16) == 1 && out[0] == kVoltage);
    // A diesel without a catalyst temperature: the exhaust gas in its place
    // on TEMPERATURES, not on MORE; with one, the exhaust on MORE.
    CHECK(page_channels(Ui::kTemperatures, false, samples, out, 16) == 6 && out[5] == kCatalyst);
    // Without a charge air temperature, the gearbox's oil in its place.
    CHECK(temperatures_fourth(samples) == kChargeAir);
    samples[kGearboxTemp].valid = true;
    CHECK(page_channels(Ui::kTemperatures, false, samples, out, 16) == 6 && out[3] == kGearboxTemp &&
          out[4] == kAmbient);
    samples[kChargeAir].valid = true;
    CHECK(page_channels(Ui::kTemperatures, false, samples, out, 16) == 6 && out[3] == kChargeAir);
    samples[kGearboxTemp].valid = samples[kChargeAir].valid = false;
    samples[kExhaust].valid = samples[kEgr].valid = samples[kNox].valid = true;
    CHECK(temperatures_last(samples) == kExhaust);
    CHECK(page_channels(Ui::kTemperatures, false, samples, out, 16) == 6 && out[5] == kExhaust);
    CHECK(page_channels(Ui::kMore, false, samples, out, 16) == 3 && out[0] == kVoltage &&
          out[1] == kEgr && out[2] == kNox);
    samples[kCatalyst].valid = true;
    CHECK(temperatures_last(samples) == kCatalyst);
    CHECK(page_channels(Ui::kMore, false, samples, out, 16) == 5 && out[1] == kExhaust &&
          out[4] == kCatalyst);
    samples[kExhaust].valid = samples[kEgr].valid = samples[kNox].valid = false;
    samples[kCatalyst].valid = false;
    // The battery's charge (definition files) right after its voltage.
    samples[kBatterySoc].valid = true;
    CHECK(channel_by_key("battery_soc") == kBatterySoc);
    CHECK(page_channels(Ui::kMore, false, samples, out, 16) == 2 && out[0] == kVoltage &&
          out[1] == kBatterySoc);
    // The fuel left and the range (car data) after the battery.
    samples[kFuelLevel].valid = samples[kRange].valid = true;
    CHECK(channel_by_key("fuel_level") == kFuelLevel && channel_by_key("range") == kRange);
    CHECK(page_channels(Ui::kMore, false, samples, out, 16) == 4 && out[1] == kBatterySoc &&
          out[2] == kFuelLevel && out[3] == kRange);
    samples[kBatterySoc].valid = samples[kFuelLevel].valid = samples[kRange].valid = false;
    // Coolant and oil: a BMW in ECO holds 108-112 C, oil runs to ~150 C.
    CHECK(channel_info(kCoolant).warn == 118 && channel_info(kCoolant).danger == 125 &&
          channel_info(kCoolant).max == 140);
    CHECK(channel_info(kOil).warn == 140 && channel_info(kOil).danger == 150);
    // Names, both ways; IGNITION is DPF on a diesel.
    CHECK(!strcmp(phone_page_name(Ui::kFuelAir, false), "Fuel & air"));
    CHECK(!strcmp(phone_page_name(Ui::kIgnition, true), "DPF"));
    CHECK(phone_page_by_name("DPF", true) == Ui::kIgnition);
    CHECK(phone_page_by_name("DPF", false) == -1);
    CHECK(phone_page_by_name("Connection", false) == Ui::kConnection);
    CHECK(phone_page_by_name("nope", false) == -1);
    // A value line: display units, the top since the reset, a dash when stale.
    Units metric = {false, false}, imperial = {true, false};
    Sample boost = {85.0f, 0.0f, 120.0f, 1000, 0, kDme, true};
    char line[160];
    phone_value_line(line, sizeof(line), kBoost, boost, -1.0f, metric, 2000);
    CHECK(!strcmp(line, "BOOST: 0.85 bar, top 1.20"));
    Sample coolant = {90.0f, 20.0f, 90.0f, 1000, 0, kDme, true};
    phone_value_line(line, sizeof(line), kCoolant, coolant, -1.0f, imperial, 2000);
    CHECK(!strcmp(line, "COOLANT: 194 \xc2\xb0" "F"));
    phone_value_line(line, sizeof(line), kCoolant, coolant, -1.0f, metric, 9000);
    CHECK(!strcmp(line, "COOLANT: --"));
    Sample gear = {3.0f, 0.0f, 3.0f, 1000, 0, kCarData, true};
    phone_value_line(line, sizeof(line), kGear, gear, 4.0f, metric, 2000);
    CHECK(!strcmp(line, "GEAR: S3"));
    phone_value_line(line, sizeof(line), kGear, gear, 4.0f, metric, 2000, 'M');
    CHECK(!strcmp(line, "GEAR: M3"));
    // In NBT Manager's language: the names, the pages and the regeneration.
    nbt::ui::set_language(nbt::ui::kFrench);
    CHECK(!strcmp(phone_page_name(Ui::kFuelAir, false), "Carburant & air"));
    CHECK(!strcmp(phone_page_name(Ui::kIgnition, true), "FAP"));
    CHECK(phone_page_by_name("FAP", true) == Ui::kIgnition);
    CHECK(phone_page_by_name("Fuel & air", false) == -1);
    phone_value_line(line, sizeof(line), kBoost, boost, -1.0f, metric, 2000);
    CHECK(!strcmp(line, "TURBO : 0.85 bar, max 1.20"));
    Sample regen = {2.0f, 0.0f, 2.0f, 1000, 0, kDme, true};
    phone_value_line(line, sizeof(line), kDpfRegen, regen, -1.0f, metric, 2000);
    CHECK(!strcmp(line, "R\xc3\x89G\xc3\x89N\xc3\x89RATION : PASSIVE"));
    CHECK(!strcmp(channel_name(kExhaust), "\xc3\x89" "CHAPPEMENT"));
    nbt::ui::set_language(nbt::ui::kGerman);
    CHECK(!strcmp(channel_name(kEgr), "AGR") && !strcmp(channel_name(kEgrTemp), "AGR-TEMP."));
    nbt::ui::set_language(nbt::ui::kEnglish);
    CHECK(!strcmp(channel_name(kCorr1 + 2), "CYL 3"));
    CHECK(!strcmp(channel_name(kNox), "NOX") && !strcmp(unit_text(kNox, metric), "ppm"));
}

static void test_diesel_lambda() {
    // A 335d's PID 0x24 (issue 29): idling, accelerating, its sensor cold.
    const uint8_t idle[] = {0xFF, 0xFF, 0x21, 0x4A}, pull[] = {0xA0, 0x00, 0x12, 0x00};
    const uint8_t cold[] = {0x7F, 0xBD, 0x00, 0x00}, off[] = {0xFF, 0xFF, 0x00, 0x00};
    CHECK(obd_diesel_lambda(0x24, idle, 4, true) == kLambdaAbove);
    CHECK(obd_diesel_lambda(0x24, idle, 4, false) == kLambdaRead); // then "no value"
    CHECK(obd_diesel_lambda(0x24, pull, 4, true) == kLambdaRead);
    CHECK(obd_diesel_lambda(0x24, cold, 4, true) == kLambdaNotReady);
    CHECK(obd_diesel_lambda(0x24, off, 4, true) == kLambdaNotReady);
    CHECK(obd_diesel_lambda(0x34, idle, 4, true) == kLambdaRead); // a current, not a voltage
    CHECK(obd_diesel_lambda(0x24, idle, 2, true) == kLambdaRead);
    char text[16];
    const Units lambda = {false, false}, afr = {false, true};
    format_value(text, sizeof(text), kLambda, kLambdaBeyond, true, lambda);
    CHECK(!strcmp(text, "2.00+"));
    format_value(text, sizeof(text), kLambda, kLambdaBeyond, true, afr);
    CHECK(!strcmp(text, "29.4+"));
    format_value(text, sizeof(text), kLambda, 2.0f, true, lambda);
    CHECK(!strcmp(text, "2.00"));
    format_value(text, sizeof(text), kLambda, kLambdaBeyond, false, lambda);
    CHECK(!strcmp(text, "--"));
}

static void test_hud() {
    HeadUp hud;
    int sockets[2];
    CHECK(!socketpair(AF_UNIX, SOCK_DGRAM, 0, sockets));
    for (int fd : sockets) CHECK(!fcntl(fd, F_SETFL, O_NONBLOCK));
    hud.init(sockets[0]);
    nbt_hud_frame f = nbt_hud_make(NBT_HUD_FEATURES, nbt::app::monotonic_ms(), 0, 7);
    CHECK(send(sockets[1], &f, sizeof(f), 0) == sizeof(f));
    Store store;
    Sample samples[kChannelCount];
    store.set(kGear, 3, kDemo, 1000);
    store.set(kRpm, 3200, kDemo, 1000);
    store.snapshot(samples);
    hud.update(samples, 1000, true);
    CHECK(recv(sockets[1], &f, sizeof(f), 0) < 0);
    store.set(kGear, -1, kCarData, 1200);
    store.set(kRpm, 1500, kDme, 1200);
    store.snapshot(samples);
    hud.update(samples, 1300, false);
    CHECK(recv(sockets[1], &f, sizeof(f), 0) < 0);
    hud.update(samples, 1400, true);
    CHECK(recv(sockets[1], &f, sizeof(f), 0) == sizeof(f));
    CHECK(f.kind == NBT_HUD_DRIVE && nbt_hud_number(f) == 1500 && f.detail == 2);
    hud.update(samples, 1500, true);
    CHECK(recv(sockets[1], &f, sizeof(f), 0) < 0);
    hud.update(samples, 2300, true);
    CHECK(recv(sockets[1], &f, sizeof(f), 0) == sizeof(f) && f.kind == NBT_HUD_CLEAR);
    close(sockets[0]);
    close(sockets[1]);
}

int main() {
    test_diesel_lambda();
    test_hud();
    test_hsfz_frames();
    test_hsfz_ident();
    test_addresses();
    test_uds();
    test_obd();
    test_obd_plan();
    test_obd_sizes();
    test_obd_diesel();
    test_obd_rail_lambda_nox();
    test_definitions();
    test_batches();
    test_diesel_gauges();
    test_units();
    test_store();
    test_json();
    test_channel_table();
    test_dpf();
    test_wheels();
    test_plot();
    test_transmission();
    test_dyno();
    test_torque_history();
    test_phone_page();
    if (g_failures) {
        fprintf(stderr, "%d of %d checks failed\n", g_failures, g_checks);
        return 1;
    }
    printf("OK: %d checks\n", g_checks);
    return 0;
}
