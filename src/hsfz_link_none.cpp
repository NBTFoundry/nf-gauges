// SPDX-License-Identifier: MPL-2.0
// hsfz_link.hpp where the program has no network: a module, whose runner gives
// none. NBT Manager's diagnostics (`diag`) are its only way to the engine
// computer; without them iDrive's car data stays.
#include "hsfz_link.hpp"

#include <stdio.h>

namespace gauges {

bool parse_address(const char *, Gateway *) {
    return false;
}

void format_ip(uint32_t, char *out, size_t size) {
    snprintf(out, size, "-");
}

int hsfz_discover(Gateway *, int, int, const char *, char *searched, size_t searched_size) {
    if (searched && searched_size) {
        searched[0] = '\0';
    }
    return -1;
}

HsfzLink::HsfzLink() : fd_(-1), tester_(kTesterAddress), refusal_(0) {
    snprintf(error_, sizeof(error_), "no network in this form of the application");
}

HsfzLink::~HsfzLink() {
}

bool HsfzLink::open(const Gateway &, int) {
    return false;
}

void HsfzLink::close() {
}

HsfzLink::Result HsfzLink::request(uint8_t, const uint8_t *, size_t, uint8_t *, size_t,
                                   size_t *answer_size, int) {
    *answer_size = 0;
    return kBroken;
}

} // namespace gauges
