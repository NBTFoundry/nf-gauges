// SPDX-License-Identifier: MPL-2.0
#include "defs.hpp"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "channels.hpp"

namespace gauges {
namespace {

enum { kFields = 13, kFieldSize = 32 };

// Built-in values a definition may give as an absolute pressure.
const struct {
    const char *key;
    int channel;
} kAbsolute[] = {
    {"boost_target_abs", kBoostTarget},
};

void add_error(DefinitionSet *set, const char *name, int line, const char *what) {
    if (set->error_count < DefinitionSet::kMaxErrors) {
        snprintf(set->errors[set->error_count], sizeof(set->errors[0]), "%s line %d: %s", name,
                 line, what);
    }
    ++set->error_count;
}

// Splits one line at commas into trimmed fields; false when a field is too
// long or there are too many.
bool split(const char *line, size_t len, char fields[kFields][kFieldSize], int *count) {
    *count = 0;
    size_t start = 0;
    for (size_t i = 0; i <= len; ++i) {
        if (i < len && line[i] != ',') {
            continue;
        }
        if (*count == kFields) {
            return false;
        }
        size_t a = start, b = i;
        while (a < b && isspace(static_cast<unsigned char>(line[a]))) {
            ++a;
        }
        while (b > a && isspace(static_cast<unsigned char>(line[b - 1]))) {
            --b;
        }
        if (b - a >= kFieldSize) {
            return false;
        }
        memcpy(fields[*count], line + a, b - a);
        fields[*count][b - a] = '\0';
        ++*count;
        start = i + 1;
    }
    return true;
}

bool parse_hex(const char *text, unsigned max, unsigned *out) {
    if (text[0] == '0' && (text[1] == 'x' || text[1] == 'X')) {
        text += 2;
    }
    if (!*text) {
        return false;
    }
    char *end = NULL;
    const unsigned long v = strtoul(text, &end, 16);
    if (*end || v > max) {
        return false;
    }
    *out = static_cast<unsigned>(v);
    return true;
}

bool parse_float(const char *text, float fallback, float *out) {
    if (!*text) {
        *out = fallback;
        return true;
    }
    char *end = NULL;
    const double v = strtod(text, &end);
    if (*end || isnan(v) || isinf(v)) {
        return false;
    }
    *out = static_cast<float>(v);
    return true;
}

bool valid_key(const char *key) {
    if (!*key || strlen(key) > 23) {
        return false;
    }
    for (const char *p = key; *p; ++p) {
        if (!((*p >= 'a' && *p <= 'z') || (*p >= '0' && *p <= '9') || *p == '_')) {
            return false;
        }
    }
    return true;
}

bool printable(const char *text) {
    for (const char *p = text; *p; ++p) {
        const unsigned char c = static_cast<unsigned char>(*p);
        if (c < 0x20 || c == 0x7F) {
            return false;
        }
    }
    return true;
}

int next_custom() {
    for (int c = kCustom1; c <= kCustomLast; ++c) {
        if (!custom_used(c)) {
            return c;
        }
    }
    return -1;
}

} // namespace

void definitions_clear(DefinitionSet *set) {
    memset(set, 0, sizeof(*set));
    clear_custom();
}

int definitions_parse(DefinitionSet *set, const char *name, const char *text, size_t size) {
    int added = 0, line_no = 0;
    size_t pos = 0;
    while (pos < size) {
        size_t end = pos;
        while (end < size && text[end] != '\n') {
            ++end;
        }
        const char *line = text + pos;
        size_t len = end - pos;
        pos = end + 1;
        ++line_no;
        if (len && line[len - 1] == '\r') {
            --len;
        }
        // Blank lines, comments, a header line and a UTF-8 byte order mark.
        if (line_no == 1 && len >= 3 && !memcmp(line, "\xEF\xBB\xBF", 3)) {
            line += 3;
            len -= 3;
        }
        size_t first = 0;
        while (first < len && isspace(static_cast<unsigned char>(line[first]))) {
            ++first;
        }
        if (first == len || line[first] == '#' || (len - first >= 3 && !memcmp(line + first, "id,", 3))) {
            continue;
        }
        char f[kFields][kFieldSize];
        int count = 0;
        if (!split(line, len, f, &count) || count < 8) {
            add_error(set, name, line_no,
                      "expected id,label,unit,ecu,did,pos,type,mul[,div,add,min,max,rate]");
            continue;
        }
        for (int i = count; i < kFields; ++i) {
            f[i][0] = '\0';
        }
        if (set->count == DefinitionSet::kMax) {
            add_error(set, name, line_no, "too many definitions (32)");
            break;
        }
        Definition d;
        memset(&d, 0, sizeof(d));
        unsigned ecu = 0, did = 0;
        float min = 0, max = 0;
        if (!valid_key(f[0])) {
            add_error(set, name, line_no, "id: lower-case letters, digits and _");
            continue;
        }
        if (!printable(f[1]) || !printable(f[2])) {
            add_error(set, name, line_no, "label or unit: printable characters only");
            continue;
        }
        if (!parse_hex(f[3], 0xFF, &ecu) || !parse_hex(f[4], 0xFFFF, &did)) {
            add_error(set, name, line_no, "ecu and did: hexadecimal (12, 0x4205)");
            continue;
        }
        char *pend = NULL;
        const long position = f[5][0] ? strtol(f[5], &pend, 10) : 1;
        if ((f[5][0] && *pend) || position < 1 || position > 250) {
            add_error(set, name, line_no, "pos: 1 for the first byte");
            continue;
        }
        if (!strcmp(f[6], "u8") || !strcmp(f[6], "s8")) {
            d.size = 1;
        } else if (!strcmp(f[6], "u16") || !strcmp(f[6], "s16")) {
            d.size = 2;
        } else if (!strcmp(f[6], "u32") || !strcmp(f[6], "s32")) {
            d.size = 4;
        } else {
            add_error(set, name, line_no, "type: u8, s8, u16, s16, u32 or s32");
            continue;
        }
        d.is_signed = f[6][0] == 's';
        if (!parse_float(f[7], 1.0f, &d.mul) || !parse_float(f[8], 1.0f, &d.div) ||
            !parse_float(f[9], 0.0f, &d.add) || d.div == 0.0f) {
            add_error(set, name, line_no, "mul, div, add: numbers, div not 0");
            continue;
        }
        if (f[12][0] && strcmp(f[12], "fast") != 0 && strcmp(f[12], "slow") != 0) {
            add_error(set, name, line_no, "rate: fast, slow or empty");
            continue;
        }
        int channel = channel_by_key(f[0]);
        for (size_t i = 0; channel < 0 && i < sizeof(kAbsolute) / sizeof(kAbsolute[0]); ++i) {
            if (!strcmp(f[0], kAbsolute[i].key)) {
                channel = kAbsolute[i].channel;
                d.minus_baro = true;
            }
        }
        if (derived_channel(channel)) {
            add_error(set, name, line_no, "slip comes from the wheel speeds (wheel_fl...)");
            continue;
        }
        bool twice = channel >= kCustom1;
        for (int i = 0; i < set->count && channel >= 0; ++i) {
            twice = twice || set->defs[i].channel == channel;
        }
        if (twice) {
            add_error(set, name, line_no, "id defined twice");
            continue;
        }
        const bool built_in = channel >= 0;
        if (!parse_float(f[10], 0.0f, &min) || !parse_float(f[11], 100.0f, &max) ||
            (!built_in && max <= min)) {
            add_error(set, name, line_no, "min, max: numbers, max above min");
            continue;
        }
        // Custom values in turn unless the line says fast: each read every
        // cycle slows every other value down.
        d.fast = f[12][0] ? f[12][0] == 'f' : built_in && channel_info(channel).fast;
        if (!built_in) {
            channel = next_custom();
            if (channel < 0) {
                add_error(set, name, line_no, "too many custom values (8)");
                continue;
            }
            set_custom(channel, f[0], f[1][0] ? f[1] : f[0], f[2], min, max, d.fast);
        }
        d.channel = channel;
        d.ecu = static_cast<uint8_t>(ecu);
        d.did = static_cast<uint16_t>(did);
        d.pos = static_cast<uint8_t>(position);
        set->defs[set->count++] = d;
        ++added;
    }
    return added;
}

namespace {

struct BuiltIn {
    int channel;
    uint8_t ecu;
    uint16_t did;
    uint8_t pos, size, length;
    bool is_signed, fast;
    float div, add;
    float low, high; // both 0: any value
    bool minus_baro;
};

// The DSC's wheel speeds, as an F36 gives them (issue 2).
const BuiltIn kWheels[] = {
    {kWheelFL, 0x29, 0xDBE4, 1, 2, 0, true, true, 100.0f, 0.0f, 0.0f, 0.0f, false},
    {kWheelFR, 0x29, 0xDBE4, 3, 2, 0, true, true, 100.0f, 0.0f, 0.0f, 0.0f, false},
    {kWheelRL, 0x29, 0xDBE4, 5, 2, 0, true, true, 100.0f, 0.0f, 0.0f, 0.0f, false},
    {kWheelRR, 0x29, 0xDBE4, 7, 2, 0, true, true, 100.0f, 0.0f, 0.0f, 0.0f, false},
};
// An 8HP's selector lever (WAEHLHEBEL_ANZEIGE_STELLUNG: display, lever, P
// button, 2 bytes each) and shift program (SCHALTSCHEMA_AGS), as an F36's
// GKEB23TU gives them (issue 2); GKEHY23, GKEG3HY, GS100A and GSB231 the
// same. Other gearboxes give these identifiers other layouts (lengths).
const BuiltIn kGearbox[] = {
    {kGearLever, 0x18, 0xDA27, 3, 2, 6, false, false, 1.0f, 0.0f, 0.0f, 0.0f, false},
    {kShiftProgram, 0x18, 0x4423, 1, 2, 2, false, false, 1.0f, 0.0f, 0.0f, 0.0f, false},
};
// Its oil temperature (GETRIEBEOELTEMPERATUR_WERT, misspelt
// GETRIEBEOELTMEPERATUR_WERT in most), the same in all five: raw - 48 degrees
// Celsius (a G31 525d's gives it, issue 5). The limits leave out the ends of a
// byte (-48, 207): no reading.
const BuiltIn kGearboxOil[] = {
    {kGearboxTemp, 0x18, 0xDA12, 1, 2, 2, true, false, 1.0f, -48.0f, -47.0f, 200.0f, false},
};

// What the DDEs below give beyond the standard values (issue 5), the same in
// D70BX7A0, D72N47A0, D73N57A0, D73N57E0, D75BX7A0 and D83BX7C0: the boost
// target (PCR_pDesVal, hPa absolute), the exhaust gas before the particulate
// filter (Exh_tPFltUs), the distance since the last regeneration
// (PFltRgn_lSnceRgn, m) and the average one between them (PFlt_lAvrgRgn, km).
// The limits leave out what no running engine gives.
const BuiltIn kDde[] = {
    {kBoostTarget, 0x12, 0x42C8, 1, 2, 2, false, true, 109.225f, 0.0f, 30.0f, 500.0f, true},
    {kDpfInTemp, 0x12, 0x44EF, 1, 2, 2, false, false, 31.9683f, -50.0f, -49.0f, 1200.0f, false},
    {kDpfSince, 0x12, 0x44BF, 1, 4, 4, false, false, 1000.0f, 0.0f, 0.0f, 99999.0f, false},
    {kDpfAvgDistance, 0x12, 0x44C7, 1, 2, 2, false, false, 1.0f, 0.0f, 1.0f, 9999.0f, false},
};
// Their engine oil temperature (STAT_MOTOROEL_TEMPERATUR_WERT, 1/100 degree
// - 100; in D83BX7C0 another identifier and scale), where the standard values
// have none: iDrive's is the instrument's, 100 when the oil has 85 (issue 29).
const BuiltIn kDdeOil = {kOil, 0x12, 0x4517, 1, 2, 2, false, false, 100.0f, -100.0f, -50.0f, 200.0f, false};
const BuiltIn kD83Oil = {kOil, 0x12, 0x428E, 1, 2, 2, false, false, 184.606f, -100.0f, -50.0f, 200.0f, false};
// Their diagnostic indexes (F150), and whether the third exhaust gas sensor is
// the one before the SCR catalyst, after the filter (D83BX7C0: TOxiCatUs,
// TPFltUs, UCatUsT, in the gas's order).
struct DdeIndex {
    uint32_t index;
    bool outlet_sensor;
};
const DdeIndex kDdes[] = {
    {0x0F10A0, false}, {0x0F1740, false}, {0x0F17B0, false}, {0x0F17B4, false}, {0x0F17B8, false},
    {0x0F17BC, false}, {0x0F18A0, false}, {0x0F1920, false}, {0x0F1EF0, false}, {0x0F1F70, false},
    {0x0F1F80, false}, {0x0F1F90, false}, {0x0F1FA0, false}, {0x0F1FE8, true},  {0x0F1FF0, true},
    {0x0F1FF4, true},  {0x0F1FF8, true},  {0x0F2670, true},  {0x0F2674, true},  {0x0F2678, true},
    {0x0F267C, true},
};

const DdeIndex *find_dde(const uint8_t *index, size_t size) {
    if (size != 3) {
        return NULL;
    }
    const uint32_t value = static_cast<uint32_t>(index[0]) << 16 | static_cast<uint32_t>(index[1]) << 8 | index[2];
    for (size_t i = 0; i < sizeof(kDdes) / sizeof(kDdes[0]); ++i) {
        if (kDdes[i].index == value) {
            return &kDdes[i];
        }
    }
    return NULL;
}

int add_group(DefinitionSet *set, const BuiltIn *group, int count) {
    for (int i = 0; i < set->count; ++i) {
        for (int k = 0; k < count; ++k) {
            if (set->defs[i].channel == group[k].channel) {
                return 0;
            }
        }
    }
    if (set->count + count > DefinitionSet::kMax) {
        return 0;
    }
    for (int k = 0; k < count; ++k) {
        Definition d;
        memset(&d, 0, sizeof(d));
        d.channel = group[k].channel;
        d.ecu = group[k].ecu;
        d.did = group[k].did;
        d.pos = group[k].pos;
        d.size = group[k].size;
        d.length = group[k].length;
        d.is_signed = group[k].is_signed;
        d.fast = group[k].fast;
        d.built_in = true;
        d.mul = 1.0f;
        d.div = group[k].div;
        d.add = group[k].add;
        d.low = group[k].low;
        d.high = group[k].high;
        d.minus_baro = group[k].minus_baro;
        set->defs[set->count++] = d;
    }
    return count;
}

} // namespace

int definitions_add_built_in(DefinitionSet *set) {
    const int wheels = add_group(set, kWheels, static_cast<int>(sizeof(kWheels) / sizeof(kWheels[0])));
    const int gearbox = add_group(set, kGearbox, static_cast<int>(sizeof(kGearbox) / sizeof(kGearbox[0])));
    return wheels + gearbox +
           add_group(set, kGearboxOil, static_cast<int>(sizeof(kGearboxOil) / sizeof(kGearboxOil[0])));
}

int definitions_add_dde_oil(DefinitionSet *set, const uint8_t *index, size_t size) {
    const DdeIndex *dde = find_dde(index, size);
    return dde ? add_group(set, dde->outlet_sensor ? &kD83Oil : &kDdeOil, 1) : 0;
}

int definitions_add_dde(DefinitionSet *set, const uint8_t *index, size_t size) {
    int added = 0;
    if (find_dde(index, size)) {
        for (size_t i = 0; i < sizeof(kDde) / sizeof(kDde[0]); ++i) {
            added += add_group(set, &kDde[i], 1);
        }
    }
    return added;
}

bool dde_known(const uint8_t *index, size_t size) {
    return find_dde(index, size) != NULL;
}

bool dde_outlet_sensor(const uint8_t *index, size_t size) {
    const DdeIndex *dde = find_dde(index, size);
    return dde && dde->outlet_sensor;
}

bool definition_value(const Definition &def, const uint8_t *record, size_t size, float *value) {
    const size_t start = def.pos - 1u;
    if (def.pos < 1 || start + def.size > size || (def.length && size != def.length)) {
        return false;
    }
    uint32_t raw = 0;
    for (unsigned i = 0; i < def.size; ++i) {
        raw = raw << 8 | record[start + i];
    }
    double v;
    if (def.is_signed) {
        const unsigned bits = def.size * 8u;
        const int64_t sign = static_cast<int64_t>(1) << (bits - 1);
        int64_t s = static_cast<int64_t>(raw);
        if (s & sign) {
            s -= sign << 1;
        }
        v = static_cast<double>(s);
    } else {
        v = static_cast<double>(raw);
    }
    const float scaled = static_cast<float>(v * def.mul / def.div + def.add);
    if ((def.low != 0.0f || def.high != 0.0f) && (scaled < def.low || scaled > def.high)) {
        return false;
    }
    *value = scaled;
    return true;
}

} // namespace gauges
