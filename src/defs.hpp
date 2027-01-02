// SPDX-License-Identifier: MPL-2.0
// Definition files: values a DME gives beyond the standard ones (per-cylinder
// ignition corrections, boost target, oil pressure...), described by the
// user in a CSV file sent to the application's files folder. Each line reads
// one value from an ECU's data identifier:
//
//   id,label,unit,ecu,did,pos,type,mul,div,add,min,max[,rate]
//   corr1,,,12,XXXX,1,s8,0.375,1,0,,
//
// value = raw * mul / div + add, raw being the big-endian integer of `type`
// (u8 s8 u16 s16 u32 s32) at byte `pos` (1 = first) of the identifier's
// record: the scaling of the DME's SGBD table SG_FUNKTIONEN (MUL, DIV, ADD).
// A built-in id (channels.cpp: boost, map, lambda, timing, corr1-corr8,
// oil_pressure, ...) replaces that channel's standard source and must give its
// canonical unit (kPa, degrees Celsius, lambda, degrees); label, unit, min
// and max are then optional. `boost_target_abs` is boost_target given as an
// absolute pressure (kPa): the outside air's is taken off (the DME's
// barometric pressure, 101.3 kPa until it gave one). Any other id adds a
// custom channel (at most 8), shown as read with its own label and unit.
// `rate`: `fast` read every cycle, `slow` in turn with the others; empty, a
// built-in value's own rate, slow for a custom one. The identifiers and
// scalings are the user's (README, "Definition files"), but for a few read
// without a file (definitions_add_built_in).
#ifndef GAUGES_DEFS_HPP
#define GAUGES_DEFS_HPP

#include <stddef.h>
#include <stdint.h>

namespace gauges {

struct Definition {
    int channel;
    uint8_t ecu;
    uint16_t did;
    uint8_t pos;  // 1-based
    uint8_t size; // 1, 2 or 4 bytes
    bool is_signed;
    bool fast;       // read every cycle, else in turn
    bool minus_baro; // an absolute pressure: the outside air's taken off
    bool built_in;   // definitions_add_built_in's, not a file's
    uint8_t length;  // the record's bytes exactly (0: any long enough); another
                     // length is another layout (a built-in one's)
    float mul, div, add;
    float low, high; // a value outside is none (both 0: any; a built-in one's)
};

struct DefinitionSet {
    enum { kMax = 32, kMaxErrors = 4 };
    Definition defs[kMax];
    int count;
    char errors[kMaxErrors][96];
    int error_count;
    int lines_ignored;
};

void definitions_clear(DefinitionSet *set);
/* Adds the lines of one file (`name` for the error messages); custom
 * channels are registered as they come (channels.hpp set_custom). Returns
 * how many definitions it added. */
int definitions_parse(DefinitionSet *set, const char *name, const char *text, size_t size);
/* The values read without a definition file: the four wheel speeds from the
 * DSC (29, DBE4: front left, front right, rear left, rear right, signed,
 * 1/100 km/h; an F36's), and the gearbox's selector lever and shift program
 * (18, DA27 bytes 3-4 of 6 and 4423, 2 bytes; an 8HP's, read in turn), and
 * its oil temperature (18, DA12, 2 bytes, less 48 degrees Celsius; the same
 * gearboxes', in turn). A group (the wheels, lever and program, the oil) is
 * left out when the files give any of its values, so a file's own wheel
 * speeds replace all four. An ECU that refuses or does not answer is
 * left out as for a file's, and an answer of another length (dme.cpp).
 * Returns how many it added (a group without room is left out). */
int definitions_add_built_in(DefinitionSet *set);
/* The same for the engine's computer, by its diagnostic index (22 F150, 3
 * bytes): a DDE 7 or 8 gives the boost target, the particulate filter's inlet
 * temperature, the distance since its last regeneration and the average one
 * between them; nothing for another. Each is left out when a file gives it. */
int definitions_add_dde(DefinitionSet *set, const uint8_t *index, size_t size);
/* The same DDE's engine oil temperature. Added before the others: of the
 * three values a DDE may hold through the MOST tunnel, one is this. */
int definitions_add_dde_oil(DefinitionSet *set, const uint8_t *index, size_t size);
/* Whether that index is one of those DDEs: the engine is a diesel. */
bool dde_known(const uint8_t *index, size_t size);
/* Whether that DDE's third exhaust gas sensor (OBD 78) is the one after the
 * particulate filter. */
bool dde_outlet_sensor(const uint8_t *index, size_t size);
/* The value of `def` in a record (the bytes after the data identifier);
 * false when the record is too short or not `length` long, or the value is
 * outside `low` to `high`. */
bool definition_value(const Definition &def, const uint8_t *record, size_t size, float *value);

} // namespace gauges

#endif
