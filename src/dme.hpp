// SPDX-License-Identifier: MPL-2.0
// Reads the engine computer (DME, address 0x12) through the car's gateway, as
// a diagnostic tester does over an ENET cable, from the head unit's own link
// to the gateway. Read-only: ReadDataByIdentifier (0x22) and dynamically
// defined identifiers (0x2C, 0xF300 and up, cleared when done) that batch the
// fast values into a few requests, as BMW's own STATUS_BLOCK_LESEN job does;
// OBD mode 01 (0x01, six PIDs a request) for a DME without the standard
// identifiers. Values go to the Store; the screen shows the state.
#ifndef GAUGES_DME_HPP
#define GAUGES_DME_HPP

#include <pthread.h>
#include <stddef.h>
#include <stdint.h>

#include "channels.hpp"
#include "defs.hpp"
#include "nbt/app/completion.hpp"
#include "nbt/app/diag.hpp"

namespace gauges {

struct DmeStatus {
    enum State { kOff, kSearching, kConnecting, kIdentifying, kRunning, kWaiting };
    State state;
    char gateway[16];  // the gateway's address
    char vin[18];      // from its identification
    char index[72];    // the DME's diagnostic index (22 F150), hex
    char standard[96]; // the standard PIDs it gives, hex
    int standard_count;
    bool mode01; // read with OBD mode 01
    enum Path { kPathUnknown, kPathGateway, kPathMost };
    Path path; // through NBT Manager: how its last answer travelled
    int defined_ok, defined_failed; // definition file values answering, refused
    bool batched;                   // fast values in one dynamically defined read
    uint8_t tester;
    float rate_hz; // fast cycles per second
    uint32_t requests, answers, timeouts, reconnects;
    char error[192];    // the last problem
    char searched[160]; // the addresses the last search asked
};

enum {
    kDmeMaxBatches = 8,     // dynamically defined identifiers, F300 to F308 (F303 is another's)
    kDmeBatchEntries = 20,  // values in one
    kDmeBatchBytes = 64,    // record bytes in one
    kDmeTunnelRequest = 16, // the longest request NBT Manager's MOST tunnel carries
};

/* The dynamically defined identifiers for the fast values, `sizes` their
 * record bytes in order: each definition request (2C 01 F3xx, then four
 * bytes a value) at most `request_max` bytes (0: no limit), each identifier
 * at most kDmeBatchEntries values and kDmeBatchBytes bytes, at most
 * kDmeMaxBatches of them. `batch[i]`: value i's identifier (0 for F300, ...),
 * -1 when it is read on its own (no room, or it would be alone). Returns how
 * many identifiers. */
int dme_batches(const uint8_t *sizes, int count, size_t request_max, int *batch);

const char *dme_state_text(DmeStatus::State state);
/* "" while not known, else ", the car's gateway" or ", the MOST link". */
const char *dme_path_text(DmeStatus::Path path);

class Dme {
public:
    explicit Dme(Store *store);
    ~Dme();

    /* Starts the thread. `gateway` ("ip[:port]", may be NULL) skips the
     * search; `extra` ("ip:port", may be NULL) is one more address it asks;
     * `diag_port` the found gateway's diagnostic port (0: 6801). */
    bool start(const char *gateway, const char *extra, int diag_port);
    /* Stops the thread, waiting up to `wait_ms` (0: until joined). Returns
     * true when the thread has joined. */
    bool stop(unsigned wait_ms = 0);
    /* Off: the connection is closed and the DME left alone. */
    void set_enabled(bool enabled);
    void set_debug(bool debug);
    /* Replaces the definition file values; applied at the next connection. */
    void set_definitions(const DefinitionSet &set);
    void status(DmeStatus *out) const;

private:
    Dme(const Dme &);
    Dme &operator=(const Dme &);
    static void *thread_main(void *self);
    void run();

    Store *store_;
    nbt::app::Diag diag_;
    pthread_t thread_;
    nbt::app::Completion *finished_;
    bool started_;
    mutable pthread_mutex_t mutex_;
    pthread_cond_t wake_;
    bool stop_, enabled_, debug_;
    uint32_t defs_generation_;
    DefinitionSet defs_;
    DmeStatus status_;
    char gateway_[32];
    char extra_[32];
    int diag_port_;
};

} // namespace gauges

#endif
