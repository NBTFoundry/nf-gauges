// SPDX-License-Identifier: MPL-2.0
#include "dme.hpp"

#include <errno.h>
#include <math.h>
#include <new>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "hsfz_link.hpp"
#include "nbt/app/clock.hpp"
#include "nbt/app/diag.hpp"
#include "nbt/app/log.hpp"
#include "obd.hpp"

namespace gauges {
namespace {

// The central gateway's usual address on the head unit's link to it.
const char kKnownGateway[] = "169.254.21.3";

enum {
    kMaxItems = 96, // the standard values a DME may give and a definition file's
    kDynamicDid = 0xF300,
    kBlockDid = 0xF303,  // the values 22 alone refuses: the one identifier BMW's DDE files define
    kMaxBlockItems = 16, // in it
    kMaxBlockTries = 3,
    kRequestTimeoutMs = 500,
    kMinCycleMs = 40, // at most 25 fast cycles a second
    kMaxMisses = 3,   // another ECU's unanswered reads before its value is left out (a
                      // PID's, left out of the DME's several-PID answers)
    kFirstHoldMs = 15000, // a slow value's hold until a turn was timed
};

const uint8_t kTransferCase = 0x19;
const float kStandardAtmosphere = 101.325f;
// Tester addresses tried in turn when the gateway refuses ours (control 0x40).
const uint8_t kTesters[] = {0xF4, 0xF5, 0xF1};

struct Item {
    uint8_t ecu;
    uint16_t did;
    uint8_t pid;  // a standard value's PID, or 0
    int def;      // a definition's index, or -1
    uint8_t size; // its bytes in a batched read
    bool fast;
    int batch;    // its dynamically defined identifier (0: F300), or -1
    bool batched; // that identifier is defined: read with it
    bool dead;
    bool seen;   // answered at least once (logged)
    bool useful; // a standard value: gave a channel no PID before it gives
    int block;   // its first byte in kBlockDid's record, or -1: read as it is
    int misses;  // unanswered reads in a row (ECUs other than the DME; a
                 // PID left out of mode 01 answers)
};

void hex(char *out, size_t size, const uint8_t *data, size_t n) {
    size_t used = 0;
    out[0] = '\0';
    for (size_t i = 0; i < n && used + 4 < size; ++i) {
        used += static_cast<size_t>(snprintf(out + used, size - used, "%s%02x", i ? " " : "", data[i]));
    }
    if (n && used + 4 >= size && size > 4) {
        snprintf(out + size - 4, 4, "...");
    }
}

uint64_t now_ms() {
    return nbt::app::monotonic_ms();
}

struct timespec deadline_ms(unsigned ms) {
    struct timespec until;
    clock_gettime(CLOCK_REALTIME, &until);
    until.tv_sec += ms / 1000u;
    until.tv_nsec += static_cast<long>(ms % 1000u) * 1000000L;
    if (until.tv_nsec >= 1000000000L) {
        until.tv_sec += 1;
        until.tv_nsec -= 1000000000L;
    }
    return until;
}

} // namespace

int dme_batches(const uint8_t *sizes, int count, size_t request_max, int *batch) {
    int per = kDmeBatchEntries;
    if (request_max) {
        const int fit = request_max >= 4 ? static_cast<int>((request_max - 4) / 4) : 0;
        per = fit < per ? fit : per;
    }
    int entries[kDmeMaxBatches], bytes[kDmeMaxBatches];
    memset(entries, 0, sizeof(entries));
    memset(bytes, 0, sizeof(bytes));
    // Each value in the first identifier with room for it.
    for (int i = 0; i < count; ++i) {
        batch[i] = -1;
        for (int b = 0; per >= 2 && b < kDmeMaxBatches; ++b) {
            if (entries[b] < per && bytes[b] + sizes[i] <= kDmeBatchBytes) {
                batch[i] = b;
                ++entries[b];
                bytes[b] += sizes[i];
                break;
            }
        }
    }
    // An identifier for one value saves no request: that value is read on
    // its own, and the others numbered from F300 on.
    int number[kDmeMaxBatches], total = 0;
    for (int b = 0; b < kDmeMaxBatches; ++b) {
        number[b] = entries[b] >= 2 ? total++ : -1;
    }
    for (int i = 0; i < count; ++i) {
        if (batch[i] >= 0) {
            batch[i] = number[batch[i]];
        }
    }
    return total;
}

const char *dme_state_text(DmeStatus::State state) {
    switch (state) {
    case DmeStatus::kOff:
        return "off";
    case DmeStatus::kSearching:
        return "searching for the gateway";
    case DmeStatus::kConnecting:
        return "connecting";
    case DmeStatus::kIdentifying:
        return "asking the DME";
    case DmeStatus::kRunning:
        return "reading";
    case DmeStatus::kWaiting:
        return "waiting to retry";
    }
    return "";
}

const char *dme_path_text(DmeStatus::Path path) {
    return path == DmeStatus::kPathGateway ? ", the car's gateway"
           : path == DmeStatus::kPathMost  ? ", the MOST link"
                                           : "";
}

Dme::Dme(Store *store)
    : store_(store), finished_(NULL), started_(false), stop_(false), enabled_(true), debug_(false),
      defs_generation_(0), diag_port_(kHsfzDiagPort) {
    pthread_mutex_init(&mutex_, NULL);
    pthread_cond_init(&wake_, NULL);
    memset(&defs_, 0, sizeof(defs_));
    memset(&status_, 0, sizeof(status_));
    status_.state = DmeStatus::kWaiting; // so the first state is logged
    status_.tester = kTesterAddress;
    gateway_[0] = extra_[0] = '\0';
}

Dme::~Dme() {
    stop();
    pthread_cond_destroy(&wake_);
    pthread_mutex_destroy(&mutex_);
}

bool Dme::start(const char *gateway, const char *extra, int diag_port) {
    if (started_) {
        return true;
    }
    finished_ = new (std::nothrow) nbt::app::Completion;
    if (!finished_ || !finished_->valid()) {
        delete finished_;
        finished_ = NULL;
        return false;
    }
    diag_port_ = diag_port > 0 && diag_port < 65536 ? diag_port : kHsfzDiagPort;
    snprintf(gateway_, sizeof(gateway_), "%s", gateway ? gateway : "");
    snprintf(extra_, sizeof(extra_), "%s", extra ? extra : "");
    stop_ = false;
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setstacksize(&attr, 256 * 1024);
    started_ = pthread_create(&thread_, &attr, &Dme::thread_main, this) == 0;
    pthread_attr_destroy(&attr);
    if (!started_) {
        delete finished_;
        finished_ = NULL;
        nbt::app::log_info("dme: no thread");
    }
    return started_;
}

bool Dme::stop(unsigned wait_ms) {
    if (!started_) {
        return true;
    }
    pthread_mutex_lock(&mutex_);
    stop_ = true;
    pthread_cond_broadcast(&wake_);
    pthread_mutex_unlock(&mutex_);
    // Give normal session cleanup a short grace period before cancellation.
    const unsigned grace_ms = wait_ms > 0 && wait_ms < 250u ? wait_ms : 250u;
    const nbt::app::Completion::Result result = finished_->wait(grace_ms);
    if (result != nbt::app::Completion::kCompleted) {
        diag_.cancel();
        if (wait_ms > 0) {
            // A failed bounded wait leaves all worker state alive for the caller.
            if (result == nbt::app::Completion::kError || wait_ms <= grace_ms) return false;
            if (finished_->wait(wait_ms - grace_ms) != nbt::app::Completion::kCompleted) return false;
        }
    }
    pthread_join(thread_, NULL);
    started_ = false;
    delete finished_;
    finished_ = NULL;
    return true;
}

void Dme::set_enabled(bool enabled) {
    pthread_mutex_lock(&mutex_);
    if (enabled_ != enabled) {
        enabled_ = enabled;
        pthread_cond_broadcast(&wake_);
    }
    pthread_mutex_unlock(&mutex_);
}

void Dme::set_debug(bool debug) {
    pthread_mutex_lock(&mutex_);
    debug_ = debug;
    pthread_mutex_unlock(&mutex_);
}

void Dme::set_definitions(const DefinitionSet &set) {
    pthread_mutex_lock(&mutex_);
    defs_ = set;
    ++defs_generation_;
    pthread_cond_broadcast(&wake_);
    pthread_mutex_unlock(&mutex_);
}

void Dme::status(DmeStatus *out) const {
    pthread_mutex_lock(&mutex_);
    *out = status_;
    pthread_mutex_unlock(&mutex_);
}

void *Dme::thread_main(void *self) {
    Dme *worker = static_cast<Dme *>(self);
    worker->run();
    worker->finished_->complete();
    return NULL;
}

// The thread's work, as one session after another.
class DmeSession {
public:
    DmeSession(Store *store, nbt::app::Diag *diag, pthread_mutex_t *mutex, pthread_cond_t *wake,
               bool *stop, bool *enabled, bool *debug, uint32_t *generation, DmeStatus *status)
        : store_(store), diag_(diag), mutex_(mutex), wake_(wake), stop_(stop), enabled_(enabled),
          debug_(debug), generation_(generation), status_(status), tester_index_(0),
          item_count_(0), block_count_(0), block_bytes_(0), block_tries_(0), block_full_(false),
          batch_total_(0), batch_limit_(0), diesel_(false),
          rpm_(0), baro_(kStandardAtmosphere), reference_torque_(0), slow_next_(0), slow_turn_ms_(0), slow_hold_ms_(kFirstHoldMs),
          hold_ms_(Store::kStaleMs) {
        memset(def_channel_, 0, sizeof(def_channel_));
        memset(batches_, 0, sizeof(batches_));
        // NBT Manager's diagnostics (bridge 1.8 `diag`) when it grants them;
        // otherwise our own tester connection to the gateway.
        manager_ = diag_->init();
        no_route_ = false;
        path_ = DmeStatus::kPathUnknown;
        mode01_ = mode01_refused_ = false;
        multi_pid_ = true;
        no_mode01_[0] = '\0';
        manager_error_[0] = '\0';
    }

    // Whether to keep going (false: stop asked or the user turned it off).
    bool wanted() {
        pthread_mutex_lock(mutex_);
        const bool go = !*stop_ && *enabled_;
        pthread_mutex_unlock(mutex_);
        return go;
    }

    bool stopping() {
        pthread_mutex_lock(mutex_);
        const bool s = *stop_;
        pthread_mutex_unlock(mutex_);
        return s;
    }

    // Waits `ms` or until woken; false when the thread must stop.
    bool pause(int ms) {
        pthread_mutex_lock(mutex_);
        if (!*stop_ && ms > 0) {
            const struct timespec until = deadline_ms(static_cast<unsigned>(ms));
            pthread_cond_timedwait(wake_, mutex_, &until);
        }
        const bool go = !*stop_;
        pthread_mutex_unlock(mutex_);
        return go;
    }

    void state(DmeStatus::State s, const char *error = NULL) {
        pthread_mutex_lock(mutex_);
        const bool changed = status_->state != s;
        status_->state = s;
        if (error) {
            snprintf(status_->error, sizeof(status_->error), "%s", error);
        }
        pthread_mutex_unlock(mutex_);
        if (changed || error) {
            nbt::app::log_info("dme: %s%s%s", dme_state_text(s), error ? ": " : "",
                               error ? error : "");
        }
    }

    template <typename F> void update(F f) {
        pthread_mutex_lock(mutex_);
        f(status_);
        pthread_mutex_unlock(mutex_);
    }

    bool debug() {
        pthread_mutex_lock(mutex_);
        const bool d = *debug_;
        pthread_mutex_unlock(mutex_);
        return d;
    }

    // One request; counts and logs it.
    HsfzLink::Result ask(uint8_t ecu, const uint8_t *req, size_t n, uint8_t *answer,
                         size_t *answer_size, bool allow_stopping = false) {
        if (!allow_stopping && !wanted()) {
            *answer_size = 0;
            no_route_ = false;
            return HsfzLink::kBroken;
        }
        const HsfzLink::Result r =
            manager_ ? via_manager(ecu, req, n, answer, answer_size)
                     : link_.request(ecu, req, n, answer, 512, answer_size, kRequestTimeoutMs);
        pthread_mutex_lock(mutex_);
        ++status_->requests;
        if (r == HsfzLink::kOk) {
            ++status_->answers;
        } else if (r == HsfzLink::kTimeout) {
            ++status_->timeouts;
        }
        const bool dbg = *debug_;
        pthread_mutex_unlock(mutex_);
        if (dbg) {
            char q[64], a[96];
            hex(q, sizeof(q), req, n);
            hex(a, sizeof(a), answer, r == HsfzLink::kOk ? *answer_size : 0);
            nbt::app::log_debug("dme: %02x <- %s -> %s", ecu, q,
                                r == HsfzLink::kOk        ? a
                                : r == HsfzLink::kTimeout ? "(no answer)"
                                                          : error());
        }
        return r;
    }

    // A request through NBT Manager, its outcome as the link's.
    HsfzLink::Result via_manager(uint8_t ecu, const uint8_t *req, size_t n, uint8_t *answer,
                                 size_t *answer_size) {
        typedef nbt::app::Diag D;
        const D::Status s = diag_->request(ecu, req, n, answer, 512, answer_size, kRequestTimeoutMs);
        const char *why = s == D::kRefused   ? "not in this package's diagnostics policy"
                          : s == D::kNoRoute ? "NBT Manager reaches no gateway"
                          : s == D::kBusy    ? "another tester holds the gateway"
                                             : "NBT Manager's diagnostics failed";
        snprintf(manager_error_, sizeof(manager_error_), "%s", why);
        no_route_ = s == D::kNoRoute;
        const D::Via via = diag_->last_via();
        const DmeStatus::Path path = via == D::kViaGateway ? DmeStatus::kPathGateway
                                     : via == D::kViaMost  ? DmeStatus::kPathMost
                                                           : path_;
        if (path != path_) {
            path_ = path;
            update([&](DmeStatus *st) { st->path = path; });
            nbt::app::log_info("dme: NBT Manager answers through%s", dme_path_text(path) + 1);
        }
        return s == D::kOk        ? HsfzLink::kOk
               : s == D::kTimeout ? HsfzLink::kTimeout
               : s == D::kRefused ? HsfzLink::kRefused
                                  : HsfzLink::kBroken;
    }

    const char *error() const {
        return manager_ ? manager_error_ : link_.error();
    }

    // ReadDataByIdentifier; the record (after 62 hi lo) in `record`.
    // Returns kOk with *nrc 0 on a positive answer, kOk with the negative
    // response code otherwise.
    HsfzLink::Result read(uint8_t ecu, uint16_t did, uint8_t *record, size_t *size, uint8_t *nrc) {
        const uint8_t req[3] = {0x22, static_cast<uint8_t>(did >> 8), static_cast<uint8_t>(did)};
        uint8_t answer[512];
        size_t n = 0;
        *nrc = 0;
        *size = 0;
        const HsfzLink::Result r = ask(ecu, req, sizeof(req), answer, &n);
        if (r != HsfzLink::kOk) {
            return r;
        }
        uint8_t service = 0;
        if (uds_negative(answer, n, &service, nrc)) {
            return HsfzLink::kOk;
        }
        if (n < 3 || answer[0] != 0x62 || answer[1] != req[1] || answer[2] != req[2]) {
            *nrc = 0x10; // not the record we asked for
            return HsfzLink::kOk;
        }
        memcpy(record, answer + 3, n - 3);
        *size = n - 3;
        return HsfzLink::kOk;
    }

    // OBD mode 01 for one PID: its data in `record`, as read().
    HsfzLink::Result read_pid(uint8_t ecu, uint8_t pid, uint8_t *record, size_t *size,
                              uint8_t *nrc) {
        const uint8_t req[2] = {0x01, pid};
        uint8_t answer[512];
        size_t n = 0;
        *nrc = 0;
        *size = 0;
        const HsfzLink::Result r = ask(ecu, req, sizeof(req), answer, &n);
        if (r != HsfzLink::kOk) {
            return r;
        }
        uint8_t service = 0;
        if (uds_negative(answer, n, &service, nrc)) {
            return HsfzLink::kOk;
        }
        int offset = -1;
        if (n < 2 || answer[0] != 0x41 || obd_split(answer + 1, n - 1, &pid, 1, &offset) != 1) {
            *nrc = 0x10; // not the value we asked for
            return HsfzLink::kOk;
        }
        *size = n - 1 - static_cast<size_t>(offset);
        memcpy(record, answer + 1 + offset, *size);
        return HsfzLink::kOk;
    }

    // A definition file's value (the CONNECTION page counts them), not a
    // standard or built-in one.
    bool from_file(const Item &it) const {
        return it.def >= 0 && !defs_.defs[it.def].built_in;
    }

    // How the logs name an item's identifier: "f40c", or "01 0c" in mode 01.
    const char *item_name(const Item &it, char out[8]) const {
        if (mode01_ && it.pid) {
            snprintf(out, 8, "01 %02x", it.pid);
        } else {
            snprintf(out, 8, "%04x", it.did);
        }
        return out;
    }

    void run(const char *fixed_gateway, const char *extra, int diag_port,
             const DefinitionSet &defs) {
        defs_ = defs;
        definitions_add_built_in(&defs_);
        memset(def_channel_, 0, sizeof(def_channel_));
        for (int i = 0; i < defs_.count; ++i) {
            def_channel_[defs_.defs[i].channel] = true;
        }
        memset(standard_channel_, 0, sizeof(standard_channel_));
        outlet_sensor_ = diesel_ = false;
        rpm_ = 0;
        if (manager_) {
            state(DmeStatus::kConnecting);
            update([](DmeStatus *s) {
                ++s->reconnects;
                s->tester = 0xF4; // the manager's
                snprintf(s->gateway, sizeof(s->gateway), "NBT Manager");
                s->path = DmeStatus::kPathUnknown;
            });
            path_ = DmeStatus::kPathUnknown;
            nbt::app::log_info("dme: through NBT Manager's diagnostics");
        } else if (!connect(fixed_gateway, extra, diag_port)) {
            return;
        }
        const bool ok = identify() && plan() && poll();
        clear_batches(true);
        batch_total_ = 0;
        clear_blocks();
        link_.close();
        store_->drop(kDme);
        if (!ok && !stopping()) {
            pause(2000);
        }
    }

    uint32_t generation_seen_;

private:
    bool connect(const char *fixed_gateway, const char *extra, int diag_port) {
        Gateway gateway;
        if (!find_gateway(fixed_gateway, extra, diag_port, &gateway) || !wanted()) {
            return false;
        }
        state(DmeStatus::kConnecting);
        link_.set_tester(kTesters[tester_index_]);
        if (!link_.open(gateway, 2000)) {
            state(DmeStatus::kWaiting, link_.error());
            pause(2000);
            return false;
        }
        update([&](DmeStatus *s) {
            ++s->reconnects;
            s->tester = link_.tester();
        });
        nbt::app::log_info("dme: connected to the gateway, tester %02x", link_.tester());
        return true;
    }

    bool find_gateway(const char *fixed, const char *extra, int diag_port, Gateway *out) {
        if (fixed && *fixed) {
            if (!parse_address(fixed, out)) {
                state(DmeStatus::kWaiting, "the gateway address is not ip[:port]");
                pause(5000);
                return false;
            }
            update([&](DmeStatus *s) { format_ip(out->ip, s->gateway, sizeof(s->gateway)); });
            return true;
        }
        state(DmeStatus::kSearching);
        // The car's packet filter on the head unit's gateway link lets TCP 6801
        // through but not the UDP identification broadcast: the usual gateway
        // address first, by its TCP port, then the broadcast (the bench).
        if (known_gateway(diag_port, out)) {
            return true;
        }
        if (!wanted()) {
            return false;
        }
        Gateway found[4];
        char searched[160];
        const int n = hsfz_discover(found, 4, 1500, extra, searched, sizeof(searched));
        update([&](DmeStatus *s) { snprintf(s->searched, sizeof(s->searched), "%s", searched); });
        if (n <= 0) {
            static uint64_t last_logged = 0;
            if (now_ms() - last_logged > 60000) {
                last_logged = now_ms();
                nbt::app::log_info("dme: no gateway answered");
            }
            state(DmeStatus::kSearching, n < 0 ? "no network socket" : "no gateway answered");
            pause(3000);
            return false;
        }
        *out = found[0];
        out->port = static_cast<uint16_t>(diag_port); // it answered on the UDP port
        char ip[16];
        format_ip(out->ip, ip, sizeof(ip));
        nbt::app::log_info("dme: gateway found (address %02x)", out->ident.address);
        update([&](DmeStatus *s) {
            snprintf(s->gateway, sizeof(s->gateway), "%s", ip);
            snprintf(s->vin, sizeof(s->vin), "%s", out->ident.vin);
        });
        return true;
    }

    // The gateway other diagnostic tools on the head unit are set to, if any:
    // the first word of /var/opt/hmi/data/ID5/gateway-ip.txt.
    static bool shared_gateway(char *out, size_t size) {
        const char *path = getenv("NBT_GAUGES_GATEWAY_FILE"); // tests
        FILE *file = fopen(path && *path ? path : "/var/opt/hmi/data/ID5/gateway-ip.txt", "r");
        char line[64] = "", word[48] = "";
        const bool read = file && fgets(line, sizeof(line), file) != NULL;
        if (file) {
            fclose(file);
        }
        return read && sscanf(line, " %47s", word) == 1 &&
               snprintf(out, size, "%s", word) < static_cast<int>(size);
    }

    bool known_gateway(int diag_port, Gateway *out) {
        char shared[48];
        const bool from_file = shared_gateway(shared, sizeof(shared));
        const char *known = from_file ? shared : getenv("NBT_GAUGES_KNOWN_GATEWAY"); // tests
        if (!known) {
            known = kKnownGateway;
        }
        if (!*known || !parse_address(known, out)) {
            return false;
        }
        if (!strchr(known, ':')) {
            out->port = static_cast<uint16_t>(diag_port);
        }
        HsfzLink probe;
        if (!probe.open(*out, 1500)) {
            return false;
        }
        probe.close();
        char ip[16];
        format_ip(out->ip, ip, sizeof(ip));
        nbt::app::log_info("dme: gateway answered on diagnostic port");
        update([&](DmeStatus *s) { snprintf(s->gateway, sizeof(s->gateway), "%s", ip); });
        return true;
    }

    // A link failure: why, and the tester address to try next.
    void broken(HsfzLink::Result r, const char *during) {
        if (!wanted()) {
            return;
        }
        char what[192];
        if (r == HsfzLink::kTimeout) {
            snprintf(what, sizeof(what), "%s: the DME did not answer", during);
        } else {
            snprintf(what, sizeof(what), "%s: %s", during, error());
        }
        if (!manager_ && r == HsfzLink::kRefused && link_.refusal() == kHsfzBadTester) {
            tester_index_ = (tester_index_ + 1) % static_cast<int>(sizeof(kTesters));
        }
        state(DmeStatus::kWaiting, what);
    }

    bool identify() {
        state(DmeStatus::kIdentifying);
        uint8_t record[512], nrc = 0;
        size_t n = 0;
        // The diagnostic index BMW's tools identify the DME by.
        HsfzLink::Result r = read(kDmeAddress, 0xF150, record, &n, &nrc);
        if (r != HsfzLink::kOk) {
            broken(r, "identification");
            return false;
        }
        char text[72];
        if (nrc) {
            snprintf(text, sizeof(text), "(%s)", uds_nrc_text(nrc));
        } else {
            hex(text, sizeof(text), record, n);
            // Not in def_channel_: a standard value goes first (plan()).
            definitions_add_dde_oil(&defs_, record, n);
            if (definitions_add_dde(&defs_, record, n) > 0) {
                nbt::app::log_info("dme: a DDE whose own boost target and filter values are known");
            }
            outlet_sensor_ = dde_outlet_sensor(record, n);
            // Its index says diesel, also without a fuel type (PID 51) or a
            // particulate filter (an N57's, issue 29).
            if (dde_known(record, n)) {
                diesel_ = true;
                store_->set(kFuelType, 4, kDme, now_ms());
            }
        }
        nbt::app::log_info("dme: diagnostic index %s", text);
        update([&](DmeStatus *s) { snprintf(s->index, sizeof(s->index), "%s", text); });
        // Which standard values it gives.
        memset(supported_, 0, sizeof(supported_));
        mode01_ = mode01_refused_ = false;
        multi_pid_ = true;
        no_mode01_[0] = '\0';
        bitmaps_[0] = '\0';
        bool any = false;
        for (unsigned base = 0; base <= 0xC0; base += 0x20) {
            r = read(kDmeAddress, static_cast<uint16_t>(0xF400 + base), record, &n, &nrc);
            if (r != HsfzLink::kOk) {
                broken(r, "standard values");
                return false;
            }
            if (nrc || n < 4) {
                if (base == 0) {
                    nbt::app::log_info("dme: no standard values (22 f400: %s)",
                                       nrc ? uds_nrc_text(nrc) : "short answer");
                }
                break;
            }
            any = true;
            note_bitmap(base, record);
            obd_support_set(supported_, static_cast<uint8_t>(base), record);
            // The last bit says whether the next block of 32 exists.
            if (!obd_supported(supported_, static_cast<uint8_t>(base + 0x20))) {
                break;
            }
        }
        if (!any) {
            const int found = mode01_support();
            if (found < 0) {
                return false;
            }
            any = found > 0;
        }
        char list[3 * 256] = "";
        int count = 0;
        size_t used = 0;
        for (unsigned pid = 1; pid < 256; ++pid) {
            if ((pid & 0x1F) && obd_supported(supported_, static_cast<uint8_t>(pid)) &&
                used + 4 < sizeof(list)) {
                used += static_cast<size_t>(snprintf(list + used, sizeof(list) - used, "%s%02x",
                                                     count ? " " : "", pid));
                ++count;
            }
        }
        if (any) {
            // As read, for the PIDs this list leaves out (the gauges' own
            // table decides what is read).
            nbt::app::log_info("dme: support bitmaps%s: %s", mode01_ ? " (OBD mode 01)" : "",
                               bitmaps_);
        }
        nbt::app::log_info("dme: standard values%s: %s", mode01_ ? " (OBD mode 01)" : "",
                           any ? list : "none");
        update([&](DmeStatus *s) {
            snprintf(s->standard, sizeof(s->standard), "%s%s%s", any ? list : "none",
                     !any && no_mode01_[0] ? ": " : "", any ? "" : no_mode01_);
            s->standard_count = count;
            s->mode01 = mode01_;
        });
        return true;
    }

    // The standard values through J1979's own service (01 00, 01 20, ...),
    // for a DME without the UDS identifiers. 1: some; 0: none (why in
    // no_mode01_); -1: the link broke.
    int mode01_support() {
        uint8_t record[512], nrc = 0;
        size_t n = 0;
        for (unsigned base = 0; base <= 0xC0; base += 0x20) {
            const HsfzLink::Result r =
                read_pid(kDmeAddress, static_cast<uint8_t>(base), record, &n, &nrc);
            if (!wanted()) {
                return -1;
            }
            if (r == HsfzLink::kBroken && !(manager_ && no_route_)) {
                broken(r, "standard values (OBD mode 01)");
                return -1;
            }
            if (r != HsfzLink::kOk || nrc || n < 4) {
                if (base == 0) {
                    mode01_refused_ = manager_ && r == HsfzLink::kRefused;
                    snprintf(no_mode01_, sizeof(no_mode01_), "%s",
                             mode01_refused_              ? "update NBT Manager (OBD mode 01)"
                             : r == HsfzLink::kTimeout     ? "no answer to OBD mode 01"
                             : r != HsfzLink::kOk          ? "OBD mode 01 not passed on"
                             : nrc == 0x10 || n < 4        ? "OBD mode 01: unexpected answer"
                                                           : "no OBD mode 01");
                    nbt::app::log_info("dme: no OBD mode 01 either (01 00: %s)",
                                       r == HsfzLink::kOk && nrc && nrc != 0x10 ? uds_nrc_text(nrc)
                                       : r == HsfzLink::kOk                   ? "unexpected answer"
                                       : r == HsfzLink::kTimeout              ? "no answer"
                                                                              : error());
                }
                break;
            }
            mode01_ = true;
            note_bitmap(base, record);
            obd_support_set(supported_, static_cast<uint8_t>(base), record);
            if (!obd_supported(supported_, static_cast<uint8_t>(base + 0x20))) {
                break;
            }
        }
        return mode01_ ? 1 : 0;
    }

    // A support bitmap as read, for the log: "00 be3fa813 20 ...".
    void note_bitmap(unsigned base, const uint8_t *bits) {
        const size_t used = strlen(bitmaps_);
        snprintf(bitmaps_ + used, sizeof(bitmaps_) - used, "%s%02x %02x%02x%02x%02x",
                 used ? " " : "", base, bits[0], bits[1], bits[2], bits[3]);
    }

    void add(uint8_t ecu, uint16_t did, uint8_t pid, int def, uint8_t size, bool fast) {
        if (item_count_ == kMaxItems) {
            return;
        }
        Item &it = items_[item_count_++];
        it.ecu = ecu;
        it.did = did;
        it.pid = pid;
        it.def = def;
        it.size = size;
        it.fast = fast;
        it.batch = it.block = -1;
        it.batched = it.dead = it.seen = it.useful = false;
        it.misses = 0;
    }

    bool plan() {
        item_count_ = block_count_ = block_bytes_ = block_tries_ = 0;
        block_full_ = false;
        owners_.clear();
        update([](DmeStatus *s) { s->defined_ok = s->defined_failed = 0; });
        uint8_t pids[kMaxItems];
        const int n = obd_plan(supported_, pids, kMaxItems);
        for (int i = 0; i < n; ++i) {
            const ObdPid *p = obd_find(pids[i]);
            int channels[kObdMaxValues];
            const int k = obd_channels(pids[i], channels, kObdMaxValues);
            bool fast = false, needed = k == 0; // 0x63 gives no channel of its own
            for (int j = 0; j < k; ++j) {
                fast = fast || channel_info(channels[j]).fast;
                needed = needed || !def_channel_[channels[j]];
            }
            if (needed) {
                add(kDmeAddress, static_cast<uint16_t>(0xF400 + pids[i]), pids[i], -1, p->size,
                    fast);
            }
        }
        for (int i = 0; i < defs_.count; ++i) {
            const Definition &d = defs_.defs[i];
            add(d.ecu, d.did, 0, i, d.size, d.fast);
        }
        // The built-in values come along with the DME's, never alone.
        bool any = false;
        for (int i = 0; i < item_count_ && !any; ++i) {
            any = items_[i].def < 0 || from_file(items_[i]);
        }
        if (!any) {
            item_count_ = 0;
            state(DmeStatus::kWaiting,
                  mode01_refused_
                      ? "nothing to read: no definition file; this DME's standard values need a "
                        "newer NBT Manager (OBD mode 01)"
                      : "nothing to read: no standard values, no definition file");
            pause(10000);
            return false;
        }
        // Each identifier once on its own first: what the DME refuses is left
        // out (and out of the batch, which one refusal would fail).
        const uint64_t now = now_ms();
        for (int i = 0; i < item_count_; ++i) {
            Item &it = items_[i];
            // A DDE's own value, read last: only when no standard one gave it.
            if (it.def >= 0 && it.ecu == kDmeAddress && !from_file(it) &&
                standard_channel_[defs_.defs[it.def].channel]) {
                it.dead = true;
            }
            if (!it.dead && first_of(i)) {
                const HsfzLink::Result r = read_items(i, now);
                if (r != HsfzLink::kOk) {
                    broken(r, "first reading");
                    return false;
                }
            }
        }
        drop_redundant();
        if (all_dead()) {
            state(DmeStatus::kWaiting, "the DME refused every value");
            pause(10000);
            return false;
        }
        plan_batches(now);
        log_plan();
        note_transfer_case();
        return true;
    }

    // For the debug log: the transfer case's diagnostic index, which tells
    // its variant and whether the way to the car reaches it. Nothing else is
    // read there without a definition file.
    void note_transfer_case() {
        if (!debug() || !wanted()) {
            return;
        }
        uint8_t record[512], nrc = 0;
        size_t n = 0;
        char text[112];
        const HsfzLink::Result r = read(kTransferCase, 0xF150, record, &n, &nrc);
        if (r == HsfzLink::kOk && !nrc) {
            hex(text, sizeof(text), record, n);
        } else {
            snprintf(text, sizeof(text), "(%s)",
                     r == HsfzLink::kOk        ? uds_nrc_text(nrc)
                     : r == HsfzLink::kTimeout ? "no answer"
                                               : error());
        }
        nbt::app::log_info("dme: transfer case (%02x) diagnostic index %s", kTransferCase, text);
    }

    // After the first reading: a standard value whose answer gave nothing of
    // its own (an earlier PID gives the same, or its first byte said it has
    // none of its values) is not read again. One whose sensor is there but
    // not ready yet (NOx while cold) gave its channel: it is read on.
    void drop_redundant() {
        for (int i = 0; i < item_count_; ++i) {
            Item &it = items_[i];
            if (it.dead || !it.pid || !it.seen || it.useful || it.pid == 0x63) {
                continue;
            }
            it.dead = true;
            char name[8];
            nbt::app::log_info("dme: %02x %s: gives nothing of its own: left out",
                               it.ecu, item_name(it, name));
        }
    }

    // What is read from now on: every cycle, and in turn.
    void log_plan() {
        char fast[160] = "", slow[256] = "";
        for (int i = 0; i < item_count_; ++i) {
            const Item &it = items_[i];
            if (it.dead || !it.pid || it.ecu != kDmeAddress) {
                continue;
            }
            char *list = it.fast ? fast : slow;
            const size_t size = it.fast ? sizeof(fast) : sizeof(slow);
            const size_t used = strlen(list);
            snprintf(list + used, size - used, "%s%02x", used ? " " : "", it.pid);
        }
        nbt::app::log_info("dme: standard values read every cycle: %s; in turn: %s",
                           fast[0] ? fast : "none", slow[0] ? slow : "none");
    }

    // The longest request the way to the DME carries: NBT Manager's MOST
    // tunnel 16 bytes (a longer one gets no route); 0 for no limit.
    size_t request_limit() const {
        return manager_ && path_ == DmeStatus::kPathMost ? static_cast<size_t>(kDmeTunnelRequest)
                                                         : 0;
    }

    static uint16_t batch_did(int b) {
        const int did = kDynamicDid + b;
        return static_cast<uint16_t>(did < kBlockDid ? did : did + 1);
    }

    // The DME's fast values in dynamically defined identifiers, each
    // definition as long as the way to the DME carries; defined at once.
    void plan_batches(uint64_t now) {
        clear_batches();
        uint8_t sizes[kMaxItems] = {0};
        int index[kMaxItems], batch[kMaxItems], n = 0;
        for (int i = 0; i < item_count_; ++i) {
            Item &it = items_[i];
            it.batch = -1;
            if (it.fast && !it.dead && it.block < 0 && it.ecu == kDmeAddress && !(mode01_ && it.pid)) {
                sizes[n] = it.size;
                index[n++] = i;
            }
        }
        batch_limit_ = request_limit();
        batch_total_ = dme_batches(sizes, n, batch_limit_, batch);
        memset(batches_, 0, sizeof(batches_));
        for (int k = 0; k < n; ++k) {
            if (batch[k] >= 0) {
                Item &it = items_[index[k]];
                it.batch = batch[k];
                ++batches_[it.batch].count;
                batches_[it.batch].bytes += it.size;
            }
        }
        define_batches(now);
    }

    // Defines, in order, the identifiers not defined whose time has come;
    // one that fails stops the round (a DME refusing one likely refuses the
    // next), the others wait for it.
    void define_batches(uint64_t now) {
        for (int b = 0; b < batch_total_ && wanted(); ++b) {
            const Batch &bt = batches_[b];
            if (bt.defined) {
                continue;
            }
            if (bt.retry_ms > now || !define_batch(b, now)) {
                break;
            }
        }
    }

    bool define_batch(int b, uint64_t now) {
        const uint16_t did = batch_did(b);
        uint8_t req[4 + 4 * kDmeBatchEntries] = {0x2C, 0x01, static_cast<uint8_t>(did >> 8),
                                                 static_cast<uint8_t>(did)};
        size_t len = 4;
        for (int i = 0; i < item_count_; ++i) {
            const Item &it = items_[i];
            if (it.batch != b) {
                continue;
            }
            const uint8_t pos = it.def >= 0 ? defs_.defs[it.def].pos : 1;
            req[len++] = static_cast<uint8_t>(it.did >> 8);
            req[len++] = static_cast<uint8_t>(it.did);
            req[len++] = pos;
            req[len++] = it.size;
        }
        clear_batch(b);
        uint8_t answer[512];
        size_t n = 0;
        const HsfzLink::Result r = ask(kDmeAddress, req, len, answer, &n);
        uint8_t service = 0, nrc = 0;
        if (r != HsfzLink::kOk || uds_negative(answer, n, &service, &nrc) || n < 2 ||
            answer[0] != 0x6C) {
            // Through NBT Manager, no route: it does not pass this request on
            // (its MOST tunnel, a request too long).
            const char *why = r == HsfzLink::kTimeout              ? "no answer"
                              : r != HsfzLink::kOk && manager_ && no_route_
                                  ? "NBT Manager does not pass it on"
                              : r != HsfzLink::kOk                 ? error()
                              : nrc                                ? uds_nrc_text(nrc)
                                                                   : "unexpected answer";
            const unsigned wait = batch_failed(b, now);
            nbt::app::log_info("dme: no batched reading (2c 01 %04x: %s); one request per value, "
                               "again in %u s",
                               did, why, wait);
            return false;
        }
        Batch &bt = batches_[b];
        bt.defined = true;
        for (int i = 0; i < item_count_; ++i) {
            if (items_[i].batch == b) {
                items_[i].batched = true;
            }
        }
        batched_status();
        nbt::app::log_info("dme: %d fast values in one read (%04x, %d bytes)", bt.count, did,
                           bt.bytes);
        return true;
    }

    // An identifier the DME refused to define or to read: its values are
    // read one by one until it is defined again, after 2 s, 4 s... a minute
    // at most. Returns the seconds until then.
    unsigned batch_failed(int b, uint64_t now) {
        Batch &bt = batches_[b];
        bt.defined = false;
        if (bt.failures < 16) {
            ++bt.failures;
        }
        uint64_t wait = static_cast<uint64_t>(2000) << (bt.failures - 1);
        wait = wait > 60000 ? 60000 : wait;
        bt.retry_ms = now + wait;
        for (int i = 0; i < item_count_; ++i) {
            if (items_[i].batch == b) {
                items_[i].batched = false;
            }
        }
        batched_status();
        return static_cast<unsigned>(wait / 1000);
    }

    void batched_status() {
        bool any = false;
        for (int b = 0; b < batch_total_; ++b) {
            any = any || batches_[b].defined;
        }
        update([&](DmeStatus *s) { s->batched = any; });
    }

    void clear_batch(int b, bool allow_stopping = false) {
        clear_defined(batch_did(b), allow_stopping);
    }

    void clear_defined(uint16_t did, bool allow_stopping) {
        if (!manager_ && !link_.is_open()) {
            return;
        }
        const uint8_t req[4] = {0x2C, 0x03, static_cast<uint8_t>(did >> 8),
                                static_cast<uint8_t>(did)};
        uint8_t answer[64];
        size_t n = 0;
        ask(kDmeAddress, req, sizeof(req), answer, &n, allow_stopping);
    }

    // Clears the identifiers the DME has; their values are read one by one.
    void clear_batches(bool allow_stopping = false) {
        for (int b = 0; b < batch_total_; ++b) {
            if (batches_[b].defined) {
                clear_batch(b, allow_stopping);
                batches_[b].defined = false;
            }
        }
        for (int i = 0; i < item_count_; ++i) {
            items_[i].batched = false;
        }
    }

    // `2C 01 F303` with the values of `items`; false when the DME did not take it.
    bool define_block(const int *items, int count, const char **why) {
        uint8_t req[4 + 4 * kMaxBlockItems] = {0x2C, 0x01, kBlockDid >> 8, kBlockDid & 0xFF};
        size_t len = 4;
        for (int i = 0; i < count; ++i) {
            const Item &it = items_[items[i]];
            req[len++] = static_cast<uint8_t>(it.did >> 8);
            req[len++] = static_cast<uint8_t>(it.did);
            req[len++] = defs_.defs[it.def].pos;
            req[len++] = it.size;
        }
        uint8_t answer[512];
        size_t n = 0;
        const HsfzLink::Result r = ask(kDmeAddress, req, len, answer, &n);
        uint8_t service = 0, nrc = 0;
        const bool negative = r == HsfzLink::kOk && uds_negative(answer, n, &service, &nrc);
        *why = r == HsfzLink::kTimeout ? "no answer"
               : r != HsfzLink::kOk    ? error()
               : negative              ? uds_nrc_text(nrc)
                                       : "unexpected answer";
        return r == HsfzLink::kOk && !negative && n >= 2 && answer[0] == 0x6C;
    }

    // A definition's identifier the DME refuses to read as it is (22): BMW's
    // DDEs give their measurements through the defined identifier F303, and
    // refuse any other (car, issue 29). Each value is added to it alone, so
    // that one the DME does not have leaves the others. True once it is in.
    bool open_block(Item &it) {
        if (it.ecu != kDmeAddress || it.def < 0 || block_count_ == kMaxBlockItems || block_full_) {
            return false;
        }
        if (!block_count_) {
            clear_defined(kBlockDid, false);
        }
        const int index = static_cast<int>(&it - items_);
        const char *why = "";
        char name[8];
        if (!define_block(&index, 1, &why)) {
            nbt::app::log_info("dme: %02x %s: not in a defined identifier either (2c 01 %04x: %s)", it.ecu,
                               item_name(it, name), kBlockDid, why);
            return false;
        }
        it.block = block_bytes_;
        block_bytes_ += it.size;
        ++block_count_;
        nbt::app::log_info("dme: %02x %s: refused alone, read in a defined identifier (%04x)", it.ecu,
                           item_name(it, name), kBlockDid);
        return true;
    }

    void clear_blocks() {
        if (block_count_) {
            clear_defined(kBlockDid, true);
        }
        block_count_ = block_bytes_ = block_tries_ = 0;
        block_full_ = false;
    }

    // The defined identifier again, from nothing: the DME forgot it, or holds
    // something else. `whole`: in one request, for a DME that does not add to
    // an identifier it has; what the way there does not carry is left out.
    void define_block_again(bool whole) {
        int items[kMaxBlockItems], count = 0;
        for (int i = 0; i < item_count_; ++i) {
            if (items_[i].block >= 0 && !items_[i].dead) {
                items[count++] = i;
            }
        }
        clear_defined(kBlockDid, false);
        block_count_ = block_bytes_ = 0;
        block_full_ = whole;
        ++block_tries_;
        const size_t limit = request_limit();
        const int room = limit ? static_cast<int>(limit - 4) / 4 : kMaxBlockItems;
        for (int first = 0; first < count; first += room) {
            const int n = count - first < room ? count - first : room;
            const char *why = "";
            const bool taken = (!whole || !first) && block_tries_ <= kMaxBlockTries && define_block(items + first, n, &why);
            for (int i = first; i < first + n; ++i) {
                Item &it = items_[items[i]];
                if (!taken) {
                    leave_out(it, 0x31);
                    continue;
                }
                it.block = block_bytes_;
                block_bytes_ += it.size;
                ++block_count_;
            }
        }
    }

    // The values in the defined identifier, all in one read: each its bytes.
    HsfzLink::Result read_block(Item &head, uint64_t now) {
        uint8_t record[512], nrc = 0;
        size_t n = 0;
        const HsfzLink::Result r = read(head.ecu, kBlockDid, record, &n, &nrc);
        if (r != HsfzLink::kOk || nrc == 0x21 || nrc == 0x22) {
            return r;
        }
        if (nrc || n != static_cast<size_t>(block_bytes_)) {
            nbt::app::log_info("dme: %04x: %s: defined again", kBlockDid, nrc ? uds_nrc_text(nrc) : "another length");
            define_block_again(block_full_ || !nrc);
            return r;
        }
        block_tries_ = 0;
        for (int i = 0; i < item_count_; ++i) {
            Item &it = items_[i];
            if (it.block >= 0 && !it.dead) {
                store_item(it, record + it.block, it.size, true, now);
            }
        }
        return r;
    }

    void leave_out(Item &it, uint8_t nrc) {
        it.dead = true;
        char name[8];
        nbt::app::log_info("dme: %02x %s refused (%s): left out", it.ecu, item_name(it, name),
                           uds_nrc_text(nrc));
        if (from_file(it)) {
            update([](DmeStatus *s) { ++s->defined_failed; });
        }
    }

    // A standard value's answer; returns how many of its values are its own
    // (a definition file or an earlier PID gives the others), a sensor not
    // ready yet included: it stays read, its value shows once there.
    int store_standard(uint8_t pid, const uint8_t *data, size_t size, uint64_t now) {
        if (pid == 0x63) {
            if (size >= 2) {
                reference_torque_ = static_cast<float>(data[0] << 8 | data[1]);
            }
            return 0;
        }
        ObdValue v[kObdMaxValues];
        int k = obd_decode(pid, data, size, v, kObdMaxValues);
        int mine = 0;
        for (int j = 0; j < k; ++j) {
            if (!def_channel_[v[j].channel]) { // else a definition file gives it
                v[mine++] = v[j];
            }
        }
        k = owners_.keep(pid, v, mine);
        // A diesel's lambda from a reply that ends just below 2: leaner than
        // that at idle and off the throttle (car, issue 29), and 1.00 with a
        // sensor voltage of 0 while the sensor is cold.
        const ObdLambda lambda = diesel_ ? obd_diesel_lambda(pid, data, size, rpm_ > 0) : kLambdaRead;
        if (lambda == kLambdaNotReady) {
            return k;
        }
        if (lambda == kLambdaAbove) {
            if (k) {
                put(kLambda, kLambdaBeyond, now);
            }
            return k;
        }
        // Every bit set is "no value" (car, engine off: speed 255 km/h, lambda
        // target 2.00): left out, so the car's own speed shows.
        if (obd_no_value(pid, data, size)) {
            return k;
        }
        for (int j = 0; j < k; ++j) {
            float value = v[j].value;
            const int ch = v[j].channel;
            if (isnan(value)) {
                continue; // not ready: no value now, the last one goes stale
            }
            if (ch == kTorque) {
                if (reference_torque_ <= 0) {
                    continue;
                }
                value = value * reference_torque_ / 100.0f;
            } else if (ch == kBoostTarget) {
                value -= baro_; // 0x70 gives it absolute
            }
            put(ch, value, now);
            standard_channel_[ch] = true;
        }
        // 0x78's third sensor (bit 2, F-G, 1/10 degree - 40) on a DDE where it
        // is the one after the particulate filter, unless 0x7C gives that.
        if (pid == 0x78 && outlet_sensor_ && size >= 7 && (data[0] & 0x04) &&
            !def_channel_[kDpfOutTemp] && !standard_channel_[kDpfOutTemp]) {
            put(kDpfOutTemp, (data[5] << 8 | data[6]) / 10.0f - 40.0f, now);
        }
        return k;
    }

    void put(int channel, float value, uint64_t now) {
        if (channel == kBaro) {
            baro_ = value;
        } else if (channel == kRpm) {
            rpm_ = value;
        } else if (channel == kFuelType) {
            diesel_ = diesel_ || diesel_fuel(static_cast<int>(value + 0.5f));
        }
        store_->set(channel, value, kDme, now, hold_ms_);
        if (channel == kMap && !def_channel_[kBoost]) {
            store_->set(kBoost, value - baro_, kDme, now, hold_ms_);
        }
        if (channel >= kWheelFL && channel <= kWheelRR) {
            derive_slip(store_, kDme, now);
        }
    }

    // Another ECU (DSC, transfer case...) that does not answer: absent from
    // this car, or asleep. Its values are left out after a few tries; the
    // DME's reading goes on.
    bool missed(const Item &head, HsfzLink::Result r) {
        // Through the manager, a refusal: not in the package's policy; no
        // route while the DME answers: the manager's way to the car (its MOST
        // tunnel) does not reach that ECU.
        const bool unreachable = manager_ && r == HsfzLink::kBroken && no_route_;
        const bool absent = unreachable || (r == HsfzLink::kRefused &&
                                            (manager_ || link_.refusal() == kHsfzBadTarget));
        if (head.ecu == kDmeAddress || (r != HsfzLink::kTimeout && !absent)) {
            return false;
        }
        for (int i = 0; i < item_count_; ++i) {
            Item &it = items_[i];
            if (it.dead || it.ecu != head.ecu || it.did != head.did) {
                continue;
            }
            if (absent || ++it.misses >= kMaxMisses) {
                it.dead = true;
                char name[8];
                nbt::app::log_info("dme: %02x %s: %s: left out", it.ecu, item_name(it, name),
                                   !absent       ? "no answer"
                                   : unreachable ? "NBT Manager has no route to this ECU"
                                   : manager_    ? "not in this package's diagnostics policy"
                                                 : "the gateway does not know this ECU");
                if (from_file(it)) {
                    update([](DmeStatus *s) { ++s->defined_failed; });
                }
            }
        }
        return true;
    }

    // `log`: the first answer is logged (once per identifier).
    void store_item(Item &it, const uint8_t *record, size_t size, bool batched, uint64_t now,
                    bool log = true) {
        if (!it.seen) {
            it.seen = true;
            char text[64];
            hex(text, sizeof(text), record, size);
            if (log) {
                char name[8];
                nbt::app::log_info("dme: %02x %s answers: %s", it.ecu, item_name(it, name), text);
            }
            if (from_file(it)) {
                update([](DmeStatus *s) { ++s->defined_ok; });
            }
        }
        // A value read in turn with the others stays current for the time a
        // turn takes (car, 0.6.0: 3 s a turn, shown for 2 s, "--" for 1 s).
        hold_ms_ = it.fast ? static_cast<uint32_t>(Store::kStaleMs) : slow_hold_ms_;
        if (it.pid) {
            if (store_standard(it.pid, record, size, now) > 0) {
                it.useful = true;
            }
            return;
        }
        Definition d = defs_.defs[it.def];
        if (batched) {
            d.pos = 1; // the batch holds exactly its bytes
        } else if (d.length && size != d.length) {
            // Another layout (another gearbox's): not what it was made for.
            it.dead = true;
            char name[8];
            nbt::app::log_info("dme: %02x %s: length %u, not %u: left out", it.ecu,
                               item_name(it, name), static_cast<unsigned>(size),
                               static_cast<unsigned>(d.length));
            return;
        }
        float value = 0;
        if (definition_value(d, record, size, &value)) {
            if (d.minus_baro) {
                value -= baro_; // given absolute: relative to the outside air
            }
            put(d.channel, value, now);
        }
    }

    // Reads one identifier and gives its record to every item reading it.
    HsfzLink::Result read_items(int first, uint64_t now) {
        Item &head = items_[first];
        if (head.block >= 0) {
            return read_block(head, now);
        }
        uint8_t record[512], nrc = 0;
        size_t n = 0;
        const HsfzLink::Result r = mode01_ && head.pid
                                       ? read_pid(head.ecu, head.pid, record, &n, &nrc)
                                       : read(head.ecu, head.did, record, &n, &nrc);
        if (r != HsfzLink::kOk) {
            return missed(head, r) ? HsfzLink::kOk : r;
        }
        bool logged = false;
        for (int i = first; i < item_count_; ++i) {
            Item &it = items_[i];
            if (it.dead || it.batched || it.block >= 0 || it.ecu != head.ecu || it.did != head.did) {
                continue;
            }
            it.misses = 0;
            if (nrc == 0x21 || nrc == 0x22 || nrc == 0x10) {
                continue; // busy or not now: next time
            }
            if (nrc) {
                if (nrc != 0x31 || !open_block(it)) {
                    leave_out(it, nrc);
                }
                continue;
            }
            const bool unseen = !it.seen;
            store_item(it, record, n, false, now, !logged);
            logged = logged || unseen;
        }
        return r;
    }

    // The defined identifiers, each in one request. One the DME refuses or
    // answers with another length is defined again later.
    HsfzLink::Result read_batches(uint64_t now) {
        for (int b = 0; b < batch_total_; ++b) {
            Batch &bt = batches_[b];
            if (!bt.defined) {
                continue;
            }
            uint8_t record[512], nrc = 0;
            size_t n = 0;
            const HsfzLink::Result r = read(kDmeAddress, batch_did(b), record, &n, &nrc);
            if (r != HsfzLink::kOk) {
                return r;
            }
            if (nrc == 0x21) {
                continue; // busy: next cycle
            }
            if (nrc || n != static_cast<size_t>(bt.bytes)) {
                const unsigned wait = batch_failed(b, now);
                nbt::app::log_info("dme: batched read failed (%04x: %s, %u bytes): one request "
                                   "per value, again in %u s",
                                   batch_did(b), nrc ? uds_nrc_text(nrc) : "size",
                                   static_cast<unsigned>(n), wait);
                continue;
            }
            bt.failures = 0;
            size_t at = 0;
            for (int i = 0; i < item_count_; ++i) {
                Item &it = items_[i];
                if (it.batch == b) {
                    store_item(it, record + at, it.size, true, now);
                    at += it.size;
                }
            }
        }
        return HsfzLink::kOk;
    }

    // Mode 01: the fast standard values, up to six PIDs a request.
    HsfzLink::Result read_pid_groups(uint64_t now) {
        int group[kObdMaxPidsPerRequest];
        int count = 0;
        for (int i = 0; i <= item_count_; ++i) {
            if (i < item_count_) {
                const Item &it = items_[i];
                if (!it.fast || !it.pid || it.dead || it.batched || !first_of(i)) {
                    continue;
                }
                group[count++] = i;
            }
            if (count == kObdMaxPidsPerRequest || (i == item_count_ && count)) {
                const HsfzLink::Result r =
                    count == 1 ? read_items(group[0], now) : read_group(group, count, now);
                if (r != HsfzLink::kOk || !multi_pid_) {
                    return r;
                }
                count = 0;
            }
        }
        return HsfzLink::kOk;
    }

    // One mode 01 request for several PIDs. A DME that leaves some out of
    // the answer is asked one PID a request from then on.
    HsfzLink::Result read_group(const int *group, int count, uint64_t now) {
        uint8_t req[1 + kObdMaxPidsPerRequest] = {0x01};
        for (int k = 0; k < count; ++k) {
            req[1 + k] = items_[group[k]].pid;
        }
        uint8_t answer[512];
        size_t n = 0;
        const HsfzLink::Result r = ask(kDmeAddress, req, 1 + static_cast<size_t>(count), answer, &n);
        if (r != HsfzLink::kOk) {
            return r;
        }
        int offset[kObdMaxPidsPerRequest];
        uint8_t service = 0, nrc = 0;
        const bool negative = uds_negative(answer, n, &service, &nrc);
        const int found = !negative && n >= 2 && answer[0] == 0x41
                              ? obd_split(answer + 1, n - 1, req + 1, count, offset)
                              : 0;
        // Several answered (or one, not the first asked): the DME takes
        // several PIDs a request and left these out of its answer; one left
        // out kMaxMisses times in a row is not asked again.
        const bool several = found >= 2 || (found == 1 && offset[0] < 0);
        if (found < count && several) {
            for (int k = 0; k < count; ++k) {
                Item &it = items_[group[k]];
                if (offset[k] >= 0 || ++it.misses < kMaxMisses) {
                    continue;
                }
                it.dead = true;
                char name[8];
                nbt::app::log_info("dme: %02x %s: not in the DME's answers: left out", it.ecu,
                                   item_name(it, name));
            }
        } else if (found < count) {
            multi_pid_ = false;
            char asked[24];
            hex(asked, sizeof(asked), req + 1, static_cast<size_t>(count));
            nbt::app::log_info("dme: one OBD value per request (01 %s: %d of %d answered%s%s)",
                               asked, found, count, negative ? ", " : "",
                               negative ? uds_nrc_text(nrc) : "");
        }
        for (int k = 0; k < count; ++k) {
            if (found == 0 || offset[k] < 0) {
                continue;
            }
            Item &it = items_[group[k]];
            const ObdPid *info = obd_find(it.pid);
            it.misses = 0;
            store_item(it, answer + 1 + offset[k], info ? info->size : 0, false, now);
        }
        return HsfzLink::kOk;
    }

    // The slow values, in turn: one identifier a cycle, or up to six PIDs in
    // one mode 01 request. A turn's length is how long each stays current.
    HsfzLink::Result read_slow(uint64_t now) {
        int group[kObdMaxPidsPerRequest];
        int count = 0;
        for (int tries = 0; tries < item_count_; ++tries) {
            const int i = static_cast<int>(slow_next_ % static_cast<unsigned>(item_count_));
            const Item &it = items_[i];
            const bool mine = !it.fast && !it.dead && !it.batched && first_of(i);
            const bool grouped = mine && mode01_ && multi_pid_ && it.pid;
            if (mine && count && !grouped) {
                break; // an identifier of its own: next cycle
            }
            ++slow_next_;
            if (i == item_count_ - 1) { // the turn ends
                if (slow_turn_ms_ && now > slow_turn_ms_) {
                    const uint64_t hold = 2 * (now - slow_turn_ms_) + 1000;
                    slow_hold_ms_ = hold > 60000 ? 60000u : static_cast<uint32_t>(hold);
                }
                slow_turn_ms_ = now;
            }
            if (!mine) {
                continue;
            }
            group[count++] = i;
            if (!grouped || count == kObdMaxPidsPerRequest) {
                break;
            }
        }
        if (!count) {
            return HsfzLink::kOk;
        }
        return count == 1 ? read_items(group[0], now) : read_group(group, count, now);
    }

    bool poll() {
        state(DmeStatus::kRunning);
        slow_turn_ms_ = 0;
        update([&](DmeStatus *s) { s->error[0] = '\0'; });
        batched_status();
        int timeouts = 0;
        float rate = 0;
        uint64_t last_cycle = now_ms();
        const uint32_t generation = generation_seen_;
        while (wanted()) {
            pthread_mutex_lock(mutex_);
            const bool redefined = *generation_ != generation;
            pthread_mutex_unlock(mutex_);
            if (redefined) {
                nbt::app::log_info("dme: definitions changed: reconnecting");
                return true;
            }
            const uint64_t start = now_ms();
            // NBT Manager took another way to the car (its MOST tunnel
            // carries shorter requests): the batches again for it; else
            // those refused before, once their time has come.
            if (batch_limit_ != request_limit()) {
                nbt::app::log_info("dme: the way to the DME changed: batches planned again");
                plan_batches(start);
            } else {
                define_batches(start);
            }
            HsfzLink::Result r = read_batches(start);
            if (r == HsfzLink::kOk && mode01_ && multi_pid_) {
                r = read_pid_groups(start);
            }
            // Fast values not in the batch, each identifier once.
            for (int i = 0; i < item_count_ && r == HsfzLink::kOk; ++i) {
                const Item &it = items_[i];
                const bool grouped = mode01_ && multi_pid_ && it.pid;
                if (it.fast && !it.batched && !it.dead && !grouped && first_of(i)) {
                    r = read_items(i, start);
                }
            }
            if (r == HsfzLink::kOk) {
                r = read_slow(start);
            }
            if (r == HsfzLink::kTimeout) {
                if (++timeouts >= 3) {
                    broken(r, "reading");
                    return false;
                }
            } else if (r != HsfzLink::kOk) {
                broken(r, "reading");
                return false;
            } else {
                timeouts = 0;
            }
            if (all_dead()) {
                state(DmeStatus::kWaiting, "the DME refused every value");
                pause(10000);
                return false;
            }
            const uint64_t end = now_ms();
            const uint64_t period = end - last_cycle;
            last_cycle = end;
            if (period > 0) {
                const float hz = 1000.0f / static_cast<float>(period);
                rate = rate == 0 ? hz : rate * 0.9f + hz * 0.1f;
                update([&](DmeStatus *s) { s->rate_hz = rate; });
            }
            const uint64_t spent = end - start;
            if (spent < kMinCycleMs && !pause(static_cast<int>(kMinCycleMs - spent))) {
                break;
            }
        }
        return true;
    }

    // Whether item i is the first live, unbatched item reading its identifier
    // (of those in the defined identifier: a fast one, when there is one).
    bool first_of(int i) const {
        if (items_[i].block >= 0) {
            for (int j = 0; j < item_count_; ++j) {
                const Item &a = items_[j];
                if (!a.dead && a.block >= 0 && (a.fast > items_[i].fast || (a.fast == items_[i].fast && j < i))) {
                    return false;
                }
            }
            return true;
        }
        for (int j = 0; j < i; ++j) {
            const Item &a = items_[j];
            if (!a.dead && !a.batched && a.block < 0 && a.ecu == items_[i].ecu && a.did == items_[i].did) {
                return false;
            }
        }
        return true;
    }

    bool all_dead() const {
        for (int i = 0; i < item_count_; ++i) {
            if (!items_[i].dead) {
                return false;
            }
        }
        return true;
    }

    Store *store_;
    nbt::app::Diag *diag_;
    pthread_mutex_t *mutex_;
    pthread_cond_t *wake_;
    bool *stop_, *enabled_, *debug_;
    uint32_t *generation_;
    DmeStatus *status_;
    HsfzLink link_;
    bool manager_;
    bool no_route_; // the manager's last answer: no route
    DmeStatus::Path path_; // how the manager's last answer travelled
    bool mode01_;         // standard values through OBD mode 01, not 22 F4xx
    bool mode01_refused_; // the manager does not pass mode 01 on (bridge < 1.12)
    bool multi_pid_;      // the DME answers several PIDs in one mode 01 request
    char no_mode01_[48];  // why mode 01 gives nothing
    char manager_error_[64];
    int tester_index_;
    DefinitionSet defs_;
    bool def_channel_[kChannelCount];
    bool standard_channel_[kChannelCount]; // a standard value gave it
    bool outlet_sensor_;                   // dde_outlet_sensor()
    uint8_t supported_[32];
    char bitmaps_[7 * 12];  // the support bitmaps as read, for the log
    ObdOwners owners_;      // which standard value gives each channel
    Item items_[kMaxItems];
    int item_count_;
    int block_count_, block_bytes_; // the values in kBlockDid, its record's length
    int block_tries_;               // its definitions in a row without a read
    bool block_full_;               // it takes no value more
    struct Batch {
        int count, bytes;  // values, record bytes
        bool defined;      // the DME has it: read every cycle
        int failures;      // definitions or reads that failed in a row
        uint64_t retry_ms; // not defined again before
    };
    Batch batches_[kDmeMaxBatches];
    int batch_total_;
    size_t batch_limit_; // the request length the batches were planned for (0: any)
    bool diesel_; // the index's or the fuel type's word
    float rpm_, baro_, reference_torque_;
    unsigned slow_next_;
    uint64_t slow_turn_ms_; // when the slow values' last turn ended; 0: none yet
    uint32_t slow_hold_ms_; // how long a slow value stays current: two turns and a second
    uint32_t hold_ms_;      // the value being stored
};

void Dme::run() {
    // The session is large (definitions, items): keep it off the stack.
    DmeSession *session = new DmeSession(store_, &diag_, &mutex_, &wake_, &stop_, &enabled_, &debug_,
                             &defs_generation_, &status_);
    while (!session->stopping()) {
        if (!session->wanted()) {
            session->state(DmeStatus::kOff);
            store_->drop(kDme);
            session->pause(1000);
            continue;
        }
        DefinitionSet *defs = new DefinitionSet;
        pthread_mutex_lock(&mutex_);
        *defs = defs_;
        session->generation_seen_ = defs_generation_;
        pthread_mutex_unlock(&mutex_);
        session->run(gateway_, extra_, diag_port_, *defs);
        delete defs;
    }
    session->state(DmeStatus::kOff);
    delete session;
}

} // namespace gauges
