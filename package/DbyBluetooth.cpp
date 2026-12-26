// SPDX-License-Identifier: BSD-2-Clause-Patent
/* DBY-W09 QCA6391 Bluetooth Step 1: QUPv3_0 SE6 UART (0x998000) + QcaBluetooth (btqca.c + GENI DMA).
 *
 * Board facts (vendor DTBO / dmesg, package/DbyBtBoard.h):
 *   - QUPv3_0 SE6 UART @ 0x00998000, wrapper @ 0x009c0000, SMMU stream 0x5a3
 *   - North TLMM (0x0F900000): GPIO16 CTS (no-pull), GPIO17 RFR (pull-down),
 *     GPIO18 TX (pull-up), GPIO19 RX (no-pull), function 1 (qup6); BT_EN = GPIO21 (ACTIVE_HIGH)
 *   - GCC (0x00100000): SE6 RCG 0x17730 (96 MHz = GPLL0 even 300 MHz * 8/25 -> 16x oversampling on QUP 2.5
 *     gives 115200 div=52 and 3 Mbaud div=2), branch halt 0x1772c, wrap0 vote 0x52008 bits 16|6|7|8|9
 *   - Shared QCA6390 rails are already voted by dby-pcie=10 before this worker runs (+22 s delay).
 *   - Vendor firmware embedded in DbyBtFwImages.h: htbtfw20.tlv (207,492 B) + dby_fem_htnv20.bin (5,839 B).
 */
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <libkern/c++/OSData.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <sys/errno.h>
#include <sys/random.h>
#include <stdarg.h>
#include <stdint.h>
#include <string.h>
#include "qbt.h"
#include "qbt_geni.h"
#include "qbt_transport.h"
extern "C" {
#include "qbt_internal.h"
vm_offset_t kvtophys(vm_offset_t va);
}
#include "DbyBtFwImages.h"

namespace {
constexpr uint64_t kGcc = 0x00100000ULL, kGccBytes = 0x000a0000ULL;
constexpr uint64_t kSe6 = 0x00998000ULL, kQup0 = 0x009c0000ULL;
constexpr uint64_t kTlmmNorth = 0x0f900000ULL, kTlmmBytes = 0x000b4000ULL;
constexpr uint64_t kSmmu = 0x15000000ULL, kSmmuBytes = 0x00100000ULL;
constexpr uint16_t kStream = 0x5a3u;
constexpr unsigned kGpioCts = 16u, kGpioRfr = 17u, kGpioTx = 18u, kGpioRx = 19u, kGpioBtEn = 21u;
constexpr uint32_t kRcg = 0x17730u, kBranch = 0x1772cu, kVote = 0x52008u;
constexpr uint32_t kVoteBits = (1u << 16) | (1u << 6) | (1u << 7) | (1u << 8) | (1u << 9);
constexpr uint32_t kSourceHz = 96000000u;
constexpr uint32_t kOut = 1u << 9, kDrive16 = 7u << 6;

struct Window {
    IOMemoryMap *map;
    volatile uint32_t *va;
};

struct State {
    Window gcc, se, qup, north, smmu;
    IOBufferMemoryDescriptor *dma;
    uint8_t *bytes;
    uint64_t pa[3];
    struct qbt_geni geni;
    struct qbt *core;
    uint32_t qupVer;
    uint8_t address[6];
    bool powered;
    bool serving;
    bool service;
    volatile uint32_t powerRequest;
};

State gBt;
volatile uint32_t gStarted;
uint32_t gShift, gPages;

void barrier() { __asm__ volatile("dsb sy" ::: "memory"); }

void logf(const char *fmt, ...) {
    char line[224];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof line, fmt, ap);
    va_end(ap);
    kprintf("[dby-bt] %s\n", line);
}

bool mapWindow(Window &w, uint64_t base, uint64_t size) {
    if (w.va) return true;
    IODeviceMemory *m = IODeviceMemory::withRange(base, size);
    w.map = m ? m->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (m) m->release();
    w.va = w.map ? reinterpret_cast<volatile uint32_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}

uint64_t nowNs(void *) {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns;
}

uint32_t grd(uint32_t off) { return gBt.gcc.va[off / 4]; }
void gwr(uint32_t off, uint32_t v) { gBt.gcc.va[off / 4] = v; barrier(); }
uint32_t qrd(uint32_t off) { return gBt.qup.va[off / 4]; }
uint32_t urd(void *, uint32_t reg) { return gBt.se.va[reg / 4]; }
void uwr(void *, uint32_t reg, uint32_t v) { gBt.se.va[reg / 4] = v; barrier(); }
uint32_t sr(uint64_t off) { return gBt.smmu.va[off / 4]; }
void sw(uint64_t off, uint32_t v) { gBt.smmu.va[off / 4] = v; barrier(); }
uint64_t cb(uint32_t i) { return (uint64_t(gPages) + i) << gShift; }

void setNorthPin(unsigned gpio, uint32_t cfg, int out = -1) {
    if (!gBt.north.va) return;
    volatile uint32_t *r = gBt.north.va + (gpio * 0x1000u) / 4u;
    if (out >= 0) r[1] = out ? 2u : 0u;
    r[0] = cfg;
    barrier();
}

void setUartPins(bool funcMode) {
    const uint32_t fn = funcMode ? (1u << 2) : 0u;
    /* DBY-W09 vendor DT biases: CTS no-pull(0), RFR pull-down(1), TX pull-up(3), RX no-pull(0). */
    setNorthPin(kGpioCts, fn | 0u);
    setNorthPin(kGpioRfr, fn | 1u);
    setNorthPin(kGpioTx,  fn | 3u);
    setNorthPin(kGpioRx,  fn | 0u);
}

void dmaBarrier(void *) { barrier(); }

void dmaSync(void *, const struct qbt_dma_buffer *buffer, size_t bytes, bool device, bool tx) {
    if (bytes && (device || !tx)) {
        uint64_t ctr = 0;
        __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
        const size_t line = 4u << ((ctr >> 16) & 15u);
        uintptr_t at = reinterpret_cast<uintptr_t>(buffer->bytes) & ~(line - 1u);
        const uintptr_t end = reinterpret_cast<uintptr_t>(buffer->bytes) + bytes;
        for (; at < end; at += line) {
            if (tx) __asm__ volatile("dc cvac, %0" :: "r"(at) : "memory");
            else if (device) __asm__ volatile("dc civac, %0" :: "r"(at) : "memory");
            else __asm__ volatile("dc ivac, %0" :: "r"(at) : "memory");
        }
    }
    barrier();
}

void irqMask(void *, bool) {}
void wakeWorker(void *) {}
// Only the existing QBT worker accesses this state. A host-supplied
// random address always takes precedence over the per-boot fallback.
bool uartDrained(void *);
static bool randomPending;
static uint8_t randomStatic[6];
static void setupRandomAfterReset() {
    auto *q = gBt.core;
    if (!randomPending || !gBt.service || !q->service || q->info.state != 2 ||
        q->tx_frame.type || q->tx_length || q->command_length || q->waiting ||
        q->forward_length || q->header_need || q->body || !uartDrained(nullptr)) return;
    randomPending = false;
    if (!randomStatic[5]) {
        for (unsigned i = 0; i < 4; ++i) {
            read_random(randomStatic, sizeof(randomStatic));
            randomStatic[5] |= 0xc0;
            bool allZero = (randomStatic[5] == 0xc0);
            bool allOne = (randomStatic[5] == 0xff);
            for (unsigned j = 0; j < 5; ++j) {
                allZero &= randomStatic[j] == 0;
                allOne &= randomStatic[j] == 0xff;
            }
            if (!allZero && !allOne && memcmp(randomStatic, gBt.address, 6)) break;
            randomStatic[5] = 0;
        }
        if (!randomStatic[5]) {
            logf("[R136 RANDOM] generation failed");
            return;
        }
    }
    uint8_t reply[258] = {};
    size_t n = sizeof(reply);
    const int rc = qbt_command(q, 0x2005u, randomStatic, sizeof(randomStatic), 0, reply, &n);
    logf("[R136 RANDOM] rc=%d status=%x len=%u", rc,
         !rc && n == 1 ? unsigned(reply[0]) : 0x100u, unsigned(n));
}
struct CreateObserver {
    uint8_t type, head[4], fields[25];
    unsigned used, need, remaining, printed;
    bool selected, stopped;

    void reset() {
        type = 0;
        stopped = false;
    }
    unsigned word(unsigned at) const {
        return unsigned(fields[at]) | (unsigned(fields[at+1]) << 8);
    }
    void feed(const uint8_t *p, size_t n) {
        while (n && !stopped && printed < 24) {
            if (!type) {
                type = *p++;
                --n;
                if (type != 1 && type != 2 && type != 3 && type != 5) {
                    stopped = true;
                    return;
                }
                used = 0;
                need = type == 1 || type == 3 ? 3 : 4;
                remaining = 0;
                selected = false;
            } else if (used < need) {
                const auto byte = *p++;
                --n;
                if (type == 1 || used >= 2) head[used] = byte;
                if (++used != need) continue;
                remaining = head[2];
                if (need == 4) remaining |= unsigned(head[3]) << 8;
                if (type == 5) remaining &= 0x3fff;
                selected = type == 1 && head[0] == 0x0d && head[1] == 0x20;
                if (selected && remaining != 25) {
                    logf("[R134 CREATE] unexpected_len=%u", remaining);
                    ++printed;
                    selected = false;
                }
                if (!remaining) type = 0;
            } else {
                const unsigned take = n < remaining ? unsigned(n) : remaining;
                if (selected) {
                    for (unsigned i = 0; i < take; ++i) {
                        const unsigned at = 25 - remaining + i;
                        if (at < 6 || at >= 12) fields[at] = p[i];
                    }
                }
                p += take;
                n -= take;
                remaining -= take;
                if (remaining) continue;
                if (selected) {
                    ++printed;
                    logf("[R134 CREATE] scan=%u win=%u filter=%u peerType=%u ownType=%u min=%u max=%u lat=%u timeout=%u ceMin=%u ceMax=%u",
                         word(0), word(2), unsigned(fields[4]), unsigned(fields[5]), unsigned(fields[12]),
                         word(13), word(15), word(17), word(19), word(21), word(23));
                }
                type = 0;
            }
        }
    }
};
static CreateObserver createObserver;
// Observe only accepted H4 fragments. Do not store ACL handles, values or keys.
struct ProfileTrace {
    unsigned type, used, need, left, offset, cid, op, plen, pb;
    unsigned logs, notifications, acl, att, smp;
    bool stopped;
    void reset() { type = 0; stopped = false; }
    void report(unsigned rx, unsigned err) {
        if (logs >= 120) return;
        ++logs;
        logf("[R137 PROFILE] rx=%u cid=%u op=%x err=%x", rx, cid, op, err);
    }
    void feed(unsigned rx, const uint8_t *p, size_t n) {
        while (n && !stopped) {
            if (!type) {
                type = *p++; --n;
                if (!type || type > 5 || (rx ? type == 1 : type == 4)) {
                    stopped = true;
                    return;
                }
                used = left = offset = cid = op = plen = pb = 0;
                need = type == 4 ? 2u : (type == 1 || type == 3 ? 3u : 4u);
            } else if (used < need) {
                const unsigned b = *p++; --n;
                if (type == 2 && used == 1) pb = (b >> 4) & 3;
                if (need == 4 && used == 2) left = b;
                if (++used != need) continue;
                if (need == 4) left |= (type == 5 ? b & 63 : b) << 8;
                else left = b;
                if (type == 2) ++acl;
                if (!left) type = 0;
            } else {
                const unsigned take = n < left ? unsigned(n) : left;
                if (type == 2 && (pb == 0 || pb == 2)) {
                    for (unsigned i = 0; i < take && offset+i < 9; ++i) {
                        const unsigned at = offset+i;
                        if (!at) plen = p[i];
                        else if (at == 1) plen |= unsigned(p[i]) << 8;
                        else if (at == 2) cid = p[i];
                        else if (at == 3) cid |= unsigned(p[i]) << 8;
                        else if (at == 4 && plen && (cid == 4 || cid == 6)) {
                            op = p[i];
                            if (cid == 4) {
                                ++att;
                                if (op == 0x1b || op == 0x1d || op == 0x23) ++notifications;
                                else if (op != 1 && att <= 32) report(rx, 0);
                            } else {
                                ++smp;
                                if (op != 5) report(rx, 0);
                            }
                        } else if (cid == 6 && op == 5 && at == 5 && plen == 2) report(rx, p[i]);
                        else if (cid == 4 && op == 1 && at == 8 && plen == 5) report(rx, p[i]);
                    }
                }
                offset += take; left -= take; p += take; n -= take;
                if (!left) type = 0;
            }
        }
    }
};
static ProfileTrace profileTx, profileRx;
static unsigned securityLogs;
static void securityTrace(unsigned event, const uint8_t *v, unsigned len) {
    if (securityLogs >= 96) return;
    if (event == 0x17 || event == 0x18 || event == 0x31 || event == 0x32 ||
        event == 0x33 || event == 0x34 || event == 0x36 || event == 6 ||
        ((event == 8 || event == 0x59) && len >= 4)) {
        ++securityLogs;
        unsigned enc = (event == 8 || event == 0x59) ? unsigned(v[3]) : 0x100u;
        unsigned status = (event == 6 || event == 0x36 || enc != 0x100u) ? unsigned(v[0]) : 0x100u;
        logf("[R137 SECURITY] event=%x status=%x enc=%x", event, status, enc);
    }
}
// The qbt worker queues a complete H4 event in forward. Inspect only its
// first accepted fragment, never an ACL, address, key or passcode.
static unsigned scanLegacy, scanExtended, inquiryRows, eventLogs;
static void observeEvent(const uint8_t *p, size_t n) {
    if (n < 3 || p[0] != 4 || n != size_t(p[2]) + 3) return;
    const unsigned event = p[1];
    const uint8_t *v = p + 3;
    const unsigned len = p[2];
    if (!len) return;
    securityTrace(event, v, len);
    unsigned op = 0, sub = 0, status = 0, reason = 0;
    switch (event) {
    case 0x02: case 0x22: case 0x2f:
        inquiryRows += v[0];
        return;
    case 0x3e:
        if (len < 2) return;
        sub = v[0];
        if (sub == 2) { scanLegacy += v[1]; return; }
        if (sub == 0x0d) { scanExtended += v[1]; return; }
        if (sub != 1 && sub != 0x0a && sub != 3 && sub != 0x29) return;
        status = v[1];
        break;
    case 0x0e: case 0x0f:
        if (len < 4) return;
        op = event == 0x0e ? unsigned(v[1]) | (unsigned(v[2]) << 8)
                           : unsigned(v[2]) | (unsigned(v[3]) << 8);
        status = event == 0x0e ? v[3] : v[0];
        if (event == 0x0e && !status && op == 0x0c03 && v[0]) randomPending = true;
        if (op == 0x2005) randomPending = false;
        switch (op) {
        case 0x0401: case 0x0402: case 0x0405: case 0x0406: case 0x0411:
        case 0x040b: case 0x040c: case 0x0413: case 0x042b: case 0x042c: case 0x042d:
        case 0x0c03: case 0x2005: case 0x2010: case 0x2011: case 0x2012:
        case 0x2027: case 0x2028: case 0x2029: case 0x202d:
        case 0x200b: case 0x200c: case 0x200d: case 0x200e: case 0x2019:
        case 0x2041: case 0x2042: case 0x2043: break;
        default: return;
        }
        break;
    case 0x05:
        if (len < 4) return;
        reason = v[3];
        status = v[0];
        break;
    case 0x01: case 0x03: case 0x06: case 0x08: case 0x10: case 0x30:
    case 0x36: case 0x59:
        status = v[0];
        break;
    default: return;
    }
    if (eventLogs < 256) {
        ++eventLogs;
        logf("[R135 HCI] seq=%u event=%x sub=%x op=%x status=%x reason=%x",
             eventLogs, event, sub, op, status, reason);
    }
}
size_t rxBytes(void *, const uint8_t *bytes, size_t n) { return qbt_receive(gBt.core, bytes, n); }

void *qAlloc(void *, size_t n) { return IOMallocData(n); }
void qFree(void *, void *p, size_t n) { IOFreeData(p, n); }
size_t writeUart(void *, const uint8_t *p, size_t n) { return qbt_geni_write(&gBt.geni, p, n); }
bool uartDrained(void *) { return qbt_geni_drained(&gBt.geni); }
int uartFlow(void *, bool enabled) { qbt_geni_set_flow(&gBt.geni, enabled); return 0; }
int clockVote(void *, bool enabled) { return enabled ? 0 : -ENOTSUP; }
size_t hostRx(void *, const uint8_t *bytes, size_t n) {
    if (!gBt.serving) return n;
    const auto consumed = qbt_transport_receive(bytes, uint32_t(n));
    if (consumed && consumed <= n) profileRx.feed(1, bytes, consumed);
    if (consumed && gBt.core->type == 4 && !gBt.core->forward_offset) observeEvent(bytes, n);
    return consumed;
}
void qbtLog(void *, int level, const char *line) { if (level <= 6) logf("qbt: %s", line); }

void pump(void *) {
    if (qbt_geni_service(&gBt.geni)) (void)qbt_geni_service(&gBt.geni);
    if (gBt.geni.state == QBT_GENI_FAILED) qbt_fail(gBt.core, gBt.geni.error);
}

void waitUntil(void *, uint64_t deadline) {
    const uint64_t t = nowNs(nullptr);
    if (deadline <= t) return;
    uint64_t ns = deadline - t;
    if (ns > 1000000ULL) ns = 1000000ULL;
    if (ns >= 1000000ULL) IOSleep(1);
    else IODelay(uint32_t(ns / 1000ULL) + 1u);
}

unsigned oversampling() { return gBt.qupVer >= 0x20050000u ? 16u : 32u; }

int quiesce() {
    const uint64_t end = nowNs(nullptr) + 40000000ULL;
    for (;;) {
        int e = qbt_geni_quiesce(&gBt.geni);
        if (!e) return 0;
        if (e != -EINPROGRESS && e != -EBUSY) return e;
        pump(nullptr);
        if (gBt.geni.state == QBT_GENI_STOPPED) return 0;
        if (nowNs(nullptr) >= end) return -ETIMEDOUT;
        IODelay(50);
    }
}

int setRate(void *, uint32_t baud) {
    int e = quiesce();
    if (e) { logf("rate %u: quiesce=%d", baud, e); return e; }
    e = qbt_geni_set_rate(&gBt.geni, baud, kSourceHz, oversampling());
    if (!e) e = qbt_geni_resume(&gBt.geni);
    logf("rate %u -> %d", baud, e);
    return e;
}

bool strEndsWith(const char *s, const char *suffix) {
    const size_t sl = strlen(s), tl = strlen(suffix);
    return sl >= tl && memcmp(s + sl - tl, suffix, tl) == 0;
}

int fwGet(void *, const char *name, const uint8_t **data, size_t *size) {
    *data = nullptr;
    *size = 0;
    if (!name) return -ENOENT;
    if (strEndsWith(name, "htbtfw20.tlv")) {
        *data = kDbyBtRampatch;
        *size = sizeof(kDbyBtRampatch);
        logf("fw %s -> embedded rampatch %u bytes", name, (unsigned)sizeof(kDbyBtRampatch));
        return 0;
    }
    if (strEndsWith(name, "htnv20.bin")) {
        *data = kDbyBtNvm;
        *size = sizeof(kDbyBtNvm);
        logf("fw %s -> embedded dby_fem_htnv20.bin %u bytes", name, (unsigned)sizeof(kDbyBtNvm));
        return 0;
    }
    logf("fw %s -> ENOENT", name);
    return -ENOENT;
}

void fwPut(void *, const uint8_t *, size_t) {}

void deriveAddress() {
    IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
    OSData *id = chosen ? OSDynamicCast(OSData, chosen->getProperty("unique-chip-id")) : nullptr;
    uint64_t h = 0xcbf29ce484222325ULL;
    static const char dom[] = "unixnu-bluetooth";
    for (unsigned i = 0; i < sizeof(dom) - 1u; ++i) h = (h ^ uint8_t(dom[i])) * 0x100000001b3ULL;
    if (id) {
        const uint8_t *s = static_cast<const uint8_t *>(id->getBytesNoCopy());
        for (unsigned i = 0; i < id->getLength(); ++i) h = (h ^ s[i]) * 0x100000001b3ULL;
    }
    if (chosen) chosen->release();
    for (unsigned i = 0; i < 6; ++i) gBt.address[i] = uint8_t(h >> (i * 8u));
    gBt.address[0] = uint8_t((gBt.address[0] & 0xfeu) | 0x02u);
}

void publishBtNode() {
    deriveAddress();
    if (IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane)) {
        if (!chosen->getProperty("mac-address-bluetooth0"))
            chosen->setProperty("mac-address-bluetooth0", gBt.address, 6);
        chosen->release();
    }
    IORegistryEntry *node = IORegistryEntry::fromPath("/arm-io/bluetooth", gIODTPlane);
    if (node) {
        if (!node->getProperty("local-mac-address"))
            node->setProperty("local-mac-address", gBt.address, 6);
        uint32_t encoding = 1u, speed = 3000000u;
        if (!node->getProperty("transport-encoding"))
            node->setProperty("transport-encoding", &encoding, sizeof(encoding));
        if (!node->getProperty("transport-speed"))
            node->setProperty("transport-speed", &speed, sizeof(speed));
        node->release();
    }
    logf("publishBtNode: %02x:%02x:%02x:%02x:%02x:%02x /arm-io/bluetooth=%s",
         gBt.address[0], gBt.address[1], gBt.address[2],
         gBt.address[3], gBt.address[4], gBt.address[5], node ? "found" : "missing");
}

int routeStream() {
    const uint32_t cr0 = sr(0), id0 = sr(0x20), id1 = sr(0x24);
    if (cr0 & (1u << 3)) return -2;
    const uint32_t streams = id0 & 0xffu, banks = id1 & 0xffu, ns2 = (id1 >> 16) & 0xffu;
    gShift = (id1 >> 31) ? 16u : 12u;
    gPages = 2u << ((id1 >> 28) & 7u);
    if (!streams || streams > 128u || !banks || banks > 128u || cb(banks) > kSmmuBytes) return -3;
    bool used[128] = {};
    uint32_t freeSmr = 0xffffu, bank = 0xffffu;
    for (uint32_t i = 0; i < streams; ++i) {
        const uint32_t smr = sr(0x800u + 4u * i), s2cr = sr(0xc00u + 4u * i);
        if (!(smr & (1u << 31))) {
            if (freeSmr == 0xffffu) freeSmr = i;
            continue;
        }
        const uint32_t id = smr & 0x7fffu, mask = (smr >> 16) & 0x7fffu;
        const bool translate = ((s2cr >> 16) & 3u) == 0u && (s2cr & 0xffu) < banks;
        if (translate) used[s2cr & 0xffu] = true;
        if (((kStream ^ id) & ~mask & 0x7fffu) == 0u) {
            const uint32_t b = s2cr & 0xffu;
            if (translate && sr((1ULL << gShift) + 4ULL * b) == 0x10000u && !(sr(cb(b)) & 1u))
                return int(1u | (i << 8) | (b << 16));
            return -4;
        }
    }
    if (freeSmr == 0xffffu) return -5;
    for (uint32_t i = ns2; i < banks && bank == 0xffffu; ++i) {
        if (i == 73u) continue; /* never touch bank 73 */
        if (!used[i] && !(sr(cb(i)) & 1u) && !(sr(cb(i) + 0x58u) & 0xc00001feu)) bank = i;
    }
    if (bank == 0xffffu) return -6;
    for (uint32_t i = 0; i < streams; ++i) {
        if ((sr(0x800u + 4u * i) & (1u << 31)) && ((sr(0xc00u + 4u * i) >> 16) & 3u) == 0u &&
            (sr(0xc00u + 4u * i) & 0xffu) == bank) return -10;
    }
    if ((sr(0x800u + 4u * freeSmr) & (1u << 31)) || (sr(cb(bank)) & 1u)) return -11;
    sw(cb(bank), 0u);
    sw((1ULL << gShift) + 0x800ULL + 4ULL * bank, 1u);
    sw((1ULL << gShift) + 4ULL * bank, 0x10000u);
    if (sr(cb(bank)) != 0u || sr((1ULL << gShift) + 4ULL * bank) != 0x10000u) return -7;
    sw(0xc00u + 4u * freeSmr, bank);
    if ((sr(0xc00u + 4u * freeSmr) & 0x300ffu) != bank) return -8;
    sw(0x800u + 4u * freeSmr, 0x80000000u | kStream);
    if (sr(0x800u + 4u * freeSmr) != (0x80000000u | kStream)) return -9;
    return int(3u | (freeSmr << 8) | (bank << 16));
}

bool branchOn() {
    static const uint32_t halts[5] = {kBranch, 0x17004u, 0x17008u, 0x23000u, 0x23008u};
    gwr(kVote, grd(kVote) | kVoteBits);
    for (unsigned i = 0; i < 1000u; ++i) {
        uint32_t off = 0;
        for (unsigned h = 0; h < 5u; ++h) {
            const uint32_t v = grd(halts[h]);
            if ((v & (1u << 31)) && !(v & 2u)) off |= 1u << h;
        }
        if (!off) {
            logf("branches on: se6=%x m_ahb=%x s_ahb=%x core=%x core2x=%x",
                 grd(halts[0]), grd(halts[1]), grd(halts[2]), grd(halts[3]), grd(halts[4]));
            return true;
        }
        IODelay(1);
    }
    logf("branches timeout: se6=%x m_ahb=%x s_ahb=%x core=%x core2x=%x",
         grd(halts[0]), grd(halts[1]), grd(halts[2]), grd(halts[3]), grd(halts[4]));
    return false;
}

int sourceClock() {
    gwr(kRcg + 8u, (grd(kRcg + 8u) & ~0xffffu) | 8u);
    gwr(kRcg + 0xcu, (grd(kRcg + 0xcu) & ~0xffffu) | (~uint32_t(25u - 8u) & 0xffffu));
    gwr(kRcg + 0x10u, (grd(kRcg + 0x10u) & ~0xffffu) | (~uint32_t(25u) & 0xffffu));
    gwr(kRcg + 4u, (grd(kRcg + 4u) & ~0x371fu) | (6u << 8) | (2u << 12) | 1u);
    gwr(kRcg, grd(kRcg) | 1u);
    unsigned i = 0;
    for (; i < 1000u && (grd(kRcg) & 1u); ++i) IODelay(1);
    return i == 1000u ? -ETIMEDOUT : 0;
}

int stopEngine() {
    uwr(nullptr, 0xe1cu, 0u);
    if ((urd(nullptr, 0x40u) & 0x1001u) || (urd(nullptr, 0xe40u) & 3u)) {
        uwr(nullptr, 0x604u, 2u);
        uwr(nullptr, 0x634u, 2u);
        unsigned i = 0;
        for (; i < 1000u && (urd(nullptr, 0x40u) & 0x1001u); ++i) IODelay(1);
        if (i == 1000u) return -ETIMEDOUT;
        uwr(nullptr, 0xc58u, 1u);
        uwr(nullptr, 0xd58u, 1u);
        for (i = 0; i < 1000u && (urd(nullptr, 0xe40u) & 3u); ++i) IODelay(1);
        if (i == 1000u) return -ETIMEDOUT;
    }
    uwr(nullptr, 0x618u, UINT32_MAX);
    uwr(nullptr, 0x648u, UINT32_MAX);
    uwr(nullptr, 0xc44u, UINT32_MAX);
    uwr(nullptr, 0xd44u, UINT32_MAX);
    gBt.geni.state = QBT_GENI_OFF;
    gBt.geni.rx_busy = false;
    gBt.geni.tx_busy = false;
    return 0;
}

int dmaBuffers() {
    gBt.dma = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task, kIODirectionInOut | kIOMemoryPhysicallyContiguous, 3u * 4096u, 0x000000fffffff000ULL);
    if (!gBt.dma) return -ENOMEM;
    if (gBt.dma->prepare() != kIOReturnSuccess) { gBt.dma->release(); gBt.dma = nullptr; return -ENOMEM; }
    gBt.bytes = static_cast<uint8_t *>(gBt.dma->getBytesNoCopy());
    if (!gBt.bytes) return -ENOMEM;
    memset(gBt.bytes, 0, 3u * 4096u);
    for (unsigned i = 0; i < 3u; ++i) {
        gBt.pa[i] = kvtophys(reinterpret_cast<vm_offset_t>(gBt.bytes + i * 4096u));
        if (!gBt.pa[i] || (gBt.pa[i] & 0xfffu)) return -EIO;
    }
    logf("dma pa=%llx %llx %llx", gBt.pa[0], gBt.pa[1], gBt.pa[2]);
    return 0;
}

int prepareEngine() {
    struct qbt_dma_buffer tx = {gBt.bytes, gBt.pa[0], QBT_GENI_TX_SIZE};
    struct qbt_dma_buffer rx[QBT_GENI_RX_COUNT];
    for (unsigned i = 0; i < QBT_GENI_RX_COUNT; ++i) {
        rx[i] = {gBt.bytes + 4096u + i * QBT_GENI_RX_SIZE,
                 gBt.pa[1u + i / 2u] + (i & 1u) * QBT_GENI_RX_SIZE,
                 QBT_GENI_RX_SIZE};
    }
    struct qbt_geni_ops ops = {nullptr, urd, uwr, dmaBarrier, dmaSync, nowNs, irqMask, wakeWorker, rxBytes};
    int e = qbt_geni_prepare(&gBt.geni, &ops, &tx, rx);
    if (e) return e;
    e = qbt_geni_set_rate(&gBt.geni, 115200u, kSourceHz, oversampling());
    logf("uart prepared 115200 os=%u qup=%x rc=%d", oversampling(), gBt.qupVer, e);
    return e;
}

void hexReply(const char *what, int e, const uint8_t *r, size_t n) {
    char hex[64] = {};
    size_t at = 0;
    for (size_t i = 0; i < n && i < 16u && at + 4u < sizeof(hex); ++i)
        at += static_cast<size_t>(snprintf(hex + at, sizeof(hex) - at, "%02x ", r[i]));
    logf("%s: rc=%d len=%zu [%s]", what, e, n, hex);
}

int hciIdentify(const char *when) {
    uint8_t r[258];
    size_t n = sizeof(r);
    int e = qbt_command(gBt.core, 0x0c03u, nullptr, 0, 0, r, &n);
    char label[40];
    snprintf(label, sizeof(label), "%s HCI_Reset", when);
    hexReply(label, e, r, e ? 0 : n);
    n = sizeof(r);
    e = qbt_command(gBt.core, 0x1001u, nullptr, 0, 0, r, &n);
    snprintf(label, sizeof(label), "%s Read_Local_Version", when);
    hexReply(label, e, r, e ? 0 : n);
    if (!e && n >= 9u && r[0] == 0u) {
        logf("%s: HCI=%u rev=%04x LMP=%u sub=%04x mfg=%04x", when,
             r[1], unsigned(r[2] | (r[3] << 8)), r[4],
             unsigned(r[7] | (r[8] << 8)), unsigned(r[5] | (r[6] << 8)));
        return 0;
    }
    return e ? e : -EIO;
}

void powerOff() {
    if (gBt.core && gBt.geni.state == QBT_GENI_RUN) { (void)qbt_shutdown(gBt.core); (void)quiesce(); }
    if (gBt.se.va) (void)stopEngine();
    setNorthPin(kGpioBtEn, kDrive16 | kOut, 0);
    setUartPins(false);
    gBt.powered = false;
}

void btWorker(void *, wait_result_t) {
    /* Wait for dby-pcie=10 & dby-wifi=6 to finish voting shared rails and claiming SMMU bank 73. */
    IOSleep(22000);
    logf("step1 start: QUP0 SE6 0x998000 BT_EN=GPIO21");
    if (!mapWindow(gBt.gcc, kGcc, kGccBytes) || !mapWindow(gBt.se, kSe6, 0x4000u) ||
        !mapWindow(gBt.qup, kQup0, 0x2000u) || !mapWindow(gBt.north, kTlmmNorth, kTlmmBytes) ||
        !mapWindow(gBt.smmu, kSmmu, kSmmuBytes)) {
        logf("mapWindow failed");
        return;
    }
    deriveAddress();
    logf("bdaddr %02x:%02x:%02x:%02x:%02x:%02x",
         gBt.address[0], gBt.address[1], gBt.address[2],
         gBt.address[3], gBt.address[4], gBt.address[5]);

    int e = dmaBuffers();
    if (e) { logf("dmaBuffers failed rc=%d", e); return; }
    e = routeStream();
    logf("smmu sid=0x5a3 route=0x%x (rc=%d)", unsigned(e), e);
    if (e < 0) return;

    struct qbt_platform plat = {
        nullptr, qAlloc, qFree, nowNs, writeUart, uartDrained, setRate, uartFlow,
        clockVote, pump, waitUntil, hostRx, fwGet, fwPut, qbtLog
    };
    gBt.core = qbt_create(&plat);
    if (!gBt.core) { logf("qbt_create failed"); return; }

    /* Hold BT_EN low 100 ms while clocks and GENI UART are initialized. */
    setNorthPin(kGpioBtEn, kDrive16 | kOut, 0);
    setUartPins(false);
    IOSleep(100);

    e = sourceClock();
    if (e) { logf("sourceClock failed rc=%d", e); return; }
    if (!branchOn()) { logf("branchOn failed"); return; }
    const uint32_t fwRev = urd(nullptr, 0x68u);
    gBt.qupVer = qrd(4u);
    const unsigned proto = (fwRev >> 8) & 0xffu;
    logf("se6 fw_rev=%08x proto=%u qup_ver=%08x", fwRev, proto, gBt.qupVer);
    if (proto != 2u) { logf("unexpected SE6 proto=%u (expected 2=UART)", proto); return; }

    e = stopEngine();
    if (e) { logf("stopEngine failed rc=%d", e); return; }
    e = prepareEngine();
    if (e) { logf("prepareEngine failed rc=%d", e); return; }

    /* Release BT_EN high, wait 110 ms, mux UART pins, start GENI engine. */
    setNorthPin(kGpioBtEn, kDrive16 | kOut, 1);
    gBt.powered = true;
    IOSleep(110);
    setUartPins(true);
    e = qbt_geni_start(&gBt.geni);
    if (e) { logf("qbt_geni_start failed rc=%d", e); powerOff(); return; }
    for (unsigned i = 0; i < 50u; ++i) { pump(nullptr); IOSleep(1); }
    logf("BT_EN high, pre-cmd rx=%llu", gBt.geni.stats.rx_bytes);

    (void)hciIdentify("rom");

    logf("starting qbt_boot QCA6390 3000000 baud");
    e = qbt_boot(gBt.core, 3000000u, gBt.address);
    struct qbt_info info;
    struct qbt_stats st;
    qbt_get_info(gBt.core, &info);
    qbt_get_stats(gBt.core, &st);
    logf("qbt_boot rc=%d state=%u product=%x soc=%x rom=%x patch=%x fw='%s' baud=%u tx=%llu rx=%llu tlv=%llu/%llu",
         e, info.state, info.product, info.soc, info.rom, info.patch, info.firmware, info.baud,
         st.tx_bytes, st.rx_bytes, st.tlv_sent, st.tlv_acks);
    if (!e) {
        (void)hciIdentify("patched");
        logf("STEP1 PASS: QCA6391 firmware booted at %u baud!", info.baud);
        struct qbt_transport_ops tops = {
            nullptr,
            [](void *) {},
            [](void *, bool enabled) -> int {
                uint32_t expected = 0;
                return __atomic_compare_exchange_n(&gBt.powerRequest, &expected, enabled ? 1u : 2u,
                    false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE) ? 0 : EBUSY;
            }
        };
        int te = qbt_transport_init(&tops);
        if (te) {
            logf("uart.sk init failed rc=%d", te);
            return;
        }
        gBt.serving = true;
        qbt_transport_power_result(true, 0, info.firmware[0] ? info.firmware : "htbtfw20.tlv",
                                   info.baud ? info.baud : 3000000u);
        logf("UART.SK ready: com.apple.uart.sk.bluetooth serving at %u baud", info.baud ? info.baud : 3000000u);
        uint64_t lastBytes = 0, lastActive = nowNs(nullptr);
        uint64_t nextLog = lastActive + 10000000000ULL;
        unsigned busy = 0;
        for (;;) {
            const uint32_t cmd = __atomic_exchange_n(&gBt.powerRequest, 0u, __ATOMIC_ACQ_REL);
            if (cmd == 1u) {
                qbt_transport_power_result(gBt.powered, gBt.powered ? 0 : EIO, "htbtfw20.tlv", 3000000u);
                logf("uart.sk power-on req -> powered=%u", gBt.powered ? 1u : 0u);
            } else if (cmd == 2u) {
                logf("uart.sk power-off req (kept powered for Step 2a)");
                qbt_transport_power_result(false, 0, "htbtfw20.tlv", 3000000u);
            }
            if (gBt.powered) {
                pump(nullptr);
                const bool active = qbt_transport_active();
                if (active != gBt.service) {
                    qbt_set_service(gBt.core, active);
                    gBt.service = active;
                    createObserver.reset();
                    profileTx.reset(); profileRx.reset();
                    randomPending = false;
                    logf("uart.sk %s (act=%u,%u,%u,%u)", active ? "connected" : "closed",
                         (unsigned)qbt_transport_activity[0], (unsigned)qbt_transport_activity[1],
                         (unsigned)qbt_transport_activity[2], (unsigned)qbt_transport_activity[3]);
                }
                setupRandomAfterReset();
                uint8_t tx[2048];
                size_t room = qbt_transmit_capacity(gBt.core);
                if (room > sizeof(tx)) room = sizeof(tx);
                if (room) {
                    const uint32_t n = qbt_transport_tx_take(tx, uint32_t(room));
                    if (n && qbt_transmit(gBt.core, tx, n)) logf("uart.sk tx %u dropped", n);
                    else if (n) { createObserver.feed(tx, n); profileTx.feed(0, tx, n); }
                }
                qbt_step(gBt.core);
            }
            const uint64_t t = nowNs(nullptr);
            if (gBt.powered) {
                struct qbt_stats s;
                qbt_get_stats(gBt.core, &s);
                const uint64_t bytes = s.tx_bytes + s.rx_bytes;
                if (bytes != lastBytes) { lastBytes = bytes; lastActive = t; }
                if (t >= nextLog) {
                    nextLog = t + 10000000000ULL;
                    logf("[R133 SCAN] le=%u ext=%u classic=%u logged=%u malformed=%llu backpressure=%llu hwerr=%llu", scanLegacy, scanExtended, inquiryRows, eventLogs, s.malformed, s.backpressure, s.hardware_errors);
                    logf("[R137 COUNTS] acl=%u,%u att=%u,%u smp=%u,%u notify=%u stopped=%u,%u", profileTx.acl, profileRx.acl, profileTx.att, profileRx.att, profileTx.smp, profileRx.smp, profileRx.notifications, unsigned(profileTx.stopped), unsigned(profileRx.stopped));
                    if (qbt_transport_activity[0] || qbt_transport_activity[1] ||
                        qbt_transport_activity[2] || qbt_transport_activity[3]) {
                        logf("uart.sk hb act=%u,%u,%u,%u host=%llu dlv=%llu",
                             (unsigned)qbt_transport_activity[0], (unsigned)qbt_transport_activity[1],
                             (unsigned)qbt_transport_activity[2], (unsigned)qbt_transport_activity[3],
                             s.host_bytes, s.delivered_bytes);
                    }
                }
            }
            const bool traffic = gBt.powered && gBt.service && (t - lastActive < 100000000ULL);
            if (traffic && qbt_deadline(gBt.core) <= t && ++busy < 8u) continue;
            busy = 0;
            IOSleep(!gBt.powered || !gBt.service ? 50 : traffic ? 1 : 8);
        }
    } else {
        logf("STEP1 FAIL: rc=%d line_err=%llu dma_err=%llu", e,
             gBt.geni.stats.line_errors, gBt.geni.stats.dma_errors);
        powerOff();
    }
}
}  // namespace

extern "C" void dby_bt_probe(void) {
    if (__atomic_exchange_n(&gStarted, 1u, __ATOMIC_ACQ_REL) != 0u) return;
    publishBtNode();
    thread_t th = nullptr;
    if (kernel_thread_start(btWorker, nullptr, &th) == KERN_SUCCESS) {
        thread_deallocate(th);
        logf("worker spawned (delay 22s)");
    } else {
        logf("worker spawn failed");
    }
}
