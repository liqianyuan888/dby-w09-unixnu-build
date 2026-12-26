/* SPDX-License-Identifier: MIT */
/* A650/XNU17 compatibility for the upstream Adreno740 refactor: BootLog still reads the older
 * native_adreno_* counters and the new pool view asks for a pager-close hook this kernel lacks.
 * The counters report zero and the hook is absent, so every optional path in BootLog stays off. */
#include <stdint.h>
#include <IOKit/IOMemoryDescriptor.h>
extern "C" {
volatile uint32_t native_adreno_submit_drain[5];
volatile uint32_t native_adreno_lock_wait[4];
volatile uint64_t native_adreno_submit_phase[7];
volatile uint32_t native_adreno_call_hold[20];
volatile uint32_t native_adreno_call_hold_max[20];
volatile uint32_t native_adreno_wait_try[4];
volatile uint32_t native_adreno_wait_dropped;
volatile uint32_t native_adreno_wait_hops;
volatile uint32_t native_adreno_tgt[8];
volatile uint32_t native_adreno_wait_last;
volatile uint32_t native_adreno_handoff_stats[4][3];
volatile uint32_t native_adreno_ib_chain[2 + 4 * 3 + 4 * 3];
const char *native_adreno_metal_report_line(uint32_t) { return nullptr; }
uint32_t native_adreno_metal_marks_dump(uint32_t *, uint32_t) { return 0; }
kern_return_t iokit_physical_descriptor_close_notify(IOMemoryDescriptor *, void (*)(void *), void *)
{
    return kIOReturnUnsupported;
}
}
