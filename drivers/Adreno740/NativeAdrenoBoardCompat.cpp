/* SPDX-License-Identifier: MIT */
/* Board compatibility surface for the pipa Adreno 650 driver line.
 *
 * The dby_w09 kernel still carries objects built against the earlier
 * Adreno740 line: package/BootLog.c and package/BootProgress.c weak-read the
 * telemetry counters, package/DbyTouch/DbyTouch.cpp reads
 * native_adreno_recover_trace strongly, and the loadable GPU addon was built
 * against the ABI that had SetPriority(17)/Note(18) and the
 * OwnedCoherent/MemoryPressure flags (see NativeAdrenoABI.h and
 * NativeAdrenoUserClient.cpp, which accept them).
 *
 * Pipa's driver keeps the same names for the counters it does maintain
 * (native_adreno_submit_phase, native_adreno_cache_stats,
 * native_adreno_fence_wait, native_adreno_unstick, ...); those stay defined in
 * the TU that owns them. This file defines only what that line no longer has,
 * so no symbol appears twice. Nothing here runs unless a reader asks for it:
 * the arrays stay zero and the functions are the smallest honest answer
 * (false/null/zero), never a fabricated success.
 */
#include <stdint.h>
#include <IOKit/IOReturn.h>
#include "NativeAdrenoGpuContext.h"
#include "NativeAdrenoSubmit.h"

extern "C" {
/* native_adreno_pool_stats and native_adreno_pool_wc are NOT defined here:
 * NativeAdrenoMemory.cpp already declares them as tentative definitions in
 * its extern "C" block (the link sees one S record), and a second definition
 * in this force-loaded archive would be a duplicate symbol. BootLog/GpuProbe
 * read them from there. */

/* BootLog's CP rows (weak) and DbyTouch's FRMGPU row (strong). The pipa
 * driver has no CP image/restart/recovery trace, so these are empty. */

/* The Adreno740 line's submit/wait instrumentation, read by BootLog's [gpu
 * call]/[gpu wait]/[gpu tgt]/[gpu ibchain] rows. Pipa's Submit keeps the
 * counters it still has (native_adreno_submit_phase, fence_wait, unstick);
 * the rest are defined here as zero so every optional row stays off rather
 * than the link failing on the boot log's weak imports (which clang emits as
 * strong undefineds on this target). */
volatile uint32_t native_adreno_submit_drain[5];
volatile uint32_t native_adreno_lock_wait[4];
volatile uint32_t native_adreno_call_hold[20];
volatile uint32_t native_adreno_call_hold_max[20];
volatile uint32_t native_adreno_wait_try[4];
volatile uint32_t native_adreno_wait_dropped;
volatile uint32_t native_adreno_wait_hops;
volatile uint32_t native_adreno_tgt[8];
volatile uint32_t native_adreno_wait_last;
volatile uint32_t native_adreno_handoff_stats[4][3];
volatile uint32_t native_adreno_ib_chain[2 + 4 * 3 + 4 * 3];
const char *native_adreno_metal_report_line(uint32_t)
{
    return nullptr;
}
uint32_t native_adreno_metal_marks_dump(uint32_t *, uint32_t)
{
    return 0;
}

/* The old probe's GPU register snapshots, read by BootLog's [gpu hwcg],
 * [gpu latch], [gpu uche] and [gpu gx] rows. The pipa probe publishes its own
 * native_gpu_rows instead; these stay zero, and the latch poll pointer being
 * null keeps BootLog from sampling the blocks it does not own. */


}

/* Alioth-line telemetry the Pipa GpuProbe still reads. */
extern "C" { volatile uint32_t dby_adreno_new_clients; volatile uint32_t native_adreno_readonly_imports_owned; volatile uint32_t native_adreno_smmu_coherent_walk; }
volatile uint32_t native_adreno_pool_mib;
volatile uint32_t native_adreno_written_imports_owned;
