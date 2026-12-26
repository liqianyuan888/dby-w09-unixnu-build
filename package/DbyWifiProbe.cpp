/* Board-level WiFi entry, stage F2-a: the smallest skeleton that can be reached from the boot thread
 * and report one read-only fact about the boot it was reached in.  It parses dby-wifi=N, latches once,
 * and prints the PCIe0 census's stage/rc mirror beside the two ABI sizes the module is compiled
 * against - the pair that decides whether a later stage may hand it a platform table at all.
 *
 * It maps nothing, writes nothing, and calls into no module code.  nw_abi.h is included for its two
 * structs only, so this object's undefined symbols are exactly the two weak PCIe mirrors below; the
 * build records that as a property, not as a claim (scripts/build-dby-wifi-probe.py verify_archive). */
#include <pexpert/pexpert.h>
#include <libkern/libkern.h>
#include <stddef.h>
#include <stdint.h>
#include "nw_abi.h"

extern "C" {

/* The board half in package/DbyWifiStack.cpp: one call starts its thread. */
void dby_wifi_stack_start(void);

/* The PCIe0 census's own mirrors (package/DbyPcie.cpp:129,131).  Weak for the same reason the call
 * site in package/BootProgress.c is: this archive is force-loaded and must also link into a kernel
 * built without libDbyPcie.a, so the reader tests the address before it reads the value. */
extern volatile uint32_t native_dbypcie_stage __attribute__((weak_import));
extern volatile int32_t native_dbypcie_rc __attribute__((weak_import));

}

/* The ABI, measured in the translation unit that will hand it over.  A module built against a
 * different layout reads a callback slot that the board filled with something else, and the failure
 * looks like a dead chip rather than a mismatch - so it is refused at build time here.  The expected
 * numbers are counted from drivers/Ath12kWifi/include/nw_abi.h on arm64 (17 pointers; fw_get is the
 * twelfth member; nw_board is void*, size_t, uint16*2, int, four pointers = 56 bytes, cfg_read at 24). */
static_assert(sizeof(struct lx_platform) == 17 * sizeof(void *),
              "lx_platform is not 17 pointers: the module would misread the platform table");
static_assert(offsetof(struct lx_platform, fw_get) == 11 * sizeof(void *),
              "lx_platform fw_get is not slot 11: the module would call a different callback");
static_assert(sizeof(struct nw_board) == 56,
              "nw_board is not 56 bytes: a pointer, a size_t, two uint16, an int and four pointers");
static_assert(offsetof(struct nw_board, cfg_read) == 24,
              "nw_board cfg_read is not at offset 24: the module would read irq_base as a function");

extern "C" void dby_wifi_probe(void)
{
	uint32_t level = 0;
	/* PE_parse_boot_argn's integer branch cannot tell a present zero from a missing argument
	 * (package/DbyPcie.cpp:1477 records the same limit), so absent and 0 are both "not armed". */
	if (!PE_parse_boot_argn("dby-wifi", &level, sizeof level) || level == 0) return;
	static bool gRan;
	if (gRan) return;
	gRan = true;

	/* Read the address first: with no libDbyPcie.a in the image there is no storage behind either
	 * mirror, and a kernel without the archive is a supported build, not an error. */
	const uint32_t stage = &native_dbypcie_stage ? native_dbypcie_stage : 0u;
	const int32_t rc = &native_dbypcie_rc ? native_dbypcie_rc : 0;
	kprintf("[dby-wifi] run=#1 arg=%u pcie_stage=%u pcie_rc=%d\n",
	    (unsigned)level, (unsigned)stage, (int)rc);
	kprintf("[dby-wifi] abi lx_platform=%u nw_board=%u\n",
	    (unsigned)sizeof(struct lx_platform), (unsigned)sizeof(struct nw_board));
	/* N >= 2 hands the board to the module: the stack thread maps BAR0, cuts the arena and calls
	 * nw_wifi_start.  The request is printed here so a boot that dies before the thread's own line
	 * still shows the decision that was made. */
	if (level >= 2) {
		kprintf("[dby-wifi] stack requested\n");
		dby_wifi_stack_start();
	}
}
