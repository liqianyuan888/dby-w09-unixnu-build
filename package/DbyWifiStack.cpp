/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* dby_w09: the board half of the Wi-Fi stack - the platform table, the DMA arena and the worker.
 *
 * The module (Linux ath11k on the Ath12kWifi mainline runtime) reaches this board only through
 * two const tables declared in the module's include/nw_abi.h, and it is started with one call.
 * This file is that board: it asks package/DbyPcie.cpp's accessors for the BAR0 window, the
 * configuration window, the 32 MiB arena and the MSI sink the stage ladder already built, runs a
 * first-fit allocator inside that arena, translates arena pointers to the addresses the endpoint
 * uses (the stream is identity-mapped through the firmware's S2-bypass bank, so bus == physical),
 * and serves the module's firmware requests out of the modem partition.
 *
 * Why this exists instead of the hand-written BHI ladder: the ladder's M6c offers the image and
 * then reads the endpoint's answer itself, which is the part ath11k's MHI already implements.  The
 * probe's dby-wifi argument selects the owner: package/DbyPcie.cpp's dby_pcie_probe() skips M6c
 * when it is at least 2, and dby_wifi_probe() starts this thread instead.
 *
 * Every failure prints one "[dby-wifi] stack ..." line and ends the thread; nothing here panics,
 * and nothing runs unless the probe's argument asked for it.
 */
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <libkern/c++/OSData.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <libkern/c++/OSMetaClass.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include "nw_abi.h"
#include "DbyWifiBdf.h"
#include "nw_control.h"
#include "nw_control_endpoint.h"

/* The board accessors package/DbyPcie.cpp defines next to the ladder that owns the state. */
extern "C" {
void native_wifi_net_static_init(void) __asm__("__GLOBAL__sub_I_DbyWifiNet.cpp");
void dby_wifi_net_start_auto(void);
void dby_supplicant_start(void);
int dby_supplicant_on_rx(uint64_t session, const void *bytes, size_t len);
void dby_supplicant_poll(void);
extern kmod_info_t g_kernel_kmod_info;
int dby_pcie_bar_map(void **va, uint64_t *len);
int dby_pcie_cfg_read(int off, int size, uint32_t *v);
int dby_pcie_cfg_write(int off, int size, uint32_t v);
int dby_pcie_arena(uint64_t *pa, void **va, uint32_t *bytes);
int dby_pcie_smmu(uint32_t *sid, unsigned *slot, unsigned *bank, uint32_t *s2cr);
int dby_pcie_msi_target(uint32_t *lo, uint32_t *hi, uint32_t *data);
void dby_pcie_msi_close(void);
int dby_pcie_fw_get(const char *name, const uint8_t **data, size_t *size);
/* The boot loader's own account of a failed handoff (package/DbyPcie.cpp): read-only. */
void dby_pbl_dump(void);
/* [iova] the real buffer behind an IOVA-shaped BHI_IMGADDR (package/DbyPcie.cpp dby_bhi_iova_setup):
 * 1 with the physical address when an inbound window was programmed for it, 0 when the registers
 * carry the physical address itself. */
int dby_bhi_iova_image(uint64_t *pa, uint32_t *size);
}

/* The two knobs package/DbyAth11k.c exposes to the board: the ath11k debug mask and the quirk bits
 * its generated MHI/PCI code tests.  Both are read once, in stackThread, before nw_wifi_start. */
extern "C" {
extern volatile unsigned int nw_wifi_dby_dbg;
extern volatile int nw_wifi_dby_quirks;
extern void (*volatile nw_wifi_pre_bhi)(uint32_t off, uint32_t v);
}

/* The module ABI this file fills: the calls into it and the two globals the counters live in. */
extern "C" {
int nw_wifi_start(const struct lx_platform *p, const struct nw_board *b);
int nw_wifi_step(void);
void nw_wifi_stop(void);
void nw_wifi_poll(void);
void nw_wifi_irq_mode(int delivered);
void nw_wifi_irq_pending(uint32_t vectors);
unsigned nw_wifi_wait_ms(unsigned maximum);
extern struct nw_wifi_stats nw_wifi_stats;
}

namespace {

/* The top of the arena belongs to the firmware copies (package/DbyPcie.cpp's fwLoad keeps them
 * there for the whole boot) and the last page is the MSI scratch, so the heap the module uses is
 * everything below that reserve. */
/* Must equal package/DbyPcie.cpp's kFwReserveBytes: that is where fwLoad copies the files.  8 MiB
 * covers amss20.bin (4.35 MB) plus a board file of up to ~2 MiB, which a QMI board id can select. */
constexpr uint32_t kFwReserve = 8u << 20;
constexpr uint32_t kScratchPage = 0x1000;
constexpr uint32_t kAlign = 16;
constexpr uint32_t kBlockHeader = 16;

/* ---- [fixedbuf] the BHI image buffer at a fixed offset inside the arena --------------------------
 *
 * Round TEST 2026-12-07 (fixedbuf-1207-1900).  One variable: where the first BHI stage's buffer sits.
 * The vendor boot loader reports its own firmware buffer at "pa: 0x00000000a1000000" - the IOVA pool's
 * first byte 0xa0000000 plus 16 MiB, a 16 MB alignment point - and no address this project has offered
 * so far (0xa012d000, 0xa2000000, 0x80000000, the physical 0xe6xxxxxx) was that place.  The IOVA is
 * already inside the stage-1 window package/DbyPcie.cpp builds (0xa0000000..0xa1ffffff), so nothing
 * there moves: only the buffer's offset inside the arena does, from "whatever the allocator picked" to
 * 0x1000000.  The buffer is the same 512 KiB sbl_size prefix boot.c has always offered.
 *
 * The region is carved out of the heap instead of allocated from it: heapInit() splits the first-fit
 * list around [kFixedImgOff, kFixedImgOff + kFixedImgBytes), so no heapAllocAligned() can hand out a
 * byte of it (the allocator only ever returns blocks whose free flag is set) and heapCoalesceLocked()
 * cannot merge across it (it stops at the first non-free block).  The carve's own block header sits 16
 * bytes BELOW the region rather than at its start, so the firmware bytes the endpoint reads never
 * overwrite the free list.  0x1080000 is far below gHeapLimit (32 MiB arena - 8 MiB firmware reserve -
 * one scratch page), so neither the reserve at the top of the arena nor the floor of the heap moves. */
constexpr uint32_t kFixedImgOff = 0x1000000u;   /* 16 MiB into the arena: the vendor's first firmware buffer */
constexpr uint32_t kFixedImgBytes = 0x80000u;   /* 512 KiB: the sbl_size prefix boot.c offers */

uint8_t *gArenaVa;
uint64_t gArenaPa;
uint32_t gArenaBytes;
uint32_t gHeapLimit;
uint8_t *gArenaUcVa;      /* gArenaPa..gHeapLimit through kIOMapInhibitCache: what the endpoint reads */
IOMemoryMap *gArenaUcMap; /* held for the life of the boot; the hook writes through gArenaUcVa */
IOMemoryDescriptor *gArenaWcMd; /* physical descriptor for Normal-NC (Write-Combine) arena view */
IOMemoryMap *gArenaWcMap;       /* held for the life of the boot */
bool gArenaWc;                  /* true when gArenaVa is Normal-NC (no CPU cache, no civac needed) */
IOLock *gArenaLock;
uint32_t gArenaPeak;
uint32_t gArenaFailures;
bool gFixedImgReady;      /* [fixedbuf] the 512 KiB at kFixedImgOff is carved out of the heap */

void *gBar;
uint64_t gBarLen;
uint32_t gMsiCapOff;

bool gStarted;
volatile int gStackRc = -999;

/* ---- cache maintenance: the CPU writes through the cached mapping, the endpoint reads DRAM --- */
void civacRange(uint8_t *p, uint32_t n)
{
	uintptr_t line = reinterpret_cast<uintptr_t>(p) & ~uintptr_t(63);
	const uintptr_t end = (reinterpret_cast<uintptr_t>(p) + n + 63) & ~uintptr_t(63);
	for (; line < end; line += 64) __asm__ volatile("dc civac, %0" :: "r"(line) : "memory");
	__asm__ volatile("dsb sy" ::: "memory");
}

/* ---- [lowaddr] the BHI image buffer, asked for at a low physical address -------------------------
 *
 * Round TEST 2026-12-07 (lowaddr-1207-1410).  One variable: the address the boot interface is handed.
 * Every offer this project has made so far carried an address at or above 2.5 GB (0xe6xxxxxx physical,
 * 0xa012d000 and 0xa2000000 as IOVAs), and the endpoint answered none of them.  If the boot loader's
 * usable window is narrow, an address outside it is refused before any read happens, which is exactly
 * the shape of the failure.  So the image buffer itself is allocated low and handed to boot.c's
 * mhi_alloc_bhi_buffer() through nw_bhi_low_img_buf() below: 512 KiB, page aligned, physically
 * contiguous, from kernel_task's DRAM, bounded by a physical mask.  Nothing else moves - the register
 * order, the size, the wait, the civac and the read-back comparison keep the code they had.
 *
 * The mask is the inclusive upper bound in the shape inTaskWithPhysicalMask() takes it (every bit the
 * address may use).  0x3FFFFFFF is the < 1 GB rung this round asked for; a device whose DRAM base sits
 * above 1 GB makes that request unsatisfiable rather than slow, so tighter-to-wider rungs follow
 * (1, 2, 2.125, 2.25, 2.5, 3, 4 GB) and the row says which one answered.  That keeps the finding in
 * the boot log instead of in a guess: the pa= that is printed is the address the endpoint gets.
 *
 * A buffer the kernel places outside the limit it was asked for is released and never passed on, so a
 * mask this kernel ignores cannot masquerade as a low allocation.
 *
 * Failure is not fatal.  With no rung satisfied the globals stay zero, nw_bhi_low_img_buf() answers
 * null, and mhi_alloc_bhi_buffer() falls back to dma_alloc_coherent() inside the arena - the exact
 * allocation and address of every previous round.  The descriptor, when it exists, is held for the
 * life of the boot: boot.c asks for the buffer again on a retry and must get the same bytes. */
constexpr uint32_t kLowImgBytes = 0x80000u;   /* 512 KiB: the sbl_size prefix boot.c offers */
/* The rungs, tightest first.  DRAM on this model starts at 0x80000000 (device-patched/dts/
 * dby_w09.dts memory@80000000), so 0x3FFFFFFF and 0x7FFFFFFF cannot be satisfied and their
 * failure rows are themselves the reading that the base is where the device tree says.  The
 * address the allocator picks with the 4 GB rung alone is NOT low - the 32 MiB arena, asked
 * for with exactly that mask, came back at 0xe6xxxxxx - so the rungs between 2 GB and the
 * first satisfiable bound are what actually force the buffer down.  The last rung is the one
 * the arena uses, so one of these always answers. */
const uint64_t kLowImgLimits[7] = {0x3FFFFFFFull, 0x7FFFFFFFull, 0x87FFFFFFull, 0x8FFFFFFFull,
                                   0x9FFFFFFFull, 0xBFFFFFFFull, 0xFFFFFFFFull};
constexpr unsigned kLowImgRungs = 7;
IOBufferMemoryDescriptor *gLowImg;            /* held for the life of the boot */
uint64_t gLowImgPa;
uint32_t gLowImgBytes;
uint8_t *gLowImgVa;

void lowImgInit()
{
	if (gLowImgVa) return;
	for (unsigned i = 0; i < kLowImgRungs; i++) {
		const uint64_t limit = kLowImgLimits[i] + 1ull;
		IOBufferMemoryDescriptor *b = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
			(IOOptionBits)kIODirectionInOut | (IOOptionBits)kIOMemoryPhysicallyContiguous, kLowImgBytes,
			kLowImgLimits[i]);
		if (!b) {
			kprintf("[lowaddr] rung limit=%llx alloc=0\n", limit);
			continue;
		}
		if (b->prepare() != kIOReturnSuccess) {
			kprintf("[lowaddr] rung limit=%llx prepare failed\n", limit);
			b->release();
			continue;
		}
		const uint64_t pa = b->getPhysicalSegment(0, nullptr, kIOMemoryMapperNone);
		const uint32_t bytes = static_cast<uint32_t>(b->getLength());
		uint8_t *va = static_cast<uint8_t *>(b->getBytesNoCopy());
		if (!va || !pa || (pa & 0xFFFull) || bytes < kLowImgBytes || pa + bytes > limit) {
			kprintf("[lowaddr] rung limit=%llx rejected pa=%llx bytes=%x va=%p\n", limit, pa, bytes, va);
			b->release();
			continue;
		}
		gLowImg = b;
		gLowImgPa = pa;
		gLowImgBytes = bytes;
		gLowImgVa = va;
		memset(va, 0, bytes);
		kprintf("[lowaddr] buf pa=%llx size=%x (limit %llx)\n", gLowImgPa, gLowImgBytes, limit);
		return;
	}
	kprintf("[lowaddr] failed size=%x (no rung 3fffffff..ffffffff answered; fallback: the arena)\n",
	    kLowImgBytes);
}

/* The endpoint reads DRAM, so a store through the cached arena mapping only reaches it after cache
 * maintenance.  This is the same alias imageCheck() reads: a second, cache-inhibited mapping of the
 * arena's physical range, through which a store lands in DRAM instead of in a cache line.  It is
 * mapped once in boardInit(): preBhiHook() runs with the MHI pm_lock held, where mapping (which may
 * allocate and sleep) is not allowed. */
/* Map the entire physically contiguous DMA arena as Normal Non-Cacheable (Write-Combine) after
 * cleaning/invalidating the original cached mapping once. Matches T970WifiStack.cpp: prevents
 * periodic dc civac from writing back dirty CPU cache lines over QCA6390's DMA writes to MHI
 * event rings / QRTR RX buffers (the root cause of QMI -110 timeouts on Gen1 and Gen2). */
bool arenaWcInit()
{
	if (!gArenaVa || !gArenaPa || !gArenaBytes) return false;
	uint8_t *const cached = gArenaVa;
	civacRange(cached, gArenaBytes);
	IOAddressRange range = {gArenaPa, gArenaBytes};
	gArenaWcMd = IOMemoryDescriptor::withAddressRanges(&range, 1,
	    kIODirectionInOut | kIOMemoryTypePhysical64, TASK_NULL);
	if (!gArenaWcMd) return false;
	gArenaWcMap = gArenaWcMd->map(kIOMapAnywhere | kIOMapWriteCombineCache);
	if (!gArenaWcMap) {
		gArenaWcMd->release();
		gArenaWcMd = nullptr;
		return false;
	}
	uint8_t *const wcVa = reinterpret_cast<uint8_t *>(gArenaWcMap->getVirtualAddress());
	if (!wcVa || wcVa == cached) {
		gArenaWcMap->release();
		gArenaWcMap = nullptr;
		gArenaWcMd->release();
		gArenaWcMd = nullptr;
		return false;
	}
	gArenaVa = wcVa;
	gArenaWc = true;
	kprintf("[dby-wifi] stack wc arena pa=%llx bytes=%u wc=%p (cached=%p)\n",
	    gArenaPa, gArenaBytes, wcVa, cached);
	return true;
}

bool arenaAliasInit()
{
	IODeviceMemory *memory = IODeviceMemory::withRange(gArenaPa, gHeapLimit);
	if (!memory) return false;
	gArenaUcMap = memory->map(kIOMapAnywhere | kIOMapInhibitCache);
	memory->release();
	if (!gArenaUcMap) return false;
	gArenaUcVa = reinterpret_cast<uint8_t *>(gArenaUcMap->getVirtualAddress());
	return gArenaUcVa != nullptr;
}

/* ---- the arena allocator: first fit inside the 32 MiB descriptor stage M5 allocated ----------
 *
 * A header carries a magic so a free of a pointer that is not ours (or a second free of one that
 * has already been merged into its neighbour) is refused instead of corrupting the list: the module
 * hands back pointers it was given, and the cost of one wrong free is the whole arena. */
constexpr uint32_t kBlockMagic = 0x57694642u;   /* WiFB */
/* [fixedbuf] The carve is a block the allocator must never touch, and its header is intact
 * (the firmware bytes start 16 bytes further on), so it carries a magic of its own: a free of a
 * pointer at kFixedImgOff is then refused as "not one of ours" rather than turning the region
 * back into anonymous free space. */
constexpr uint32_t kPinnedMagic = 0x46697850u;   /* FixP */
struct Block {
	uint32_t magic;  /* kBlockMagic on every header this allocator owns */
	uint32_t size;   /* payload bytes, header excluded */
	uint32_t free;
	uint32_t pad;    /* keeps the payload 16-byte aligned */
};
static_assert(sizeof(Block) == kBlockHeader, "the block header and the alignment constant disagree");

uint32_t gArenaBadFree;

Block *firstBlock() {return reinterpret_cast<Block *>(gArenaVa);}

bool heapInit()
{
	if (!gArenaVa || gArenaBytes <= 2 * (kFwReserve + kScratchPage)) return false;
	gHeapLimit = gArenaBytes - kFwReserve - kScratchPage;
	Block *b = firstBlock();
	b->magic = kBlockMagic;
	b->size = gHeapLimit - kBlockHeader;
	b->free = 1;
	/* [fixedbuf] Take the fixed 512 KiB out of the list before anything can allocate from it.  The
	 * carve's header sits at kFixedImgOff - kBlockHeader, so its payload starts exactly at
	 * kFixedImgOff; the block stays marked used for the life of the boot, which is what keeps the
	 * allocator out of the region and the coalescer from walking over it.  The block below the carve
	 * is shortened and the one above it is created, both in the first-fit list's own shape
	 * (next = off + kBlockHeader + size), so the walk lands on the same bytes it did before. */
	const uint32_t end = kFixedImgOff + kFixedImgBytes;
	if (kFixedImgOff >= 2 * kBlockHeader && end + kBlockHeader <= gHeapLimit) {
		const uint32_t at = kFixedImgOff - kBlockHeader;
		Block *hole = reinterpret_cast<Block *>(gArenaVa + at);
		Block *rest = reinterpret_cast<Block *>(gArenaVa + end);
		hole->magic = kPinnedMagic;
		hole->size = kFixedImgBytes;
		hole->free = 0;
		hole->pad = 0;
		rest->magic = kBlockMagic;
		rest->size = gHeapLimit - end - kBlockHeader;
		rest->free = 1;
		rest->pad = 0;
		b->size = at - kBlockHeader;
		memset(gArenaVa + kFixedImgOff, 0, kFixedImgBytes);
		gFixedImgReady = true;
		kprintf("[fixedbuf] reserved off=%x bytes=%x pa=%llx heap=%x limit=%x\n", kFixedImgOff,
		    kFixedImgBytes, gArenaPa + kFixedImgOff, gArenaBytes, gHeapLimit);
	} else {
		kprintf("[fixedbuf] unavailable off=%x bytes=%x heap_limit=%x (heap too small to carve it)\n",
		    kFixedImgOff, kFixedImgBytes, gHeapLimit);
	}
	gArenaLock = IOLockAlloc();
	return gArenaLock != nullptr;
}

/* Called with gArenaLock held (heapFree is the only caller). */
void heapCoalesceLocked()
{
	uint32_t off = 0;
	while (off + kBlockHeader <= gHeapLimit) {
		Block *b = reinterpret_cast<Block *>(gArenaVa + off);
		const uint32_t next = off + kBlockHeader + b->size;
		if (next + kBlockHeader > gHeapLimit) break;
		Block *n = reinterpret_cast<Block *>(gArenaVa + next);
		if (b->free && n->free && n->magic == kBlockMagic) {
			b->size += kBlockHeader + n->size;
			continue;
		}
		break;
	}
}

/* The alignment applies to the physical address the endpoint sees, not to the cached pointer:
 * pDmaAlloc reports gArenaPa + (p - gArenaVa), and the arena base itself is only page aligned.  Aligning
 * the pointer would therefore leave the bus address's low bits equal to the arena base's low bits, so
 * the pad below is computed from gArenaPa. */
void *heapAllocAligned(size_t size, size_t align)
{
	if (!gArenaLock || !size || size > gHeapLimit) return nullptr;
	if (align < kAlign) align = kAlign;
	const uint32_t need = static_cast<uint32_t>((size + kAlign - 1) & ~size_t(kAlign - 1));
	IOLockLock(gArenaLock);
	uint32_t off = 0;
	void *result = nullptr;
	while (off + kBlockHeader <= gHeapLimit) {
		Block *b = reinterpret_cast<Block *>(gArenaVa + off);
		const uint32_t next = off + kBlockHeader + b->size;
		if (b->free) {
			const uintptr_t payloadPa = static_cast<uintptr_t>(gArenaPa + off + kBlockHeader);
			const uint32_t rem = static_cast<uint32_t>(payloadPa & (align - 1));
			uint32_t pad = rem ? static_cast<uint32_t>(align - rem) : 0u;
			if (pad && pad < kBlockHeader + kAlign) pad += static_cast<uint32_t>(align);
			if (b->size >= pad + need) {
				if (pad) {
					b->size = pad - kBlockHeader;
					off += pad;
					b = reinterpret_cast<Block *>(gArenaVa + off);
					b->magic = kBlockMagic;
					b->size = (next - off) - kBlockHeader;
					b->free = 1;
				}
				if (b->size >= need + kBlockHeader + kAlign) {
					Block *rest = reinterpret_cast<Block *>(gArenaVa + off + kBlockHeader + need);
					rest->magic = kBlockMagic;
					rest->size = b->size - need - kBlockHeader;
					rest->free = 1;
					b->size = need;
				}
				b->free = 0;
				result = gArenaVa + off + kBlockHeader;
				const uint32_t used = off + kBlockHeader + b->size;
				if (used > gArenaPeak) gArenaPeak = used;
				break;
			}
		}
		if (next <= off) break;
		off = next;
	}
	if (!result) ++gArenaFailures;
	if (result) memset(result, 0, need);
	IOLockUnlock(gArenaLock);
	return result;
}

void heapFree(void *p)
{
	if (!p || !gArenaLock) return;
	const uintptr_t at = reinterpret_cast<uintptr_t>(p);
	const uintptr_t base = reinterpret_cast<uintptr_t>(gArenaVa);
	if (at < base + kBlockHeader || at >= base + gHeapLimit || ((at - base) & (kAlign - 1))) {
		++gArenaBadFree;
		return;
	}
	IOLockLock(gArenaLock);
	Block *b = reinterpret_cast<Block *>(at - kBlockHeader);
	if (b->magic != kBlockMagic || b->free) {
		/* not a block header this allocator owns, or already free: refusing is what keeps the
		 * list intact, and the counter makes the refusal visible in the stack row. */
		++gArenaBadFree;
		IOLockUnlock(gArenaLock);
		return;
	}
	b->free = 1;
	heapCoalesceLocked();
	IOLockUnlock(gArenaLock);
}

/* ---- lx_platform ---------------------------------------------------------------- */
uint64_t pNowNs()
{
	uint64_t ns = 0;
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns;
}
uint64_t pBootNs()
{
	uint64_t ns = 0;
	absolutetime_to_nanoseconds(mach_continuous_time(), &ns);
	return ns;
}
uint64_t pNowMs() {return pNowNs() / 1000000ull;}
void pSleepMs(unsigned int ms) {if (ms) IOSleep(ms);}
void pBusyUs(unsigned int us) {if (us) IODelay(us);}
void cleanArenaBlocks(uint32_t maxSize)
{
	if (gArenaWc) {
		__asm__ volatile("dsb sy" ::: "memory");
		return;
	}
	if (!gArenaVa || !gArenaLock || !gHeapLimit) return;
	uint32_t bytes = 0;
	IOLockLock(gArenaLock);
	uint32_t off = 0;
	while (off + kBlockHeader <= gHeapLimit) {
		Block *b = reinterpret_cast<Block *>(gArenaVa + off);
		if ((b->magic != kBlockMagic && b->magic != kPinnedMagic) ||
		    b->size > gHeapLimit - off - kBlockHeader) {
			break;
		}
		if (!b->free && b->magic == kBlockMagic && b->size <= maxSize) {
			civacRange(gArenaVa + off + kBlockHeader, b->size);
			bytes += b->size;
		}
		off += kBlockHeader + b->size;
	}
	IOLockUnlock(gArenaLock);
	static bool loggedSmall;
	if (maxSize == 0xFFFFFFFFu) {
		kprintf("[dby-wifi] bhie-maint all bytes=%u\n", bytes);
	} else if (!loggedSmall && bytes) {
		loggedSmall = true;
		kprintf("[dby-wifi] mhi-maint first small bytes=%u\n", bytes);
	}
}
void pPoll()
{
	cleanArenaBlocks(0x10000u);
	nw_wifi_irq_mode(0);   /* no SPI is attached on this board: the dispatcher polls */
	nw_wifi_poll();
}
void pLog(int level, const char *line) {kprintf("[wifi] %d %s\n", level, line ? line : "");}
volatile uint32_t gWakeFlag = 0;
int cSend(void *, uint64_t session, const void *bytes, size_t len)
{
	return dby_supplicant_on_rx(session, bytes, len);
}
void cWake(void *)
{
	__atomic_store_n(&gWakeFlag, 1u, __ATOMIC_RELEASE);
}
void netStart()
{
	void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
	if (!handle) {
		kprintf("[dby-wifi] netStart: OSMetaClass::preModLoad returned null\n");
		return;
	}
	native_wifi_net_static_init();
	const OSReturn r = OSMetaClass::postModLoad(handle);
	if (r) {
		kprintf("[dby-wifi] netStart: OSMetaClass::postModLoad failed rc=%d\n", static_cast<int>(r));
		return;
	}
	dby_wifi_net_start_auto();
	kprintf("[dby-wifi] netStart: en0 + DbyWLAN registered\n");
}

uint32_t gBhiBase = 0x100;
uint32_t gBhiLo, gBhiHi, gBhiSize;

/* pFwGet() records the buffer fwLoad() handed the module.  That is the firmware source the module
 * copies from (the modem volume's image in the arena's firmware reserve); the BHI DMA block is a
 * different allocation, so the rewrite below can never copy a dirty BHI buffer back onto itself. */
const uint8_t *gFwSrc;
size_t gFwSrcBytes;

/* mhi_load_image_bhi() copies the 512 KiB SBL into dma_alloc_coherent memory (cached gArenaVa)
 * without calling dma_sync before BHI_IMGTXDB; clean-invalidate it before the doorbell write.
 * The civac stays exactly as it was.  After it, the same firmware bytes are written once more,
 * through the arena's cache-inhibited alias, so the image the endpoint reads at the doorbell is in
 * DRAM because the CPU stored it there, not because a clean happened to write it back. */
void preBhiHook(uint32_t off, uint32_t v)
{
	if (off == gBhiBase + 0x08u) {gBhiLo = v; return;}
	if (off == gBhiBase + 0x0Cu) {gBhiHi = v; return;}
	if (off == gBhiBase + 0x10u) {gBhiSize = v; return;}
	if (off == gBhiBase + 0x18u && gArenaVa && gBhiSize) {
		/* [iova] The registers may carry 0xa0000000 rather than the buffer's physical address: the
		 * board programmed an inbound window for it (package/DbyPcie.cpp nw_bhi_img_addr) and keeps
		 * the buffer it translates to.  The civac and the cache-inhibited rewrite below must act on
		 * the real bytes, so they use that record; when no window was programmed nothing is recorded
		 * and this is the register value, i.e. the rows this hook printed before. */
		uint64_t pa = (static_cast<uint64_t>(gBhiHi) << 32) | gBhiLo;
		{
			uint64_t realPa = 0;
			uint32_t realSize = 0;
			if (dby_bhi_iova_image(&realPa, &realSize)) {
				kprintf("[iova] hook img reg=%llx real=%llx size=%u civac+rewrite=real\n",
				    pa, realPa, gBhiSize);
				pa = realPa;
			}
		}
		if (gLowImgVa && pa == gLowImgPa) {
			/* [lowaddr] The image is the board's own low buffer, not a slice of the arena, so the
			 * arena-relative clean below cannot name it.  Same duty, same instruction: clean and
			 * invalidate the lines the CPU wrote the firmware through, so the doorbell finds the
			 * bytes in DRAM.  No cache-inhibited rewrite follows it: the buffer is written once, by
			 * boot.c's memcpy into the pointer handed over above, and this clean is the only cache
			 * action those bytes need. */
			const uint32_t n = (gBhiSize < gLowImgBytes) ? gBhiSize : gLowImgBytes;
			civacRange(gLowImgVa, n);
			kprintf("[lowaddr] pre_bhi img=%llx civac_pa=%llx size=%u\n",
			    (static_cast<uint64_t>(gBhiHi) << 32) | gBhiLo, pa, n);
		} else if (pa >= gArenaPa && (pa - gArenaPa) + gBhiSize <= gHeapLimit) {
			civacRange(gArenaVa + (pa - gArenaPa), gBhiSize);
			kprintf("[dby-wifi] pre_bhi civac pa=%llx size=%u\n", pa, gBhiSize);
			const uintptr_t base = reinterpret_cast<uintptr_t>(gArenaVa);
			const uintptr_t srcVa = reinterpret_cast<uintptr_t>(gFwSrc);
			const uintptr_t srcOff = srcVa - base;
			const uint32_t head = gFwSrc ? *reinterpret_cast<const volatile uint32_t *>(gFwSrc) : 0;
			if (!gFwSrc || srcVa < base || srcOff + gBhiSize > gArenaBytes || gFwSrcBytes < gBhiSize) {
				kprintf("[bhi-hook] uncached rewrite skipped src=%p len=%u need=%u\n",
				    gFwSrc, static_cast<unsigned>(gFwSrcBytes), gBhiSize);
			} else if (head != 0x464C457Fu) {
				kprintf("[bhi-hook] uncached rewrite skipped badsrc head=%08x\n", head);
			} else if (!gArenaUcVa) {
				kprintf("[bhi-hook] uncached rewrite skipped alias=0 pa=%llx bytes=%u\n", pa, gBhiSize);
			} else {
				memcpy(gArenaUcVa + (pa - gArenaPa), gFwSrc, gBhiSize);
				__asm__ volatile("dsb sy" ::: "memory");
				kprintf("[bhi-hook] uncached rewrite pa=%llx bytes=%u src=%llx src_head=%08x %08x %08x %08x\n",
				    pa, gBhiSize, static_cast<uint64_t>(srcOff), head,
				    *reinterpret_cast<const volatile uint32_t *>(gFwSrc + 4),
				    *reinterpret_cast<const volatile uint32_t *>(gFwSrc + 8),
				    *reinterpret_cast<const volatile uint32_t *>(gFwSrc + 12));
			}
		}
		return;
	}
	if (off >= gBhiBase && off < gBhiBase + 0x40u) return;
	const uint32_t bhie = gBar ? reinterpret_cast<const volatile uint32_t *>(gBar)[0x2cu / 4u] : 0x224u;
	if (bhie < 0x1000u && off == bhie + 0x3cu) {
		cleanArenaBlocks(0xFFFFFFFFu);
		return;
	}
	if (bhie < 0x1000u && off >= bhie && off < bhie + 0x80u) return;
	cleanArenaBlocks(0x10000u);
}
void pHalt() {for (;;) IOSleep(1000);}
void *hAlloc(size_t n)
{
	uint8_t *p = static_cast<uint8_t *>(IOMallocData(n + 16));
	if (!p) return nullptr;
	*reinterpret_cast<size_t *>(p) = n + 16;
	return p + 16;
}
void hFree(void *q)
{
	if (!q) return;
	uint8_t *p = static_cast<uint8_t *>(q) - 16;
	IOFreeData(p, *reinterpret_cast<size_t *>(p));
}
void *pDmaAlloc(size_t n, uint64_t *bus)
{
	const size_t dmaAlign = (n == 0x1000u) ? 64u : ((n > 0x40000u && n != 0x80000u) ? 0x100000u : 0x1000u);
	void *p = heapAllocAligned(n, dmaAlign);
	if (!p) {
		if (n) kprintf("[dma-align] align=0x%x alloc size=%u failed (arena limit)\n",
		    static_cast<uint32_t>(dmaAlign), static_cast<uint32_t>(n));
		return nullptr;
	}
	if (gArenaWc) __asm__ volatile("dsb sy" ::: "memory");
	else civacRange(static_cast<uint8_t *>(p), static_cast<uint32_t>(n));
	const uint64_t pa = gArenaPa + static_cast<uint64_t>(static_cast<uint8_t *>(p) - gArenaVa);
	if (bus) *bus = pa;
	if (n > 0x10000u) {
		kprintf("[dma-civac] pa=%llx size=%u\n", pa, static_cast<uint32_t>(n));
	}
	if (n != 0x1000u) kprintf("[dma-align] align=0x%x alloc size=%u -> pa=%llx (low=%x)\n",
	    static_cast<uint32_t>(dmaAlign), static_cast<uint32_t>(n), pa, static_cast<uint32_t>(pa & (dmaAlign - 1)));
	return p;
}
void pDmaFree(size_t, void *p, uint64_t) {heapFree(p);}
uint64_t pDmaMap(void *p, size_t n, int)
{
	uint8_t *q = static_cast<uint8_t *>(p);
	if (!gArenaVa || q < gArenaVa + kBlockHeader || q >= gArenaVa + gHeapLimit) return 0;
	const uint64_t off = static_cast<uint64_t>(q - gArenaVa);
	if (off + n > gHeapLimit) return 0;
	if (gArenaWc) __asm__ volatile("dsb sy" ::: "memory");
	else civacRange(q, static_cast<uint32_t>(n));
	return gArenaPa + off;
}
void pDmaSync(uint64_t bus, size_t n, int)
{
	if (!gArenaVa || bus < gArenaPa || !n) return;
	const uint64_t off = bus - gArenaPa;
	if (off + n > gHeapLimit) return;
	if (gArenaWc) __asm__ volatile("dsb sy" ::: "memory");
	else civacRange(gArenaVa + off, static_cast<uint32_t>(n));
}
bool boardMac(uint8_t m[6])
{
	IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
	OSData *id = chosen ? OSDynamicCast(OSData, chosen->getProperty("unique-chip-id")) : nullptr;
	uint64_t seed = 0;
	if (id && id->getLength() >= sizeof seed) memcpy(&seed, id->getBytesNoCopy(), sizeof seed);
	OSSafeReleaseNULL(chosen);
	if (!seed) return false;
	uint64_t h = 0xcbf29ce484222325ull;
	for (unsigned i = 0; i < 8; ++i) h = (h ^ ((seed >> (8 * i)) & 0xff)) * 0x100000001b3ull;
	for (unsigned i = 0; i < 6; ++i) m[i] = static_cast<uint8_t>(h >> (8 * i));
	m[0] = static_cast<uint8_t>((m[0] & 0xfe) | 0x02);
	return true;
}
int macFile(const uint8_t **data, size_t *size)
{
	static char text[40];
	static size_t len;
	if (!len) {
		uint8_t m[6];
		if (!boardMac(m)) return -1;
		len = static_cast<size_t>(snprintf(text, sizeof text,
		    "address=%02x%02x%02x%02x%02x%02x\n", m[0], m[1], m[2], m[3], m[4], m[5]));
	}
	*data = reinterpret_cast<const uint8_t *>(text);
	*size = len;
	return 0;
}
void publishMac()
{
	uint8_t m[6];
	if (!boardMac(m)) {
		kprintf("[dby-wifi] publishMac: unique-chip-id missing\n");
		return;
	}
	bool cset = false, wset = false;
	if (IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane)) {
		if (!chosen->getProperty("mac-address-wifi0")) {
			chosen->setProperty("mac-address-wifi0", m, sizeof m);
			cset = true;
		}
		chosen->release();
	}
	if (IORegistryEntry *wlan = IORegistryEntry::fromPath("/arm-io/wlan", gIODTPlane)) {
		if (!wlan->getProperty("local-mac-address")) {
			wlan->setProperty("local-mac-address", m, sizeof m);
			wset = true;
		}
		wlan->release();
	}
	kprintf("[dby-wifi] publishMac: %02x:%02x:%02x:%02x:%02x:%02x chosen=%u wlan=%u\n",
	    m[0], m[1], m[2], m[3], m[4], m[5], cset ? 1u : 0u, wset ? 1u : 0u);
}
int pFwGet(const char *name, const uint8_t **data, size_t *size)
{
	if (name && data && size) {
		const char *base0 = name;
		for (const char *q = name; *q; q++) if (*q == '/' && q[1]) base0 = q + 1;
		if (!strcmp(base0, "wlan_mac.bin")) return macFile(data, size);
	}
	if (name && data && size) {
		const char *base = name;
		for (const char *q = name; *q; q++) if (*q == '/' && q[1]) base = q + 1;
		if (!strcmp(base, "bdwlan.elf")) {
			*data = kVendorDbyBdf;
			*size = sizeof(kVendorDbyBdf);
			kprintf("[dby-wifi] bdf override: dby_fem_lx9_bdwlan.bin bytes=%u head=%02x%02x%02x%02x\n",
			    static_cast<uint32_t>(sizeof(kVendorDbyBdf)),
			    kVendorDbyBdf[0], kVendorDbyBdf[1], kVendorDbyBdf[2], kVendorDbyBdf[3]);
			return 0;
		}
	}
	const int rc = dby_pcie_fw_get(name, data, size) == 0 ? 0 : -1;
	if (rc == 0) {
		gFwSrc = *data;
		gFwSrcBytes = *size;
	}
	return rc;
}

const struct lx_platform gPlatform = {
	pNowMs, pSleepMs, pPoll, pLog, pHalt, hAlloc, hFree, pDmaAlloc, pDmaFree, pDmaMap, pDmaSync,
	pFwGet, pNowNs, pBootNs, pBusyUs, nullptr, nullptr,
};

/* ---- nw_board ------------------------------------------------------------------- */
int bCfgRead(int off, int size, uint32_t *v) {return dby_pcie_cfg_read(off, size, v) == 0 ? 0 : -1;}
int bCfgWrite(int off, int size, uint32_t v) {return dby_pcie_cfg_write(off, size, v) == 0 ? 0 : -1;}
int bMsiTarget(uint32_t *lo, uint32_t *hi, uint32_t *data)
{
	return dby_pcie_msi_target(lo, hi, data) == 0 ? 0 : -1;
}

struct nw_board gBoard;

/* The endpoint's MSI capability offset, from the capability list the endpoint advertises.  The
 * configuration accessor resolves a bit-31 offset inside the PCIe capability, which is not where
 * the MSI capability lives, so this walks the plain list the way pci_find_capability does. */
bool findMsiCap()
{
	uint32_t status = 0;
	if (dby_pcie_cfg_read(0x06, 2, &status) != 0 || (status & 0x10u) == 0) return false;
	uint32_t off = 0;
	if (dby_pcie_cfg_read(0x34, 1, &off) != 0) return false;
	off &= 0xFCu;
	for (unsigned i = 0; i < 32 && off; i++) {
		uint32_t id = 0, next = 0;
		if (dby_pcie_cfg_read(static_cast<int>(off), 1, &id) != 0) return false;
		if (dby_pcie_cfg_read(static_cast<int>(off) + 1, 1, &next) != 0) return false;
		if (id == 0x05u) {gMsiCapOff = off; return true;}
		off = next & 0xFCu;
	}
	return false;
}

bool boardInit()
{
	if (dby_pcie_bar_map(&gBar, &gBarLen) != 0 || !gBar || gBarLen < 0x100000ull) {
		kprintf("[dby-wifi] stack barmap failed\n");
		return false;
	}
	uint64_t pa = 0;
	void *va = nullptr;
	if (dby_pcie_arena(&pa, &va, &gArenaBytes) != 0 || !va || !pa) {
		kprintf("[dby-wifi] stack arena missing\n");
		return false;
	}
	gArenaPa = pa;
	gArenaVa = static_cast<uint8_t *>(va);
	if (!arenaWcInit()) {
		kprintf("[dby-wifi] stack wc arena fallback=cached\n");
	}
	if (!heapInit()) {
		kprintf("[dby-wifi] stack heap init failed\n");
		return false;
	}
	if (arenaAliasInit())
		kprintf("[dby-wifi] stack uncached arena alias pa=%llx bytes=%u\n", gArenaPa, gHeapLimit);
	else
		kprintf("[dby-wifi] stack uncached arena alias unmapped\n");
	/* [lowaddr] the BHI image buffer, allocated once before the stack owns the handoff.  Normally
	 * already allocated: the probe's stage-1 table carries this buffer as a second extent and asks
	 * for it through nw_bhi_low_prepare() before this thread exists, so this call is the fallback
	 * for a boot whose table build did not run. */
	lowImgInit();
	if (!findMsiCap()) {
		kprintf("[dby-wifi] stack no MSI capability\n");
		return false;
	}
	uint32_t sid = 0, s2cr = 0;
	unsigned slot = 0, bank = 0;
	const bool smmu = dby_pcie_smmu(&sid, &slot, &bank, &s2cr) == 0;
	memset(&gBoard, 0, sizeof gBoard);
	/* The endpoint's identity is read from its own configuration space, not hardcoded: the board
	 * rule is that a hardware value comes from the device or a record, and the module checks this
	 * one (DbyAth11k.c:203). */
	uint32_t idWord = 0;
	if (dby_pcie_cfg_read(0x00, 4, &idWord) != 0) {
		kprintf("[dby-wifi] stack config id unreadable\n");
		return false;
	}
	const uint32_t vendorId = idWord & 0xFFFFu;
	const uint32_t deviceId = idWord >> 16;
	if (vendorId != 0x17CBu || deviceId != 0x1101u) {
		kprintf("[dby-wifi] stack unexpected endpoint id=%04x:%04x\n", vendorId, deviceId);
		return false;
	}
	gBoard.bar = gBar;
	gBoard.bar_len = static_cast<size_t>(gBarLen);
	gBoard.device_id = static_cast<uint16_t>(deviceId);
	gBoard.msi_cap = static_cast<uint16_t>(gMsiCapOff);
	gBoard.irq_base = 1000;
	gBoard.cfg_read = bCfgRead;
	gBoard.cfg_write = bCfgWrite;
	gBoard.msi_target = bMsiTarget;
	gBoard.map_phys = nullptr;
	kprintf("[dby-wifi] stack board bar=%p len=%llx arena=%llx:%x msi=0x%x smmu=%u sid=%x bank=%u\n",
	    gBar, gBarLen, gArenaPa, gArenaBytes, unsigned(gMsiCapOff), smmu ? 1u : 0u,
	    smmu ? unsigned(sid) : 0u, smmu ? bank : 0u);
	return true;
}

void stackThread(void *, wait_result_t)
{
	thread_set_thread_name(current_thread(), "dby-wifi");
	publishMac();
	IOSleep(2000);
	if (!boardInit()) {gStackRc = -1; return;}
	/* dby-wifi-quirks / dby-wifi-dbg: the only way to bisect the module's MHI behaviour without a
	 * rebuild.  Defaults are the module's own (no quirks, BOOT|QMI logging). */
	unsigned quirks = 0, dbg = 0x60;
	PE_parse_boot_argn("dby-wifi-quirks", &quirks, sizeof quirks);
	PE_parse_boot_argn("dby-wifi-dbg", &dbg, sizeof dbg);
	nw_wifi_dby_quirks = static_cast<int>(quirks);
	nw_wifi_dby_dbg = dbg;
	{
		const uint32_t bhi = *reinterpret_cast<const volatile uint32_t *>(static_cast<const uint8_t *>(gBar) + 0x28);
		gBhiBase = (bhi < gBarLen && bhi <= 0x1000u) ? bhi : 0x100u;
	}
	nw_wifi_pre_bhi = preBhiHook;
	kprintf("[dby-wifi] stack quirks=0x%x dbg=0x%x\n", quirks, dbg);
	/* nl80211_init() binds to the control endpoint during nw_wifi_start(), and nw_wifi_control_bind()
	 * refuses with NW_CONTROL_NOT_READY (-EBUSY from nl80211_init) until a transport is installed.
	 * Until F3 brings up DbyWifiNet's real control socket, install a closed stub transport here. */
	const struct nw_control_transport transport = {nullptr, cSend, cWake};
	const int trc = nw_wifi_control_transport_set(&transport);
	if (trc != NW_CONTROL_OK && trc != NW_CONTROL_BUSY) {
		kprintf("[dby-wifi] stack control transport rc=%d\n", trc);
		gStackRc = -1;
		return;
	}
	const int rc = nw_wifi_start(&gPlatform, &gBoard);
	gStackRc = rc;
	if (rc != 0) {
		/* BHI is the stage that fails first on this board, and with dby-wifi>=2 the ath11k stack
		 * owns that handoff, so package/DbyPcie.cpp's M6c and its pblLog() never run in this boot.
		 * pci_started is false on this path, so nw_wifi_stop has not run the PCI exit and the
		 * endpoint is still the one the failed handoff left behind, with the BAR0 window the stack
		 * used.  This is therefore the point where the boot loader's own account of the failure is
		 * still readable; read-only, prints [pbl] rows. */
		dby_pbl_dump();
		kprintf("[dby-wifi] stack rc=%d stage=%u last_err=%d heap peak=%u fail=%u badfree=%u\n", rc,
		    (unsigned)nw_wifi_stats.stage, (int)nw_wifi_stats.last_err, gArenaPeak, gArenaFailures, gArenaBadFree);
		return;
	}
	kprintf("[dby-wifi] stack up heap peak=%u fail=%u badfree=%u\n", gArenaPeak, gArenaFailures, gArenaBadFree);
	bool netStarted = false;
	for (;;) {
		const int busy = nw_wifi_step();
		if (!netStarted && nw_wifi_stats.stage >= 4) {
			netStarted = true;
			netStart();
			dby_supplicant_start();
		}
		if (netStarted) dby_supplicant_poll();
		const uint32_t woken = __atomic_exchange_n(&gWakeFlag, 0u, __ATOMIC_ACQ_REL);
		if (!busy && !woken) IOSleep(1);
	}
}

}  /* namespace */

extern "C" void native_wifi_logf(int level, const char *fmt, ...)
{
	char line[180];
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(line, sizeof line, fmt, ap);
	va_end(ap);
	pLog(level, line);
}

extern "C" void dby_wifi_wake(void)
{
	__atomic_store_n(&gWakeFlag, 1u, __ATOMIC_RELEASE);
}

extern "C" int dby_wifi_file(const char *name, const uint8_t **data, size_t *size)
{
	return pFwGet(name, data, size);
}

/* boot.c's mhi_alloc_bhi_buffer() asks here, through this extern, for the image buffer.  The answer is
 * the board's low buffer with its physical address in *pa, or null - which is also the answer before
 * lowImgInit() ran and after it failed, and which puts boot.c back on the arena.  C linkage, and
 * outside the anonymous namespace above: the generated mhi-src/boot.c calls it by that name. */
extern "C" void *nw_bhi_low_img_buf(unsigned int size, unsigned long long *pa)
{
	if (!gLowImgVa || !size || size > gLowImgBytes) return nullptr;
	if (pa) *pa = gLowImgPa;
	kprintf("[lowaddr] hand size=%x pa=%llx (board low buffer, not the arena)\n", size, gLowImgPa);
	return gLowImgVa;
}

/* [fixedbuf] boot.c's mhi_alloc_bhi_buffer() asks here first this round: the image buffer at the
 * arena's 0x1000000, the offset the vendor's boot loader reports for its own firmware buffer.  The
 * answer carries that buffer's physical address in *pa; nw_bhi_img_addr() then reports the stage-1
 * IOVA 0xa1000000 for it because M5c's window already covers the arena, and preBhiHook's civac and
 * cache-inhibited rewrite name the same bytes as the arena slice they are.  Null when the board has no
 * such region or the ask is larger than it - boot.c then tries the low buffer and then the arena,
 * exactly the ladder it walked before this round. */
extern "C" void *nw_bhi_fixed_img_buf(unsigned int size, unsigned long long *pa)
{
	if (!gFixedImgReady || !size || size > kFixedImgBytes) return nullptr;
	const uint64_t p = static_cast<uint64_t>(gArenaPa) + kFixedImgOff;
	if (pa) *pa = p;
	kprintf("[fixedbuf] buf va=%p pa=%llx off=%x\n",
	    static_cast<void *>(gArenaVa + kFixedImgOff), p, kFixedImgOff);
	return gArenaVa + kFixedImgOff;
}

/* boot.c's [fixedbuf] row asks whether the buffer it holds is this one. */
extern "C" int nw_bhi_fixed_owner(void *p)
{
	return (gFixedImgReady && p && p == static_cast<void *>(gArenaVa + kFixedImgOff)) ? 1 : 0;
}

/* Round 2026-12-07 (lowmap): the same buffer, asked by package/DbyPcie.cpp before it builds the
 * endpoint's stage-1 table.  The low buffer is the table's second extent, and the table is written in
 * one pass before SCTLR.M enables the bank, so its physical address has to exist at that moment rather
 * than 27 s later when boardInit() reaches lowImgInit().  nw_bhi_low_prepare() pulls the allocation
 * forward: it calls the same lowImgInit(), whose "already have one" guard makes the later call a no-op
 * that returns the same buffer, the same physical address and no second [lowaddr] row.
 *
 * 0 = the board owns the buffer now, -1 = no rung of the allocation answered.  The two readers answer
 * 0 for both "not allocated" and "failed", which are the same answer to the table: no second extent. */
extern "C" int nw_bhi_low_prepare(void)
{
	lowImgInit();
	return gLowImgVa ? 0 : -1;
}

extern "C" uint64_t nw_bhi_low_pa(void)
{
	return gLowImgPa;
}

extern "C" uint32_t nw_bhi_low_bytes(void)
{
	return gLowImgBytes;
}

/* The same buffer, asked by mhi_free_bhi_buffer(): 1 means the board owns it for the life of the boot
 * and boot.c must not dma_free_coherent() it, 0 means an arena buffer that is freed as before. */
extern "C" int nw_bhi_low_owner(void *p)
{
	if (p && p == static_cast<void *>(gLowImgVa)) return 1;
	/* [fixedbuf] the fixed-offset buffer is a slice of the arena, not a dma_alloc_coherent()
	 * allocation: the board owns it for the life of the boot exactly as it owns the low one, so
	 * mhi_free_bhi_buffer() must not hand it back. */
	if (gFixedImgReady && p && p == static_cast<void *>(gArenaVa + kFixedImgOff)) return 1;
	return 0;
}

extern "C" void dby_wifi_stack_start(void)
{
	/* Set before the thread exists: a failed kernel_thread_start is not retried, because the probe
	 * that calls this owns a once-per-boot latch as well and a second attempt would duplicate the
	 * rows without changing the outcome. */
	if (gStarted) return;
	gStarted = true;
	thread_t thread = nullptr;
	if (kernel_thread_start(stackThread, nullptr, &thread) != KERN_SUCCESS) {
		kprintf("[dby-wifi] stack thread not started\n");
		return;
	}
	thread_deallocate(thread);
}
