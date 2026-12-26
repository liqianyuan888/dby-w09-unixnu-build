/* DbyPcie — the wireless bring-up's board-level probe: M1 census (read-only) and M2a power-up.
 *
 * SPEC  docs/wireless-spec-2026-11-20.md §4.2 (stage ladder), §4.5 (register sheet), §5 (acceptance).
 * PLAN  docs/wireless-bring-up-plan-2026-11-20.md §1 (why this chip is a QCA6390 on PCIe0).
 *
 * THE LADDER (kernel argument dby-pcie=N, one stage per flash)
 *   N=1  M1  census only, ZERO writes: GCC GDSCR and the six halt registers, the M2 "before" state
 *            (votes, TBU/PHY-AUX/DDRSS enables, three reset registers), the three TLMM tiles for
 *            GPIO20/GPIO79, and - only if GDSCR says the controller is powered - PARF, ELBI and (only
 *            if ELBI reports link-up) the DBI vendor/device ID.
 *   N=2  M2a power-up from GCC alone, no RPMh rail vote: vote the six PCIe0 branches and the four
 *            single-bit enables, clear SW_COLLAPSE and poll PWR_ON, then release the two PCIe0 resets
 *            ONLY if the GDSC reports power.  If power is refused every vote and GDSCR itself are
 *            written back, so the boot ends where it started.  Whether the GDSC needs the rail vote is
 *            exactly what this stage answers (M2b is the razor-thin follow-up if it says no).
 *   N=3  M3 pads, PHY and LTSSM: WLAN_EN high, 1 ms, PERST# released, the 99-write PHY sequence from
 *            this board's own device tree, then LTSSM enabled with ELBI polled for 100 ms.  Only on
 *            link-up are DBI 0x00/0x80 and BAR0's TCSR_SOC_HW_VERSION read - that is where the chip's
 *            vendor/device ID (17cb:1101 vs 17cb:1103) finally comes from.  On failure the pads go
 *            back to sleep rather than leaving a released reset on an untrained link.
 *   N=4  M4 the address translator: program the memory window that covers BAR0 and a CFG0 region that
 *            turns the conf window into the endpoint's configuration space, then read the identity that
 *            only a real endpoint can answer - vendor/device (17cb:1101 for a QCA6390), class code, and
 *            BAR0's TCSR_SOC_HW_VERSION, whose major field must be 2.
 *   N>=5 is not implemented yet.
 *
 * WHY READS ARE GATED (this is the rule the two earlier work lines paid for)
 *   The GPU SMMU read froze this device at t=19 s on 2026-11-03, and alioth's first DBI read never
 *   returned until the PCIe pipe clock was voted (UniXNU-alioth/porting.toml, area network, pc3).  On
 *   this SoC an unanswered device read is an SError, i.e. a panic.  So:
 *     - GCC at 0x00100000 and the three TLMM tiles are always-on domains and are read unconditionally;
 *     - PARF/ELBI are read only when GCC_PCIE_0_GDSCR bit 31 says the controller is powered;
 *     - DBI is read only when ELBI already reports XMLH_LINK_UP, because DBI is the access that hung
 *       alioth with the pipe clock off.
 *
 * WHAT M1 SETTLED ON HARDWARE (2026-11-20): the bootloader hands PCIe0 over POWERED DOWN
 * (gdscr=0x0022f001, same shape as alioth's), GCC_PCIE_WIFI_CLKREF_EN off, PHY REFGEN already on.  That
 * is why M2a exists and why it starts from the reset side.
 *
 * WRITES: none below stage 2.  Every store goes through wr() and every wr() call site is inside
 * stage2a(), which the dispatch reaches only when the argument parsed as >= 2.
 *
 * ROWS (kprintf is today's only channel; see the note on native_dbypcie_census)
 *   [dby-pcie] gcc gdscr=xxxxxxxx clkref=xxxxxxxx refgen=xxxxxxxx
 *   [dby-pcie] halt xxxxxxxx xxxxxxxx xxxxxxxx xxxxxxxx xxxxxxxx xxxxxxxx     (pre-write snapshot)
 *   [dby-pcie] gcc2 votes=xxxxxxxx tbu=xxxxxxxx phyaux=xxxxxxxx ddrss=xxxxxxxx
 *   [dby-pcie] resets bcr=xxxxxxxx phybcr=xxxxxxxx phycom=xxxxxxxx
 *   [dby-pcie] pin20 west=xxxxxxxx/xxxxxxxx south=... north=...
 *   [dby-pcie] pin79 west=xxxxxxxx/xxxxxxxx south=... north=...
 *   [dby-pcie] tile wlan_en=NORTH(src) cfg=xxxxxxxx perst=NORTH(src) cfg=xxxxxxxx
 *   [dby-pcie] m2 before gdscr=... votes=... clkref=... refgen=...              (stage >= 2)
 *   [dby-pcie] m2 voted votes=... clkref=... refgen=... tbu=... phyaux=... ddrss=...
 *   [dby-pcie] m2 halt xxxxxxxx xxxxxxxx xxxxxxxx xxxxxxxx xxxxxxxx xxxxxxxx  (after the votes)
 *   [dby-pcie] m2 gdsc after=xxxxxxxx pwron=n waited=nnnus
 *   [dby-pcie] m2 resets bcr=xxxxxxxx phybcr=xxxxxxxx released                (only when pwron=1)
 *   [dby-pcie] m2 power refused, votes and gdscr restored, resets untouched   (only when pwron=0)
 *   [dby-pcie] parf sys=... phy=... refclk=... dbi_base=... ltssm=xx
 *   [dby-pcie] m3 pads gpio20=xxxxxxxx/xxxxxxxx gpio79=xxxxxxxx/xxxxxxxx        (stage >= 3)
 *   [dby-pcie] m3 phy count=nn first=xxx:xx last=xxx:xx
 *   [dby-pcie] m3 ltssm xx->xx elbi=xxxxxxxx up=n waited=nnnnnus
 *   [dby-pcie] m3 dbi id=xxxxxxxx dllla=n bar0_soc_hw=xxxxxxxx major=n
 *   [dby-pcie] m3 no link in 100 ms, pads returned to sleep (link stays down)
 *   [dby-pcie] m4 atu r0 ctrl1=xxxxxxxx ctrl2=xxxxxxxx base=xxxxxxxx limit=xxxxxxxx   (stage >= 4)
 *   [dby-pcie] m4 atu mem ctrl1=xxxxxxxx ctrl2=xxxxxxxx base=xxxxxxxx limit=xxxxxxxx
 *   [dby-pcie] m4 cfg id=xxxxxxxx class=xxxxxxxx soc_hw=xxxxxxxx major=n
 *   [dby-pcie] m4 no config answer (vendor xxxx), windows left as programmed
 *   [dby-pcie] link elbi=xxxxxxxx up=n dbi=xxxxxxxx dllla=n
 *   [dby-pcie] stage=N rc=n
 */
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <libkern/libkern.h>
#include <mach/mach_time.h>
/* A2 needs the platform's timebase, and mach_timebase_info() itself is declared only for userspace
 * (osfmk/mach/mach_time.h wraps it in #ifndef KERNEL).  The kernel-side door is clock_timebase_info()
 * in kern/clock.h, which is the call package/AudioProbe.cpp:471-472 already makes in this same build. */
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#include <stdint.h>

/* 99 PHY writes copied verbatim from this tablet's device tree (qcom,phy-sequence); see the
 * header for the dtb path, the line and why it is generated rather than typed. */
#include "DbyPciePhySeq.h"
/* The board's stream-mapping planner, the same one the audio and touch paths use: a stream is
 * mapped by pointing it at the last context bank - which the firmware leaves in
 * S1_TRANS_S2_BYPASS - with an S2CR of TYPE=TRANSLATE, because a TYPE=BYPASS S2CR reads back as
 * FAULT on this firmware (package/SmmuBypass.h:4-7). Reusing it is the point: a second
 * hand-written copy of that sequence is exactly what the repository rules forbid. */
#include "SmmuBypass.h"
/* The PMIC clock outputs the pin/clock controller does not own are voted through the apps RSC, and this
 * tree already does that for other subsystems: package/AudioProbe.cpp's micRail() is the reference copy of
 * the sequence (cmd-db copy, RSC layout, active request on one TCS, trigger, finish), and
 * package/AdspProbe.cpp uses the same planner for its own rails.  QcomRpmh.h is the planner; nothing here
 * touches the RSC registers directly except through the writes it returns. */
#include "QcomRpmh.h"
/* The board's own read-only FAT reader and the two UFS hooks package/AdspFirmware.c already
 * uses to take firmware out of a partition in place (no copy, no install).  M7 uses them to
 * enumerate what this tablet actually ships, because the port has never read its firmware
 * partition and the vendor's file names are the one thing a download cannot guess. */
#include "FatVolume.h"
/* POLARITY, because getting it wrong silently deletes this stage: native_ufs_part_find() returns 1 when
 * the partition was found and 0 otherwise (NativeUfs.cpp, and package/AdspFirmware.c tests it with
 * `if (!native_ufs_part_find(...))`), and native_ufs_part_read() returns 1 on success and 0 on failure
 * (AdspFirmware.c tests it with `if (!native_ufs_part_read(...))`).  Both are truthy-on-success, i.e. the
 * opposite of the usual 0-is-success convention of the rest of this file. */
extern "C" int native_ufs_part_find(const char *name, uint32_t *lun, uint64_t *first, uint64_t *blocks) __attribute__((weak_import));
extern "C" int native_ufs_part_read(uint32_t lun, uint64_t lba, uint32_t blocks, void *dst) __attribute__((weak_import));
/* Absolute block read on LUN 0, same 4096-byte block unit and the same truthy-on-success polarity
 * (NativeUfs.cpp:1364).  M7b uses it to read the partition table itself. */
extern "C" int native_ufs_abs_read(uint64_t lba, uint32_t blocks, void *dst) __attribute__((weak_import));

/* Round 2026-12-07 (lowmap): the low BHI image buffer belongs to package/DbyWifiStack.cpp (lowImgInit,
 * nw_bhi_low_img_buf), and the endpoint's stage-1 table has to translate it, so this file asks that
 * module three things.  Weak, the way the UFS hooks above are: a build without that source still links
 * and simply reports no low extent, which is the single-extent behaviour of every earlier round.
 *
 *   nw_bhi_low_prepare()  allocate the buffer now and answer 0 when the board owns one.  lowImgInit()
 *                         is idempotent, so the stack's own call from boardInit() later is a no-op.
 *   nw_bhi_low_pa()       its physical base, 0 when there is none.
 *   nw_bhi_low_bytes()    its size, 0 when there is none.
 *
 * Why before the table and not after it: both extents are written into one table while the bank is
 * still disabled, so the second extent costs no second SCTLR.M, no second TLBI and no window in which
 * the bank translates one range and not the other. */
extern "C" int nw_bhi_low_prepare(void) __attribute__((weak_import));
extern "C" uint64_t nw_bhi_low_pa(void) __attribute__((weak_import));
extern "C" uint32_t nw_bhi_low_bytes(void) __attribute__((weak_import));

extern "C" {

/* The row mirror.  Ninety-six rows of 120 bytes, NUL-terminated, the same shape as native_gpusmmu_census and
 * native_cpufreq_census, which package/BootLog.c walks for the boot page.  Nothing walks this one yet:
 * package/BootLog.c declares and walks the other two (:901, :909) but has no reference to this array, so
 * kprintf is today's only channel for the [dby-pcie] rows.  Wiring it in is a follow-up that touches a file
 * another work line holds, and it is recorded as a gap rather than claimed as a feature.  Ninety-six rows because the
 * stage-10 success path prints up to sixty and M1 alone prints ten; a mirror exactly as full as its writers silently drops the
 * next row, which this array has already happened to twice at eight and twelve - and at seventy-two: the 2026-12-03
 * 15:52 boot printed "census full" before the probe's last stage.  This round replaces the two pin rows with four
 * and adds two rows of its own, so the bound moves to ninety-six.  row() below carries the same number; raising
 * one without the other would leave the extra rows unused. */
char native_dbypcie_census[96][120];

/* 0 = the probe never ran this boot, otherwise the stage number from dby-pcie=N. */
volatile uint32_t native_dbypcie_stage;
/* 0 = the census completed; negative = the step that refused, positive = a verdict code. */
volatile int32_t native_dbypcie_rc;

/* The entry point named by the weak import in package/BootProgress.c. */
void dby_pcie_probe(void);

}

/* One lock for all AP RSC DRV 2 active TCS 0 transactions on this board. */
static IOLock *gAppsRscTcs0Lock;

extern "C" int dby_apps_rsc_tcs0_lock(void)
{
    IOLock *lock = __atomic_load_n(&gAppsRscTcs0Lock, __ATOMIC_ACQUIRE);
    if (!lock) {
        IOLock *candidate = IOLockAlloc();
        if (!candidate) return QcomRpmhNoMemory;
        if (__atomic_compare_exchange_n(&gAppsRscTcs0Lock, &lock, candidate,
            false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            lock = candidate;
        } else {
            IOLockFree(candidate);
        }
    }
    IOLockLock(lock);
    return QcomRpmhOk;
}

extern "C" void dby_apps_rsc_tcs0_unlock(void)
{
    IOLockUnlock(__atomic_load_n(&gAppsRscTcs0Lock, __ATOMIC_ACQUIRE));
}

namespace {

/* Register windows, all physical.  GCC 0x00100000 is this board's own value, agreed by two
 * independent board files (package/AppleARMBacklight.cpp:61 and package/DbyTouch/DbyTouchBoard.h:52);
 * the PCIe0 windows are the device tree's reg entries (dts says parf 0x01c00000+0x3000,
 * dm_core 0x60000000+0xf1d with ELBI at +0xf20). */
constexpr uint64_t kGcc = 0x00100000, kGccSpan = 0x94000;   /* covers 0x6b004 .. 0x9000c */
constexpr uint64_t kParf = 0x01C00000, kParfSpan = 0x3000;
constexpr uint64_t kDbi = 0x60000000, kDbiSpan = 0x2000;    /* DBI at +0x000, ELBI status at +0xf28 */
constexpr uint64_t kTile[3] = {0x0F100000, 0x0F500000, 0x0F900000};
constexpr const char *kTileName[3] = {"WEST", "SOUTH", "NORTH"};
constexpr uint64_t kTileSpan = 0x80000;                     /* pins 0..127 per tile */

/* GCC offsets (unchanged across kona and the same ones UniXNU-alioth's probe uses,
 * package/alioth_pcie.c:328-346). */
constexpr uint32_t kGdscr = 0x6B004;
constexpr uint32_t kHalts[6] = {0x6B010, 0x6B014, 0x6B01C, 0x6B024, 0x6B028, 0x6B02C};
constexpr uint32_t kClkref = 0x8C004;     /* GCC_PCIE_WIFI_CLKREF_EN, the DT's pcie_0_ldo */
constexpr uint32_t kRefgen = 0x6F02C;     /* GCC_PCIE_0_PHY_REFGEN */

/* The rest of M2's GCC surface, censused read-only so M2 starts from a measured state instead of an
 * assumed one (docs/wireless-spec-2026-11-20.md §4.5; all from mainline drivers/clk/qcom/gcc-sm8250.c,
 * fetched 2026-11-20, with the line each value came from recorded in that table):
 *   0x52008 bits 0..5    the six PCIe0 branch votes (slv_axi, mstr_axi, cfg_ahb, aux, pipe, q2a)
 *   0x9000c bit 0        gcc_aggre_noc_pcie_tbu_clk (enable and halt share the register)
 *   0x6f004 bit 0        gcc_pcie_phy_aux_clk
 *   0x8d058 bit 0        gcc_ddrss_pcie_sf_tbu_clk (not in alioth's list; M2 votes it and watches the halt)
 *   0x6b000 / 0x6c01c    GCC_PCIE_0_BCR and GCC_PCIE_0_PHY_BCR: assert = bit 0 set, release = clear
 *   0x6f000              GCC_PCIE_PHY_BCR, which alioth's corrected sequence deliberately leaves alone */
constexpr uint32_t kVotes = 0x52008;
constexpr uint32_t kTbu = 0x9000C;
constexpr uint32_t kPhyAux = 0x6F004;
constexpr uint32_t kDdrssSfTbu = 0x8D058;
constexpr uint32_t kPcieBcr = 0x6B000;
constexpr uint32_t kPciePhyBcr = 0x6C01C;
constexpr uint32_t kPciePhyComBcr = 0x6F000;
/* m6s2's branch table: name, enable register and bit, halt register.  The enable bit is the one m2's
 * vote writes (kVotes 0x52008 carries the six PCIe0 branches in bits 0..5; the other four are their own
 * single-word registers); the halt register is where clk_branch2_check_halt() reads CBCR_CLK_OFF, bit 31,
 * and clk-branch.h states the polarity ("pol: 1 = halt").  The six PCIe0 branches share one enable word
 * and each owns a halt word (mainline gcc-sm8250.c:1615-1704; the halt names are
 * UniXNU-alioth/package/alioth_pcie.c:330-335, and the kHalts[] table above reads the same six); the other
 * four branches enable and halt in the same word.  gcc_pcie_0_pipe_clk is BRANCH_HALT_SKIP
 * (gcc-sm8250.c:1661), so its halt word is printed under the same field name but is not a verdict - the
 * m6s2 block says so.  A row is read-only: every register here is a status word after the votes m2 cast. */
struct GccBranchClock {
	const char *name;
	uint32_t enable_reg;
	uint32_t enable_bit;
	uint32_t halt_reg;
};
constexpr struct GccBranchClock kGccBranches[] = {
	{"gcc_pcie_0_slv_axi_clk",     kVotes, 0, 0x6B014},
	{"gcc_pcie_0_mstr_axi_clk",    kVotes, 1, 0x6B01C},
	{"gcc_pcie_0_cfg_ahb_clk",     kVotes, 2, 0x6B024},
	{"gcc_pcie_0_aux_clk",         kVotes, 3, 0x6B028},
	{"gcc_pcie_0_pipe_clk",        kVotes, 4, 0x6B02C},
	{"gcc_pcie_0_slv_q2a_axi_clk", kVotes, 5, 0x6B010},
	{"gcc_aggre_noc_pcie_tbu_clk", kTbu,   0, kTbu},
	{"gcc_ddrss_pcie_sf_tbu_clk",  kDdrssSfTbu, 0, kDdrssSfTbu},
	{"gcc_pcie_phy_aux_clk",       kPhyAux, 0, kPhyAux},
	{"gcc_pcie_wifi_clkref_en",    kClkref, 0, kClkref},
};
constexpr unsigned kGccBranchCount = sizeof(kGccBranches) / sizeof(kGccBranches[0]);

/* GDSC bits and the poll bound.  SW_COLLAPSE is bit 0 of the gdscr and PWR_ON is bit 31; the same two
 * bits the GPU's GDSC uses (package/Sm8250Platform/A650GmuPower.h:76-78), with the 2 ms bound alioth's
 * probe uses for the PCIe gdsc instead of the GPU's shorter one. */
constexpr uint32_t kGdscSwCollapse = 1u << 0;
constexpr uint32_t kGdscPwrOn = 1u << 31;
constexpr unsigned kGdscPollUs = 2000;

/* Stage 3: the PHY window (device tree `phy` = 0x01C06000 + 0x1000), the two NORTH pads, and the
 * vendor's two delays.  Pad values are built from the device tree's own pinctrl entries:
 *   cnss_wlan_en_active: function gpio, drive-strength 16, bias-pull-up, output-high
 *   pcie0's perst pad:   function gpio, drive-strength 2,  bias-pull-down, then output-high releases
 *                        the active-low reset
 * with the TLMM bit layout this board already uses (package/DbyTouch/DbyTouchBoard.h:234-241 and
 * UniXNU-alioth/package/alioth_pcie.c:355-363): function [5:2], drive ((mA/2)-1) at [8:6], pull at
 * [1:0], output-enable bit 9, and the level as bit 1 of the IN register. */
constexpr uint64_t kPhy = 0x01C06000, kPhySpan = 0x1000;
constexpr uint32_t kPadFuncGpio = 0u << 2;
constexpr uint32_t kPadDrive16 = 7u << 6;
constexpr uint32_t kPadDrive2 = 0u << 6;
constexpr uint32_t kPadPullUp = 3u;
constexpr uint32_t kPadPullDown = 1u;
constexpr uint32_t kPadOutputEnable = 1u << 9;
constexpr uint32_t kPadOut = 1u << 1;
constexpr unsigned kWlanEnableDelayUs = 1000;   /* alioth's WLAN_ENABLE_DELAY, same vendor constant */
constexpr unsigned kEpLatencyUs = 10000;        /* the device tree's qcom,ep-latency = <10> ms, waited
                                                 * after WLAN_EN and before PERST# is released */
/* The power sequencer's own post-enable delay, drivers/power/sequencing/pwrseq-qcom-wcn.c:353
 * (pwrseq_qca6390_of_data .pwup_delay_ms = 60) applied at :260-268 (pwrseq_qcom_wcn_pwup_delay ->
 * msleep) and attached to the wlan target at :292 (.post_enable).  It runs AFTER WLAN_EN goes high and
 * BEFORE the target is reported ready, i.e. before anything downstream touches the endpoint - which is
 * this stage: the 1 ms vendor constant and the 10 ms ep-latency above are a different quantity that
 * happens to be spent in the same window, so the sequencer's 60 ms is added rather than substituted.
 * This is the one quantity of the pwrseq timing that this probe never reproduced; the record says so at
 * docs/wireless-research-2026-11-24.md:96-97 and :182-184, and the same file gives the criterion:
 * a different code or elapsed time means the failure is upstream of the doorbell. */
constexpr unsigned kPwupDelayUs = 60000;
constexpr unsigned kPerstDelayUs = 1000;
constexpr unsigned kLinkPollUs = 100000;        /* 100 ms, pci-msm's link-up bound */
constexpr unsigned kLinkPollStepUs = 100;

/* Stage 3b: the controller initialisation and DBI training words the vendor writes around PERST#.
 * Every offset and value below is UniXNU-alioth's hardware-validated sequence for this same SoC
 * (package/alioth_pcie.c, step 10 "parf init" and step 11 "vendor link training"), not a guess:
 *   parf device type 0x1000 = 4 (root complex), phy_ctrl bit 0 out, phy_refclk bit 12 out,
 *   pm_ctrl bit 5 out, dbi_base 0x350 = 0 (verified by read-back), sys_ctrl bit 29 out with bits 6
 *   and 1 in, slv_addr_space_size 0x358 = 0x4000000 (the device tree's own value), mhi_clock_reset
 *   bit 4 in, axi_mstr_wr_addr_halt bit 31 in, PARF interrupts masked and cleared, and the PHY
 *   reference generator's RCG set to source 1 divide 6 = 100 MHz.
 * The DBI half is pci-msm's seven training words (alioth's DWC_* constants): gen3_gen2_ctrl field
 * 0x1f00 = 1, gen3_eq_control bit 5, gen3_related bit 0 out, gen3_misc_control bit 0 in and back
 * out around the 0x55555555 preset write, and device_control_status field 0x7000 = 5. */
constexpr uint32_t kParfDeviceType = 0x1000;
constexpr uint32_t kParfPhyCtrlReg = 0x40;
constexpr uint32_t kParfPhyRefclkReg = 0x4C;
constexpr uint32_t kParfPmCtrl = 0x20;
constexpr uint32_t kParfSlvAddrSpace = 0x358;
constexpr uint32_t kParfSlvAddrSpaceValue = 0x4000000;
constexpr uint32_t kParfMhiClkReset = 0x174;
constexpr uint32_t kParfAxiMstrWrHalt = 0x1A8;
constexpr uint32_t kParfIntAllMask = 0x22C;
constexpr uint32_t kParfIntAllClear = 0x228;
constexpr uint32_t kGccRefgenCfg = 0x6F018;      /* GCC RCG: source 1, divide by 6 = 100 MHz */
constexpr uint32_t kGccRefgenCfgValue = 0x105;
constexpr uint32_t kGccRefgenRootEn = 0x6F014;
constexpr uint32_t kGccRefgenRootEnValue = 0x2;
constexpr uint32_t kDbiGen3Gen2Ctrl = 0x80C;
constexpr uint32_t kDbiGen3EqControl = 0x8A8;
constexpr uint32_t kDbiGen3Related = 0x890;
constexpr uint32_t kDbiGen3MiscControl = 0x8BC;
constexpr uint32_t kDbiSpcieCap = 0x154;
constexpr uint32_t kDbiDeviceControlStatus = 0x78;
constexpr uint32_t kDbiCorePreset = 0x55555555;
constexpr uint32_t kDbiTlpRdSize = 5;

/* M4: the address translator.  DWC's iATU region registers are 0x200 apart (drivers/pci/controller/
 * dwc/pcie-designware.h: PCIE_ATU_REGION_CTRL1_OFF 0x000, CTRL2 0x004, LOWER_BASE 0x008, UPPER_BASE
 * 0x00C, LIMIT 0x010, LOWER_TARGET 0x014, UPPER_TARGET 0x018), and the device tree gives the
 * translator its own window at `iatu` = 0x60001000 + 0x1000.  The two ranges M4 programs are the
 * device tree's own: IO 0x60200000 + 0x100000 and MEM 0x60300000 + 0x3d00000, of which the first
 * megabyte covers BAR0.  CPIO target addresses: a MEM region maps CPU -> PCI unchanged, a CFG0 region
 * maps CPU -> (bus << 20 | dev << 15 | fn << 12), which is how the endpoint's own configuration space
 * becomes readable at the conf window (0x60100000). */
constexpr uint32_t kAtuRegionStride = 0x200;
constexpr uint32_t kAtuCtrl1 = 0x000;
constexpr uint32_t kAtuCtrl2 = 0x004;
constexpr uint32_t kAtuLowerBase = 0x008;
constexpr uint32_t kAtuUpperBase = 0x00C;
constexpr uint32_t kAtuLimit = 0x010;
constexpr uint32_t kAtuLowerTarget = 0x014;
constexpr uint32_t kAtuUpperTarget = 0x018;
constexpr uint32_t kAtuTypeMem = 0x0;      /* PCIE_ATU_TYPE_MEM */
constexpr uint32_t kAtuTypeCfg0 = 0x4;     /* PCIE_ATU_TYPE_CFG0 */
constexpr uint32_t kAtuEnable = 1u << 31;  /* PCIE_ATU_ENABLE */
constexpr uint64_t kAtuWindow = 0x60001000, kAtuWindowSpan = 0x1000;
/* Inbound regions interleave with the outbound ones in the unrolled layout: outbound n starts at
 * n * 0x200, inbound n at 0x100 + n * 0x200.  UniXNU-alioth package/alioth_pcie.c:1975 uses exactly
 * that for its inbound region 1 (`const uint32_t r = 0x100 + 0x200;`) and says why the endpoint needs
 * one at all (:1952-1966): "MHI's SBL load is the first transfer the endpoint starts by itself, and it
 * reads host memory ... the endpoint reads that address as a PCI memory read", with region 0 inbound
 * being the MSI doorbell page.  This probe has never programmed an inbound region, so the read the
 * doorbell asks for had no window on this side of the link. */
constexpr uint32_t kAtuInboundOffset = 0x100;
constexpr uint64_t kMemWindow = 0x60300000, kMemWindowSpan = 0x100000;   /* BAR0 is the first 1 MiB */
constexpr uint64_t kConfWindow = 0x60100000, kConfWindowSpan = 0x1000;
constexpr uint32_t kEndpointBusDevFn = (1u << 24);   /* ATU_BUS=31:24, ATU_DEV=23:19, ATU_FUNC=18:16
                                                      * (mainline pcie-designware.h:212-215); bus 1, dev 0, fn 0.
                                                      * The first draft used 1<<20, which is the DEV field - it would
                                                      * have aimed the conf window at bus 0 device 2. */
constexpr uint32_t kParfAtuBase = 0x634;             /* PARF_ATU_BASE_ADDR: where the core's iATU CSRs live */
constexpr uint32_t kParfAtuBaseHi = 0x638;
constexpr uint32_t kParfDbiBaseHi = 0x354;           /* PARF_DBI_BASE_ADDR_V2_HI */
constexpr uint32_t kParfSlvSize = 0x358;             /* PARF_SLV_ADDR_SPACE_SIZE_V2 */
constexpr uint32_t kParfSlvSizeHi = 0x35C;
constexpr uint32_t kParfSlvSizeValueHi = 0x80000000u; /* SLV_ADDR_SPACE_SZ, mainline's value */

/* M5: the applications SMMU and the endpoint's stream id.  Base and size are the ones the touch and
 * audio paths already map (package/TouchBoard.h:19-20, 0x15000000 + 0x100000); the stream id comes
 * from the device tree's pcie0 iommu-map, requester 0x100 -> SID 0x1c01 (/root/dby-full.dts:8968,
 * qcom,smmu-sid-base = 0x1c00).  The DMA arena is 32 MiB physically contiguous, the size the same-SoC
 * record settled on for the endpoint. */
constexpr uint64_t kAppsSmmu = 0x15000000, kAppsSmmuSpan = 0x100000;
/* 0x1c01 is the device tree's own mapping, not a choice: /root/dby-full.dts:8968-8969 has
 * qcom,smmu-sid-base = <0x1c00> and iommu-map = <0x00 0x47 0x1c00 0x01 0x100 0x47 0x1c01 0x01>, i.e.
 * requester 0x100 - the endpoint - at SID 0x1c01.  This repository's own dts/dby_w09.dts does not carry
 * an iommu-map (the translator is not part of the ported device tree yet), which is why the citation is
 * the tablet's DT dump rather than a line in this repo. */
constexpr uint16_t kPcieSid = 0x1C01;
constexpr unsigned kDmaArenaBytes = 64u << 20;

/* M6: the MHI register block inside the endpoint's BAR0, read through the outbound memory window M4
 * programmed.  The offsets are the ones the working same-chip port uses - repository
 * rui12366B/UniXNU-gts7xlwifi, file package/MhiBoot.h (lines 15-29 of the checkout this was read
 * from: MHI_REGLEN 0x00, MHI_BHIOFF 0x28, MHI_BHIEOFF 0x2c, MHI_CTRL 0x38, MHI_STATUS 0x48, state
 * field 15:8, SYSERR 1<<2, READY 1<<0) - not a copy of that header, only the fields this stage reads;
 * the boot state machine itself is M6b's job, not this census's.  That file is not part of this
 * repository. */
constexpr uint32_t kMhiRegLen = 0x00;
constexpr uint32_t kMhiBhiOff = 0x28;
constexpr uint32_t kMhiBhieOff = 0x2C;
constexpr uint32_t kMhiCtrl = 0x38;
constexpr uint32_t kMhiStatus = 0x48;
constexpr uint32_t kMhiStatusReady = 1u << 0;
/* MHI_CTRL bit 0 is MHE, the block enable.  Mainline does not touch it for a BHI download, which is
 * why M6e tries it as ONE of three preambles rather than as the answer. */

constexpr uint32_t kMhiStatusSysErr = 1u << 2;
/* BHI_STATUS: offset and field from drivers/bus/mhi/common.h (BHI_STATUS 0x2c, BHI_STATUS_MASK
 * GENMASK(31, 30), BHI_STATUS_RESET 0x00, SUCCESS 0x02, ERROR 0x03).  The same header names MHICFG at
 * 0x10, which is what the census reads as MHI_CFG. */
constexpr uint32_t kBhiStatusReg = 0x2C;
/* The doorbell's low thirty bits carry a NON-ZERO sequence number, and mainline draws a fresh one for
 * every transfer: MHI_RANDOM_U32_NONZERO(BHI_TXDB_SEQNUM_BMSK) at drivers/bus/mhi/host/boot.c:273 for
 * BHI and at :225 for the BHIe doorbell, with #define MHI_RANDOM_U32_NONZERO(bmsk)
 * get_random_u32_inclusive(1, bmsk) at host/internal.h:179 and BHI_TXDB_SEQNUM_BMSK = GENMASK(29, 0) at
 * common.h:66.  Until this change the value was the constant 0x1A5A0001: inside the mask and non-zero,
 * so a legal descriptor, but the same number on EVERY boot - and a boot loader that deduplicates
 * transfers by sequence number would then ignore every one after the first.  The history is written
 * down rather than deleted because three boots of this record quote that value in their rows, so this
 * change has to be visible to whoever reads them.  bhiSeqNum() below generates one value per boot from
 * the boot's own clock; the BHI and BHIe doorbells share it, which mainline does not (it draws two), and
 * which is harmless because the device never echoes it back on either interface. */
constexpr uint32_t kBhiTxDbSeqNumMask = 0x3FFFFFFFu;   /* GENMASK(29, 0), drivers/bus/mhi/common.h:66 */
/* How much of the firmware goes to BHI.  This is the contract's number, not a choice of this probe:
 * ath11k sets mhi_ctrl->sbl_size = SZ_512K (drivers/net/wireless/ath/ath11k/mhi.c:384) and the BHI
 * transfer is mhi_buf->len = min(sbl_size, firmware size) (drivers/bus/mhi/host/boot.c:528, with the
 * clamp to the file's own length at :547-551), because fbc_download (:386) hands the REST of amss.bin to
 * the vector table once the SBL runs (:586-595, mhi_download_amss_image()).  Offering the whole file
 * here is not a variant of the upstream path, it is a transfer the protocol does not define: it is why
 * this record's only consumed doorbell was a 0x80000-byte offer, and why two whole-image attempts that
 * ended in the same 0xef128100 could not be read as "length does not matter" - both were over-quotes,
 * so neither says anything about the length the device would have accepted.
 * notes/S1-ath11k-qca6390-contract.md sections 2.4 and 8 carry the readings and the line numbers. */
constexpr uint32_t kBhiSblBytes = 0x80000;
/* The MSI vector handed to the boot host interface.  One is a real vector index for a function with the
 * usual 32-vector table, and matches what the working same-chip port writes (its msi_vector). */
/* 0 from the 2026-11-23 16:30 boot on, which is the last value in the transfer descriptor this probe had
 * never changed.  The reasoning that made it 1 is in the record - the working same-chip port's start_sbl
 * writes "m->msi_vector", which read like a vector the device needs - but the only value that port ever
 * passes is 0 (T970WifiProbe.cpp:747, mhi_boot_begin(&boot, 0, pa, kSblBytes, 0, 0, ...)), and mainline's
 * mhi_fw_load_bhi() does not write BHI_INTVEC at all.  With the image verified in DRAM, no SMMU fault across
 * the transfer and the device staying in PBL, the descriptor's own values are what is left to vary. */
constexpr uint32_t kBhiMsiVector = 0;
/* RUNTIME OVERRIDE, and an EXPERIMENT rather than part of the contract: boot argument
 * dby-bhi-slice=<bytes>.  0 or an absent argument means kBhiSblBytes, i.e. the transfer the endpoint is
 * specified to take, so a bare boot asks for the contract's offer; > 0 hands over that many bytes from
 * the head of the image, clamped to the file's own length.  An n above 524288 is an over-quote of the
 * first transfer by definition: it probes what this endpoint tolerates, and it is not a boot sequence -
 * any record entry for such a boot has to say that in as many words.
 *
 * The knob exists because the one variable that has ever changed what this endpoint did is the transfer
 * length - the record's only consumed doorbell was a 0x80000-byte offer, while every whole-image attempt
 * ended in the same 0xef128100 - and comparing lengths inside one boot needs the length to be a runtime
 * value rather than a constant plus a reflash.  Parsed by bhiSliceBytes() at the point of use in
 * stage6c(), so nothing else in the probe reads it, and NOT added to board.toml's kernel_args: that
 * command line is 984 bytes of a 1024-byte limit and this patch spends none of it.  The discrimination
 * boot passes the argument in the payload's own unixnu.toml; notes/S0-W0-patch.md carries the exact line
 * and the byte cost. */
/* false: do not touch PERST# before handing the image over.  The toggle was the recovery step of the
 * soc-reset experiment that has since been removed, so it now resets an endpoint M4 had already armed.
 * HYPOTHESIS, not a proven mechanism: an asserted PERST# is expected to send BAR0 back to its default
 * and to clear Memory-Enable, after which every BAR0 read is answered UR and reads back as all ones,
 * which is what the 2026-11-22 19:50 boot printed right after this block ran (tools/console-m30.log:
 * "retrain ltssm 10d->10d ... up=1" then "m6h after reset reglen=ffffffff bhi=ffffffff ...").  That
 * frame cannot settle it - the retrain's poll starts only after its two PERST# delays, so a link that
 * dropped and came back inside them looks like up=1 waited=0us - and what it does establish is only
 * that the block's own reads went all-ones after this block ran, while the boots without it read real
 * values.  Removing the writes is therefore a one-variable experiment, not a repair on its own.  Kept
 * as a switch rather than deleted: a cold-boot path will want a real PERST# followed by a full re-arm. */
constexpr bool kRetrainBeforeBhi = false;
/* The boot host interface's own registers, offsets inside the BHI space whose base M6a read from
 * BAR0+0x28 (0x100 on this unit) - rui12366B/UniXNU-gts7xlwifi package/MhiBoot.h:20-31, the same
 * header the census offsets came from.  M6b writes the image address and size, clears the interrupt
 * vector, rings the doorbell, and then reads the execution environment back until the secondary boot
 * loader reports itself. */
constexpr uint32_t kBhiImgAddrLow = 0x08;
constexpr uint32_t kBhiImgAddrHigh = 0x0C;
constexpr uint32_t kBhiImgSize = 0x10;
constexpr uint32_t kBhiImgTxDb = 0x18;
constexpr uint32_t kBhiIntVec = 0x20;
constexpr uint32_t kBhiExecEnv = 0x28;
constexpr uint32_t kBhiErrCode = 0x30;
/* BHI_ERRDBG1..3: what the boot loader leaves behind when it fails - the working port reads all three
 * the moment BHI_STATUS reports an error (UniXNU-gts7xlwifi package/T970WifiProbe.cpp:752-756, into its
 * check array at bhi + 0x34/0x38/0x3c), and mainline's mhi_fw_load_error_dump() reads the same trio
 * (drivers/bus/mhi/host/boot.c).  The 2026-11-22 21:19 boot is why they are read here: the device accepted
 * a 0x80000-byte transfer, took 416 ms over it and then reported BHI_ERRCODE 0xef128100, which is the boot
 * loader saying something - and these three registers are the only place it says what. */
constexpr uint32_t kBhiErrDbg1 = 0x34;
constexpr uint32_t kBhiErrDbg2 = 0x38;
constexpr uint32_t kBhiErrDbg3 = 0x3C;
/* The boot host interface's DESCRIPTION OF ITSELF, which this record has never read: the version pair,
 * the serial number, the segment count, the five MSM hardware-id words and the four OEM PK hash words.
 * The offsets are mainline's, drivers/bus/mhi/common.h:42-63 - BHI_BHIVERSION_MINOR 0x00,
 * BHI_BHIVERSION_MAJOR 0x04, BHI_SERIALNU 0x40, BHI_NUMSEG 0x48, BHI_MSMHWID(n) 0x4c + 4n for n = 0..4,
 * BHI_OEMPKHASH(n) 0x64 + 4n for n = 0..3; the header names nothing between BHI_OEMPKHASH(3) at 0x70
 * and BHI_RSVD5 at 0xc4, which is why the reads below stop at 0x70.  All of them are READS: nothing in
 * this file writes any of these offsets.  The warning that matters here is that a register which is
 * read-clear cannot be read twice - see the m6q row's own note for why these thirteen words are
 * treated as plain registers.
 *
 * Why a boot is spent on them: the same boot now carries two BHI offers that differ by 128x (524,288
 * and 4,096 bytes) with identical status (3), identical BHI_ERRCODE (0xef128100), the same 413-414 ms
 * wait and the same BHI_ERRDBG3 read back as the offered length, which takes the image's content and
 * length out of the list of explanations.  What is left is the device's own precondition, and the
 * cheapest one to test is H4: this block may not be a primary boot loader at all.  BHI_EXECENV = 0 is
 * not evidence for it - zero is also the field's reset value - while a real PBL answers with a non-zero
 * version pair and the OEM PK hash its loader was signed against.  A block that answers 0 everywhere
 * here and 0xffffffff after the transfer is a block that has been reset, not one that refused a file. */
constexpr uint32_t kBhiVersionMinor = 0x00;   /* BHI_BHIVERSION_MINOR */
constexpr uint32_t kBhiVersionMajor = 0x04;   /* BHI_BHIVERSION_MAJOR */
constexpr uint32_t kBhiSerialNum = 0x40;      /* BHI_SERIALNU */
constexpr uint32_t kBhiNumSeg = 0x48;         /* BHI_NUMSEG */
constexpr uint32_t kBhiMsmHwId = 0x4C;        /* BHI_MSMHWID(0), four more follow at +4 .. +16 */
constexpr uint32_t kBhiOemPkHash = 0x64;      /* BHI_OEMPKHASH(0), three more follow at +4 .. +12 */
/* One past the last byte the m6q row reads: BHI_OEMPKHASH(3) at 0x70 plus its four bytes.  The stage's
 * own window bound below still uses kBhiErrDbg3, because that check guards the WRITE path and this
 * change does not touch it; the row skips itself instead when the device-reported offset leaves no room
 * for these registers inside the single mapped page. */
constexpr uint32_t kBhiDescribeEnd = 0x74;
constexpr unsigned kBhiPollUs = 20000000;    /* 20 s, the working same-chip port's own deadline for the boot
                                              * loader (it samples every 800 ms), and no longer a guess: the
                                              * device transfers 524,288 bytes in 416,500 us and 266,684 in
                                              * 115,000 us, i.e. about 1.2-2.3 MB/s, so the whole 4,352,144
                                              * byte image needs 2-4 s and a 3 s window would have expired
                                              * just before the answer arrived - printing xfer=0, which is
                                              * indistinguishable from the silence that four earlier versions
                                              * of this probe read as 'the doorbell is ignored'.  A wait that
                                              * is too short is worse than no wait, because its result looks
                                              * like a device fault. */
constexpr unsigned kBhiPollStepUs = 500;
/* The execution environment values the gates below use.  The enumeration's order IS its numbering
 * (drivers/bus/mhi/host/internal.h:59-69: PBL 0, SBL 1, AMSS 2, RDDM 3, WFW 4, PTHRU 5, EDL 6, FP 7);
 * the two predicates this file mirrors are MHI_FW_LOAD_CAPABLE(ee) = {PBL, EDL} (:78) and
 * MHI_IN_MISSION_MODE(ee) = {AMSS, WFW, FP} (:79-80). */
constexpr uint32_t kMhiEePbl = 0;
constexpr uint32_t kMhiEeSbl = 1;
constexpr uint32_t kMhiEeEdl = 6;
/* MHI_IN_MISSION_MODE(ee): the device is already running firmware, so it did not stop in the SBL and
 * the vector table below would be offered to a stage that no longer reads it.  AMSS 2, WFW 4, FP 7. */
bool mhiInMissionMode(uint32_t ee) { return ee == 2u || ee == 4u || ee == 7u; }
/* BHIe, the SECOND doorbell.  Register offsets inside the BHIe block, same driver header as BHI's:
 * drivers/bus/mhi/common.h:75-79 (BHIE_TXVECADDR_LOW_OFFS 0x2c, TXVECADDR_HIGH_OFFS 0x30,
 * TXVECSIZE_OFFS 0x34, TXVECDB_OFFS 0x3c, TXVECSTATUS_OFFS 0x44) and the status field at :91-95
 * (GENMASK(31, 30), RESET 0x00, XFER_COMPL 0x02, ERROR 0x03).  The BLOCK base is not one of these
 * offsets: it is what the device reports at BAR0+0x2c (0x224 on this unit, the bhie= field of the m6h
 * row), and it is read at run time exactly as the BHI base is. */
constexpr uint32_t kBhieTxVecAddrLow = 0x2C;
constexpr uint32_t kBhieTxVecAddrHigh = 0x30;
constexpr uint32_t kBhieTxVecSize = 0x34;
constexpr uint32_t kBhieTxVecDb = 0x3C;
constexpr uint32_t kBhieTxVecStatus = 0x44;
constexpr uint32_t kBhieStatusXferCompl = 0x02;
constexpr uint32_t kBhieStatusError = 0x03;
/* One vector entry per segment.  The segment size is ath11k's seg_len = SZ_512K
 * (drivers/net/wireless/ath/ath11k/mhi.c:385); an entry is struct bhi_vec_entry { __le64 dma_addr;
 * __le64 size; }, 16 bytes (drivers/bus/mhi/host/internal.h:27-30); the table is the last allocation
 * mhi_alloc_bhie_table() makes (boot.c:390-406) and TXVECSIZE is that allocation's byte length
 * (mhi_fw_load_bhie(): BHIE_TXVECSIZE_OFFS <- mhi_buf->len, boot.c:234), i.e. entries * 16. */
constexpr uint32_t kBhieSegBytes = 0x80000;
constexpr uint32_t kBhieVecEntryBytes = 16;
/* 20 s for each of the two BHIe waits below, taken from the controller's own timeout rather than picked:
 * ath11k sets mhi_ctrl->timeout_ms = MHI_TIMEOUT_DEFAULT_MS (drivers/net/wireless/ath/ath11k/mhi.c:440;
 * 20000 at drivers/bus/mhi/host/mhi.h:20), which is what the vector table's completion wait uses
 * (mhi_fw_load_bhie(): msecs_to_jiffies(mhi_cntrl->timeout_ms), boot.c:244-250) and what the wait for
 * the SBL transition is bounded by (mhi_sync_power_up -> DEV_ST_TRANSITION_SBL, host/pm.c:820-831).
 * Sampled every 500 us, the step the BHI poll already uses. */
constexpr unsigned kBhiePollUs = 20000000;
constexpr unsigned kBhiePollStepUs = 500;

/* ath11k reaches the chip's SoC-side registers through a WINDOW: an access to BAR0+0x310c with the
 * enable bit and a window number, after which the register inside that window is read or written at
 * BAR0+0x80000+(offset & 0x7ffff).  ath11k's pci.c declares exactly these (ATH11K_PCI_WINDOW_REG_ADDRESS
 * 0x310c, ATH11K_PCI_WINDOW_ENABLE_BIT 0x40000000, ATH11K_PCI_WINDOW_START 0x80000,
 * ATH11K_PCI_WINDOW_RANGE_MASK 0x7ffff, WINDOW_VALUE 1), and the working same-chip port implements the
 * same mapping in its `struct W` (UniXNU-gts7xlwifi package/T970WifiProbe.cpp:694-700) with a comment
 * saying offsets above 512 KiB go through 0x310c.  This probe has never used it, which is why every
 * ath11k offset at or above 0x80000 has been out of reach: the record's own 2026-11-22 note about
 * "window-relative" offsets is this. */
constexpr uint32_t kPcieWindowSel = 0x310C;
constexpr uint32_t kPcieWindowEnable = 0x40000000u;
constexpr uint32_t kPcieWindowStart = 0x80000;
constexpr uint32_t kPcieWindowRangeMask = 0x7FFFF;
/* ath11k_pci_select_window() writes enable | ((offset >> 19) & 0x3f) and nothing else; the working port
 * does the same (T970WifiProbe.cpp:698).  An earlier draft of this probe ORed in ath11k's WINDOW_VALUE
 * (1) as well, which is a no-op for every offset used here - they all land in window 63, whose bit 0 is
 * already set - and would diverge on an even-numbered window.  Not written. */
/* The WLAN always-on registers the same port clears before its boot host interface will answer
 * (T970WifiProbe.cpp:719-730).  WLAON_QFPROM_PWR_CTRL governs the block's power: VDD4BLOW is bit 2 and
 * the port clears bit 0 with it, citing cnss2's set_wlaon_pwr_ctrl(false, false, ...).  WARM_SW_ENTRY
 * makes the chip's Q6 take the warm path into a dead loop when it is non-zero, and PCIE_Q6_COOKIE_ADDR
 * is read beside it because the two are the pair the vendor's own WAR touches. */
constexpr uint32_t kWlaonQfpromPwrCtrl = 0x1F8031C;
constexpr uint32_t kWlaonQ6CookieAddr = 0x1F80500;
constexpr uint32_t kWlaonWarmSwEntry = 0x1F80504;
constexpr uint32_t kWlaonQfpromClear = 0x5;       /* VDD4BLOW (bit 2) and bit 0 */
/* WLAON_SOC_RESET_CAUSE is ath11k's read-clear reset cause (notes/S1-src/pci.h:17, read once at
 * notes/S1-src/pci.c:229-233).  A READ CONSUMES IT: the m6t row in bhiHandoff() reads it once per boot,
 * names the consumption in the row, and never uses it as a before/after pair. */
constexpr uint32_t kWlaonSocResetCause = 0x1F8060C;
/* ath11k_mhi_clear_vector() in ath11k's pci.c, as the same port performs it (T970WifiProbe.cpp:730). */
constexpr uint32_t kMhiVectorRegs[4] = {0x360, 0x368, 0x394, 0x39C};
constexpr uint32_t kMhiCtrlReset = 2;             /* MHICTRL_RESET; clears the SYSERR a reset leaves */
/* The two registers the same port writes between the power fix and the MHI reset
 * (T970WifiProbe.cpp:713-734): PCIE_PCIE_INT_ALL_CLEAR at 0x1e08228, and PCIE_SOC_GLOBAL_RESET at 0x3008,
 * which ath11k pulses 1 -> 0 with 10 ms on each side ("10 ms is the time delay specified by the hardware
 * team").  The 2026-11-22 20:52 boot is why they are here rather than skipped: with the power fix in place
 * MHICTRL's reset bit took but never cleared (m6k mhi ctrl 00000000 -> 00000002), and the working port's
 * state machine will not start a boot loader until that bit is gone (package/MhiBoot.inc: MhiResetting
 * waits for it before start_sbl).  The pulse is the step this probe had been missing in between, and the
 * two boots that died on 0x3008 reached it with the subsystem unpowered. */
constexpr uint32_t kPcieIntAllClear = 0x1E08228;
constexpr uint32_t kPcieSocGlobalReset = 0x3008;
constexpr uint32_t kPcieSocGlobalResetV = 1;
constexpr unsigned kSocResetDelayUs = 10000;
constexpr unsigned kMhiResetPollUs = 200000;      /* how long the reset bit is given to clear itself */
constexpr unsigned kMhiResetPollStepUs = 2000;
/* How long the block is given to report READY after the interface stops answering.  The same-chip port
 * allows 20 s for the whole handoff and samples every 800 ms; this is a shorter, separate look because it
 * only decides whether the loader started, not whether it finished. */
constexpr unsigned kMhiReadyPollUs = 2000000;
constexpr unsigned kMhiReadyPollStepUs = 20000;
/* The apps SMMU's fault status, read after a failed handoff.  These are the offsets the working same-chip
 * port reads for the same purpose (UniXNU-gts7xlwifi package/T970WifiProbe.cpp:749 and :770-772:
 * wdom::r32(0x48) before and after the transfer, and its context bank's FSR at CBBASE+0x58): the global
 * fault status register itself, the faulting address, and the two syndrome registers, one of which carries
 * the stream id of the access that faulted.  A stream id of 0x1c01 with an address inside the arena means
 * the endpoint really does read this memory through the SMMU and the read failed; silence in all four means
 * either that its reads succeeded or that they never reached the SMMU at all - different answers, which is
 * why the row prints the raw registers rather than a verdict. */
constexpr uint64_t kSmmuFaultStatus = 0x48, kSmmuFaultAddress = 0x40;
constexpr uint64_t kSmmuFaultSynr0 = 0x50, kSmmuFaultSynr1 = 0x54;
/* The primary boot loader's own account of a failed boot, read through the same 0x310c window.  The
 * offsets are the working same-chip port's periph23 (UniXNU-gts7xlwifi package/T970WifiProbe.cpp:774-786),
 * taken there from cnss2's cnss_pci_dump_qca6390_sram_mem: TCSR_PBL_LOGGING, PBL_WLAN_BOOT_CFG,
 * PBL_BOOTSTRAP_STATUS, the PCie error-debug register, and then a twenty-word log buffer.  That port used
 * exactly this census to find that its device read every page of its boot loader and still failed its check
 * at stage 0x0e with code 3, and that the boot loader faulted at an address in the 0xa0000000 range - which
 * is why this probe reads them too: the device answers a failed handoff with an error code (this boot:
 * 0xef128100) and nothing else, and the log is where it explains itself.  All read-only. */
constexpr uint32_t kPblLogging = 0x1B000F8;
constexpr uint32_t kPblWlanBootCfg = 0x1E22B34;
constexpr uint32_t kPblBootstrapStatus = 0x1910008;
constexpr uint32_t kPcieBhiErrDbg2 = 0x1E0E238;
constexpr uint32_t kPblLogBase = 0x1403D58;
constexpr unsigned kPblLogWords = 20;
/* How the WLAN subsystem is woken: the command database and the applications RSC, and the four clock
 * outputs the working same-chip port turns on for the same
 * reason - T970WifiProbe.cpp:227-231, "the PMIC clock outputs the command DB lists (clk-rpmh: one word,
 * 1 = on).  The PBL runs from the chip's own oscillator, then fails 300 ms after the boot loader arrives
 * (ERRCODE ef0e0003, PBL stage 0x0e02), which fits a wait for an XO that never comes."  Which output feeds
 * QCA6390's XO is not in this unit's device tree either, so all four go on; a clock enable is idempotent
 * and cannot brown out a rail.  TCS 0 is the WiFi bring-up's by convention - package/AdspProbe.cpp:248 says
 * "the WiFi bring-up sends through TCS 0, so the two never share one", and the audio path's comment says the
 * same - but this repository has a real collision here: package/DbyCamera/DbyCamera.cpp:32 takes kArcTcs = 0
 * because its header (:8-10) believed the board had no WiFi path.  That reasoning no longer holds, and the
 * camera is the one that should move (to 2, which the audio copy nominally uses but does not run on this
 * board).  Until it does, this probe and the camera driver must not vote at the same instant; the probe runs
 * once, early, before anything opens a camera, so the exposure is a boot and not a steady state. */
/* This board's addresses, not the ones the audio copy carries: package/AdspProbe.cpp:15 states them for
 * kona - "RSC DRV 2 at 0x18220000 with TCS block at +0xd00 ... cmd-db 0x80860000" - and :57 defines them,
 * while package/AudioProbe.cpp's micRail() still holds SM8550's 0x17a20000 / 0x81c60000, which
 * package/DbyCamera/DbyCamera.cpp:8-10 records explicitly ("its RSC and cmd-db bases are still SM8550's;
 * this board is 0x18220000 / 0x80860000").  Copying the audio addresses would have voted into a window that
 * is not the RSC on this chip. */
constexpr uint64_t kCmdDb = 0x80860000, kCmdDbBytes = 0x20000;
constexpr uint64_t kAppsRsc = 0x18220000, kAppsRscBytes = 0x10000;
constexpr uint32_t kRscTcsWindow = 0xD00;
constexpr unsigned kWifiTcs = 0;
constexpr const char *kWifiClocks[4] = {"rfclka1", "rfclka3", "lnbclka2", "lnbclka3"};
/* The WLAN rails, named and priced by this tablet's own device tree rather than guessed: the cnss node
 * declares vdd-wlan-aon and vdd-wlan-dig on the same supply, then vdd-wlan-io, vdd-wlan-rfa1 and
 * vdd-wlan-rfa2, and those phandles resolve to the rpmh regulators smpa6, smpa4, smpa5 and smpc8 with the
 * voltages below (/root/dby-full.dts: the cnss node at 6270, its supply phandles 0xa8..0xab, and the
 * regulator nodes that own them - smpa6 0xe7ef0 = 950 mV, smpa4 0x1b7740 = 1800 mV, smpa5 0x1cfde0 = 1900
 * mV, smpc8 via pm8150a-s8 0x149970 = 1350 mV).  The device tree also names smpa6 outright as the WLAN
 * command-database resource (qcom,cmd_db_name = smpa6), which is the one resource the vendor driver votes
 * beside the supplies.  The working same-chip port votes four rails of its own for the same reason
 * (T970WifiProbe.cpp:145: smpa4 1800, smpa6 950, smpa5 2040, smpc8 1350) and this is the same set - the only
 * difference is smpa5's voltage, where this unit's tree says 1900 mV and the tree wins.
 *
 * Two things this table's first version was asked to say and did not.  First, attribution: the four clock
 * votes below are unchanged in content by this change, and the boot that first made them (2026-11-23 15:54)
 * showed they make no difference - so if the handoff behaves differently now it is the rails that moved, even
 * though the clock requests now follow ~8 ms of rail voting.  Second, the hazard a rail vote carries, stated
 * correctly this time: an active vote REPLACES the level the boot loader left behind rather than joining it,
 * because a level left by ABL is static hardware state and not a vote.  What makes 1900 mV safe here is
 * therefore not aggregation but the two facts around it - RPMh does aggregate concurrent active votes by
 * taking the highest, so this cannot pull a rail below what another *active* client asks for, and the only
 * other consumer of smpa5 in this device tree is the vddio supply of qcom,wil6210 (/root/dby-full.dts:6421),
 * a 60 GHz device this tablet does not carry.  If that device were fitted, this vote would change its supply
 * level and the value below would have to be reconciled with its driver rather than with cnss. */
constexpr struct {const char *name; uint32_t millivolts;} kWifiRails[4] = {
	{"smpa6", 950}, {"smpa4", 1800}, {"smpa5", 1900}, {"smpc8", 1350},
};

constexpr unsigned kMhiStateShift = 8;        /* the state / execution-environment field is 15:8 */
constexpr uint64_t kMhiWindowSpan = 0x1000;   /* one page: the stage accepts a register block of at most 0x1000 */
/* The root complex's own type-0 header.  Mainline and the same-SoC record both program it before the
 * translator is asked to do anything, and the reason is the one line UniXNU-alioth/package/alioth_pcie.c
 * records at its step for this: "without those two the address translator has nothing to translate and
 * the window reads 0xffffffff however it is programmed".  Config writes to the core's own header are
 * gated by DBI 0x8BC bit 0. */
constexpr uint32_t kDbiCommandStatus = 0x04;
constexpr uint32_t kDbiBusNumbers = 0x18;
constexpr uint32_t kDbiCommandMemIoBm = 0x7;
constexpr uint32_t kDbiBusNumbersValue = 0x00FF0100u;   /* primary 0, secondary 1, subordinate 0xff */
/* The endpoint's own configuration space, reached through the CFG0 window once it is aimed. */
constexpr uint32_t kCfgCommand = 0x04;
constexpr uint32_t kCfgBar0 = 0x10;
constexpr uint32_t kCfgBar0Value = 0x60300000u;         /* the memory window's base */
constexpr uint32_t kCfgCommandMemMaster = 0x6;          /* memory space + bus master */

/* The second translator layout, and the one this board actually answers: the viewport registers at
 * DBI + 0x900.  M4's first run read the unrolled block the device tree calls "iatu" (0x60001000) and
 * got 0xffffffff for every field, before and after programming - so on this board that window does not
 * decode, exactly as the same-SoC record warns ("dm_core and iatu both hang on their first access",
 * UniXNU-alioth/package/alioth_pcie.c:1086).  Its step_config therefore probes the viewport at
 * DBI+0x900 and programs one layout or the other; M4 does the same, and reports which answered. */
constexpr uint32_t kAtuViewport = 0x900;
constexpr uint32_t kAtuVpCtrl1 = 0x904;
constexpr uint32_t kAtuVpCtrl2 = 0x908;
constexpr uint32_t kAtuVpLowerBase = 0x90C;
constexpr uint32_t kAtuVpUpperBase = 0x910;
constexpr uint32_t kAtuVpLimit = 0x914;
constexpr uint32_t kAtuVpLowerTarget = 0x918;
constexpr uint32_t kAtuVpUpperTarget = 0x91C;


/* PARF offsets (pci-msm.c through UniXNU-alioth/package/alioth_pcie.c:487-495). */
constexpr uint32_t kParfSysCtrl = 0x00;
constexpr uint32_t kParfPhyCtrl = 0x40;
constexpr uint32_t kParfPhyRefclk = 0x4C;
constexpr uint32_t kParfDbiBase = 0x350;  /* 2.7.0 layout; 0x168 is the 2.3.2 one */
constexpr uint32_t kParfLtssm = 0x1B0;
/* LNKCTL2, the root port's link control 2: bits 3:0 are the target link speed, and the working
 * same-chip port sets them to 1 (2.5 GT/s) BEFORE it releases PERST# and enables the LTSSM, with this
 * note (UniXNU-gts7xlwifi package/T970WifiProbe.cpp:388-391): "Samsung's msm_pcie (TWRP dmesg 'PCIe RC0
 * Target GEN1 ... Current GEN1') leaves the root port's LNKCTL2 (DBI 0xa0) at 0x00010001; at the Gen2 this
 * file trained to (LNKSTA 0xb012) the PBL read the SBL and rejected it (ERRCODE ef0e0003) although DRAM
 * held the right bytes."  That is the one observation in this line's record that explains a boot loader
 * rejecting two different images with the same code, and this probe trains at Gen2 (its own m3 row prints
 * dll=b0120008, whose LNKSTA speed field - bits 19:16 - is 2), so it now asks for Gen1 the same way. */
constexpr uint32_t kDbiLinkControl2 = 0xA0;
/* DBI 0x80 is the link control/status PAIR as one 32-bit read: LNKCTL in bits 15:0 and LNKSTA in 31:16.
 * The negotiated speed is LNKSTA bits 3:0, i.e. bits 19:16 of that word, and DLLLA - which the link test
 * uses - is LNKSTA bit 13, bit 29 of the word.  The first version of this row printed `dll & 0xf` and the
 * review caught it against the probe's own evidence: dll = 0xb0120008 has 8 in the low nibble (LNKCTL's
 * ASPM control) and the negotiated 2 in nibble 4. */
constexpr uint32_t kDbiLinkSpeedShift = 16;
constexpr uint32_t kLinkSpeedGen2 = 2;

/* ELBI / DBI.  The ELBI status word is at 0xf20 + 0x08; XMLH_LINK_UP is bit 10.  DLLLA is bit 29 of
 * DBI 0x80.  (pci-msm.c:4379-4424, alioth's :967-1004.) */
constexpr uint32_t kElbiStatus = 0xF28;
constexpr uint32_t kDbiId = 0x000;
constexpr uint32_t kDbiLinkStatus = 0x080;
constexpr uint32_t kLinkUpBit = 1u << 10;
constexpr uint32_t kDlllaBit = 1u << 29;

/* TLMM per-pin layout, verified in package/DbyTouch/DbyTouch.cpp:1239-1242: CFG at +0, IN at +4,
 * stride 0x1000.  The fields the census tests come from package/alioth's own translation
 * (alioth_pcie.c:355-363): function bits [5:2], drive ((mA/2)-1) at [8:6], pull at [1:0],
 * output-enable at bit 9, and the output level as bit 1 of the IN register. */
constexpr uint32_t kPinCfg = 0x0;
constexpr uint32_t kPinIn = 0x4;
constexpr uint32_t kPinStride = 0x1000;

struct Window {
	IOMemoryMap *map;
	volatile uint32_t *va;
};

bool mapWindow(Window &w, uint64_t base, uint64_t size)
{
	IODeviceMemory *memory = IODeviceMemory::withRange(base, size);
	w.map = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
	if (memory) memory->release();
	w.va = w.map ? reinterpret_cast<volatile uint32_t *>(w.map->getVirtualAddress()) : nullptr;
	return w.va != nullptr;
}

void unmapWindow(Window &w)
{
	if (w.map) { w.map->release(); w.map = nullptr; }
	w.va = nullptr;
}

inline uint32_t rd(volatile uint32_t *base, uint32_t reg)
{
	return base[reg / 4];
}

/* A store into one of the windows above.  M1 never reaches this: only stage 2 and later call it, and
 * the reviewer's check for "reads only" is therefore now "reads only while stage < 2".  The barrier is
 * the same one package/AppleARMBacklight.cpp uses for its GCC votes. */
inline void wr(volatile uint32_t *base, uint32_t reg, uint32_t value)
{
	base[reg / 4] = value;
	__asm__ volatile("dsb sy" ::: "memory");
}

/* A2: mach_absolute_time() counts this platform's timer ticks, and the tick is not a property of the API:
 * it is whatever clock_timebase_info() reports for this SoC.  Both the conversion and the row that reports
 * it therefore read the timebase rather than assuming the 24 MHz this unit's record quotes - a hardcoded
 * numerator would be the same mistake as hardcoding the timer, one layer up.  Cached after the first call:
 * the value cannot change while the kernel runs. */
void machTimebase(uint32_t *numer, uint32_t *denom)
{
	static mach_timebase_info_data_t tb;
	static bool read;
	if (!read) {
		read = true;
		clock_timebase_info(&tb);
		if (tb.numer == 0u) tb.numer = 1u;
		if (tb.denom == 0u) tb.denom = 1u;
	}
	*numer = tb.numer;
	*denom = tb.denom;
}

/* Ticks to nanoseconds through the reported timebase.  The result is nanoseconds, not microseconds: XNU's
 * timebase_callback (osfmk/arm/rtclock.c) sets numer = timebase_den * 1e9 and denom = timebase_num, so
 * ticks * numer / denom is already absolute time in nanoseconds - the conversion absolutetime_to_nanoseconds()
 * makes, and what the m5 row below calls "ticks to nanoseconds".  Overflow is not a concern for the deltas
 * this file measures: a delta is bounded by kBhiPollUs (20 s) worth of ticks, and the multiply is done in
 * 64 bits before the divide. */
uint64_t machTicksToNs(uint64_t ticks)
{
	uint32_t numer = 1, denom = 1;
	machTimebase(&numer, &denom);
	return ticks * numer / denom;
}

bool gDone;
char *gRow;

/* One census row: printed to the console and mirrored for the page.  Rows are filled in order, so a
 * stage that stops early leaves the rows it did produce instead of an empty array. */
void row(const char *text)
{
	unsigned index = 0;
	while (index < 96 && gRow[index * 120] != '\0') index++;
	if (index < 96) {
		unsigned i = 0;
		while (text[i] != '\0' && i < 119) { gRow[index * 120 + i] = text[i]; i++; }
		gRow[index * 120 + i] = '\0';
	} else {
		/* The mirror is full.  The row still reaches the console below - that is today's only channel
		 * anyway - and this one line says why a later row is missing from the array, instead of leaving
		 * a reader to wonder. */
		static bool announced;
		if (!announced) {announced = true; kprintf("[dby-pcie] census full, page mirror stopped\n");}
	}
	kprintf("%s\n", text);
	/* Pace the serial.  Two boots in a row lost the rows that followed a burst - one of them lost the
	 * whole m6c/m7d block while the rows on either side printed, and a capture duplicated a row, which
	 * is what a CDC endpoint without flow control does when the device writes faster than the host
	 * drains.  Three milliseconds per row costs a fifth of a second across the whole probe and makes the
	 * console trustworthy again. */
	IODelay(3000);
}

/* The tile a pin lives in comes from the SoC's pin table, not from what the pad happens to contain.
 *
 * RETIRED 2026-11-21: M1 shipped with a matcher that picked the tile whose CFG matched the device
 * tree's cnss_wlan_en_active programming (gpio, 16 mA, pull-up).  On hardware it printed "none" for a
 * reason that should have been obvious in advance - that programming is what M3 writes, so before M3
 * every candidate is at its reset default - and the observation it did produce (WEST 0x0, SOUTH 0x0,
 * NORTH 0x1 for both pins) was three candidates and no answer.
 *
 * The authority is mainline drivers/pinctrl/qcom/pinctrl-sm8250.c, which carries the tile of every
 * pin (fetched 2026-11-21, 45,514 bytes; this board's own touch header already pointed at it,
 * package/DbyTouch/DbyTouchBoard.h:222-236):
 *     pinctrl-sm8250.c:1151  [20] = PINGROUP(20, NORTH, qup7, ...)        <- WLAN_EN
 *     pinctrl-sm8250.c:1152  [21] = PINGROUP(21, NORTH, qup7, ...)        <- BT_EN
 *     pinctrl-sm8250.c:1210  [79] = PINGROUP(79, NORTH, pci_e0, ...)      <- PERST#, first function pci_e0
 *     pinctrl-sm8250.c:1211  [80] = PINGROUP(80, NORTH, pci_e0, ...)      <- CLKREQ
 *     pinctrl-sm8250.c:1212  [81] = PINGROUP(81, NORTH, phase_flag, ...)  <- WAKE
 * So all five pads this area drives are in NORTH, and the 0x0 reads from WEST and SOUTH are simply
 * pins that do not exist in those tiles.  The census now prints the source tile beside the raw
 * three-tile reading, so a later reader sees both the authority and the state. */
constexpr int kPinTile[2] = {2, 2};   /* both pins are NORTH; index into kTile/kTileName */

/* ---- M2a: bring PCIe0 up from GCC alone -------------------------------------------------------
 *
 * The gate this stage exists for (spec §5 M2): PCIe0 arrives powered down (measured 2026-11-20,
 * gdscr=0x0022f001), and the question is whether the GDSC can be powered by GCC votes alone or needs
 * the vendor's rail vote first.  M2a answers that without mixing in the RPMh work:
 *
 *   1. vote the six PCIe0 branches (one register, 0x52008 bits 0..5) and the four single-bit enables;
 *   2. clear GDSCR.SW_COLLAPSE as a read-modify-write - a blind value would clear the GDSC's timing
 *      fields, which is the failure package/DbyGpuPowerProbe.cpp:5778 records for the GPU;
 *   3. poll GDSCR.PWR_ON for up to 2 ms;
 *   4. only when the GDSC reports power: release GCC_PCIE_0_BCR and GCC_PCIE_0_PHY_BCR.  Releasing a
 *      reset into an unpowered controller is the one ordering this stage refuses.
 *
 * If power is refused, every vote is written back to its snapshot, so the boot ends where it started
 * and the next stage (the rail vote) is the only new variable.
 *
 * Returns 0 powered and resets released, 2 power refused, -1 the GCC window did not map. */
int stage2a(uint32_t *gdscrAfter)
{
	Window gcc = {};
	if (!mapWindow(gcc, kGcc, kGccSpan)) return -1;

	char line[120];
	const uint32_t gdscr = rd(gcc.va, kGdscr);
	const uint32_t votesBefore = rd(gcc.va, kVotes);
	const uint32_t phyAuxBefore = rd(gcc.va, kPhyAux);
	const uint32_t refgenBefore = rd(gcc.va, kRefgen);
	const uint32_t clkrefBefore = rd(gcc.va, kClkref);
	const uint32_t tbuBefore = rd(gcc.va, kTbu);
	const uint32_t ddrssBefore = rd(gcc.va, kDdrssSfTbu);
	snprintf(line, sizeof(line), "[dby-pcie] m2 before gdscr=%08x votes=%08x clkref=%08x refgen=%08x",
	    gdscr, votesBefore, clkrefBefore, refgenBefore);
	row(line);

	/* One register carries all six branch votes (mainline gcc-sm8250.c:1615-1704); the other four are
	 * their own enable registers and halt in place. */
	wr(gcc.va, kVotes, votesBefore | 0x3Fu);
	wr(gcc.va, kPhyAux, phyAuxBefore | 1u);
	wr(gcc.va, kRefgen, refgenBefore | 1u);
	wr(gcc.va, kClkref, clkrefBefore | 1u);
	wr(gcc.va, kTbu, tbuBefore | 1u);
	wr(gcc.va, kDdrssSfTbu, ddrssBefore | 1u);
	snprintf(line, sizeof(line), "[dby-pcie] m2 voted votes=%08x clkref=%08x refgen=%08x tbu=%08x phyaux=%08x ddrss=%08x",
	    rd(gcc.va, kVotes), rd(gcc.va, kClkref), rd(gcc.va, kRefgen), rd(gcc.va, kTbu),
	    rd(gcc.va, kPhyAux), rd(gcc.va, kDdrssSfTbu));
	row(line);
	/* The halt registers again, after the votes: the snapshot row above is the "before", and §5's M2a
	 * verdict ("a halt that stays asserted names which leaf is still off") cannot be read from it. */
	snprintf(line, sizeof(line), "[dby-pcie] m2 halt %08x %08x %08x %08x %08x %08x",
	    rd(gcc.va, kHalts[0]), rd(gcc.va, kHalts[1]), rd(gcc.va, kHalts[2]),
	    rd(gcc.va, kHalts[3]), rd(gcc.va, kHalts[4]), rd(gcc.va, kHalts[5]));
	row(line);

	uint32_t now = gdscr;
	unsigned waited = 0;
	if ((gdscr & kGdscPwrOn) == 0) {
		wr(gcc.va, kGdscr, gdscr & ~kGdscSwCollapse);
		IODelay(1);
		for (;;) {
			now = rd(gcc.va, kGdscr);
			if ((now & kGdscPwrOn) != 0 || waited >= kGdscPollUs) break;
			IODelay(10);
			waited += 10;
		}
	} else {
		now = gdscr;
	}
	*gdscrAfter = now;
	const bool powered = (now & kGdscPwrOn) != 0;
	snprintf(line, sizeof(line), "[dby-pcie] m2 gdsc after=%08x pwron=%u waited=%uus",
	    now, powered ? 1u : 0u, waited);
	row(line);

	int rc = 0;
	if (!powered) {
		wr(gcc.va, kVotes, votesBefore);
		wr(gcc.va, kPhyAux, phyAuxBefore);
		wr(gcc.va, kRefgen, refgenBefore);
		wr(gcc.va, kClkref, clkrefBefore);
		wr(gcc.va, kTbu, tbuBefore);
		wr(gcc.va, kDdrssSfTbu, ddrssBefore);
		/* GDSCR goes back as well, and this is the point the review caught: restoring only the votes
		 * leaves SW_COLLAPSE clear, so the GDSC keeps asking for power on rails nobody voted for the
		 * rest of the boot - the opposite of "the boot ends where it started".  The snapshot value is
		 * written back verbatim, timing fields included. */
		wr(gcc.va, kGdscr, gdscr);
		rc = 2;
		row("[dby-pcie] m2 power refused, votes and gdscr restored, resets untouched (M2b: rail vote)");
	} else {
		wr(gcc.va, kPcieBcr, rd(gcc.va, kPcieBcr) & ~1u);
		wr(gcc.va, kPciePhyBcr, rd(gcc.va, kPciePhyBcr) & ~1u);
		snprintf(line, sizeof(line), "[dby-pcie] m2 resets bcr=%08x phybcr=%08x released",
		    rd(gcc.va, kPcieBcr), rd(gcc.va, kPciePhyBcr));
		row(line);
	}
	unmapWindow(gcc);
	return rc;
}

/* One pad, written in the order that avoids a glitch: the output level first (the pad is still an
 * input, so the level is only latched), then CFG with output-enable, then a read-back compared under
 * the mask of the fields this code owns.  package/DbyTouch/DbyTouch.cpp:1505-1521 is the same shape -
 * mask what you own, keep the rest, verify what came back - and the review of this stage asked for it
 * because a blanket CFG write with OE set first can drive a pad for the instants between the two
 * writes, which for an active-low PERST# is a reset pulse nobody asked for.
 *
 * Returns true when the read-back matches; on a mismatch `got` carries what the register holds. */
constexpr uint32_t kPadOwnedMask = 0x3FFu;   /* func [5:2], drive [8:6], pull [1:0], OE bit 9 */

bool padWrite(Window &tile, int pin, uint32_t cfg, uint32_t level, uint32_t *got)
{
	const uint32_t base = static_cast<uint32_t>(pin) * kPinStride;
	if (level != 0) wr(tile.va, base + kPinIn, kPadOut);
	else wr(tile.va, base + kPinIn, 0);
	wr(tile.va, base + kPinCfg, cfg);
	*got = rd(tile.va, base + kPinCfg);
	return (*got & kPadOwnedMask) == (cfg & kPadOwnedMask);
}

/* ---- M3: pads, PHY, LTSSM -----------------------------------------------------------------------
 *
 * M2a released the resets but the link cannot train without the PHY programming, so this stage is
 * three steps in the vendor's order (pci-msm's msm_pcie_enable): pads up (WLAN_EN high, then PERST#
 * released), the 99-write PHY sequence from this board's own tree, then LTSSM enabled with the link
 * polled on ELBI bit 10.  Only when the link reports up are the identification registers read - the
 * same guard M1 uses, because that is the access that hung alioth with the pipe clock off.
 *
 * Returns 0 when the link came up and the DBI ID was read, 3 when it did not within 100 ms (the pads
 * are then returned to their sleep levels so the tablet does not sit with a powered, unclocked
 * endpoint), -1 when a window did not map. */
int stage3a(uint32_t *dbiId, uint32_t *dllla, uint32_t *barSocHw)
{
	*dbiId = 0;
	*dllla = 0;
	*barSocHw = 0;

	Window north = {}, phy = {}, parf = {}, dbi = {}, gcc = {};
	char line[120];
	if (!mapWindow(north, kTile[kPinTile[0]], kTileSpan)) return -1;
	if (!mapWindow(gcc, kGcc, kGccSpan)) {unmapWindow(north); return -1;}
	if (!mapWindow(phy, kPhy, kPhySpan)) {unmapWindow(north); unmapWindow(gcc); return -1;}
	if (!mapWindow(parf, kParf, kParfSpan)) {unmapWindow(north); unmapWindow(phy); unmapWindow(gcc); return -1;}
	if (!mapWindow(dbi, kDbi, kDbiSpan)) {unmapWindow(north); unmapWindow(phy); unmapWindow(parf); unmapWindow(gcc); return -1;}

	/* ---- 1. WLAN_EN, the vendor's 1 ms, then the device tree's ep-latency --------------------
	 * The order is the vendor's (cnss2/power.c then pci-msm.c): the radio's enable goes high, the
	 * controller is brought up, and PERST# is released only after qcom,ep-latency = <10> ms has
	 * passed.  M3 released PERST# after 1 ms and the link stopped in LTSSM state 7 - config but
	 * never L0 - which is what this wait is for. */
	const uint32_t cfg20 = kPadFuncGpio | kPadDrive16 | kPadPullUp | kPadOutputEnable;
	const uint32_t cfg79 = kPadFuncGpio | kPadDrive2 | kPadPullDown | kPadOutputEnable;
	uint32_t got20 = 0, got79 = 0;
	if (!padWrite(north, 20, cfg20, kPadOut, &got20)) {
		snprintf(line, sizeof(line), "[dby-pcie] m3 pad20 mismatch want=%08x got=%08x",
		    cfg20 & kPadOwnedMask, got20 & kPadOwnedMask);
		row(line);
		unmapWindow(dbi); unmapWindow(parf); unmapWindow(phy); unmapWindow(north); unmapWindow(gcc);
		return -7;
	}
	IODelay(kWlanEnableDelayUs);       /* cnss2's WLAN_ENABLE_DELAY, 1000 us */
	IODelay(kEpLatencyUs);             /* the device tree's qcom,ep-latency, 10 ms */
	IODelay(kPwupDelayUs);             /* pwrseq's pwup_delay_ms = 60, see kPwupDelayUs */
	snprintf(line, sizeof(line), "[dby-pcie] m3 wlan_en high, ep-latency %uus pwup %uus waited",
	    kEpLatencyUs, kPwupDelayUs);
	row(line);

	/* ---- 2. the controller's own initialisation --------------------------------------------- */
	/* GCC_PCIE_0_BCR is not re-toggled here: stage2a released it after the GDSC came up, and the
	 * same-SoC record's init block does not touch it either, so re-asserting it would add a variable
	 * this stage is not measuring. */
	wr(parf.va, kParfDeviceType, 4u);                       /* root complex */
	/* These two are GCC registers (gcc_pcie0_phy_refgen_clk_src's RCG), NOT PARF PHY registers:
	 * the same-SoC record writes them through its GCC window (UniXNU-alioth/package/alioth_pcie.c:777-778),
	 * and aiming them at the 4 KB PHY mapping would have stored ~0x6F018 bytes past it. */
	wr(gcc.va, kGccRefgenCfg, kGccRefgenCfgValue);          /* 100 MHz reference */
	wr(gcc.va, kGccRefgenRootEn, kGccRefgenRootEnValue);
	IODelay(2000);
	wr(parf.va, kParfPhyCtrlReg, rd(parf.va, kParfPhyCtrlReg) & ~1u);
	wr(parf.va, kParfPhyRefclkReg, rd(parf.va, kParfPhyRefclkReg) & ~(1u << 12));
	wr(parf.va, kParfPmCtrl, rd(parf.va, kParfPmCtrl) & ~(1u << 5));
	wr(parf.va, kParfDbiBase, 0u);
	const uint32_t dbiBase = rd(parf.va, kParfDbiBase);
	wr(parf.va, kParfSysCtrl, (rd(parf.va, kParfSysCtrl) & ~(1u << 29)) | (1u << 6) | (1u << 1));
	wr(parf.va, kParfSlvAddrSpace, kParfSlvAddrSpaceValue);
	wr(parf.va, kParfMhiClkReset, rd(parf.va, kParfMhiClkReset) | (1u << 4));
	wr(parf.va, kParfAxiMstrWrHalt, rd(parf.va, kParfAxiMstrWrHalt) | (1u << 31));
	wr(parf.va, kParfIntAllMask, 0u);
	wr(parf.va, kParfIntAllClear, 0xffffffffu);
	{
		/* HarmonyOS 4.2 DT: qcom,smmu-sid-base=<0x1c00>, iommu-map=<0x100 ... 0x1c01 0x01>.
		 * Program PARF BDF-to-SID table (0x2000) and clear bypass in PARF_BDF_TO_SID_CFG (0x2c00)
		 * so endpoint 01:00.0 (BDF 0x0100) tags upstream DMA with SID 0x1c01. */
		constexpr uint32_t kParfBdfToSidTable = 0x2000u;
		constexpr uint32_t kParfBdfToSidCfg = 0x2c00u;
		uint8_t crc = 0;
		const uint8_t bdfBytes[2] = {0x01u, 0x00u};
		for (uint8_t byte : bdfBytes) {
			crc ^= byte;
			for (int bit = 0; bit < 8; ++bit)
				crc = (crc & 0x80u) ? static_cast<uint8_t>((crc << 1) ^ 7u)
				                    : static_cast<uint8_t>(crc << 1);
		}
		const uint32_t cfgBefore = rd(parf.va, kParfBdfToSidCfg);
		const uint32_t entryBefore = rd(parf.va, kParfBdfToSidTable + 4u * crc);
		for (unsigned i = 0; i < 256u; ++i) wr(parf.va, kParfBdfToSidTable + 4u * i, 0u);
		wr(parf.va, kParfBdfToSidCfg, cfgBefore & ~1u);
		wr(parf.va, kParfBdfToSidTable + 4u * crc, (0x100u << 16) | (1u << 8));
		snprintf(line, sizeof(line), "[dby-pcie] m3 sid_tbl cfg=%08x->%08x crc=%02x entry=%08x->%08x",
		    cfgBefore, rd(parf.va, kParfBdfToSidCfg), static_cast<unsigned>(crc),
		    entryBefore, rd(parf.va, kParfBdfToSidTable + 4u * crc));
		row(line);
	}
	snprintf(line, sizeof(line), "[dby-pcie] m3 parf dev=%x sys=%08x refclk=%08x dbi_base=%08x slv=%08x",
	    rd(parf.va, kParfDeviceType), rd(parf.va, kParfSysCtrl), rd(parf.va, kParfPhyRefclkReg),
	    dbiBase, rd(parf.va, kParfSlvAddrSpace));
	row(line);
	if (dbiBase != 0) {
		/* The same-SoC record stops here for a reason (alioth_pcie.c:807-815): with a non-zero base
		 * in 0x350 the DBI window is not aimed at the core's own 4 KB, so every later DBI access is an
		 * unaimed read that no timeout can catch.  Restore the pads and say which offset is real. */
		uint32_t got = 0;
		(void)padWrite(north, 20, kPadFuncGpio | kPadDrive2 | kPadPullDown | kPadOutputEnable, 0, &got);
		snprintf(line, sizeof(line), "[dby-pcie] m3 dbi_base did not take zero (reads %08x), training skipped",
		    dbiBase);
		row(line);
		unmapWindow(dbi); unmapWindow(parf); unmapWindow(phy); unmapWindow(north); unmapWindow(gcc);
		return 4;
	}

	/* ---- 3. the PHY sequence, verbatim from the device tree -------------------------------- */
	for (unsigned i = 0; i < kDbyPciePhySeqCount; i++) {
		wr(phy.va, kDbyPciePhySeq[i].offset, kDbyPciePhySeq[i].value);
		if (kDbyPciePhySeq[i].delay != 0) IODelay(kDbyPciePhySeq[i].delay);
	}
	snprintf(line, sizeof(line), "[dby-pcie] m3 phy count=%u first=%03x:%02x last=%03x:%02x",
	    kDbyPciePhySeqCount, kDbyPciePhySeq[0].offset, kDbyPciePhySeq[0].value,
	    kDbyPciePhySeq[kDbyPciePhySeqCount - 1].offset, kDbyPciePhySeq[kDbyPciePhySeqCount - 1].value);
	row(line);

	/* ---- 4. PERST# released, 2 ms ---------------------------------------------------------- */
	if (!padWrite(north, 79, cfg79, kPadOut, &got79)) {
		snprintf(line, sizeof(line), "[dby-pcie] m3 pad79 mismatch want=%08x got=%08x",
		    cfg79 & kPadOwnedMask, got79 & kPadOwnedMask);
		row(line);
		(void)padWrite(north, 79, cfg79, 0, &got79);
		(void)padWrite(north, 20, kPadFuncGpio | kPadDrive2 | kPadPullDown | kPadOutputEnable, 0, &got20);
		unmapWindow(dbi); unmapWindow(parf); unmapWindow(phy); unmapWindow(north); unmapWindow(gcc);
		return -7;
	}
	IODelay(kPerstDelayUs);
	snprintf(line, sizeof(line), "[dby-pcie] m3 pads gpio20=%08x/%08x gpio79=%08x/%08x",
	    rd(north.va, 20u * kPinStride + kPinCfg), rd(north.va, 20u * kPinStride + kPinIn),
	    rd(north.va, 79u * kPinStride + kPinCfg), rd(north.va, 79u * kPinStride + kPinIn));
	row(line);

	/* ---- 5. the vendor's DBI training words, then LTSSM ------------------------------------ */
	uint32_t value = rd(dbi.va, kDbiGen3Gen2Ctrl);
	wr(dbi.va, kDbiGen3Gen2Ctrl, (value & ~0x1F00u) | (1u << 8));
	value = rd(dbi.va, kDbiGen3EqControl);
	wr(dbi.va, kDbiGen3EqControl, value | 0x20u);
	value = rd(dbi.va, kDbiGen3Related);
	wr(dbi.va, kDbiGen3Related, value & ~1u);
	value = rd(dbi.va, kDbiGen3MiscControl);
	wr(dbi.va, kDbiGen3MiscControl, value | 1u);
	wr(dbi.va, kDbiSpcieCap, kDbiCorePreset);
	wr(dbi.va, kDbiGen3MiscControl, value & ~1u);
	value = rd(dbi.va, kDbiDeviceControlStatus);
	wr(dbi.va, kDbiDeviceControlStatus, (value & ~0x7000u) | (kDbiTlpRdSize << 12));
	snprintf(line, sizeof(line), "[dby-pcie] m3 dbi gen2=%08x eq=%08x misc=%08x devctl=%08x",
	    rd(dbi.va, kDbiGen3Gen2Ctrl), rd(dbi.va, kDbiGen3EqControl),
	    rd(dbi.va, kDbiGen3MiscControl), rd(dbi.va, kDbiDeviceControlStatus));
	row(line);

	/* Ask for Gen1 before the link trains, and say what the register held first: a port already at
	 * 0x00010001 needs no change and that reading is itself the answer to "was this the difference". */
	const uint32_t lnkctl2Before = rd(dbi.va, kDbiLinkControl2);
	if ((lnkctl2Before & 0xFu) != kLinkSpeedGen2) {
		wr(dbi.va, kDbiLinkControl2, (lnkctl2Before & ~0xFu) | kLinkSpeedGen2);
	}
	snprintf(line, sizeof(line), "[dby-pcie] m3 lnkctl2 %08x -> %08x (target Gen2)",
	    lnkctl2Before, rd(dbi.va, kDbiLinkControl2));
	row(line);

	const uint32_t ltssmBefore = rd(parf.va, kParfLtssm);
	wr(parf.va, kParfLtssm, ltssmBefore | (1u << 8));
	unsigned waited = 0;
	uint32_t elbi = rd(dbi.va, kElbiStatus);
	uint32_t id = 0, dll = 0;
	bool up = false;
	for (;;) {
		elbi = rd(dbi.va, kElbiStatus);
		/* ELBI first, and the DBI reads only once it reports XMLH_LINK_UP: this file's own guard two
		 * places up says a DBI access with the pipe clock off is what hung alioth, and no poll bound
		 * can rescue a read that never returns. */
		if ((elbi & kLinkUpBit) != 0) {
			dll = rd(dbi.va, kDbiLinkStatus);
			id = rd(dbi.va, kDbiId);
			/* The vendor's three checks, pci-msm.c:4416-4424: ELBI link-up, DBI DLLLA, and a real
			 * vendor/device word rather than the all-ones a silent bus returns. */
			up = (dll & kDlllaBit) != 0 && id != 0xFFFFFFFFu && id != 0;
		}
		if (up || waited >= kLinkPollUs) break;
		IODelay(kLinkPollStepUs);
		waited += kLinkPollStepUs;
	}
	snprintf(line, sizeof(line), "[dby-pcie] m3 ltssm %x->%x elbi=%08x dll=%08x id=%08x up=%u spd=%u waited=%uus",
	    ltssmBefore, rd(parf.va, kParfLtssm), elbi, dll, id, up ? 1u : 0u,
	    (dll >> kDbiLinkSpeedShift) & 0xFu, waited);
	row(line);

	int rc = 3;
	if (up) {
		*dbiId = id;
		*dllla = (dll & kDlllaBit) ? 1u : 0u;
		Window bar = {};
		if (mapWindow(bar, 0x60300000u, 0x1000)) {
			*barSocHw = rd(bar.va, 0x224);
			unmapWindow(bar);
		}
		snprintf(line, sizeof(line), "[dby-pcie] m3 dbi id=%08x dllla=%u bar0_soc_hw=%08x major=%u",
		    *dbiId, *dllla, *barSocHw, (*barSocHw >> 8) & 0xFu);
		row(line);
		rc = 0;
	} else {
		uint32_t got = 0;
		(void)padWrite(north, 79, cfg79, 0, &got);
		(void)padWrite(north, 20, kPadFuncGpio | kPadDrive2 | kPadPullDown | kPadOutputEnable, 0, &got);
		wr(parf.va, kParfLtssm, ltssmBefore);
		snprintf(line, sizeof(line), "[dby-pcie] m3 no link in 100 ms, pads low and ltssm=%x restored",
		    rd(parf.va, kParfLtssm));
		row(line);
	}
	unmapWindow(dbi);
	unmapWindow(parf);
	unmapWindow(phy);
	unmapWindow(north);
	unmapWindow(gcc);
	return rc;
}


/* ---- M4: program the outbound windows and identify the endpoint ---------------------------------
 *
 * M3b proved the link trains, but every read past the link still returned all-ones because the address
 * translator had never been programmed: BAR0 at 0x60300000 was not aimed at anything and the DBI ID
 * read 0x010b17cb, the DWC core's own pre-configuration ID, not the endpoint's.  This stage programs
 * two outbound regions - the memory window that covers BAR0 and a CFG0 region that turns the conf
 * window (0x60100000) into the endpoint's configuration space - and then reads what only a real
 * endpoint can answer: the vendor/device word (17cb:1101 for a QCA6390), its class code, and BAR0's
 * TCSR_SOC_HW_VERSION, whose major field must be 2 for ath11k.
 *
 * Returns 0 when the config space answered with a real vendor id, 5 when it stayed all-ones (the
 * window or the endpoint is not answering), -1 when a window did not map. */
/* Program one outbound region in whichever layout answered.  `viewport` selects DBI+0x900 (one region
 * at a time, selected by the index register) or the unrolled block at 0x60001000 (index << 9).  In
 * both layouts: CTRL2 = 0 first (bit 31 is the enable), then base/limit/target, then the type, then
 * enable, and LIMIT is the region's last address, not its size. */
void atuProgram(Window &atu, Window &dbi, bool viewport, uint32_t index, uint32_t type,
    uint32_t hostBase, uint32_t hostSpan, uint32_t target)
{
	const uint32_t base = viewport ? 0 : index * kAtuRegionStride;
	volatile uint32_t *w = viewport ? dbi.va : atu.va;
	const uint32_t off = viewport ? kAtuViewport : 0;
	const uint32_t ctrl1 = viewport ? kAtuVpCtrl1 : kAtuCtrl1;
	const uint32_t ctrl2 = viewport ? kAtuVpCtrl2 : kAtuCtrl2;
	const uint32_t lowerBase = viewport ? kAtuVpLowerBase : kAtuLowerBase;
	const uint32_t upperBase = viewport ? kAtuVpUpperBase : kAtuUpperBase;
	const uint32_t limit = viewport ? kAtuVpLimit : kAtuLimit;
	const uint32_t lowerTarget = viewport ? kAtuVpLowerTarget : kAtuLowerTarget;
	const uint32_t upperTarget = viewport ? kAtuVpUpperTarget : kAtuUpperTarget;

	if (viewport) {
		wr(w, off, index);            /* the viewport selects the region */
		wr(w, ctrl2, 0);
		wr(w, ctrl1, 0);
		wr(w, lowerBase, hostBase);
		wr(w, upperBase, 0);
		wr(w, limit, hostBase + hostSpan - 1);
		wr(w, lowerTarget, target);
		wr(w, upperTarget, 0);
		wr(w, ctrl1, type);
		wr(w, ctrl2, kAtuEnable);
		return;
	}
	wr(w, base + kAtuCtrl2, 0);
	wr(w, base + kAtuCtrl1, 0);
	wr(w, base + kAtuLowerBase, hostBase);
	wr(w, base + kAtuUpperBase, 0);
	wr(w, base + kAtuLimit, hostBase + hostSpan - 1);
	wr(w, base + kAtuLowerTarget, target);
	wr(w, base + kAtuUpperTarget, 0);
	wr(w, base + kAtuCtrl1, type);
	wr(w, base + kAtuCtrl2, kAtuEnable);
}

/* Whether the rails and clocks were actually voted before the chip was enabled; the probe's entry point
 * prints a row when they were not, because the boot continues either way. */
bool gPowerVoted;

/* Which iATU layout answered in M4: false = the unrolled block at 0x60001000, true = the one-region
 * viewport at DBI+0x900.  The doorbell's inbound window has to be written in the same layout. */
bool gAtuViewport;

/* Which inbound region this boot's probe programmed, or -1 when it wrote nothing.  The handoff rows in
 * dby_bhi_iova_prepare()/dby_bhi_iova_setup() report it: after this round those rows can no longer say
 * "owner=none" on a boot where the probe owns the window. */
int32_t gAtuInboundRegion = -1;

/* Program one INBOUND region: the window the endpoint uses when IT reads host memory.  The only caller
 * passes viewport=false, because the direction bit that selects INBOUND in the viewport layout has never
 * been exercised on this core (see the block in bhiHandoff); the viewport branch is kept so the two
 * layouts stay side by side, not because it is trusted.  Same register
 * order as atuProgram(), but LOWER_BASE/LIMIT are the PCI (device-side) address range and
 * LOWER_TARGET is the system address it is translated to.  Identity here on purpose: the address the
 * device is handed in BHI_IMGADDR is the arena's physical address, so the two are the same number and
 * a wrong mapping cannot hide behind a second translation.  Returns true when the region reads back
 * enabled with the target it was given. */
bool atuProgramInbound(Window &atu, Window &dbi, bool viewport, uint32_t index, uint32_t pciBase,
    uint32_t span, uint32_t sysBase)
{
	if (viewport) {
		/* PCIE_ATU_REGION_INBOUND is bit 31 of the viewport index (mainline pcie-designware.h). */
		wr(dbi.va, kAtuViewport, index | 0x80000000u);
		wr(dbi.va, kAtuVpCtrl2, 0);
		wr(dbi.va, kAtuVpCtrl1, 0);
		wr(dbi.va, kAtuVpLowerBase, pciBase);
		wr(dbi.va, kAtuVpUpperBase, 0);
		wr(dbi.va, kAtuVpLimit, pciBase + span - 1);
		wr(dbi.va, kAtuVpLowerTarget, sysBase);
		wr(dbi.va, kAtuVpUpperTarget, 0);
		wr(dbi.va, kAtuVpCtrl1, kAtuTypeMem);
		wr(dbi.va, kAtuVpCtrl2, kAtuEnable);
		return (rd(dbi.va, kAtuVpCtrl2) & kAtuEnable) != 0 && rd(dbi.va, kAtuVpLowerTarget) == sysBase;
	}
	const uint32_t base = kAtuInboundOffset + index * kAtuRegionStride;
	wr(atu.va, base + kAtuCtrl2, 0);
	wr(atu.va, base + kAtuCtrl1, 0);
	wr(atu.va, base + kAtuLowerBase, pciBase);
	wr(atu.va, base + kAtuUpperBase, 0);
	wr(atu.va, base + kAtuLimit, pciBase + span - 1);
	wr(atu.va, base + kAtuLowerTarget, sysBase);
	wr(atu.va, base + kAtuUpperTarget, 0);
	wr(atu.va, base + kAtuCtrl1, kAtuTypeMem);
	wr(atu.va, base + kAtuCtrl2, kAtuEnable);
	return (rd(atu.va, base + kAtuCtrl2) & kAtuEnable) != 0 && rd(atu.va, base + kAtuLowerTarget) == sysBase;
}

int stage4a(uint32_t *cfgId, uint32_t *cfgClass, uint32_t *socHw)
{
	*cfgId = 0;
	*cfgClass = 0;
	*socHw = 0;

	Window atu = {}, mem = {}, conf = {}, parf = {}, dbi = {};
	char line[120];
	if (!mapWindow(atu, kAtuWindow, kAtuWindowSpan)) return -1;
	if (!mapWindow(parf, kParf, kParfSpan)) {unmapWindow(atu); return -1;}
	if (!mapWindow(dbi, kDbi, kDbiSpan)) {unmapWindow(atu); unmapWindow(parf); return -1;}
	if (!mapWindow(conf, kConfWindow, kConfWindowSpan)) {
		unmapWindow(atu); unmapWindow(parf); unmapWindow(dbi); return -1;
	}
	if (!mapWindow(mem, kMemWindow, kMemWindowSpan)) {
		unmapWindow(atu); unmapWindow(parf); unmapWindow(dbi); unmapWindow(conf); return -1;
	}

	/* 1. Tell the core where its iATU CSRs live (mainline qcom_pcie_configure_dbi_atu_base(),
	 * pcie-qcom.c:446-459); nothing on this boot has written it. */
	wr(parf.va, kParfAtuBase, static_cast<uint32_t>(kAtuWindow & 0xFFFFFFFFu));
	wr(parf.va, kParfAtuBaseHi, static_cast<uint32_t>(kAtuWindow >> 32));

	/* 2. Which layout answers.  The vendor's own test reads the viewport register and treats
	 * 0xffffffff as "unrolled", but on this board the unrolled window itself reads 0xffffffff, so
	 * the probe below is empirical: program a region each way and see which one reads back. */
	const uint32_t vpProbe = rd(dbi.va, kAtuViewport);
	const uint32_t unrolledProbe = rd(atu.va, kAtuCtrl1);
	snprintf(line, sizeof(line), "[dby-pcie] m4 atu probe vp=%08x unrolled=%08x", vpProbe, unrolledProbe);
	row(line);

	const uint32_t memBase = static_cast<uint32_t>(kMemWindow & 0xFFFFFFFFu);
	const uint32_t memSpan = static_cast<uint32_t>(kMemWindowSpan);
	const uint32_t confBase = static_cast<uint32_t>(kConfWindow & 0xFFFFFFFFu);
	const uint32_t confSpan = static_cast<uint32_t>(kConfWindowSpan);

	/* Region 0 = the memory window.  Try the viewport layout first: it is the one that answered on
	 * the same-SoC board, and the unrolled block is the one this board just read as all ones. */
	atuProgram(atu, dbi, true, 0, kAtuTypeMem, memBase, memSpan, memBase);
	bool viewport = rd(dbi.va, kAtuVpLowerBase) == memBase && (rd(dbi.va, kAtuVpCtrl2) & kAtuEnable) != 0;
	if (!viewport) {
		atuProgram(atu, dbi, false, 0, kAtuTypeMem, memBase, memSpan, memBase);
	}
	const bool unrolled = !viewport && rd(atu.va, kAtuLowerBase) == memBase && (rd(atu.va, kAtuCtrl2) & kAtuEnable) != 0;
	snprintf(line, sizeof(line), "[dby-pcie] m4 atu layout vp=%u unrolled=%u", viewport ? 1u : 0u,
	    unrolled ? 1u : 0u);
	row(line);

	/* 2b. Neither layout answered, which on this board is a real possibility: the unrolled window is
	 * the device tree's `iatu` and it reads all ones, and DBI+0x900 reads all ones too.  Mainline's
	 * qcom_pcie_configure_dbi_atu_base() writes four PARF registers for this IP generation
	 * (pcie-qcom.c:440-465) - DBI_BASE_ADDR_V2/_HI with the DBI's physical address and
	 * SLV_ADDR_SPACE_SIZE_V2/_HI - and this boot has only ever written 0x350 = 0, because that is
	 * what the same-SoC record found made ELBI work.  Attempt C therefore re-points the pair the way
	 * mainline does and retries both layouts, restoring the previous values if it still fails. */
	bool vpC = false, unrolledC = false;
	if (!viewport && !unrolled) {
		const uint32_t dbiBefore = rd(parf.va, kParfDbiBase);
		const uint32_t dbiHiBefore = rd(parf.va, kParfDbiBaseHi);
		const uint32_t slvBefore = rd(parf.va, kParfSlvSize);
		const uint32_t slvHiBefore = rd(parf.va, kParfSlvSizeHi);
		wr(parf.va, kParfDbiBase, static_cast<uint32_t>(kDbi & 0xFFFFFFFFu));
		wr(parf.va, kParfDbiBaseHi, 0);
		wr(parf.va, kParfSlvSize, 0);
		wr(parf.va, kParfSlvSizeHi, kParfSlvSizeValueHi);
		snprintf(line, sizeof(line), "[dby-pcie] m4 atu retry dbi_base=%08x slv=%08x/%08x",
		    rd(parf.va, kParfDbiBase), rd(parf.va, kParfSlvSize), rd(parf.va, kParfSlvSizeHi));
		row(line);
		atuProgram(atu, dbi, true, 0, kAtuTypeMem, memBase, memSpan, memBase);
		vpC = rd(dbi.va, kAtuVpLowerBase) == memBase && (rd(dbi.va, kAtuVpCtrl2) & kAtuEnable) != 0;
		if (!vpC) {
			atuProgram(atu, dbi, false, 0, kAtuTypeMem, memBase, memSpan, memBase);
			unrolledC = rd(atu.va, kAtuLowerBase) == memBase && (rd(atu.va, kAtuCtrl2) & kAtuEnable) != 0;
		}
		snprintf(line, sizeof(line), "[dby-pcie] m4 atu retry layout vp=%u unrolled=%u",
		    vpC ? 1u : 0u, unrolledC ? 1u : 0u);
		row(line);
		if (!vpC && !unrolledC) {
			wr(parf.va, kParfDbiBase, dbiBefore);
			wr(parf.va, kParfDbiBaseHi, dbiHiBefore);
			wr(parf.va, kParfSlvSize, slvBefore);
			wr(parf.va, kParfSlvSizeHi, slvHiBefore);
			row("[dby-pcie] m4 no translator layout answered, config read skipped");
			unmapWindow(mem); unmapWindow(conf); unmapWindow(dbi); unmapWindow(parf); unmapWindow(atu);
			return 5;
		}
	}
	const bool useViewport = viewport || vpC;
	gAtuViewport = useViewport;
	snprintf(line, sizeof(line), "[dby-pcie] m4 atu mem ctrl2=%08x base=%08x limit=%08x",
	    useViewport ? rd(dbi.va, kAtuVpCtrl2) : rd(atu.va, kAtuCtrl2),
	    useViewport ? rd(dbi.va, kAtuVpLowerBase) : rd(atu.va, kAtuLowerBase),
	    useViewport ? rd(dbi.va, kAtuVpLimit) : rd(atu.va, kAtuLimit));
	row(line);

	/* Region 1 = CFG0 for bus 1 device 0 function 0 at the conf window. */
	atuProgram(atu, dbi, useViewport, 1, kAtuTypeCfg0, confBase, confSpan, kEndpointBusDevFn);
	const uint32_t cfgCtrl2 = useViewport ? rd(dbi.va, kAtuVpCtrl2) : rd(atu.va, 1 * kAtuRegionStride + kAtuCtrl2);
	snprintf(line, sizeof(line), "[dby-pcie] m4 atu cfg ctrl2=%08x base=%08x limit=%08x",
	    cfgCtrl2, useViewport ? rd(dbi.va, kAtuVpLowerBase) : rd(atu.va, 1 * kAtuRegionStride + kAtuLowerBase),
	    useViewport ? rd(dbi.va, kAtuVpLimit) : rd(atu.va, 1 * kAtuRegionStride + kAtuLimit));
	row(line);
	if ((cfgCtrl2 & kAtuEnable) == 0) {
		row("[dby-pcie] m4 the cfg window did not enable, config read skipped");
		unmapWindow(mem); unmapWindow(conf); unmapWindow(dbi); unmapWindow(parf); unmapWindow(atu);
		return 5;
	}

	/* 3. The root complex's own type-0 header.  Without a command word and bus numbers the
	 * translator has nothing to translate, whatever the windows say.  DBI 0x8BC bit 0 unlocks the
	 * write and is put back; 0x18 keeps its top byte, as the vendor's dw_pcie_setup_rc does. */
	const uint32_t miscBefore = rd(dbi.va, kDbiGen3MiscControl);
	wr(dbi.va, kDbiGen3MiscControl, miscBefore | 1u);
	const uint32_t rcCmd = rd(dbi.va, kDbiCommandStatus);
	wr(dbi.va, kDbiCommandStatus, (rcCmd & 0xFFFF0000u) | kDbiCommandMemIoBm);
	const uint32_t rcBus = rd(dbi.va, kDbiBusNumbers);
	wr(dbi.va, kDbiBusNumbers, (rcBus & 0xFF000000u) | kDbiBusNumbersValue);
	wr(dbi.va, kDbiGen3MiscControl, miscBefore);
	snprintf(line, sizeof(line), "[dby-pcie] m4 rc hdr cmd=%08x busn=%08x",
	    rd(dbi.va, kDbiCommandStatus), rd(dbi.va, kDbiBusNumbers));
	row(line);

	/* 4. The endpoint's own header through the aimed CFG0 window: BAR0 has to name the memory
	 * window's base and the command register has to allow memory cycles before BAR0 means anything. */
	const uint32_t epCmdBefore = rd(conf.va, kCfgCommand);
	const uint32_t epBar0Before = rd(conf.va, kCfgBar0);
	if (epBar0Before != kCfgBar0Value) wr(conf.va, kCfgBar0, kCfgBar0Value);
	if ((epCmdBefore & kCfgCommandMemMaster) != kCfgCommandMemMaster)
		wr(conf.va, kCfgCommand, epCmdBefore | kCfgCommandMemMaster);
	/* How big is BAR0?  The next stage needs a register at offset 0x3008 inside it (the SoC global reset
	 * ath11k performs before MHI), and two boots died on that access without printing anything - which is
	 * what an access outside a BAR's decode does.  Measured the standard way: write all ones, read the
	 * mask back, restore.  Read-only in effect: the original value is written back immediately. */
	const uint32_t bar0Before = rd(conf.va, kCfgBar0);
	wr(conf.va, kCfgBar0, 0xFFFFFFFFu);
	const uint32_t bar0Mask = rd(conf.va, kCfgBar0);
	wr(conf.va, kCfgBar0, bar0Before);
	const uint32_t bar0Size = (~(bar0Mask & ~0xFu) + 1u) & ~0xFu;
	snprintf(line, sizeof(line), "[dby-pcie] m4 bar0 size=%08x (mask %08x, restored %08x)", bar0Size,
	    bar0Mask, rd(conf.va, kCfgBar0));
	row(line);

	*cfgId = rd(conf.va, 0x00);
	*cfgClass = rd(conf.va, 0x08);
	snprintf(line, sizeof(line), "[dby-pcie] m4 ep cmd=%04x->%04x bar0=%08x->%08x id=%08x",
	    epCmdBefore & 0xFFFFu, rd(conf.va, kCfgCommand) & 0xFFFFu, epBar0Before, rd(conf.va, kCfgBar0), *cfgId);
	row(line);

	/* 5. BAR0's TCSR_SOC_HW_VERSION, now that the memory window and BAR0 agree. */
	*socHw = rd(mem.va, 0x224);
	snprintf(line, sizeof(line), "[dby-pcie] m4 cfg id=%08x class=%08x soc_hw=%08x major=%u",
	    *cfgId, *cfgClass, *socHw, (*socHw >> 8) & 0xFu);
	row(line);

	const uint32_t vendor = *cfgId & 0xFFFFu;
	int rc = 5;
	if (vendor == 0x17CBu) rc = 0;
	else {
		snprintf(line, sizeof(line), "[dby-pcie] m4 no config answer (vendor %04x), windows left as programmed",
		    vendor);
		row(line);
	}
	unmapWindow(mem);
	unmapWindow(conf);
	unmapWindow(dbi);
	unmapWindow(parf);
	unmapWindow(atu);
	return rc;
}


/* ---- M5: the endpoint's SMMU stream and its DMA arena --------------------------------------------
 *
 * The endpoint now speaks PCIe (M4 read its configuration space), but any DMA it does still has to pass
 * the applications SMMU, and that SMMU does not know SID 0x1c01 yet: the stream falls through to
 * whatever default the firmware left, which is a fault rather than a pass-through.  This stage maps the
 * stream the way this board already maps the audio and touch streams - through package/SmmuBypass.h,
 * which encodes the one thing a hand-written copy would get wrong: on this firmware a TYPE=BYPASS S2CR
 * reads back as FAULT, so the stream is pointed at the last context bank (left in S1_TRANS_S2_BYPASS by
 * the firmware) with TYPE=TRANSLATE.  It also allocates the 32 MiB physically contiguous arena the MHI
 * rings will come out of, because an arena that is not contiguous is not usable for that.
 *
 * Returns 0 when the stream is mapped and the arena exists, 6 when the SMMU refused, -9 when the arena
 * could not be allocated. */
IOBufferMemoryDescriptor *gDmaArena;
IOBufferMemoryDescriptor *gReservedArena;
uint64_t gDmaArenaPa;
uint32_t gDmaArenaBytes;
unsigned gSmmuSlot = 0xFFFFFFFFu;
unsigned gSmmuBank;
uint32_t gSmmuSmr, gSmmuS2cr;

/* ---- M5b: the two opt-in SMMU experiments ---------------------------------------------------------
 *
 * One boot argument each, both absent by default, and with both absent not one register below is read or
 * written: everything sits behind the first two lines of smmuExperiment(), so a boot without the
 * arguments performs exactly the writes and prints exactly the rows it did before this block existed.
 *
 * dby-smmu-tlbi=<n>  (n != 0) TLB-invalidate-all before and after the (otherwise unchanged) mapping:
 *                    separates "a stale TLB entry describes this arena" from "the stream's VMID collides".
 * dby-smmu-vmid=<n>  (n != 0) move the stream off VMID 0 - both the S2CR field and the context bank's
 *                    CBAR field - and invalidate around the change.
 *
 * Why a boot is spent on it: the same-chip port (SM-T970, QCA6390 hw2.0) ended this stage with the bank
 * on a dedicated VMID, and its record names the mechanism this reproduces
 * (dby-w09-wifi-bt/_research/raw2/g_wifi-sources.md:114-118): several stage-1 banks shared VMID 0 while
 * only TLBIASID had ever been issued, so "a global TLB entry for 0xa0000000 from another bank on VMID 0
 * would send the PBL's reads elsewhere with no fault in this bank".  This board's W0 failure has that
 * shape - the endpoint latches the parameters (BHI_ERRDBG1/3 echo what was written), the SMMU records no
 * new fault (cbfsr 0x400 is also its value before the transfer), and the rejection always lands at 414 ms.
 *
 * The record also says the VMID change alone did NOT get that port past the PBL (int16b: "VMID 0xfb,
 * ef128100 again"); what did was rewriting the image through the cached mapping and cleaning it before
 * the doorbell (int17a).  So these two arguments are discriminators, not candidate repairs, and a null
 * result here is the expected one unless the two ports differ in a way this board has not found yet. */
constexpr uint32_t kGr0TlbIAllNsNh = 0x70;   /* GR0 0x70.  Qualcomm's own header for this SMMU names it
                                              * ARM_SMMU_GR0_TLBIALLNSNH and puts the status word at 0x74
                                              * (uefi-dby_w09/Silicon/Qualcomm/QcomPkg/Library/
                                              * ArmSmmuDetachLib/ArmSmmuDetachLibInternal.h:38-40); the ARM
                                              * SMMU-500 map names the same pair sTLBGSYNC/sTLBGSTATUS.
                                              * Either reading makes the write a global TLB-maintenance
                                              * request followed by a status poll, which is what the flush
                                              * below needs and why the poll is bounded. */
constexpr uint32_t kGr0StlbgStatus = 0x74;
constexpr uint32_t kStlbgActive = 1u << 0;
constexpr uint32_t kCbTlbIAll = 0x618;       /* CB_TLBIALL: every cached translation of the bank */
constexpr uint32_t kCbTlbSync = 0x7F0;       /* CB_TLBSYNC */
constexpr uint32_t kCbTlbStatus = 0x7F4;     /* CB_TLBSTATUS, bit 0 set while the sync is in flight */
constexpr uint32_t kCbTtbr0 = 0x20;          /* CB2R.  AArch64 TTBR0 format: ASID in bits[63:48]. */
constexpr unsigned kTlbPollLimit = 4000;     /* bounded: a stalled TLB is a reading, not a spin */
constexpr uint32_t kS2crVmidShift = 8, kS2crVmidMask = 0xFFu;   /* S2CR[15:8]: the stream's VMID */
constexpr uint32_t kCbarVmidShift = 0, kCbarVmidMask = 0xFFu;   /* CBAR[7:0]: the bank's VMID */
constexpr uint32_t kGr1Cbar = 0x1000;        /* CBAR(n) at GR1 + 4n; GR1 is one 4 KiB page here */

/* The two switches, read once where they are used and nowhere else.  PE_parse_boot_argn's numeric branch
 * stores a 32-bit value into a four-byte buffer - the same reason bhiSliceBytes() needs no conversion:
 * only an argument NAME beginning with an underscore forces a string copy - so both are plain integers.
 * 0 means "no argument" and is also what both fields hold before this runs, so dby-smmu-vmid=0 is a no-op
 * rather than a way to ask for VMID 0. */
uint32_t smmuVmidArg(void)
{
	uint32_t value = 0;
	if (!PE_parse_boot_argn("dby-smmu-vmid", &value, sizeof value)) return 0;
	return value;
}

uint32_t smmuTlbiArg(void)
{
	uint32_t value = 0;
	if (!PE_parse_boot_argn("dby-smmu-tlbi", &value, sizeof value)) return 0;
	return value;
}

/* TLBIALL, global half then bank half, each followed by its own bounded sync.  Both are forms this tree
 * already has: the firmware's GR0 pair (vendor header above) and the context-bank trio
 * drivers/ArmSmmu4K/ArmSmmu4KProgram.c:26-44 uses (TLBIALL 0x618, TLBSYNC 0x7f0, poll TLBSTATUS 0x7f4
 * bit 0).  No primitive is invented and package/SmmuBypass.h is not edited: only the two callbacks it
 * already hands out are used, and its write callback ends in dsb sy, so the order below is the order the
 * device sees.  Returns a mask of the polls that drained, bit 0 global and bit 1 bank. */
unsigned smmuTlbFlush(const struct smmu_io &io, uint32_t cb)
{
	unsigned drained = 0;
	io.wr(io.ctx, kGr0TlbIAllNsNh, 0);   /* value ignored under either reading of the offset */
	uint32_t status = 0xFFFFFFFFu;
	for (unsigned i = 0; i < kTlbPollLimit; ++i) {
		status = io.rd(io.ctx, kGr0StlbgStatus);
		if (!(status & kStlbgActive)) break;
	}
	if (!(status & kStlbgActive)) drained |= 1u;
	io.wr(io.ctx, cb + kCbTlbIAll, 0);
	io.wr(io.ctx, cb + kCbTlbSync, 0xFFFFFFFFu);
	status = 0xFFFFFFFFu;
	for (unsigned i = 0; i < kTlbPollLimit; ++i) {
		status = io.rd(io.ctx, cb + kCbTlbStatus);
		if (!(status & 1u)) break;
	}
	if (!(status & 1u)) drained |= 2u;
	return drained;
}

/* One pass of the experiment.  stage5a calls it only after M5 accepted the stream, and the first two
 * lines are the whole "default is unchanged" guarantee: below them every path begins with a register
 * write or a row, so no argument means no write and no output. */
void smmuExperiment(const struct smmu_io &io, unsigned slot, unsigned bank, uint32_t s2crOld)
{
	const uint32_t vmid = smmuVmidArg(), tlbi = smmuTlbiArg();
	if (!vmid && !tlbi) return;
	char line[200];

	/* The context-bank block is addressed the way M5 and package/SmmuBypass.h address it: (pages + bank)
	 * * 4096, with pages from IDR1.NUMPAG + 1.  A geometry that would put CB_TLBSTATUS past the 1 MiB
	 * window is refused here rather than read past the mapping. */
	const uint32_t idr1 = io.rd(io.ctx, 0x24);
	const uint32_t pages = 1u << (((idr1 >> 28) & 7u) + 1u);
	const uint64_t cb64 = static_cast<uint64_t>(pages + bank) * 4096u;
	if (bank > 127u || pages > 128u || cb64 + 0x800u > kAppsSmmuSpan) {
		snprintf(line, sizeof(line), "[dby-pcie] m5b bank=%u pages=%u leaves no room in the window", bank, pages);
		row(line);
		return;
	}
	const uint32_t cb = static_cast<uint32_t>(cb64);
	const uint32_t s2crAt = 0xC00u + 4u * slot, cbarAt = kGr1Cbar + 4u * bank;
	const uint32_t cbarOld = io.rd(io.ctx, cbarAt);
	const uint32_t asid = io.rd(io.ctx, cb + kCbTtbr0 + 4u) >> 16;   /* TTBR0[63:48] */
	snprintf(line, sizeof(line),
	    "[dby-pcie] m5b pre s2cr=%08x cbar=%08x vs2cr=%u vcbar=%u asid=%04x varg=%u targ=%u",
	    s2crOld, cbarOld, (s2crOld >> kS2crVmidShift) & kS2crVmidMask, cbarOld & kCbarVmidMask, asid,
	    vmid, tlbi);
	row(line);

	/* Before: with dby-smmu-tlbi alone this is the whole experiment, so it has to come first and the
	 * second flush below is then the only thing between the two rows. */
	unsigned drainedBefore = smmuTlbFlush(io, cb);
	uint32_t s2crNew = s2crOld, s2crRb = s2crOld, cbarNew = cbarOld, cbarRb = cbarOld;
	if (vmid) {
		/* Two fields of two registers, both written because they answer different questions: S2CR[15:8]
		 * is the stream's VMID and CBAR[7:0] is the context bank's - the value a stage-1 bank's cached
		 * translations are actually tagged with, and the one the same-chip port changed.  S2CR keeps its
		 * CBNDX and TYPE; only the VMID byte moves. */
		s2crNew = (s2crOld & ~(kS2crVmidMask << kS2crVmidShift)) |
		    ((vmid & kS2crVmidMask) << kS2crVmidShift);
		io.wr(io.ctx, s2crAt, s2crNew);
		s2crRb = io.rd(io.ctx, s2crAt);
		cbarNew = (cbarOld & ~(kCbarVmidMask << kCbarVmidShift)) |
		    ((vmid & kCbarVmidMask) << kCbarVmidShift);
		io.wr(io.ctx, cbarAt, cbarNew);
		cbarRb = io.rd(io.ctx, cbarAt);
	}
	const unsigned drainedAfter = smmuTlbFlush(io, cb);

	/* Read back after the flush as well: the point of the window is what the SMMU holds once the
	 * invalidate has completed, not what the write left a cycle later. */
	const uint32_t s2crPost = io.rd(io.ctx, s2crAt);
	snprintf(line, sizeof(line),
	    "[dby-pcie] m5b post s2cr=%08x rb=%08x s2cr_post=%08x cbar=%08x rb=%08x vmid=%u tlbi=%u dr=%u/%u",
	    s2crNew, s2crRb, s2crPost, cbarNew, cbarRb, vmid, (tlbi || vmid) ? 1u : 0u,
	    drainedBefore, drainedAfter);
	row(line);
	/* A write the block did not keep is the one result this cannot report as a reading: name it instead
	 * of letting a healthy-looking row stand over a refused write (the shape this project has been
	 * burned by twice). */
	if (s2crPost != s2crNew || cbarRb != cbarNew) row("[dby-pcie] m5b readback differs from the write");
}

/* ---- M5c: the endpoint's real stage-1 translation ------------------------------------------------
 *
 * M5 put the endpoint's stream on the firmware's stage-1 bank with that bank's SCTLR.M = 0, i.e. a
 * pass-through: the address the endpoint reads is the physical address the stack wrote into
 * BHI_IMGADDR.  The two working same-chip ports instead translate the image window through a real
 * AArch64 stage-1 page table (0xa0000000 -> the DMA buffer), which is the capability this file did
 * not have.  This block builds that mapping with the SMMU's own table format, the way mainline
 * drivers/iommu/arm/arm-smmu/arm-smmu.c programs a stage-1 context bank:
 *
 *   - the bank: graded scan, and never one another stream already owns.  SID 0x1c01's SMR as
 *     M5 plans it (S2CR CBNDX=73, TYPE=TRANSLATE, SCTLR.M=0) points at bank 73, but this repo's own
 *     DbyAudio.cpp binds its audio stream (sid 0x1801, through SmmuBypass.h) to the same bank when
 *     its ladder runs - two enabled SMRs name CBNDX 73 - so opening SCTLR.M on 73 would put another
 *     device's DMA through a table that maps one 32 MiB window, and because both devices live in the
 *     same boot a resulting fault could not be attributed to either.  refs >= 1 is therefore a hard
 *     refusal, not a log line.  What is taken instead is the first bank that survives a graded scan:
 *     an unreferenced, completely
 *     blank bank first (cls=zero), then an unreferenced bank the firmware already programmed
 *     (cls=configured, its eleven registers saved before the first store).  Bank 73, every
 *     referenced bank and every bank below ID1[23:16] (stage-2-only) are excluded; if none
 *     survives the stage-1 mapping is refused and the boot keeps the bypass M5 built.  The stream's
 *     S2CR is then re-pointed at the chosen bank - the one behaviour this round changes - with TYPE
 *     kept TRANSLATE and the VMID and attribute bits kept as the SMR was planned with.
 *   - CBA2R = VA64, CBAR = S1_TRANS_S2_BYPASS with the weakest bypass attributes mainline writes
 *     (0x1f300), TCR2 = PASIZE|SEP|AS, TCR = TG1(4K)|EPD1|SH0(outer, non-cacheable walk)|T0SZ, TTBR0 =
 *     ASID<<48 | root, MAIR0 = 0xff44 (Attr0 normal non-cacheable, Attr1 normal WB/WA), SCTLR =
 *     0x1067 (M|TRE|AFE|CFRE|CFIE|S1_ASIDPNE).  Every leaf is a 4 KiB page with AttrIndx 0 (normal
 *     non-cacheable), SH outer, AF=1, nG=1, AP read/write, UXN|PXN=1.
 *   - the tables are one separately allocated, physically contiguous, page-aligned DRAM pool: a
 *     second IOBufferMemoryDescriptor from kernel_task, below 4 GiB like the arena, so the firmware
 *     map's reserved ranges and the stack's first-fit arena allocator can never be underneath them.
 *     They are cleaned to DRAM before SCTLR.M, because the TCR below selects a non-cacheable walk.
 *   - the stream is pointed at the bank only after the bank reads back exactly as written; any
 *     mismatch puts the old S2CR back first and then takes the bank down, so the boot never leaves
 *     the endpoint half-configured.
 *
 * Non-cacheable is a decision, not a default: the endpoint is not described as I/O-coherent here and
 * the image is written by the CPU and read once by the endpoint, so a cacheable stage-1 mapping would
 * make the device's reads depend on a clean this file does not control (the stack owns the civac).
 * A cacheable walk buys nothing either: the tables are written once and never again.  0xff44 is the
 * same MAIR the repo's own inactive-table kit (core/kits/ArmSmmu4K/ArmSmmu4K.c) and mainline's
 * io-pgtable-arm.c build, with the same index (0) for normal non-cacheable.
 *
 * kUseS1 is the rollback switch: false restores the pre-S1 behaviour in one line - no table, no bank,
 * and nw_bhi_img_addr() answers the physical address again. */
constexpr bool kUseS1 = false;
constexpr uint64_t kS1Iova = 0xA0000000ull;      /* the IOVA the working same-chip ports hand BHI */
/* Round TEST 2026-12-07: one variable, the address in BHI_IMGADDR.  true hands the endpoint an address
 * OUTSIDE the stage-1 window (kS1Iova + the window size) while every table, S2CR and cache action keeps
 * its normal value: a read of the image then cannot translate, so a new fault bit in the bank's CB_FSR
 * is evidence the endpoint did read, and an unchanged FSR/errcode is evidence it did not.  false = the
 * mapped IOVA again, one line, nothing else in this file changes. */
constexpr bool kTestOutsideWindow = false;
constexpr uint64_t kTestOutsideIova = 0xA2000000ull;  /* window is 0xa0000000..0xa1ffffff */
/* Round 2026-12-07 (lowmap): the second extent.  The low BHI buffer that package/DbyWifiStack.cpp
 * allocates (lowImgInit) is 512 KiB below 2.125 GiB, i.e. outside the arena's IOVA window, so until
 * now nw_bhi_img_addr() had to hand the endpoint that buffer's physical address - the one address in
 * this boot that is not translated.  One table can carry both ranges: kLowIova is in the same 1 GiB
 * block as the arena's 0xa0000000, so the root and the L2 table are shared and the second extent
 * costs one new L3 page.  kLowWindow is the size the window is declared for; it is the size the stack
 * asks boot.c's mhi_alloc_bhi_buffer() for, so the extent covers every byte that buffer can hold. */
constexpr uint64_t kLowIova = 0x80000000ull;
constexpr uint32_t kLowWindow = 0x80000ull;      /* 512 KiB, the same ask as DbyWifiStack.cpp's kLowImgBytes */
constexpr uint32_t kS1PoolBytes = 0x20000u;      /* 128 KiB: 18 pages used for a 32 MiB window */
constexpr unsigned kS1Asid = 0x1C01u;            /* TTBR0.ASID: the stream id, unique per bank */
constexpr uint32_t kS1Mair0 = 0xFF44u;           /* Attr0 normal NC (0x44), Attr1 normal WB/WA */
constexpr uint32_t kS1Sctlr = 0x1067u;           /* M|TRE|AFE|CFRE|CFIE plus S1_ASIDPNE */
constexpr uint32_t kS1Cbar = 0x1F300u;           /* TYPE=S1_TRANS_S2_BYPASS, BPSHCFG=NSH, MEMATTR=WB */
constexpr uint64_t kS1LeafAttr = 0x0060000000000F03ull;  /* page|AF|nG|SH=OS|AttrIndx=0|UXN|PXN */
/* The bank's complete pre-takeover state: read before the first store and written back on every
 * refusal, so a failed conversion leaves the endpoint on the bank it came in on.  One struct rather
 * than a local per register because the restore has to name what it put back - s1RestoreBank()
 * compares every field after its own store and the [s1] restore row lists the ones that differ.
 * CB_FSR belongs here too: the takeover clears it (W1C) and a rollback that left a fault bit the bank
 * did not have would be a change to the bank. */
constexpr unsigned kS1StateFields = 11;
struct S1BankState {
	uint32_t s2cr, sctlr, tcr, tcr2, mair0, mair1, cbar, cba2r, fsr;
	uint64_t ttbr0, ttbr1;
};
IOBufferMemoryDescriptor *gS1Tables;
uint64_t gS1TablePa;
uint32_t gS1TableBytes;
bool gS1Ready;
uint64_t gS1MappedPa;        /* physical base the IOVA window maps to */
uint64_t gS1MappedBytes;
unsigned gS1Bank = 0xFFFFFFFFu;
uint64_t gS1ImagePa;         /* real PA for the current valid S1 image record */
uint64_t gS1ImageBytes;
bool gS1ImageValid;          /* true only when the current call returned an S1 IOVA */
/* The optional low extent, as built.  gS1LowReady is false on every boot whose stack asked for no low
 * buffer, and whenever the low extent was refused, so nw_bhi_img_addr() then answers exactly what it
 * answered before this round. */
uint64_t gS1LowIova;         /* IOVA the low buffer's first byte is exposed at */
uint64_t gS1LowPa;           /* physical base the low window was built over */
uint64_t gS1LowBytes;        /* size of the low window */
bool gS1LowReady;            /* true only when the low extent is in the same table as the arena */

/* dc civac over a byte range, line-aligned at both ends, then dsb sy: the SMMU's table walk is
 * non-cacheable in TCR, so the entries have to be in DRAM before SCTLR.M is set. */
void s1Clean(void *base, uint32_t bytes)
{
	uint64_t at = reinterpret_cast<uint64_t>(base) & ~63ull;
	const uint64_t end = reinterpret_cast<uint64_t>(base) + bytes;
	for (; at < end; at += 64ull) __asm__ volatile("dc civac, %0" :: "r"(at) : "memory");
	__asm__ volatile("dsb sy" ::: "memory");
}

/* The context-bank registers are 32-bit MMIO even when they hold a 64-bit value (TTBR0/TTBR1), so a
 * 64-bit field is two accesses - the shape the vendor's ArmSmmuCbWrite64() has
 * (uefi-dby_w09/Silicon/Qualcomm/QcomPkg/Library/ArmSmmuDetachLib/SmmuIo.c).  They are written while
 * SCTLR.M is 0, so the transient low/high split of a 64-bit store is never used for a translation. */
uint64_t s1Rd64(volatile uint32_t *va, uint32_t at)
{
	return static_cast<uint64_t>(rd(va, at)) | (static_cast<uint64_t>(rd(va, at + 4)) << 32);
}

void s1Wr64(volatile uint32_t *va, uint32_t at, uint64_t value)
{
	wr(va, at, static_cast<uint32_t>(value));
	wr(va, at + 4, static_cast<uint32_t>(value >> 32));
}

struct S1Io {
	volatile uint32_t *va;
};

uint32_t s1IoRd(void *ctx, unsigned at)
{
	return rd(static_cast<S1Io *>(ctx)->va, at);
}

void s1IoWr(void *ctx, unsigned at, uint32_t value)
{
	wr(static_cast<S1Io *>(ctx)->va, at, value);
}

/* Append one name to the write-order string s1RestoreBank() builds, so the row is made by the stores
 * themselves and not copied from the source order. */
static void s1OrderAdd(char *order, size_t orderLen, size_t &used, const char *name)
{
	if (used + 1u >= orderLen) return;
	const int n = snprintf(order + used, orderLen - used, "%s%s", used ? "," : "", name);
	if (n > 0) used += static_cast<size_t>(n);
	if (used >= orderLen) used = orderLen - 1u;
}

/* Put the bank back the way the caller found it: every saved field, one store at a time, each with its
 * own readback - wr() ends in dsb sy, so every reading below is the device's.  Returns how many fields
 * read back as saved and appends the names of the ones that did not to bad[] as a comma list
 * ("tcr2,cbar").  order[] receives the stores in the order they were made, for the caller's row.
 *
 * SCTLR.M is cleared before anything else and saved.sctlr is written last.  The saved state can have
 * M=1 (a cls=configured bank the firmware left translating), and writing that value back early would
 * re-enable translation while TCR/TTBR/MAIR below still hold the takeover's values or half of the
 * saved set - the walk would then use a table base the bank did not come in with.  Disabling first
 * makes every store between the two SCTLR writes visible only as register state.  The stream is
 * pointed away from the bank immediately after (s2cr is the first saved field), so the window in
 * which a live stream sees a disabled bank is one store; that is a fault, not a translation through
 * the wrong table.  CB_FSR is compared differently and is restored while M=0, just before the final
 * SCTLR store: it is write-1-to-clear, so storing the saved value clears exactly the bits that were
 * set instead of making them read back.  "Restored" for it therefore means "it holds no bit it did
 * not hold before" - a new bit is a fault the rollback itself caused, and a stuck bit that stays set
 * is what the bank had, which is also its saved state. */
unsigned s1RestoreBank(volatile uint32_t *va, uint32_t cb, uint32_t cbarAt, uint32_t cba2rAt,
    uint32_t s2crAt, const struct S1BankState &saved, char *bad, size_t badLen, char *order,
    size_t orderLen)
{
	struct Field {
		const char *name;
		uint32_t at;
		bool wide;
		uint32_t v32;
		uint64_t v64;
	};
	const Field back[] = {
		{"s2cr", s2crAt, false, saved.s2cr, 0},
		{"tcr", cb + 0x30, false, saved.tcr, 0},
		{"tcr2", cb + 0x10, false, saved.tcr2, 0},
		{"ttbr0", cb + 0x20, true, 0, saved.ttbr0},
		{"ttbr1", cb + 0x28, true, 0, saved.ttbr1},
		{"mair0", cb + 0x38, false, saved.mair0, 0},
		{"mair1", cb + 0x3C, false, saved.mair1, 0},
		{"cbar", cbarAt, false, saved.cbar, 0},
		{"cba2r", cba2rAt, false, saved.cba2r, 0},
	};
	unsigned kept = 0;
	size_t used = 0, oused = 0;
	bad[0] = '\0';
	order[0] = '\0';
	/* Translation off first, before the first saved field: saved.sctlr may have M=1. */
	wr(va, cb, 0u);
	s1OrderAdd(order, orderLen, oused, "sctlr=0");
	for (unsigned i = 0; i < sizeof(back) / sizeof(back[0]); ++i) {
		uint64_t want = 0, got = 0;
		s1OrderAdd(order, orderLen, oused, back[i].name);
		if (back[i].wide) {
			s1Wr64(va, back[i].at, back[i].v64);
			got = s1Rd64(va, back[i].at);
			want = back[i].v64;
		} else {
			wr(va, back[i].at, back[i].v32);
			got = rd(va, back[i].at);
			want = back[i].v32;
		}
		if (got == want) { ++kept; continue; }
		if (used + 1u < badLen) {
			const int n = snprintf(bad + used, badLen - used, "%s%s", used ? "," : "", back[i].name);
			if (n > 0) used += static_cast<size_t>(n);
			if (used >= badLen) used = badLen - 1u;
		}
	}
	/* FSR is a status register, not a translation input: restore it while M is still 0. */
	s1OrderAdd(order, orderLen, oused, "fsr");
	wr(va, cb + 0x58, saved.fsr);
	const uint32_t fsr = rd(va, cb + 0x58);
	if ((fsr & ~saved.fsr) == 0u) ++kept;
	else if (used + 1u < badLen) {
		const int n = snprintf(bad + used, badLen - used, "%sfsr", used ? "," : "");
		if (n > 0) used += static_cast<size_t>(n);
		if (used >= badLen) used = badLen - 1u;
	}
	/* saved.sctlr last: this is the store that may turn translation back on, and it must be the
	 * last thing the bank sees - every base and table register is already the saved value. */
	s1OrderAdd(order, orderLen, oused, "sctlr");
	wr(va, cb, saved.sctlr);
	const uint32_t sctlrBack = rd(va, cb);
	if (sctlrBack == saved.sctlr) ++kept;
	else if (used + 1u < badLen) {
		const int n = snprintf(bad + used, badLen - used, "%ssctlr", used ? "," : "");
		if (n > 0) used += static_cast<size_t>(n);
		if (used >= badLen) used = badLen - 1u;
	}
	return kept;
}

/* The bank's complete pre-takeover state, all eleven fields, read in the order the [s1] pre row
 * prints them.  Every register the takeover writes passes through here exactly once, before any
 * store, so a refusal can put the bank back the way it was found.  The scan below calls it once per
 * candidate: a candidate that does not answer a write is restored from exactly this snapshot before
 * the next one is read. */
void s1ReadState(volatile uint32_t *va, uint32_t cb, uint32_t cbarAt, uint32_t cba2rAt,
    uint32_t s2crAt, struct S1BankState &out)
{
	out.s2cr = rd(va, s2crAt);
	out.sctlr = rd(va, cb);
	out.tcr = rd(va, cb + 0x30);
	out.tcr2 = rd(va, cb + 0x10);
	out.ttbr0 = s1Rd64(va, cb + 0x20);
	out.ttbr1 = s1Rd64(va, cb + 0x28);
	out.mair0 = rd(va, cb + 0x38);
	out.mair1 = rd(va, cb + 0x3C);
	out.cbar = rd(va, cbarAt);
	out.cba2r = rd(va, cba2rAt);
	out.fsr = rd(va, cb + 0x58);
}

/* Is this bank untouched?  The ten registers that belong to a bank, all zero.  The eleventh field of
 * S1BankState is the stream's S2CR: every candidate shares one value there, so it cannot say anything
 * about a bank and takes no part in the cls=zero reading.  Reads only. */
bool s1BankAllZero(volatile uint32_t *va, uint32_t cb, uint32_t cbarAt, uint32_t cba2rAt)
{
	return rd(va, cb) == 0u && rd(va, cb + 0x10) == 0u && s1Rd64(va, cb + 0x20) == 0u &&
	    s1Rd64(va, cb + 0x28) == 0u && rd(va, cb + 0x30) == 0u && rd(va, cb + 0x38) == 0u &&
	    rd(va, cb + 0x3C) == 0u && rd(va, cb + 0x58) == 0u && rd(va, cbarAt) == 0u &&
	    rd(va, cba2rAt) == 0u;
}

/* Does the candidate's register file answer at this address?  A takeover is only a rollback if the
 * stores land where they were read from, so the candidate is probed once, before anything that
 * matters is written, and one that fails is put back and the next one is tried.  Three stores, none
 * of which can start a walk, each read back:
 *
 *   - SCTLR.M: stored 0 and required to read back 0.  This is the store the takeover starts with, and
 *     the one that has to work: with M=0 nothing after it can translate.
 *   - CB_FSR: stored all ones, its write-1-to-clear encoding.  A new bit in its FAULT field that
 *     the saved value did not have is the bank reporting a fault on a store, and refuses it.  The
 *     other status bits are tolerated in both directions: FORMAT (0x400) is the walk's own bit, and
 *     the takeover's read below already treats a set status bit as a reading rather than a failure.
 *     The clear is what the takeover wants anyway, so a passing probe leaves the bank ready.
 *   - MAIR0: stored 0 and then all ones, and the two readbacks must differ.  MAIR0 is plain
 *     read/write and no walk consults it while M=0, so this is the positive half of the test: a
 *     register that answers two different patterns the same way is not behind this address.  The
 *     saved value is stored back and read, so the field ends the probe as it started it.
 *
 * Returns 1 when the bank answered; 0 with a one-line reason in why[] when it did not (the caller
 * restores that candidate and moves on).  Prints nothing. */
bool s1ProbeBank(volatile uint32_t *va, uint32_t cb, const struct S1BankState &saved, char *why,
    size_t whyLen)
{
	wr(va, cb, 0);
	const uint32_t sctlr = rd(va, cb);
	if (sctlr & 1u) {
		snprintf(why, whyLen, "sctlr=%08x M did not clear", sctlr);
		return false;
	}
	wr(va, cb + 0x58, 0xFFFFFFFFu);
	const uint32_t fsr = rd(va, cb + 0x58);
	if (((fsr & ~saved.fsr) & 0xFFu) != 0u) {
		snprintf(why, whyLen, "fsr=%08x newfault=%02x", fsr, (fsr & ~saved.fsr) & 0xFFu);
		return false;
	}
	wr(va, cb + 0x38, 0u);
	const uint32_t mairZero = rd(va, cb + 0x38);
	wr(va, cb + 0x38, 0xFFFFFFFFu);
	const uint32_t mairOnes = rd(va, cb + 0x38);
	wr(va, cb + 0x38, saved.mair0);
	const uint32_t mairBack = rd(va, cb + 0x38);
	if (mairZero == mairOnes || mairBack != saved.mair0) {
		snprintf(why, whyLen, "mair0=%08x/%08x back=%08x want=%08x", mairZero, mairOnes, mairBack,
		    saved.mair0);
		return false;
	}
	return true;
}

/* How many tables of each level one extent of this size needs.  Over-counted on purpose when both
 * extents share a 1 GiB block: the number is only a budget, and the build below allocates on demand
 * and is checked against it. */
uint32_t s1L2Pages(uint64_t size)
{
	return size ? static_cast<uint32_t>((size + 0x3FFFFFFFull) / 0x40000000ull) : 0u;
}

uint32_t s1L3Pages(uint64_t size)
{
	return size ? static_cast<uint32_t>((size + 0x1FFFFFull) / 0x200000ull) : 0u;
}

/* Half-open [a, a+n) against [b, b+m); an empty range overlaps nothing.  Used both for the two
 * extents' IOVA and physical ranges and for the page-table pool against the low extent. */
bool s1Overlap(uint64_t a, uint64_t n, uint64_t b, uint64_t m)
{
	if (!n || !m) return false;
	return a < b + m && b < a + n;
}

/* Build a stage-1 mapping for [iova, iova+size) -> [pa, pa+size) through a scanned, unreferenced
 * context bank, and point the endpoint's stream at it by writing that bank's CBNDX into the SMR's
 * S2CR.  Returns 0 when the stream translates through the page table on return, -1 when it does not
 * and whichever bank was touched has been put back to its saved state.  Called once, from the probe,
 * before the Wi-Fi stack owns the handoff; nw_bhi_img_addr() only reports the result.  A second call
 * is a no-op: gS1Ready means the window is already translated, and taking a live bank down to program
 * the same values again is not a reading of anything. */
int dby_smmu_s1_map(uint64_t iova, uint64_t pa, uint64_t size, uint64_t iovaLow, uint64_t paLow,
    uint64_t sizeLow)
{
	char line[400];
	if (gS1Ready) {
		/* The bank is scanned now, so gSmmuBank - M5's latch, 73 - is no longer the bank this file
		 * programs: the same window is the same request whatever bank the scan took. */
		const bool same = gS1MappedPa == pa && gS1MappedBytes == size && gS1Bank != 0xFFFFFFFFu &&
		    gS1LowPa == paLow && gS1LowBytes == sizeLow;
		snprintf(line, sizeof(line), "[s1] ready bank=%u pa=%llx size=%llx, not reconfigured same=%u",
		    gS1Bank, gS1MappedPa, gS1MappedBytes, same ? 1u : 0u);
		row(line);
		return same ? 0 : -1;
	}
	gS1Ready = false;
	if (!kUseS1) {
		row("[s1] disabled by kUseS1, fallback to physical");
		return -1;
	}
	gS1LowReady = false;
	if (!iova || !size || (iova & 0xFFFull) || (pa & 0xFFFull) || pa + size < pa || iova + size < iova ||
	    iova + size > 0x100000000ull) {
		row("[s1] failed, fallback to physical (not a 4 KiB aligned window below 4 GiB)");
		return -1;
	}

	/* 1a. the optional second extent: the low BHI buffer's window.  Every reason to refuse it is
	 * checked here, before a single table page is written, because a refusal must cost nothing but
	 * a row - the arena window is then built exactly as the single-extent version built it, and
	 * the boot keeps that round's behaviour for the endpoint's own image address.  extN is the
	 * number of extents the build below writes; lowAsked is "the caller has a low buffer for us". */
	unsigned extN = 1;
	const bool lowAsked = (iovaLow | paLow | sizeLow) != 0ull;
	const char *lowWhy = nullptr;
	if (lowAsked) {
		if (!iovaLow || !sizeLow) lowWhy = "incomplete triple (iova or size is zero)";
		else if (!paLow) lowWhy = "low pa is zero";
		else if (sizeLow > static_cast<uint64_t>(kLowWindow)) lowWhy = "larger than kLowWindow";
		else if ((iovaLow & 0xFFFull) || (paLow & 0xFFFull) || (sizeLow & 0xFFFull))
			lowWhy = "not 4 KiB aligned";
		else if (iovaLow + sizeLow < iovaLow || paLow + sizeLow < paLow ||
		    iovaLow + sizeLow > 0x100000000ull || paLow + sizeLow > 0x100000000ull)
			lowWhy = "wraps or is not below 4 GiB";
		else if (s1Overlap(iovaLow, sizeLow, iova, size)) lowWhy = "iova overlaps the arena extent";
		else if (s1Overlap(paLow, sizeLow, pa, size)) lowWhy = "pa overlaps the arena extent";
		if (!lowWhy) extN = 2;
		if (lowWhy) {
			snprintf(line, sizeof(line), "[s1] low extent refused reason=%s iova=%llx pa=%llx size=%llx",
			    lowWhy, iovaLow, paLow, sizeLow);
			row(line);
		}
	}

	/* 1. the page tables: their own pool, from the kernel's DRAM, physically contiguous and 4 KiB
	 * aligned, below 4 GiB so every entry address fits the register pair the SMMU has.  A second
	 * descriptor rather than a slice of the arena keeps the firmware's copy and the stack's first-fit
	 * allocator from ever growing into the tables. */
	if (!gS1Tables) {
		gS1Tables = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
		    (IOOptionBits)kIODirectionInOut | (IOOptionBits)kIOMemoryPhysicallyContiguous,
		    kS1PoolBytes, 0xFFFFFFFFull);
		if (!gS1Tables || gS1Tables->prepare() != kIOReturnSuccess) {
			if (gS1Tables) {
				/* prepare() failed, so there is no preparation to complete: releasing the
				 * descriptor is what keeps the static from holding an unusable pool. */
				gS1Tables->release();
				gS1Tables = nullptr;
			}
			row("[s1] failed, fallback to physical (page-table pool allocation failed)");
			return -1;
		}
		gS1TablePa = gS1Tables->getPhysicalSegment(0, nullptr, kIOMemoryMapperNone);
		gS1TableBytes = static_cast<uint32_t>(gS1Tables->getLength());
	}
	if (!gS1TablePa || (gS1TablePa & 0xFFFull) || gS1TablePa + gS1TableBytes > 0x100000000ull ||
	    (gS1TablePa < pa + size && pa < gS1TablePa + gS1TableBytes)) {
		row("[s1] failed, fallback to physical (page-table pool not usable: below 4 GiB, disjoint)");
		return -1;
	}
	snprintf(line, sizeof(line), "[s1] tables pa=%llx bytes=%u source=kernel DRAM, phys contig, below 4GiB",
	    gS1TablePa, gS1TableBytes);
	row(line);

	/* 1b. what two extents cost, and whether this pool can pay.  The root, one L2 per 1 GiB and one
	 * L3 per 2 MiB, counted per extent; the count is a budget, the build below allocates on demand
	 * and is checked against its own counter.  The low window's 512 KiB fall in a 2 MiB block of
	 * their own, so the second extent adds one L3 page and re-uses the arena's root and L2 table.
	 * Two reasons survive to here and both refuse the low extent only: a pool that cannot hold it,
	 * and a low buffer that lands on the pool's own physical range.  The arena window is built
	 * either way, which is the single-extent behaviour of every round before this one. */
	const uint32_t l2Pages = s1L2Pages(size);
	const uint32_t l3Pages = s1L3Pages(size);
	uint32_t need = 1u + l2Pages + l3Pages;
	const uint32_t poolPages = gS1TableBytes / 4096u;
	uint32_t lowPages = 0;
	if (extN == 2) {
		const uint32_t lowL3 = s1L3Pages(sizeLow);
		const uint32_t needLow = need + s1L2Pages(sizeLow) + lowL3;
		if (s1Overlap(gS1TablePa, gS1TableBytes, paLow, sizeLow))
			lowWhy = "pa overlaps the page-table pool";
		else if (needLow > poolPages)
			lowWhy = "page-table pool too small for two extents";
		else {
			need = needLow;
			lowPages = lowL3;
		}
		if (lowWhy) {
			extN = 1;
			lowPages = 0;
			snprintf(line, sizeof(line),
			    "[s1] low extent refused reason=%s iova=%llx pa=%llx size=%llx need=%u pool=%u", lowWhy,
			    iovaLow, paLow, sizeLow, needLow, poolPages);
			row(line);
		}
	}
	snprintf(line, sizeof(line),
	    "[s1] extents arena iova=%llx pa=%llx size=%llx low=%s need=%u pool=%u", iova, pa, size,
	    extN == 2 ? "mapped" : (lowAsked ? "refused" : "none"), need, poolPages);
	row(line);

	/* 2. the translator's geometry and capabilities, read from the SMMU itself. */
	Window smmu = {};
	if (!mapWindow(smmu, kAppsSmmu, kAppsSmmuSpan)) {
		row("[s1] failed, fallback to physical (smmu window did not map)");
		return -1;
	}
	volatile uint32_t *va = smmu.va;
	const uint32_t id0 = rd(va, 0x20), id1 = rd(va, 0x24), id2 = rd(va, 0x28);
	const unsigned pages = 1u << (((id1 >> 28) & 7u) + 1u);
	const uint32_t stride = (id1 & (1u << 31)) ? 0x10000u : 0x1000u;
	const unsigned banks = id1 & 0xFFu;
	const unsigned s2 = (id1 >> 16) & 0xFFu;   /* ID1[23:16]: the first stage-2-only bank */
	const unsigned smrgs = id0 & 0xFFu;
	const unsigned iasCode = id2 & 0xFu, oasCode = (id2 >> 4) & 0xFu;
	const unsigned ias = smmu_bits(iasCode), oas = smmu_bits(oasCode);
	const bool s1ts = (id0 & (1u << 30)) != 0, ptfs4k = (id2 & (1u << 12)) != 0;
	snprintf(line, sizeof(line), "[s1] ids id0=%08x id1=%08x id2=%08x ias=%u oas=%u", id0, id1, id2, ias,
	    oas);
	row(line);
	snprintf(line, sizeof(line),
	    "[s1] geom s1ts=%u ptfs4k=%u pages=%u stride=%x banks=%u s2=%u smrgs=%u sms=%u", s1ts ? 1u : 0u,
	    ptfs4k ? 1u : 0u, pages, stride, banks, s2, smrgs, (id0 & (1u << 27)) ? 1u : 0u);
	row(line);
	/* ID0.SMS: with stream matching, the SMR[n]/S2CR[n] pair is the unit a stream is counted in, and
	 * refsOf below reads exactly that pair.  Without it there is no SMR group at all, S2CR is indexed
	 * by SID, and refsOf[S2CR.CBNDX] would be reading an unrelated register's owner - refuse rather
	 * than build the bank selection on a table that is not there. */
	if (!(id0 & (1u << 27))) {
		row("[s1] failed, fallback to physical (ID0.SMS=0: stream matching is not implemented; S2CR is "
		    "SID-indexed and SMR[n] is not paired with S2CR[n], so refsOf cannot count the banks the "
		    "streams name)");
		unmapWindow(smmu);
		return -1;
	}
	/* sCR0, 0x0: the configuration register the split guard names.  Bit 0 is CLIENTPD: 1 makes every
	 * transaction bypass the stream table, so there is no translating Secure side to hide; 0 keeps
	 * stream matching on, and the Secure SMR/S2CR set is banked and not visible from this view.
	 * ID0.SES (bit 31) is RAZ for a Non-secure read, so it cannot answer "are the Security Extensions
	 * implemented" here; CLIENTPD=0 is the condition that makes an invisible Secure bank matter, and
	 * split=1 says exactly that.  The audit's choice is to keep taking the bank, because refsOf is the
	 * only view this side has; the cost is stated on the row and in the report. */
	const uint32_t scr0 = rd(va, 0x0);
	const unsigned ses = (id0 >> 31) & 1u;
	const unsigned clpd = scr0 & 1u;
	/* 0xFFFFFFFF is "the read did not answer", not "CLIENTPD=1": treat it as the risk too. */
	const unsigned split = (!clpd || scr0 == 0xFFFFFFFFu) ? 1u : 0u;
	snprintf(line, sizeof(line), "[s1] sec scr0=%08x clpd=%u ses=%u split=%u", scr0, clpd, ses, split);
	row(line);
	if (split) {
		row("[s1] warn split=1: sCR0.CLIENTPD=0, the SMMU is stream-matching and its Secure SMR/S2CR bank "
		    "is invisible here; a passing probe proves the register file answers writes, not that no "
		    "Secure stream names the chosen bank. Continuing (audit choice); see report for the residual "
		    "risk.");
	}
	if (!s1ts || !ptfs4k || !banks || !smrgs || !ias || !oas || oasCode > 5u ||
	    (pages + banks) * stride > kAppsSmmuSpan) {
		row("[s1] failed, fallback to physical (translator cannot do an AArch64 4 KiB stage 1)");
		unmapWindow(smmu);
		return -1;
	}
	if (s2 > banks) {
		/* The kit's own precondition (core/kits/ArmSmmu4K/ArmSmmu4KProgram.c:78): a translator whose
		 * stage-2 banks start past its bank count has no stage-1 bank to hand out. */
		row("[s1] failed, fallback to physical (ID1's first stage-2 bank is past the bank count)");
		unmapWindow(smmu);
		return -1;
	}
	const unsigned inputBits = ias >= 39u ? 39u : ias;   /* 32..39: three levels, L1 is the root */

	/* 3. the stream: the SMR the endpoint already owns, found by id rather than assumed, plus the
	 * per-bank reference count the bank selection below is built on.  One pass answers both: slot is
	 * the match group whose ID is the endpoint's sid, and refsOf[b] is how many enabled match groups
	 * point a stage-1 (TYPE=TRANSLATE) stream at context bank b - which is exactly what makes a bank
	 * somebody else's.  Nothing is written. */
	if (gSmmuSlot > 127u) {
		row("[s1] failed, fallback to physical (bank: M5 reserved no stream for sid 1c01)");
		unmapWindow(smmu);
		return -1;
	}
	unsigned refsOf[256] = {};
	unsigned slot = 0xFFFFFFFFu;
	for (unsigned i = 0; i < smrgs && i < 128u; ++i) {
		const uint32_t smr = rd(va, 0x800u + 4u * i);
		if (!(smr & 0x80000000u)) continue;
		const uint32_t s2crI = rd(va, 0xC00u + 4u * i);
		if (((s2crI >> 16) & 3u) == 0u) ++refsOf[s2crI & 0xFFu];
		if (slot == 0xFFFFFFFFu && (smr & 0xFFFFu) == kPcieSid && ((smr >> 16) & 0x7FFFu) == 0u)
			slot = i;
	}
	if (slot == 0xFFFFFFFFu && gSmmuSlot <= 127u) slot = gSmmuSlot;
	if (slot == 0xFFFFFFFFu) {
		row("[s1] failed, fallback to physical (no SMR carries the endpoint's sid)");
		unmapWindow(smmu);
		return -1;
	}

	/* 4. the bank: graded, and never one another stream already owns.
	 *
	 * Bank 73 is what M5 latched for this sid (gSmmuBank = banks-1) and it is exactly what must not
	 * be taken: this repo's own DbyAudio.cpp points a second stream at it - the audio/touch sid
	 * 0x1801, through SmmuBypass.h, once that driver's ladder has run - so two enabled SMRs
	 * translate through CBNDX 73 (refs=2 at boot).  Converting 73 would put that device's DMA
	 * through a table that maps one 32 MiB window, and because both devices live in the same boot a
	 * resulting fault could not be attributed to either.  refs >= 1 is therefore a hard
	 * refusal, not a log line: a referenced bank is never saved, probed or written, and the count that
	 * decides it comes from the SMR pass above rather than from an assumption about this board.
	 *
	 * The scan is graded, first match wins, and each class is walked from the top of the bank space
	 * down (banks-1 .. s2) so the pick is deterministic:
	 *
	 *   a) refs == 0 and the bank's ten registers are all zero  -> cls=zero
	 *   b) refs == 0 but the firmware already programmed it     -> cls=configured
	 *   c) neither                                              -> refuse S1, keep the bypass
	 *
	 * Excluded from both classes: every bank below ID1[23:16] (the stage-2-only banks), every bank
	 * past the count, and - before a single register of it is read - every bank with refs >= 1.
	 * Class b) is taken only after class a) is exhausted, and a configured bank is never touched
	 * before all eleven of its registers are saved.  At most three candidates are tried, so a board
	 * whose whole bank space answers no writes refuses in bounded time instead of scanning. */
	unsigned ok = 0, skipped = 0;
	bool blank[256] = {};
	for (unsigned b = 0; b < banks && b < 256u; ++b) {
		if (b < s2) { ++skipped; continue; }        /* stage-2 only: no stage-1 context */
		if (refsOf[b]) { ++skipped; continue; }     /* a stream already translates through it */
		++ok;
		blank[b] = s1BankAllZero(va, (pages + b) * stride, stride + 4u * b, 0x1800u + 4u * b);
	}
	unsigned candBank[3] = {}, candCls[3] = {}, candN = 0;
	for (unsigned tier = 0; tier < 2u; ++tier) {
		for (unsigned b = banks; b > s2 && candN < 3u; --b) {
			const unsigned c = b - 1u;
			if (refsOf[c] || ((tier == 0u) != blank[c])) continue;
			candBank[candN] = c;
			candCls[candN] = tier;
			++candN;
		}
	}
	if (!candN) {
		snprintf(line, sizeof(line),
		    "[s1] scan failed banks=%u s2=%u ok=%u skipped=%u: no unreferenced stage-1 bank (every "
		    "bank is referenced by a stream or stage-2 only), refusing S1", banks, s2, ok, skipped);
		row(line);
		unmapWindow(smmu);
		return -1;
	}
	char refs73[12] = "na";
	if (73u < banks) snprintf(refs73, sizeof(refs73), "%u", refsOf[73]);
	snprintf(line, sizeof(line), "[s1] scan ok=%u cand=%u cls=%s skipped=%u refs73=%s", ok, candBank[0],
	    candCls[0] ? "configured" : "zero", skipped, refs73);
	row(line);
	/* Take the first candidate whose register file answers a write: its state is saved first, and a
	 * candidate that refuses the probe is restored from that snapshot before the next one is read.
	 * pick stays 0xFFFFFFFF until one passes. */
	unsigned pick = 0xFFFFFFFFu, pickCls = 0;
	unsigned probed = 0, live = 0;
	struct S1BankState before = {};
	for (unsigned c = 0; c < candN && pick == 0xFFFFFFFFu; ++c) {
		const unsigned b = candBank[c];
		const uint32_t tryCb = (pages + b) * stride;
		const uint32_t tryCbar = stride + 4u * b, tryCba2r = 0x1800u + 4u * b;
		s1ReadState(va, tryCb, tryCbar, tryCba2r, 0xC00u + 4u * slot, before);
		if (before.sctlr & 1u) {
			/* refs==0 is a statement about the SMRs this side can see, not about every stream the
			 * SMMU is translating: a bank whose own SCTLR.M is already 1 is live (a secure SMR the
			 * scan cannot read, or the firmware leaving it on).  Taking it over would put that
			 * stream through a table built for this endpoint, so the candidate is refused before a
			 * single store - read-only, nothing to restore. */
			snprintf(line, sizeof(line),
			    "[s1] probe bank=%u cls=%s refused (sctlr=%08x M=1, bank is live) not written", b,
			    candCls[c] ? "configured" : "zero", before.sctlr);
			row(line);
			++live;
			continue;
		}
		char why[96] = {};
		++probed;
		if (s1ProbeBank(va, tryCb, before, why, sizeof why)) {
			snprintf(line, sizeof(line),
			    "[s1] probe bank=%u cls=%s accepted sctlr=%08x (M cleared, FSR clear, MAIR0 two-pattern)",
			    b, candCls[c] ? "configured" : "zero", before.sctlr);
			row(line);
			pick = b;
			pickCls = candCls[c];
			break;
		}
		char bad[64] = {};
		char order[128] = {};
		const unsigned kept = s1RestoreBank(va, tryCb, tryCbar, tryCba2r, 0xC00u + 4u * slot,
		    before, bad, sizeof bad, order, sizeof order);
		snprintf(line, sizeof(line), "[s1] restore bank=%u order=%s", b, order);
		row(line);
		snprintf(line, sizeof(line), "[s1] probe bank=%u cls=%s refused (%s) restored=%u/%u%s%s",
		    b, candCls[c] ? "configured" : "zero", why, kept, kS1StateFields, bad[0] ? " bad=" : "",
		    bad);
		row(line);
	}
	if (pick == 0xFFFFFFFFu) {
		snprintf(line, sizeof(line),
		    "[s1] scan failed banks=%u s2=%u ok=%u skipped=%u tried=%u live=%u: no candidate was safe "
		    "to take, refusing S1", banks, s2, ok, skipped, probed, live);
		row(line);
		unmapWindow(smmu);
		return -1;
	}
	const unsigned refs = refsOf[pick];
	snprintf(line, sizeof(line), "[s1] bank pick=%u banks=%u s2=%u slot=%u refs=%u cls=%s (%s)",
	    pick, banks, s2, slot, refs, pickCls ? "configured" : "zero",
	    pickCls ? "graded scan: unreferenced but configured, state saved first"
	            : "graded scan: unreferenced and blank");
	row(line);
	const uint32_t cb = (pages + pick) * stride;
	const uint32_t gr1 = stride;
	const uint32_t cbarAt = gr1 + 4u * pick, cba2rAt = 0x1800u + 4u * pick;
	const uint32_t s2crAt = 0xC00u + 4u * slot, smrAt = 0x800u + 4u * slot;
	/* before already holds this bank's state as the scan found it: s1ReadState() read all eleven
	 * fields before the probe wrote anything, and the probe put back what it changed.  That
	 * snapshot, not a fresh read, is what a refusal restores - a register the probe could not put
	 * back must not be mistaken for the state the bank came in with. */
	/* TCR: TG1=4K (bits[31:30]=0b10) | EPD1 (bit 23: no upper-region walk) | SH0=outer shareable
	 * (bits[13:12]=0b10) | T0SZ.  Bit for bit the repo kit's encoder for a lower-only, non-coherent
	 * walk (core/kits/ArmSmmu4K/ArmSmmu4KContext.c:47-52): 2<<30 | 1<<23 | 0x2000 | (64-39) =
	 * 0x80802019.  TG1=0b00 is a reserved encoding, so it is set even though EPD1=1 makes most
	 * implementations ignore the upper half. */
	const uint32_t tcr = (2u << 30) | (1u << 23) | (2u << 12) | (64u - inputBits);
	const uint32_t tcr2 = (7u << 15) | (1u << 4) | (oasCode & 0xFu);
	const uint64_t ttbr0 = (static_cast<uint64_t>(kS1Asid) << 48) | gS1TablePa;
	/* One row and all eleven fields, before the first store into the bank: the evidence a refusal or a
	 * fault needs is what the bank was, and splitting it over two rows invites a log that has one of
	 * them and not the other.  The row is wider than the page mirror's 120-byte slot - the console
	 * prints it whole, the same trade m6q already lives with - so the counters a reader scans the
	 * mirror for (bank, slot, refs) are on the [s1] bank row above as well. */
	snprintf(line, sizeof(line),
	    "[s1] pre bank=%u slot=%u refs=%u s2cr=%08x sctlr=%08x tcr=%08x tcr2=%08x ttbr0=%llx"
	    " ttbr1=%llx mair0=%08x mair1=%08x cbar=%08x cba2r=%08x fsr=%08x",
	    pick, slot, refs, before.s2cr, before.sctlr, before.tcr, before.tcr2, before.ttbr0,
	    before.ttbr1, before.mair0, before.mair1, before.cbar, before.cba2r, before.fsr);
	row(line);
	/* 5. the tables: root plus one table per 1 GiB and per 2 MiB of window, 4 KiB leaves, both
	 * extents in the same tree. */
	uint8_t *pool = static_cast<uint8_t *>(gS1Tables->getBytesNoCopy());
	if (!pool || need * 4096u > gS1TableBytes) {
		row("[s1] failed, fallback to physical (page-table pool too small)");
		unmapWindow(smmu);
		return -1;
	}
	memset(pool, 0, static_cast<size_t>(need) * 4096u);
	uint32_t next = 1u;
	const uint32_t l1Mask = (1u << (inputBits - 30u)) - 1u;
	for (unsigned e = 0; e < extN; ++e) {
		/* One pass per extent, the arena's window first.  The leaf entry names that extent's own
		 * physical base, and both passes share the root - and the L2 table - when the two windows
		 * fall in the same 1 GiB block, which 0xa0000000 and 0x80000000 do. */
		const uint64_t eIova = e ? iovaLow : iova;
		const uint64_t ePa = e ? paLow : pa;
		const uint64_t eSize = e ? sizeLow : size;
		for (uint64_t off = 0; off < eSize; off += 4096ull) {
			const uint64_t v = eIova + off;
			const uint32_t l1i = static_cast<uint32_t>((v >> 30) & l1Mask);
			const uint32_t l2i = static_cast<uint32_t>((v >> 21) & 0x1FFu);
			const uint32_t l3i = static_cast<uint32_t>((v >> 12) & 0x1FFu);
			uint64_t *root = reinterpret_cast<uint64_t *>(pool);
			if (!root[l1i]) {
				const uint32_t t = next++;
				root[l1i] = (gS1TablePa + static_cast<uint64_t>(t) * 4096ull) | 3ull;
			}
			uint64_t *l2t = reinterpret_cast<uint64_t *>(pool + (root[l1i] & 0x0000FFFFFFFFF000ull) -
			    gS1TablePa);
			if (!l2t[l2i]) {
				const uint32_t t = next++;
				l2t[l2i] = (gS1TablePa + static_cast<uint64_t>(t) * 4096ull) | 3ull;
			}
			uint64_t *l3t = reinterpret_cast<uint64_t *>(pool + (l2t[l2i] & 0x0000FFFFFFFFF000ull) -
			    gS1TablePa);
			l3t[l3i] = ((ePa + off) & 0x0000FFFFFFFFF000ull) | kS1LeafAttr;
		}
	}
	if (next > need) {
		/* The capacity was counted above; this reading exists so a miscount refuses instead of
		 * writing past the pool. */
		row("[s1] failed, fallback to physical (table accounting differs)");
		unmapWindow(smmu);
		return -1;
	}
	s1Clean(pool, need * 4096u);

	/* 6. program the bank with its stream still pointed elsewhere: SCTLR=0 first, so no walk can
	 * start from a half-written table, and TCR2/TCR before TTBR0 (mainline's order: TCR decides how
	 * ASID[15:8] is interpreted). */
	wr(va, cb, 0);
	wr(va, cba2rAt, 1u);
	wr(va, cbarAt, kS1Cbar);
	wr(va, cb + 0x10, tcr2);
	wr(va, cb + 0x30, tcr);
	s1Wr64(va, cb + 0x20, ttbr0);
	s1Wr64(va, cb + 0x28, static_cast<uint64_t>(kS1Asid) << 48);
	wr(va, cb + 0x38, kS1Mair0);
	wr(va, cb + 0x3C, 0);
	/* CB_FSR is write-1-to-clear, so an all-ones store is the clear - the store the repo kit makes
	 * before it enables a bank (core/kits/ArmSmmu4K/ArmSmmu4KProgram.c:102).  The bank is enabled
	 * with CFIE (bit 6 of kS1Sctlr), so a sticky FAULT bit left by whoever used this bank before
	 * would ask for an interrupt nobody handles.  The readback is printed, not required: FSR takes
	 * no part in a translation, and a status bit that reads back set must not turn a good mapping
	 * into a fallback. */
	wr(va, cb + 0x58, 0xFFFFFFFFu);
	const uint32_t fsrCleared = rd(va, cb + 0x58);
	if (fsrCleared) {
		snprintf(line, sizeof(line), "[s1] warn fsr did not clear: old=%08x now=%08x", before.fsr,
		    fsrCleared);
		row(line);
	}
	S1Io s1view = {va};
	struct smmu_io io = {};
	io.ctx = &s1view;
	io.rd = s1IoRd;
	io.wr = s1IoWr;
	const unsigned tlbiBefore = smmuTlbFlush(io, cb);
	wr(va, cb, kS1Sctlr);

	/* 7. read every programmed register back before the endpoint is pointed at the bank.  The FSR is
	 * read too: FORMAT (0x400) is the AArch64 walk's own bit, not a fault - the same reading the
	 * working same-chip port records for its stage-1 bank. */
	const uint32_t sctlrRb = rd(va, cb);
	const uint64_t ttbr0Rb = s1Rd64(va, cb + 0x20);
	const uint32_t tcrRb = rd(va, cb + 0x30), tcr2Rb = rd(va, cb + 0x10);
	const uint32_t mairRb = rd(va, cb + 0x38), cbarRb = rd(va, cbarAt), cba2rRb = rd(va, cba2rAt);
	const uint32_t fsr = rd(va, cb + 0x58);
	/* What is compared strictly is what changes a translation.  Two bits this SMMU family is documented
	 * to read back differently from the write (core/kits/ArmSmmu4K/ArmSmmu4KContext.c, int-008/int-009:
	 * this same driver's Adreno MMU-500 reads TCR2 0x38071 for 0x38011 and SCTLR 0x167 for 0x1167) are
	 * tolerated in the only direction that cannot move an address: TCR2.TBI0/TBI1 (bits 6:5) may read 1
	 * although written 0, and SCTLR.ASIDPNE (bit 12) may read 0 although written 1.  Everything else is
	 * exact.  CBAR is compared on its TYPE field: bits 15:8 describe the bypass (S2) memory type and
	 * are not consulted while stage 1 translates.  The post row prints all of them as read, so the
	 * tolerance is visible in the log rather than implied. */
	const char *why = nullptr;
	if ((sctlrRb & 1u) == 0 || ((sctlrRb ^ kS1Sctlr) & ~0x1000u)) why = "SCTLR readback";
	else if (ttbr0Rb != ttbr0) why = "TTBR0 readback";
	else if (tcrRb != tcr) why = "TCR readback";
	else if ((tcr2Rb ^ tcr2) & ~0x60u) why = "TCR2 readback";
	else if (mairRb != kS1Mair0) why = "MAIR0 readback";
	else if ((cbarRb & 0x00030000u) != (kS1Cbar & 0x00030000u)) why = "CBAR type readback";
	else if (cba2rRb != 1u) why = "CBA2R readback";
	uint32_t s2crNew = 0, s2crRb = 0;
	if (!why) {
		/* The S2CR is the one register here that is not the bank's: its CBNDX has to name the bank
		 * that now translates.  Only [7:0] moves - TYPE is forced to TRANSLATE (0), because a bypass
		 * or fault encoding would never reach the table just built, and every bit above CBNDX (VMID,
		 * the memory attributes, privilege and shareability) keeps the value the firmware's SMR was
		 * planned with.  The SMR itself is not rewritten: the same sid keeps the same match group, it
		 * just lands in another context bank.  This is the one behaviour this round changes, and it is
		 * why before.s2cr is part of the saved state - a refusal writes it back first, so a failed
		 * conversion leaves the stream on the bank it came in on. */
		s2crNew = (pick & 0xFFu) | (before.s2cr & ~0x000300FFu);
		snprintf(line, sizeof(line), "[s1] stream sid=%04x slot=%u s2cr=%08x->%08x cbbank=%u->%u",
		    kPcieSid, slot, before.s2cr, s2crNew, before.s2cr & 0xFFu, pick);
		row(line);
		wr(va, s2crAt, s2crNew);
		s2crRb = rd(va, s2crAt);
		if (s2crRb != s2crNew) why = "S2CR readback";
		else if (rd(va, smrAt) != (0x80000000u | kPcieSid)) why = "SMR is not the endpoint's any more";
	}

	if (why) {
		/* The device must never be left half-configured: the stream goes back to the bank/value it
		 * had before this function first, then every register the takeover wrote goes back to the value
		 * it was read with - and each one is compared after its own store, so the row below names what
		 * could not be put back instead of asserting that the rollback worked. */
		char bad[160] = {};
		char order[128] = {};
		const unsigned kept = s1RestoreBank(va, cb, cbarAt, cba2rAt, s2crAt, before, bad, sizeof bad,
		    order, sizeof order);
		const unsigned tlbiDown = smmuTlbFlush(io, cb);
		snprintf(line, sizeof(line), "[s1] restore bank=%u order=%s", pick, order);
		row(line);
		snprintf(line, sizeof(line), "[s1] restore match=%u fields=%u/%u%s%s",
		    kept == kS1StateFields ? 1u : 0u, kept, kS1StateFields, bad[0] ? " bad=" : "", bad);
		row(line);
		snprintf(line, sizeof(line),
		    "[s1] restore kept s2cr=%08x sctlr=%08x tcr=%08x tcr2=%08x ttbr0=%llx ttbr1=%llx"
		    " mair0=%08x mair1=%08x cbar=%08x cba2r=%08x fsr=%08x",
		    rd(va, s2crAt), rd(va, cb), rd(va, cb + 0x30), rd(va, cb + 0x10), s1Rd64(va, cb + 0x20),
		    s1Rd64(va, cb + 0x28), rd(va, cb + 0x38), rd(va, cb + 0x3C), rd(va, cbarAt), rd(va, cba2rAt),
		    rd(va, cb + 0x58));
		row(line);
		snprintf(line, sizeof(line),
		    "[s1] failed, fallback to physical reason=%s bank=%u slot=%u tlbi=%u", why, pick, slot,
		    tlbiDown);
		row(line);
		unmapWindow(smmu);
		return -1;
	}
	gS1Ready = true;
	gS1MappedPa = pa;
	gS1MappedBytes = size;
	gS1Bank = pick;
	/* The table is live now, so the low extent is answerable: one row says whether the low BHI buffer
	 * is translated by this bank, the next how many pages the two extents cost.  A boot with no low
	 * buffer (or one whose extent was refused) says so in the first row and then behaves exactly as
	 * the single-extent version did. */
	if (extN == 2) {
		gS1LowIova = iovaLow;
		gS1LowPa = paLow;
		gS1LowBytes = sizeLow;
		gS1LowReady = true;
		snprintf(line, sizeof(line), "[s1] low extent iova=%llx pa=%llx size=%llx pages=%u", iovaLow,
		    paLow, sizeLow, lowPages);
		row(line);
	} else {
		row("[s1] low extent none: the arena window alone is translated, the low buffer stays physical");
	}
	snprintf(line, sizeof(line), "[s1] pages used=%u arena=%u low=%u pool=%u extents=%u", next,
	    1u + l2Pages + l3Pages, lowPages, poolPages, extN);
	row(line);
	snprintf(line, sizeof(line), "[s1] post bank=%u slot=%u cbar=%08x sctlr=%08x", pick, slot,
	    cbarRb, sctlrRb);
	row(line);
	snprintf(line, sizeof(line), "[s1] post ttbr0=%llx tcr=%08x mair=%08x s2cr=%08x fsr=%08x", ttbr0Rb,
	    tcrRb, mairRb, s2crRb, fsr);
	row(line);
	snprintf(line, sizeof(line), "[s1] mapped iova=%08llx pa=%llx size=%x tlbi=%u", iova, pa,
	    static_cast<uint32_t>(size), tlbiBefore);
	row(line);
	unmapWindow(smmu);
	return 0;
}


/* ---- M6k: the inbound window the endpoint fetches the image through -------------------------------
 *
 * Through M6c this file programs an inbound ATU region in exactly one place - bhiHandoff()'s m6j
 * block, region 1, unrolled layout, identity - and dby_pcie_probe skips M6c entirely when dby-wifi>=2
 * gives the handoff to the ath11k stack (the F2-b exclusion in the probe).  A dby-wifi=6 boot therefore
 * runs with whatever inbound window the firmware left behind, and earlier boots printed region 1
 * CTRL2 = 0x00000000 - disabled - while the stack hands the endpoint an address in DRAM and rings
 * BHI_IMGTXDB.  An endpoint whose inbound window does not cover that address cannot read the image,
 * and PBL rejecting an image it cannot fetch is the shape "EE stays 0 and cache or length change
 * nothing" was missing.
 *
 * Read and, since round atuin-1207-1945, write only when nothing covers: the "before" row still reports
 * region 1 as the boot loader left it, and the rows after it scan every inbound region the core answers
 * for and ask the question the earlier rounds never asked - is there an ENABLED window that covers the
 * address M5c exposes the arena at (kS1Iova, 32 MiB)?  A device read of an address no inbound window
 * covers is answered by the root complex with UR, never reaches the SMMU (so no FSR anywhere), and the
 * completion times out - the shape this boot has shown.  When no region covers it, the probe programs
 * the lowest free region (1 preferred, the one m6j uses) identity over kS1Iova with the same
 * atuProgramInbound() call m6j uses, then reads it back; when one already covers it, nothing is written.
 * After it, index 2 gets the same identity treatment over the arena's own physical range: whether the
 * iATU sits in front of the SMMU or behind it cannot be observed from here, and with both windows an
 * endpoint read is answered either way (the order-guard row reports both halves).
 * The two-owner objection of rounds 3 and 9 is what the "cover=" row still guards: the write happens
 * only on the uncovered path, so a later reading is attributable to "the probe programmed it" or to
 * "it was already covered", never to both.  Outbound windows are never touched by this block.
 *
 * The range the caller passes is the whole DMA arena, not one image address: at this point in the boot
 * no image has been loaded yet - the stack loads it into the arena's firmware reserve from its own
 * thread at t>=29 s, after this probe has returned - and both the stack's heap and that reserve live
 * inside the arena, so the arena is the smallest range known now that cannot miss the image.  The
 * first row prints the range, so a boot log says which interval was used.
 *
 * Returns 0 when the region covers the range on return, -1 when it does not or could not be read. */
static void atuInboundRow(const char *tag, uint32_t c1, uint32_t c2, uint32_t baseLo, uint32_t baseHi,
    uint32_t limitLo, uint32_t targetLo, uint32_t targetHi)
{
	char line[160];
	snprintf(line, sizeof(line),
	    "[atu] %s c1=%08x c2=%08x base=%08x/%08x lim=%08x tgt=%08x/%08x", tag, c1, c2, baseLo,
	    baseHi, limitLo, targetLo, targetHi);
	row(line);
}

static int dby_atu_inbound_check(uint64_t pa, uint64_t size)
{
	char line[160];
	if (!pa || !size) {
		row("[atu] scope empty, nothing programmed");
		row("[atu] cover=0");
		return -1;
	}
	const uint64_t lastByte = pa + size - 1ull;
	snprintf(line, sizeof(line), "[atu] scope arena pa=%llx size=%llx (BHI image lands inside it)",
	    pa, size);
	row(line);
	if (gAtuViewport) {
		/* Same refusal as m6j: the direction bit is bit 31 of the viewport index and this probe has
		 * never set it on this core, so a write the core ignored would land on OUTBOUND region 1 -
		 * M4's CFG0 window.  M4 answered the unrolled layout on this board (the m6j "before" rows in
		 * the earlier boots came from that branch), so this row is for a boot that changed. */
		row("[atu] cover=0 skipped: viewport layout, inbound direction bit unverified on this core");
		return -1;
	}
	if ((pa >> 32) != 0 || lastByte > 0xFFFFFFFFull) {
		snprintf(line, sizeof(line), "[atu] cover=0 needs an address below 4 GiB (pa=%llx last=%llx)",
		    pa, lastByte);
		row(line);
		return -1;
	}
	Window atuIn = {}, dbiIn = {};
	if (!mapWindow(atuIn, kAtuWindow, kAtuWindowSpan) || !mapWindow(dbiIn, kDbi, kDbiSpan)) {
		unmapWindow(atuIn);
		unmapWindow(dbiIn);
		row("[atu] cover=0 atu window did not map, endpoint left without a window");
		return -1;
	}
	/* Region 1, not 0: inbound region 0 is the MSI doorbell page in this board's sibling tree
	 * (UniXNU-alioth package/alioth_pcie.c:1975 uses 0x100 + 0x200 for the region MHI needs).  LIMIT is
	 * one 32-bit CSR in the unrolled layout - kAtuLimit at 0x010 is followed by LOWER_TARGET at 0x014,
	 * there is no upper word - which is why a range above 4 GiB is refused above rather than printed
	 * with a manufactured upper half. */
	const uint32_t at = kAtuInboundOffset + 1u * kAtuRegionStride;
	uint32_t c1 = rd(atuIn.va, at + kAtuCtrl1);
	uint32_t c2 = rd(atuIn.va, at + kAtuCtrl2);
	uint32_t baseLo = rd(atuIn.va, at + kAtuLowerBase);
	uint32_t baseHi = rd(atuIn.va, at + kAtuUpperBase);
	uint32_t limitLo = rd(atuIn.va, at + kAtuLimit);
	uint32_t targetLo = rd(atuIn.va, at + kAtuLowerTarget);
	uint32_t targetHi = rd(atuIn.va, at + kAtuUpperTarget);
	atuInboundRow("before", c1, c2, baseLo, baseHi, limitLo, targetLo, targetHi);
	const bool enabled = (c2 & kAtuEnable) != 0;
	const bool inRange = enabled && ((static_cast<uint64_t>(baseHi) << 32) | baseLo) <= pa &&
	    static_cast<uint64_t>(limitLo) >= lastByte;
	/* Identity is part of the verdict: a window that covers the range but translates it hands the
	 * endpoint a different address than the one the stack wrote into BHI_IMGADDR, which fails exactly
	 * like no window at all.  It also keeps cover=1 from blessing a foreign mapping. */
	const bool identity = ((static_cast<uint64_t>(targetHi) << 32) | targetLo) ==
	    ((static_cast<uint64_t>(baseHi) << 32) | baseLo);
	const bool covers = inRange && identity;
	snprintf(line, sizeof(line),
	    "[atu] cover=%u enable=%u ident=%u pa=%llx last=%llx base=%llx limit=%llx tgt=%llx",
	    covers ? 1u : 0u, enabled ? 1u : 0u, identity ? 1u : 0u, pa, lastByte,
	    (static_cast<uint64_t>(baseHi) << 32) | baseLo, static_cast<uint64_t>(limitLo),
	    (static_cast<uint64_t>(targetHi) << 32) | targetLo);
	row(line);
	/* ---- every inbound region, and whether any of them covers the address the endpoint is handed ----
	 *
	 * The path the doorbell exercise assumes is device -> PCI address (the one nw_bhi_img_addr() reports)
	 * -> RC inbound window -> SMMU stage 1 (SID 0x1c01) -> DRAM.  M5c builds the stage-1 mapping, so the
	 * one piece never inspected is the window the RC matches PCI addresses against.  With no window over
	 * the IOVA the RC answers UR before the SMMU ever sees the request: every bank's FSR stays clean, and
	 * the device retries into the ~716 ms completion timeout.  Reading only region 1 cannot tell "no
	 * window anywhere" from "the window is at another index", so this walks all of them.
	 *
	 * How many regions: the viewport register (DBI+0x900, REGION_DIRECTION bit 31, REGION_INDEX bits 4:0)
	 * is the only in-core statement of the layout, and DBI+0x900 reads all ones on this board (the m4
	 * probe's vp=), so it cannot enumerate anything - and these boots are in the unrolled layout anyway
	 * (gAtuViewport is false, or this function returned above).  The scan therefore covers the DWC
	 * maximum of 8 inbound regions, which is mainline's region count for this IP, and prints each
	 * readback; a region beyond the implemented count reads 0xffffffff in CTRL1/CTRL2, the same
	 * signature the whole unrolled block had before PARF's ATU base was written, and that readback - not
	 * an assumed count - is the criterion for "answers".  LIMIT is one 32-bit CSR here (no upper word),
	 * which is why the 4 GiB refusal above applies to this window too.
	 *
	 * Safety: only inbound CSRs are read or written; outbound regions 0/1 (M4's MEM and CFG0 windows) are
	 * not touched.  A region with enable=1 belongs to someone else and is never chosen; a disabled region
	 * is reusable, with a virgin (all-zero) one preferred over one that still holds a stale programming.
	 * If the chosen region does not read back as programmed, the row says so and the boot continues. */
	constexpr uint32_t kAtuInboundRegions = 8;
	constexpr uint64_t kAtuInboundIova = 0xA0000000ull;   /* kS1Iova: the IOVA M5c maps the arena to */
	constexpr uint32_t kAtuInboundSpan = 0x2000000u;      /* 32 MiB: the arena and the stage-1 window */
	const uint64_t iovaFirst = kAtuInboundIova;
	const uint64_t iovaLast = kAtuInboundIova + kAtuInboundSpan - 1u;
	snprintf(line, sizeof(line),
	    "[atu] in r0..r7 scan vp=%08x (viewport bit31=dir, bits4:0=index; all-ones=absent)",
	    rd(dbiIn.va, kAtuViewport));
	row(line);
	bool inCovered = false;
	int32_t inFree = -1;
	int32_t inStale = -1;
	for (uint32_t i = 0; i < kAtuInboundRegions; i++) {
		const uint32_t rAt = kAtuInboundOffset + i * kAtuRegionStride;
		const uint32_t rc1 = rd(atuIn.va, rAt + kAtuCtrl1);
		const uint32_t rc2 = rd(atuIn.va, rAt + kAtuCtrl2);
		const uint32_t rBaseLo = rd(atuIn.va, rAt + kAtuLowerBase);
		const uint32_t rBaseHi = rd(atuIn.va, rAt + kAtuUpperBase);
		const uint32_t rLimit = rd(atuIn.va, rAt + kAtuLimit);
		const uint32_t rTgtLo = rd(atuIn.va, rAt + kAtuLowerTarget);
		const uint32_t rTgtHi = rd(atuIn.va, rAt + kAtuUpperTarget);
		const uint64_t rBase = (static_cast<uint64_t>(rBaseHi) << 32) | rBaseLo;
		const uint64_t rTgt = (static_cast<uint64_t>(rTgtHi) << 32) | rTgtLo;
		const bool answers = rc1 != 0xFFFFFFFFu || rc2 != 0xFFFFFFFFu;
		const bool rEnabled = (rc2 & kAtuEnable) != 0;
		snprintf(line, sizeof(line),
		    "[atu] in r%u c1=%08x c2=%08x base=%llx limit=%llx tgt=%llx", i, rc1, rc2, rBase,
		    static_cast<uint64_t>(rLimit), rTgt);
		row(line);
		if (rEnabled && rBase <= iovaFirst && static_cast<uint64_t>(rLimit) >= iovaLast) inCovered = true;
		const bool virgin = rc1 == 0 && rc2 == 0 && rBase == 0 && rLimit == 0 && rTgt == 0;
		if (answers && !rEnabled && virgin && (inFree < 0 || i == 1u)) {
			inFree = static_cast<int32_t>(i);
		} else if (answers && !rEnabled && !virgin && inStale < 0) {
			inStale = static_cast<int32_t>(i);
		}
	}
	snprintf(line, sizeof(line), "[atu] in cover=%u (for iova=%08x..%08x)", inCovered ? 1u : 0u,
	    static_cast<uint32_t>(iovaFirst), static_cast<uint32_t>(iovaLast));
	row(line);
	if (inCovered) {
		row("[atu] in already covers iova window, nothing written");
	} else {
		const int32_t pick = (inFree >= 0) ? inFree : inStale;
		if (pick < 0) {
			row("[atu] in no free region, nothing written (every region enabled or not answering)");
		} else {
			const uint32_t pAt = kAtuInboundOffset + static_cast<uint32_t>(pick) * kAtuRegionStride;
			if (inFree < 0) {
				snprintf(line, sizeof(line),
				    "[atu] in r%u disabled but programmed (c1=%08x base=%llx), reused",
				    static_cast<uint32_t>(pick),
				    rd(atuIn.va, pAt + kAtuCtrl1),
				    static_cast<uint64_t>(rd(atuIn.va, pAt + kAtuLowerBase)));
				row(line);
			}
			const bool programmed = atuProgramInbound(atuIn, dbiIn, false,
			    static_cast<uint32_t>(pick), static_cast<uint32_t>(kAtuInboundIova), kAtuInboundSpan,
			    static_cast<uint32_t>(kAtuInboundIova));
			const uint32_t pC2 = rd(atuIn.va, pAt + kAtuCtrl2);
			const uint32_t pBase = rd(atuIn.va, pAt + kAtuLowerBase);
			const uint32_t pBaseHi = rd(atuIn.va, pAt + kAtuUpperBase);
			const uint32_t pLimit = rd(atuIn.va, pAt + kAtuLimit);
			const uint32_t pTgt = rd(atuIn.va, pAt + kAtuLowerTarget);
			const uint32_t pTgtHi = rd(atuIn.va, pAt + kAtuUpperTarget);
			snprintf(line, sizeof(line),
			    "[atu] in programmed r%u base=%llx tgt=%llx span=%x c2=%08x",
			    static_cast<uint32_t>(pick),
			    static_cast<uint64_t>(pBase), static_cast<uint64_t>(pTgt), kAtuInboundSpan, pC2);
			row(line);
			const bool inOk = programmed && (pC2 & kAtuEnable) != 0 && pBaseHi == 0 && pTgtHi == 0 &&
			    pBase == static_cast<uint32_t>(kAtuInboundIova) &&
			    pLimit == static_cast<uint32_t>(iovaLast) &&
			    pTgt == static_cast<uint32_t>(kAtuInboundIova);
			snprintf(line, sizeof(line), "[atu] in verify r%u ok=%u c1=%08x limit=%llx",
			    static_cast<uint32_t>(pick), inOk ? 1u : 0u, rd(atuIn.va, pAt + kAtuCtrl1),
			    static_cast<uint64_t>(pLimit));
			row(line);
			if (inOk) gAtuInboundRegion = pick;
		}
	}
	/* ---- r2: the ordering guard, a second identity region over the arena's physical range ------------
	 *
	 * Region 1 answers for the IOVA the stage-1 mapping hands the endpoint (kS1Iova).  Whether that alone
	 * is enough depends on where this core puts the iATU relative to the SMMU, and nothing in this probe
	 * can observe that order:
	 *   iATU first : device sends 0xa1000000 -> r1 identity -> SMMU stage 1 -> arena PA   (r1 answers)
	 *   SMMU first : device sends 0xa1000000 -> SMMU stage 1 -> arena PA -> iATU must pass PA (r1 misses)
	 * A second identity region over the arena's own physical range answers the second order as well.  The
	 * index is 2 because the scan above programmes 1 when it programmes anything and index 0 is the MSI
	 * doorbell page on this board's sibling tree.
	 *
	 * Every skip has its own row: the arena is unknown or reaches above 4 GiB (LIMIT is one 32-bit CSR
	 * here), the region does not answer at all (all ones = not implemented), region 1 was programmed into
	 * index 2, another owner left region 2 enabled (only an exact identity window over the arena counts as
	 * this probe's own), inbound region 0 is enabled over a range that overlaps the arena's, or the
	 * arena's PCI range already lies inside r1's window.  Nothing here writes an enabled region, and
	 * region 0 and the outbound windows are never written. */
	char rline[192];
	constexpr uint32_t kR2Index = 2;
	const uint32_t r2At = kAtuInboundOffset + kR2Index * kAtuRegionStride;
	const uint64_t arenaFirst = gDmaArenaPa;
	const uint64_t arenaLast = arenaFirst + static_cast<uint64_t>(gDmaArenaBytes) - 1u;
	uint32_t r2Ok = 0;
	{
		const uint32_t r2c1 = rd(atuIn.va, r2At + kAtuCtrl1);
		const uint32_t r2c2 = rd(atuIn.va, r2At + kAtuCtrl2);
		const uint64_t r2base = (static_cast<uint64_t>(rd(atuIn.va, r2At + kAtuUpperBase)) << 32) |
		    rd(atuIn.va, r2At + kAtuLowerBase);
		const uint64_t r2limit = static_cast<uint64_t>(rd(atuIn.va, r2At + kAtuLimit));
		const uint64_t r2tgt = (static_cast<uint64_t>(rd(atuIn.va, r2At + kAtuUpperTarget)) << 32) |
		    rd(atuIn.va, r2At + kAtuLowerTarget);
		const bool r2enabled = (r2c2 & kAtuEnable) != 0;
		const bool r2ours = r2enabled && arenaFirst != 0 && gDmaArenaBytes != 0 &&
		    r2base == arenaFirst && r2tgt == arenaFirst &&
		    r2limit == static_cast<uint64_t>(static_cast<uint32_t>(arenaLast));
		snprintf(rline, sizeof(rline), "[atu] in r2 before c1=%08x c2=%08x base=%llx limit=%llx tgt=%llx",
		    r2c1, r2c2, r2base, r2limit, r2tgt);
		row(rline);
		/* Region 0 is the MSI doorbell page in this board's sibling tree (UniXNU-alioth
		 * package/alioth_pcie.c:1975); this function never writes it, but an enabled r0 over the arena's
		 * range would make a second window over the same PCI addresses ambiguous, so r2 is skipped. */
		const uint32_t r0c2 = rd(atuIn.va, kAtuInboundOffset + kAtuCtrl2);
		const uint64_t r0base = (static_cast<uint64_t>(rd(atuIn.va, kAtuInboundOffset + kAtuUpperBase)) << 32) |
		    rd(atuIn.va, kAtuInboundOffset + kAtuLowerBase);
		const uint64_t r0limit = static_cast<uint64_t>(rd(atuIn.va, kAtuInboundOffset + kAtuLimit));
		const bool r0enabled = (r0c2 & kAtuEnable) != 0;
		const bool r0overlap = r0enabled && arenaFirst != 0 && gDmaArenaBytes != 0 &&
		    r0base <= arenaLast && arenaFirst <= r0limit;
		snprintf(rline, sizeof(rline), "[atu] in r2 r0 doorbell enable=%u base=%llx limit=%llx overlap=%u",
		    r0enabled ? 1u : 0u, r0base, r0limit, r0overlap ? 1u : 0u);
		row(rline);
		if (arenaFirst == 0 || gDmaArenaBytes == 0) {
			snprintf(rline, sizeof(rline), "[atu] in r2 skipped (arena unknown pa=%llx size=%x)",
			    arenaFirst, gDmaArenaBytes);
			row(rline);
		} else if ((arenaFirst >> 32) != 0 || arenaLast > 0xFFFFFFFFull) {
			snprintf(rline, sizeof(rline), "[atu] in r2 skipped (arena pa above 4GiB) pa=%llx last=%llx",
			    arenaFirst, arenaLast);
			row(rline);
		} else if (gAtuInboundRegion == static_cast<int32_t>(kR2Index)) {
			row("[atu] in r2 skipped (index 2 is the region r1 was programmed into)");
		} else if (r2c1 == 0xFFFFFFFFu && r2c2 == 0xFFFFFFFFu) {
			snprintf(rline, sizeof(rline),
			    "[atu] in r2 skipped (region 2 does not answer c1=%08x c2=%08x)", r2c1, r2c2);
			row(rline);
		} else if (r2enabled && !r2ours) {
			snprintf(rline, sizeof(rline), "[atu] in r2 skipped (region 2 held by another owner c2=%08x"
			    " base=%llx limit=%llx tgt=%llx)", r2c2, r2base, r2limit, r2tgt);
			row(rline);
		} else if (r0overlap) {
			snprintf(rline, sizeof(rline), "[atu] in r2 skipped (r0 doorbell enabled over an overlapping"
			    " range base=%llx limit=%llx)", r0base, r0limit);
			row(rline);
		} else if (arenaFirst <= iovaLast && iovaFirst <= arenaLast) {
			snprintf(rline, sizeof(rline), "[atu] in r2 skipped (arena %llx..%llx lies in r1 window, r1"
			    " answers it)", arenaFirst, arenaLast);
			row(rline);
			r2Ok = 1;   /* r1's identity window already answers the arena's PCI range */
		} else if (r2ours) {
			snprintf(rline, sizeof(rline), "[atu] in r2 identity arena pa=%llx span=%x (already programmed)",
			    arenaFirst, gDmaArenaBytes);
			row(rline);
			r2Ok = 1;
		} else {
			/* Same programmer, same register order as r1; the readback below is the verdict. */
			const bool r2programmed = atuProgramInbound(atuIn, dbiIn, false, kR2Index,
			    static_cast<uint32_t>(arenaFirst), gDmaArenaBytes, static_cast<uint32_t>(arenaFirst));
			const uint32_t vC2 = rd(atuIn.va, r2At + kAtuCtrl2);
			const uint32_t vBase = rd(atuIn.va, r2At + kAtuLowerBase);
			const uint32_t vBaseHi = rd(atuIn.va, r2At + kAtuUpperBase);
			const uint32_t vLimit = rd(atuIn.va, r2At + kAtuLimit);
			const uint32_t vTgt = rd(atuIn.va, r2At + kAtuLowerTarget);
			const uint32_t vTgtHi = rd(atuIn.va, r2At + kAtuUpperTarget);
			snprintf(rline, sizeof(rline), "[atu] in r2 identity arena pa=%llx span=%x",
			    arenaFirst, gDmaArenaBytes);
			row(rline);
			const bool r2verified = r2programmed && (vC2 & kAtuEnable) != 0 && vBaseHi == 0 &&
			    vTgtHi == 0 && vBase == static_cast<uint32_t>(arenaFirst) &&
			    vLimit == static_cast<uint32_t>(arenaLast) && vTgt == static_cast<uint32_t>(arenaFirst);
			snprintf(rline, sizeof(rline), "[atu] in r2 verify ok=%u c2=%08x limit=%llx tgt=%llx",
			    r2verified ? 1u : 0u, vC2, static_cast<uint64_t>(vLimit),
			    static_cast<uint64_t>(vTgt));
			row(rline);
			if (r2verified) r2Ok = 1;
		}
	}
	/* r1's row says what the IOVA window is on return, not what the branch intended: the scan above
	 * either found it covered or programmed it, and the identity is in the row because a translating
	 * window fails exactly like no window at all. */
	const uint32_t r1Ok = (inCovered || gAtuInboundRegion >= 0) ? 1u : 0u;
	if (gAtuInboundRegion >= 0) {
		snprintf(rline, sizeof(rline), "[atu] in r1 identity iova=%08x pa=%08x span=%x region=%d",
		    static_cast<uint32_t>(kAtuInboundIova), static_cast<uint32_t>(kAtuInboundIova),
		    kAtuInboundSpan, gAtuInboundRegion);
	} else {
		snprintf(rline, sizeof(rline),
		    "[atu] in r1 identity iova=%08x pa=%08x span=%x region=none (covered, nothing written)",
		    static_cast<uint32_t>(kAtuInboundIova), static_cast<uint32_t>(kAtuInboundIova), kAtuInboundSpan);
	}
	row(rline);
	snprintf(rline, sizeof(rline),
	    "[atu] in order-guard: r1=%u r2=%u (covers both iATU-first and SMMU-first)", r1Ok, r2Ok);
	row(rline);

	unmapWindow(atuIn);
	unmapWindow(dbiIn);
	return covers ? 0 : -1;
}


int stage5a(uint32_t *slot, uint32_t *bank, uint32_t *smr, uint32_t *s2cr, uint64_t *arenaPa, uint32_t *arenaBytes)
{
	*slot = 0xFFFFFFFFu; *bank = 0; *smr = 0; *s2cr = 0; *arenaPa = 0; *arenaBytes = 0;
	char line[120];

	/* 1. the arena: physically contiguous, 4 KiB aligned by the mask, retained for the rest of the boot. */
	if (!gDmaArena) {
		/* Ask for memory BELOW 4 GiB first.  Every arena so far landed above it (0x145628000,
		 * 0x14a400000, 0x153428000 ...) and the boot host interface never answered a doorbell, which is
		 * also what a device that cannot fetch from a 36-bit address would look like.  A 32-bit-bounded
		 * allocation turns that hypothesis into a reading: if BHI completes with the image low, the
		 * address width is the cause; if it behaves the same, the cause is elsewhere and the higher
		 * allocation is restored on the next run. */
		gDmaArena = gReservedArena;
		gReservedArena = nullptr;
		kprintf("[wifi reserve] m5 reuse=%u\n", unsigned(gDmaArena != nullptr));
		if (!gDmaArena) gDmaArena = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
		    (IOOptionBits)kIODirectionInOut | (IOOptionBits)kIOMemoryPhysicallyContiguous,
		    kDmaArenaBytes, 0xFFFFFFFFull);
		if (!gDmaArena || gDmaArena->prepare() != kIOReturnSuccess) {
			/* Leave nothing armed behind: gDone makes this probe one-shot, so a descriptor left in the
			 * static after a failed prepare() could never be completed or released by anything. */
			if (gDmaArena) {
				/* prepare() failed, so there is no preparation to complete - releasing the descriptor is
				 * what keeps the static from holding an unusable arena for the rest of the boot. */
				gDmaArena->release();
				gDmaArena = nullptr;
			}
			row("[dby-pcie] m5 dma arena allocation failed");
			return -9;
		}
		gDmaArenaPa = gDmaArena->getPhysicalSegment(0, nullptr, kIOMemoryMapperNone);
		gDmaArenaBytes = static_cast<uint32_t>(gDmaArena->getLength());
	}
	*arenaPa = gDmaArenaPa;
	*arenaBytes = gDmaArenaBytes;
	snprintf(line, sizeof(line), "[dby-pcie] m5 arena pa=%llx size=%u %s", gDmaArenaPa, gDmaArenaBytes,
	    (gDmaArenaPa >> 32) ? "(above 4 GiB)" : "(below 4 GiB)");
	row(line);
	/* A2: the timebase the bhi row's wall_ns= is converted with, printed once.  It sits here rather than
	 * beside the measurement because a reader checking a wall clock wants the conversion factor from a row
	 * that precedes every measurement in the boot, not from the row being checked: the comment that follows
	 * the plus sign is the only place a hardcoded rate could hide, and a row that prints numer/denom cannot. */
	{
		static bool shown;
		if (!shown) {
			shown = true;
			uint32_t numer = 0, denom = 0;
			machTimebase(&numer, &denom);
			snprintf(line, sizeof(line),
			    "[dby-pcie] m5 timebase numer=%u denom=%u (mach_absolute_time ticks to nanoseconds)",
			    numer, denom);
			row(line);
		}
	}
	if (!gDmaArenaPa) return -9;

	/* 2. the stream.  The planner needs a read/write view of the SMMU's GR0 block; the callbacks are the
	 * same shape package/DbyAudio.cpp uses (smmuRd/smmuWr), local here because the audio ones are static. */
	Window smmu = {};
	if (!mapWindow(smmu, kAppsSmmu, kAppsSmmuSpan)) {
		row("[dby-pcie] m5 smmu map failed");
		return -9;
	}
	struct LocalSmmu {volatile uint8_t *va;};
	LocalSmmu view = {reinterpret_cast<volatile uint8_t *>(smmu.va)};
	struct smmu_io io = {};
	io.ctx = &view;
	io.rd = [](void *ctx, unsigned at) -> uint32_t {
		return *reinterpret_cast<volatile uint32_t *>(static_cast<LocalSmmu *>(ctx)->va + at);
	};
	io.wr = [](void *ctx, unsigned at, uint32_t value) {
		*reinterpret_cast<volatile uint32_t *>(static_cast<LocalSmmu *>(ctx)->va + at) = value;
		__asm__ volatile("dsb sy" ::: "memory");
	};

	struct smmu_plan plan = smmu_plan_bypass(&io, kPcieSid, gDmaArenaPa, gDmaArenaBytes);
	const char *error = plan.error;
	if (!error) {
		error = smmu_configure_bypass(&io, &plan, kPcieSid);
		/* Latch and print only what the configure call accepted: a slot row that looks healthy after a
		 * refused write is the shape of evidence this project has been burned by.  The failure branch
		 * below still prints the slot and the two words, so a refusal is readable rather than silent. */
		if (!error && plan.slot <= 127) {
			gSmmuSlot = plan.slot;
			gSmmuBank = plan.bank;
			gSmmuSmr = io.rd(io.ctx, 0x800 + 4 * plan.slot);
			gSmmuS2cr = io.rd(io.ctx, 0xc00 + 4 * plan.slot);
			*slot = plan.slot; *bank = plan.bank; *smr = gSmmuSmr; *s2cr = gSmmuS2cr;
			snprintf(line, sizeof(line), "[dby-pcie] m5 smmu sid=%04x slot=%u bank=%u smr=%08x s2cr=%08x t=%u",
			    kPcieSid, gSmmuSlot, gSmmuBank, gSmmuSmr, gSmmuS2cr, (gSmmuS2cr >> 16) & 3u);
			row(line);
		} else {
			snprintf(line, sizeof(line), "[dby-pcie] m5 smmu %s slot=%u bank=%u smr=%08x s2cr=%08x",
			    error ? error : "no free stream-match group", plan.slot, plan.bank,
			    plan.slot <= 127 ? io.rd(io.ctx, 0x800 + 4 * plan.slot) : 0u,
			    plan.slot <= 127 ? io.rd(io.ctx, 0xc00 + 4 * plan.slot) : 0u);
			row(line);
		}
	} else {
		snprintf(line, sizeof(line), "[dby-pcie] m5 smmu %s", error);
		row(line);
	}
	/* M5b: the opt-in VMID/TLB experiment, after M5 has accepted the stream and before the window goes
	 * away.  With neither boot argument set it reads no register, writes none and prints no row. */
	if (!error && plan.slot <= 127) smmuExperiment(io, plan.slot, plan.bank, gSmmuS2cr);
	unmapWindow(smmu);
	return error ? 6 : 0;
}



/* ---- M6a: the MHI register block, read before anything is downloaded ------------------------------
 *
 * M4 proved BAR0 answers at 0x224 (TCSR_SOC_HW_VERSION, major 2).  The next gate is the endpoint's MHI
 * register block, which sits at the start of that same BAR0 and is what the firmware download will be
 * driven through.  This stage reads it and nothing else: the register-space length, the two boot-host
 * interface offsets, MHI_CTRL and MHI_STATUS decoded into the state and execution-environment fields.
 * A device that has not been given firmware should read state PBL (0) with READY clear, which is the
 * baseline M6b has to move away from; a SYSERR bit or an implausible register length means the block
 * is not what we think it is, and is worth knowing before any download code exists.
 *
 * Returns 0 when the block looks like MHI, 7 when it does not, -1 when the window did not map. */
int stage6a(uint32_t *regLen, uint32_t *bhiOff, uint32_t *bhieOff, uint32_t *status)
{
	*regLen = 0; *bhiOff = 0; *bhieOff = 0; *status = 0;
	Window bar = {};
	if (!mapWindow(bar, kMemWindow, kMhiWindowSpan)) return -1;

	const uint32_t reglen = rd(bar.va, kMhiRegLen);
	const uint32_t bhi = rd(bar.va, kMhiBhiOff);
	const uint32_t bhie = rd(bar.va, kMhiBhieOff);
	const uint32_t ctrl = rd(bar.va, kMhiCtrl);
	const uint32_t sts = rd(bar.va, kMhiStatus);
	*regLen = reglen; *bhiOff = bhi; *bhieOff = bhie; *status = sts;

	char line[120];
	snprintf(line, sizeof(line), "[dby-pcie] m6 mhi reglen=%08x bhi=%08x bhie=%08x ctrl=%08x sts=%08x",
	    reglen, bhi, bhie, ctrl, sts);
	row(line);
	snprintf(line, sizeof(line), "[dby-pcie] m6 mhi state=%u ee=%u ready=%u syserr=%u",
	    (sts >> kMhiStateShift) & 0xFFu, (ctrl >> kMhiStateShift) & 0xFFu,
	    (sts & kMhiStatusReady) ? 1u : 0u, (sts & kMhiStatusSysErr) ? 1u : 0u);
	row(line);
	unmapWindow(bar);

	/* A register-space length of zero or one page's worth of ones is the "nothing here" shape; the
	 * MHI block declares a small length (0x100..0x1000 on these parts). */
	const bool plausible = reglen != 0 && reglen != 0xFFFFFFFFu && reglen <= 0x1000u &&
	    (sts & kMhiStatusSysErr) == 0;
	if (!plausible) {
		row("[dby-pcie] m6 mhi block does not look like MHI (length or SYSERR), no download attempted");
		return 7;
	}
	return 0;
}

/* Hand one image at a known physical address to the boot host interface, in the order
 * drivers/bus/mhi/host/boot.c uses (mhi_fw_load_bhi): BHI_STATUS cleared to zero, then the address
 * high and low, the size, the interrupt vector, a doorbell carrying a NON-ZERO session id, and a poll
 * of BHI_STATUS's low two bits (2 = transfer complete, 3 = error).  The execution environment is read
 * too, for the row, but it is not the completion signal - that was the mistake of the first attempt. */

bool retrainLink(Window &north, Window &parf, Window &dbi);

bool retrainLink(Window &north, Window &parf, Window &dbi)
{
	char line[120];
	const uint32_t cfg79 = kPadFuncGpio | kPadDrive2 | kPadPullDown | kPadOutputEnable;
	uint32_t got = 0;
	if (!padWrite(north, 79, cfg79, 0, &got)) {
		snprintf(line, sizeof(line), "[dby-pcie] retrain pad79 low mismatch got=%08x", got & kPadOwnedMask);
		row(line);
		return false;
	}
	IODelay(kPerstDelayUs);
	if (!padWrite(north, 79, cfg79, kPadOut, &got)) {
		snprintf(line, sizeof(line), "[dby-pcie] retrain pad79 high mismatch got=%08x", got & kPadOwnedMask);
		row(line);
		return false;
	}
	IODelay(kPerstDelayUs);
	/* A retrain re-latches the target speed, so the Gen1 request has to be repeated here or this helper
	 * would silently return the link to Gen2 (its caller is off by default, but it is the recovery path). */
	const uint32_t lnkctl2 = rd(dbi.va, kDbiLinkControl2);
	if ((lnkctl2 & 0xFu) != kLinkSpeedGen2) wr(dbi.va, kDbiLinkControl2, (lnkctl2 & ~0xFu) | kLinkSpeedGen2);
	const uint32_t ltssmBefore = rd(parf.va, kParfLtssm);
	wr(parf.va, kParfLtssm, ltssmBefore | (1u << 8));
	unsigned waited = 0;
	uint32_t elbi = 0, dll = 0, id = 0;
	bool up = false;
	while (waited < kLinkPollUs) {
		elbi = rd(dbi.va, kElbiStatus);
		if ((elbi & kLinkUpBit) != 0) {
			dll = rd(dbi.va, kDbiLinkStatus);
			id = rd(dbi.va, kDbiId);
			up = (dll & kDlllaBit) != 0 && id != 0xFFFFFFFFu && id != 0;
			if (up) break;
		}
		IODelay(kLinkPollStepUs);
		waited += kLinkPollStepUs;
	}
	snprintf(line, sizeof(line), "[dby-pcie] retrain ltssm %x->%x elbi=%08x dll=%08x id=%08x up=%u waited=%uus",
	    ltssmBefore, rd(parf.va, kParfLtssm), elbi, dll, id, up ? 1u : 0u, waited);
	row(line);
	return up;
}


/* The caller owns AP RSC DRV 2 active TCS 0 until this request is cleaned up. */
static void voteBluetoothAsd(Window &rsc, const QcomRscLayout &layout,
    const uint8_t *db, size_t dbSize)
{
	/* HarmonyOS 4.2 DT: ldoa16 starts at 3024 mV. The stock PMIC5 LDO table
	 * maps DT mode 4 (selected at the 10 mA threshold) to hardware value 7. */
	QcomRpmhResource asd = {};
	const int result = qcom_cmd_db_find(db, dbSize, "ldoa16", &asd);
	if (result != QcomRpmhOk || !asd.address || asd.address > UINT32_MAX - 8u) {
		kprintf("[bt-asd] cmd-db lookup failed rc=%d addr=%08x\n", result, asd.address);
		return;
	}

	const uint32_t addresses[] = {asd.address, asd.address + 8u, asd.address + 4u};
	const uint32_t values[] = {3024u, 7u, 1u};
	QcomRpmhWrite writes[16];
	const unsigned count = qcom_rpmh_active_request(&layout, kWifiTcs, addresses, values, 3, writes, 16);
	if (!count) {
		kprintf("[bt-asd] request preparation failed\n");
		return;
	}

	for (unsigned i = 0; i < count; ++i)
		wr(rsc.va, kRscTcsWindow + writes[i].offset, writes[i].value);

	/* Keep the existing TCS 0 settling interval. The request planner cleared the
	 * slot's IRQ before submission, so a fresh bit confirms RSC completion. */
	IODelay(2000);
	const uint32_t irq = rd(rsc.va, kRscTcsWindow + layout.irq_status);
	const bool done = irq != UINT32_MAX && (irq & (1u << kWifiTcs)) != 0;
	const unsigned finish = qcom_rpmh_finish(&layout, kWifiTcs, writes, 16);
	for (unsigned i = 0; i < finish; ++i)
		wr(rsc.va, kRscTcsWindow + writes[i].offset, writes[i].value);
	kprintf("[bt-asd] ldoa16 addr=%08x mv=%u mode=%u enable=%u irq=%08x done=%u\n",
	    asd.address, values[0], values[1], values[2], irq, done ? 1u : 0u);
}

/* Vote the four WLAN rails and the four PMIC clock outputs, once per boot, before the chip is enabled.
 * Split out of stage6k for one reason: ordering.  See the comment inside for the source that fixes the
 * order, and note that this is idempotent - a second call returns immediately, so the caller cannot vote
 * twice even though the probe reaches its entry point more than once. */
int wifiPowerVote(void)
{
	static bool ran;
	if (ran) return 0;
	char line[120];
	/* Function scope, so the latch and the return value below can see it. */
	bool ok = false;
	/* POWER FIRST, AND BEFORE THE CHIP IS ENABLED.  This block used to run inside the handoff, after the
	 * link was already trained - and that ordering was wrong against the one implementation that works on
	 * this tablet: the mainline port's device tree models the same part as qcom,qca6390-pmu with four
	 * external rails (s6a 0.95 V, s4a 1.8 V, s5a 1.9 V, s8c 1.35 V) and wlan-enable-gpios on GPIO20, and
	 * its power sequencing driver brings the rails up before it raises WLAN_EN (svesnav/linux-dby-w09
	 * sm8250-huawei-dby-w09.dts:137-160, and configure-and-build.sh enables POWER_SEQUENCING_QCOM_WCN and
	 * PCI_PWRCTRL_PWRSEQ for exactly that).  Raising WLAN_EN with the rails down and voting them later is
	 * the one thing this probe has done differently from every working implementation, so the vote moved
	 * here, ahead of every pad and every link access.  The result is printed as two masks and four addresses
	 * so a later boot can tell "voted" from "there was nothing to vote". */
	{
		constexpr size_t kDbSize = static_cast<size_t>(kCmdDbBytes);
		uint8_t *db = static_cast<uint8_t *>(IOMallocData(kDbSize));
		Window dbw = {}, rsc = {};
		if (db && mapWindow(dbw, kCmdDb, kCmdDbBytes) && mapWindow(rsc, kAppsRsc, kAppsRscBytes) &&
		    dby_apps_rsc_tcs0_lock() == QcomRpmhOk) {
			/* The planner walks the database byte by byte, so it is copied out of the uncached mapping
			 * once rather than read through it at memory speed for every lookup. */
			for (size_t i = 0; i < kDbSize; i += 4) {
				const uint32_t w = rd(dbw.va, static_cast<uint32_t>(i));
				memcpy(db + i, &w, 4);
			}
			const QcomRscLayout layout = qcom_rsc_layout(rd(rsc.va, 0));
			uint32_t found = 0, voted = 0;
			uint32_t addresses[4] = {0, 0, 0, 0};
			/* Rails first: a clock on an unpowered rail is not a clock.  Each rail takes the same three
			 * writes the audio path uses for its own - high power mode at +8, the voltage at the resource
			 * address, then enable at +4 - so one loop, one helper. */
			{
				auto rail = [&](const QcomRpmhResource &res, uint32_t millivolts) {
					const uint32_t words[3] = {res.address + 8u, res.address, res.address + 4u};
					const uint32_t values[3] = {7u, millivolts, 1u};
					QcomRpmhWrite writes[16];
					const unsigned n = qcom_rpmh_active_request(&layout, kWifiTcs, words, values, 3, writes, 16);
					for (unsigned k = 0; k < n; k++) wr(rsc.va, kRscTcsWindow + writes[k].offset, writes[k].value);
					IODelay(2000);
					const unsigned m = qcom_rpmh_finish(&layout, kWifiTcs, writes, 16);
					for (unsigned k = 0; k < m; k++) wr(rsc.va, kRscTcsWindow + writes[k].offset, writes[k].value);
				};
				uint32_t railsFound = 0, railsVoted = 0;
				uint32_t railAddresses[4] = {0, 0, 0, 0};
				for (unsigned i = 0; i < 4; i++) {
					QcomRpmhResource res;
					if (qcom_cmd_db_find(db, kDbSize, kWifiRails[i].name, &res) != 0) continue;
					railsFound |= 1u << i;
					railAddresses[i] = res.address;
					rail(res, kWifiRails[i].millivolts);
					railsVoted |= 1u << i;
				}
				/* Two masks, and the distinction matters: found says the name is in this unit's command
				 * database, voted says the request was issued for it.  Neither says the RSC accepted it -
				 * this path does not wait for the done interrupt (the audio path it copies does not either,
				 * while package/AdspProbe.cpp's does) - so a mask that matches is not proof of a live vote,
				 * only of an attempted one. */
				snprintf(line, sizeof(line), "[dby-pcie] m6k rails found=%x voted=%x %08x %08x %08x %08x",
				    railsFound, railsVoted, railAddresses[0], railAddresses[1], railAddresses[2],
				    railAddresses[3]);
				row(line);
				/* AON/DIG, RFA1 and RFA2 are kWifiRails[0], [2] and [3]. */
				constexpr uint32_t kBluetoothSharedRails = (1u << 0) | (1u << 2) | (1u << 3);
				if ((railsVoted & kBluetoothSharedRails) == kBluetoothSharedRails)
					voteBluetoothAsd(rsc, layout, db, kDbSize);
				else
					kprintf("[bt-asd] shared rail request missing, votes=%x\n", railsVoted);
			}
			for (unsigned i = 0; i < 4; i++) {
				QcomRpmhResource res;
				if (qcom_cmd_db_find(db, kDbSize, kWifiClocks[i], &res) != 0) continue;
				found |= 1u << i;
				addresses[i] = res.address;
				/* A clock's vote is one word at the resource address with the value that turns it on:
				 * the same shape the port writes with t970_rpmh_write(name, 0, 1). */
				const uint32_t value = 1;
				QcomRpmhWrite writes[16];
				const unsigned n = qcom_rpmh_active_request(&layout, kWifiTcs, &res.address, &value, 1,
				    writes, 16);
				for (unsigned k = 0; k < n; k++) wr(rsc.va, kRscTcsWindow + writes[k].offset, writes[k].value);
				IODelay(2000);
				const unsigned m = qcom_rpmh_finish(&layout, kWifiTcs, writes, 16);
				for (unsigned k = 0; k < m; k++) wr(rsc.va, kRscTcsWindow + writes[k].offset, writes[k].value);
				voted |= 1u << i;
			}
			snprintf(line, sizeof(line), "[dby-pcie] m6k clocks found=%x voted=%x %08x %08x %08x %08x",
			    found, voted, addresses[0], addresses[1], addresses[2], addresses[3]);
			row(line);
			/* Latched below, only after the vote has actually been issued: a mapping or allocation failure
			 * is not something to remember as done, even though this probe reaches its entry point once. */
			ok = true;
			dby_apps_rsc_tcs0_unlock();
		} else {
			row("[dby-pcie] m6k clocks not votable: command database, RSC mapping or TCS lock unavailable");
		}
		/* One exit, so the mapping and the allocation are released exactly once on both paths. */
		unmapWindow(dbw);
		unmapWindow(rsc);
		if (db) IOFreeData(db, kDbSize);
	}
	if (ok) ran = true;
	return ok ? 0 : -1;
}

/* A windowed access to the chip's SoC-side registers.  `at()` is the whole protocol: below the window
 * start the offset is used as it is; above it the selector is written first and the access lands at
 * the window start plus the offset's low nineteen bits.  Both the write and a read-back of the selector
 * complete before the real access, because a posted selector write that is still in flight would send
 * the access to the previous window. */
uint32_t regAt(volatile uint32_t *regs, uint32_t off)
{
	if (off < kPcieWindowStart) return off;
	wr(regs, kPcieWindowSel, kPcieWindowEnable | ((off >> 19) & 0x3F));
	(void)rd(regs, kPcieWindowSel);
	return kPcieWindowStart + (off & kPcieWindowRangeMask);
}

uint32_t regRd(volatile uint32_t *regs, uint32_t off) {return rd(regs, regAt(regs, off));}
void regWr(volatile uint32_t *regs, uint32_t off, uint32_t value) {wr(regs, regAt(regs, off), value);}

/* M6k: wake the WLAN subsystem up before ringing its doorbell.
 *
 * The 2026-11-22 20:35 boot settled a lot and left one thing unexplained: the boot host interface is
 * readable, writable, in PBL, and has a live inbound window over the image, yet a correct doorbell is
 * never consumed - the status register does not even echo the sequence number.  A device whose PCIe
 * stub answers while the subsystem behind it is not running looks exactly like that, and the working
 * same-chip port does a great deal about it before its first doorbell (UniXNU-gts7xlwifi
 * package/T970WifiProbe.cpp:687-740, "ath11k_pci_sw_reset(power_on) before MHI, as Linux v6.6
 * drivers/net/wireless/ath/ath11k/pci.c does for QCA6390"): it clears WLAON_QFPROM_PWR_CTRL's
 * VDD4BLOW and bit 0, zeroes WLAON_WARM_SW_ENTRY so the chip's Q6 does not take the warm path into a
 * dead loop, clears the MHI vector registers with ath11k_mhi_clear_vector(), and resets MHI_CTRL to
 * clear the error state a reset leaves behind.
 *
 * What this stage deliberately does NOT do yet, and why: the same port's sequence also writes the
 * PCIe hot reset through the window, clears all interrupts, pulses PCIE_SOC_GLOBAL_RESET (0x3008,
 * which took this probe down twice when it was reached without any of this preamble) and writes the
 * LTSSM.  Each of those can drop the link that the rest of this boot depends on.  They belong in the
 * next stage, one at a time, after this one's rows show whether the power and warm-entry state was
 * the reason the doorbell was ignored. */
int stage6k(void)
{
	/* ONCE per boot, not once per handoff.  The probe reaches this function twice on a stage-10 boot (two
	 * runs, two arena addresses), and the sequence below resets MHI_CTRL: on a second pass that would reset
	 * the endpoint the first pass had just woken, and if the reset drops the BAR decode there is no
	 * recovery inside the same boot - kRetrainBeforeBhi is off by default.  This is the same one-shot
	 * idiom the probe's entry point uses (gDone). */
	static bool ran;
	if (ran) return 0;
	ran = true;

	/* Note on state this leaves behind: the last windowed access selects window 60 (0x1e08228), so the
	 * selector is left at 60 rather than 63.  Every later access in this file either goes through regAt()
	 * - which re-selects from the offset - or addresses a register below 0x80000, which does not use the
	 * selector at all.  Nothing else may assume the selector still holds the last window it wrote. */
	Window regs = {};
	if (!mapWindow(regs, kMemWindow, kMemWindowSpan)) {
		row("[dby-pcie] m6k register window did not map, endpoint left as it was");
		return -1;
	}
	char line[120];
	volatile uint32_t *r = regs.va;


	const uint32_t qfBefore = regRd(r, kWlaonQfpromPwrCtrl);
	const bool qfPlausible = qfBefore != 0xFFFFFFFFu && qfBefore != 0;
	if (qfPlausible) regWr(r, kWlaonQfpromPwrCtrl, qfBefore & ~kWlaonQfpromClear);
	const uint32_t qfAfter = regRd(r, kWlaonQfpromPwrCtrl);
	snprintf(line, sizeof(line), "[dby-pcie] m6k qfprom %08x -> %08x (clear mask %x) plausible=%u",
	    qfBefore, qfAfter, kWlaonQfpromClear, qfPlausible ? 1u : 0u);
	row(line);

	const uint32_t cookie = regRd(r, kWlaonQ6CookieAddr);
	const uint32_t warmBefore = regRd(r, kWlaonWarmSwEntry);
	if (warmBefore != 0xFFFFFFFFu && warmBefore != 0) regWr(r, kWlaonWarmSwEntry, 0);
	snprintf(line, sizeof(line), "[dby-pcie] m6k cookie=%08x warm=%08x -> %08x",
	    cookie, warmBefore, regRd(r, kWlaonWarmSwEntry));
	row(line);

	for (unsigned i = 0; i < 4; i++) wr(r, kMhiVectorRegs[i], 0);
	snprintf(line, sizeof(line), "[dby-pcie] m6k mhi vectors cleared %08x %08x %08x %08x",
	    rd(r, kMhiVectorRegs[0]), rd(r, kMhiVectorRegs[1]), rd(r, kMhiVectorRegs[2]), rd(r, kMhiVectorRegs[3]));
	row(line);

	/* Clear any interrupt the chip is still holding.  The working port's comment is specific about why:
	 * a reset leaves one pending that crashes the secondary boot loader as soon as it unmasks interrupts
	 * (T970WifiProbe.cpp:712, ath11k's clear_all_intrs). */
	row("[dby-pcie] m6k int clear: touching 1e08228");
	regWr(r, kPcieIntAllClear, 0xFFFFFFFFu);
	snprintf(line, sizeof(line), "[dby-pcie] m6k int clear readback=%08x", regRd(r, kPcieIntAllClear));
	row(line);

	/* The SoC global reset, pulsed through the same window.  The row that says it is being touched comes
	 * before the access, not after: two earlier boots died on this register without printing anything, and
	 * if that happens again this boot's rows must say which line it was. */
	row("[dby-pcie] m6k soc reset: touching 3008");
	const uint32_t socBefore = rd(r, kPcieSocGlobalReset);
	if (socBefore == 0xFFFFFFFFu) {
		/* All ones is not a value this register can hold; writing it back would assert every bit - and
		 * this is the register whose access took two boots down.  Report and leave it alone. */
		row("[dby-pcie] m6k soc reset reads all ones, not written; the reset pulse is skipped");
	} else {
		wr(r, kPcieSocGlobalReset, socBefore | kPcieSocGlobalResetV);
		(void)rd(r, kPcieSocGlobalReset);
		IODelay(kSocResetDelayUs);
		wr(r, kPcieSocGlobalReset, socBefore & ~kPcieSocGlobalResetV);
		(void)rd(r, kPcieSocGlobalReset);
		IODelay(kSocResetDelayUs);
		snprintf(line, sizeof(line), "[dby-pcie] m6k soc reset %08x -> %08x", socBefore,
		    rd(r, kPcieSocGlobalReset));
		row(line);
	}

	/* The reset a driver performs before MHI: the bit is expected to clear itself when the block has
	 * taken it, and MHI_STATUS's SYSERR goes with it.  If the block answers all ones afterwards, the
	 * endpoint dropped its own configuration and the BAR/CONFIG pair has to be written again - that is
	 * the lesson of the PERST# experiment (kRetrainBeforeBhi), applied here instead of assumed away. */
	const uint32_t ctrlBefore = rd(r, kMhiCtrl);
	wr(r, kMhiCtrl, kMhiCtrlReset);
	/* Wait for the block to take it.  This is the step the 20:52 boot shows was missing: the bit read
	 * back set ten milliseconds later, and the doorbell was rung while the block was still in reset. */
	unsigned resetWaited = 0;
	uint32_t ctrlAfter = rd(r, kMhiCtrl);
	while ((ctrlAfter & kMhiCtrlReset) != 0 && resetWaited < kMhiResetPollUs) {
		IODelay(kMhiResetPollStepUs);
		resetWaited += kMhiResetPollStepUs;
		ctrlAfter = rd(r, kMhiCtrl);
	}
	const bool resetReleased = (ctrlAfter & kMhiCtrlReset) == 0;
	if (resetReleased) {
		snprintf(line, sizeof(line), "[dby-pcie] m6k mhi reset released after %uus (ctrl=%08x)",
		    resetWaited, ctrlAfter);
		row(line);
	} else {
		/* The working port's state machine does not ring a doorbell in this state, and neither should
		 * this probe: a block that is still in reset ignores it, and ringing anyway would put a row that
		 * looks like a device fault on top of a condition this probe caused itself. */
		snprintf(line, sizeof(line),
		    "[dby-pcie] m6k mhi reset still set after %uus (ctrl=%08x), the handoff is refused",
		    resetWaited, ctrlAfter);
		row(line);
	}
	const uint32_t regLenAfter = rd(r, kMhiRegLen);
	snprintf(line, sizeof(line), "[dby-pcie] m6k mhi ctrl %08x -> %08x reglen=%08x sts=%08x",
	    ctrlBefore, ctrlAfter, regLenAfter, rd(r, kMhiStatus));
	row(line);
	bool recovered = regLenAfter != 0xFFFFFFFFu;
	if (!recovered) {
		Window conf = {};
		if (mapWindow(conf, kConfWindow, kConfWindowSpan)) {
			/* Same two writes M4 does, with the same treatment of the command/status word: keep every
			 * low-half command bit and carry the status half back exactly as it was read, because those
			 * bits are write-one-to-clear and dropping them to zero would acknowledge them. */
			const uint32_t cmdBefore = rd(conf.va, kCfgCommand);
			wr(conf.va, kCfgBar0, kCfgBar0Value);
			wr(conf.va, kCfgCommand,
			    (cmdBefore & 0xFFFF0000u) | ((cmdBefore & 0xFFFFu) | kCfgCommandMemMaster));
			snprintf(line, sizeof(line),
			    "[dby-pcie] m6k endpoint re-armed cmd=%04x bar0=%08x reglen=%08x",
			    rd(conf.va, kCfgCommand) & 0xFFFFu, rd(conf.va, kCfgBar0), rd(r, kMhiRegLen));
			row(line);
			recovered = rd(r, kMhiRegLen) != 0xFFFFFFFFu;
		}
		unmapWindow(conf);
	}
	unmapWindow(regs);
	/* A block that still reads all ones after the reset and the re-arm is an endpoint this boot cannot
	 * talk to, and ringing its doorbell would only add rows that look like a device failure.  A block still
	 * held in reset is the same answer for the same reason. */
	if (!resetReleased) return -1;
	if (!recovered) {
		row("[dby-pcie] m6k the register block did not come back, the handoff is refused");
		return -1;
	}
	return 0;
}

/* Print what the primary boot loader logged about the handoff that just failed.  Five rows: the four
 * single registers, then the twenty-word log in groups of five.  Called only after the poll, because the
 * window it maps (the whole 1 MiB BAR0) is not the one bhiHandoff is using, and only on a failure, because
 * on success these registers describe a boot the device has already left behind. */
void pblLog(void)
{
	Window regs = {};
	if (!mapWindow(regs, kMemWindow, kMemWindowSpan)) {
		row("[dby-pcie] m6l pbl log window did not map");
		return;
	}
	char line[120];
	volatile uint32_t *r = regs.va;
	snprintf(line, sizeof(line), "[dby-pcie] m6l pbl log=%08x cfg=%08x boot=%08x dbg2=%08x",
	    regRd(r, kPblLogging), regRd(r, kPblWlanBootCfg), regRd(r, kPblBootstrapStatus),
	    regRd(r, kPcieBhiErrDbg2));
	row(line);
	for (unsigned base = 0; base < kPblLogWords; base += 5) {
		uint32_t w[5];
		for (unsigned i = 0; i < 5; i++)
			w[i] = regRd(r, kPblLogBase + 4u * (base + i));
		snprintf(line, sizeof(line), "[dby-pcie] m6l log%02u %08x %08x %08x %08x %08x",
		    base, w[0], w[1], w[2], w[3], w[4]);
		row(line);
	}
	unmapWindow(regs);
}

/* What a bhiHandoff call measured, kept in the order its rows already print it so stage6c() can emit the
 * single w0 line the W0 evidence table is read from.  A file-scope value rather than a fifth parameter:
 * the call already returns two values through pointers, this one has no other reader, and a global is
 * what the probe already uses for the arena and the census mirror.  measured is false on every refusal
 * path, which is what keeps the w0 row from printing zeros that would read as a quiet success. */
struct BhiOutcome {
	uint32_t status;    /* BHI_STATUS as it stood when the poll ended */
	uint32_t xfer;      /* (status >> 30) & 3: 0 reset, 2 success, 3 error */
	uint32_t err;       /* BHI_ERRCODE, offset 0x30 */
	uint32_t dbg1, dbg2, dbg3;
	/* 0xFF, not 0, for both environments: on a refusal nothing was read, and 0 is PBL - a value a reader
	 * would take as "the endpoint was in the download state after all". */
	uint32_t eeBefore = 0xFFu;  /* BHI_EXECENV low byte before the download */
	uint32_t ee = 0xFFu;        /* ... at the end of the last poll (the BHIe stage's, when it ran) */
	uint32_t offered;   /* bytes the BHI transfer was asked to hand over */
	/* What the BHIe stage did, as one token for the w0 row: "none" when the file fitted one transfer,
	 * "ok", "err", "timeout", "layout" (the remainder does not fit the arena), "nomap" (BAR0 or the arena
	 * could not be mapped), "mission" (the endpoint booted past the SBL on its own), "ee" (the SBL never
	 * appeared), or "n/a" when no BHI transfer happened at all. */
	const char *bhie = "n/a";
	bool measured;
};
BhiOutcome gBhiOutcome;

/* The doorbell's sequence number for this boot.  Mainline draws a fresh random non-zero value for every
 * transfer (MHI_RANDOM_U32_NONZERO(BHI_TXDB_SEQNUM_BMSK): drivers/bus/mhi/host/boot.c:273 for BHI and
 * :225 for BHIe, macro at host/internal.h:179, mask GENMASK(29, 0) at common.h:66).  This probe wrote
 * the constant 0x1A5A0001 until now - inside the mask, non-zero, and identical on every boot.  A boot
 * loader that tells one transfer from the next by that number is a device this record cannot rule out,
 * so the value is generated rather than chosen.
 *
 * Entropy: the boot's own timer, run through a 64-bit finalizer so two boots a millisecond apart do not
 * ring with numbers a millisecond apart.  Nothing here needs a cryptographic draw - the number only has
 * to differ between boots - and the kernel RNG is deliberately not used: this runs at a point where
 * nothing has established that the pool is ready.  Cached, so both doorbells share one value; mainline
 * draws two, but the two handoffs here are one download, and the device never echoes either number back
 * (BHI_STATUS carries no sequence field, and the BHIe status field's copy is reported, not checked). */
uint32_t bhiSeqNum()
{
	static uint32_t seq;
	if (seq != 0) return seq;
	uint64_t x = mach_absolute_time();
	x ^= 0x9E3779B97F4A7C15ull * (x + 1ull);
	x ^= x >> 33;
	x *= 0xFF51AFD7ED558CCDull;
	x ^= x >> 33;
	x *= 0xC4CEB9FE1A85EC53ull;
	x ^= x >> 33;
	seq = static_cast<uint32_t>(x) & kBhiTxDbSeqNumMask;
	if (seq == 0u) seq = 1u;   /* GENMASK(29, 0) and non-zero: zero is not a sequence number */
	return seq;
}

/* ---- M6q: what the endpoint says it is, and what its context bank has faulted on -----------------
 *
 * One row, printed twice with where=pre and where=post: the same thirteen registers before the doorbell
 * and after the poll.  The pre copy is the state the transfer starts from; the post copy is what is
 * left of it once the device has answered - or stopped answering - and on this unit that is where a
 * block that reads all ones can no longer be told from a block that never held a boot loader unless the
 * two rows are compared.
 *
 * Read-only, deliberately, and for two reasons that are not the same reason:
 *
 * 1. The BHI identity registers (0x00, 0x04, 0x40, 0x48, 0x4c..0x5c, 0x64..0x70) are read and nothing
 *    else.  No upstream document or MHI source says any one of them is read-clear, and the host code
 *    that reads them treats them as ordinary registers: mhi_fw_load_handler() reads BHI_SERIALNU into
 *    mhi_cntrl->serial_number on EVERY firmware load (notes/S1-src/mhi/boot.c:507-511) and
 *    oem_pk_hash_show() reads all four BHI_OEMPKHASH words on every sysfs read (init.c:102-108), neither
 *    of which would work twice on a register that clears itself when read.  The one read-clear idiom in
 *    that source tree is ath11k's WLAON_SOC_RESET_CAUSE_REG, read once on purpose (S1-src/pci.c:229-233),
 *    and it is not one of the BHI offsets below.  They are
 *    therefore treated as plain registers here; if a later boot shows them changing between the pre and
 *    post rows while nothing else did, that is the observation, not a prediction.
 * 2. The context bank's CB_FSR is READ and NOT cleared even when it holds a fault.  That is the same
 *    rule the m6n rows above follow for the global fault registers, and it has a concrete cost if it is
 *    broken: the apps SMMU is shared with the audio and touch streams, whose banks sit beside this one,
 *    and acknowledging a fault here would delete the other owners' evidence.  CB_FSR on an ARM SMMU-500
 *    is sticky until a write acknowledges it, so a read leaves the byte-for-byte state m6n reports.
 * 3. The stage-1 bank is read the same way, and for the same reason.  Once the endpoint's stream
 *    points at that bank every translation fault the endpoint takes is recorded there.  The two
 *    banks can be the same or different, so both values are printed and neither is inferred: M5c
 *    takes a bank no SMR references at scan time (bank 73 is excluded because the PCIe stream and
 *    the audio stream this repo binds in DbyAudio.cpp both name it), while cbbank is M5's own
 *    latch; if that latch is unreferenced when the scan runs - the endpoint's SMR absent or not
 *    TYPE=TRANSLATE - the scan can land on it too.  The printed pair answers for the boot that
 *    produced it, not for an assumption about the layout.  s1fsr is the reading that answers for the
 *    mapped stream: 0x400 on this unit, the AArch64 FORMAT bit, which is not a fault and reads the
 *    same before and after a failed transfer.  Both banks are read, neither is cleared, and the s1
 *    pair is skipped (left at the
 *    "not read" sentinel) when M5c did not run.
 *
 * The context bank is addressed the way package/SmmuBypass.h addresses it, because that is the same
 * bank M5 reserved for stream 0x1c01: the CB register block is at (pages + bank) * 4096, where pages is
 * 1 << (NUMPAG + 1) from IDR1, and CB_FSR is at 0x58 inside it - the offset the working same-chip port
 * reads for the same purpose (UniXNU-gts7xlwifi package/T970WifiProbe.cpp:770-772).  Recomputing pages
 * from IDR1 rather than latching it keeps this row independent of M5's own bookkeeping, which is the
 * point of a cross-check. */
void m6qRow(Window &bar, uint32_t bhi, const char *where)
{
	/* 320 bytes: thirteen eight-digit words and six labels for the endpoint, two more words and two
	 * more labels for the stage-1 bank, and where= come to about 240 with these field names.  row()
	 * keeps 120 bytes per row in the page mirror, so the mirror truncates this line while the console
	 * row - the channel every row in this record was read from - carries it whole; the "bhi wrote" row
	 * above already lives with the same trade at 137 characters. */
	char line[320];
	/* Not 0, not all ones: a value that reads as "this was not read", which is the honest field for a
	 * boot where M5 never reached the point of reserving a bank, and for a boot where M5c built no
	 * stage-1 bank. */
	uint32_t cbfsr = 0xFFFFFFFFu, cbbank = 0xFFFFFFFFu;
	uint32_t s1fsr = 0xFFFFFFFFu, s1bank = 0xFFFFFFFFu;
	if (gSmmuSlot != 0xFFFFFFFFu || gS1Ready) {
		Window smmu = {};
		if (mapWindow(smmu, kAppsSmmu, kAppsSmmuSpan)) {
			const uint32_t idr1 = rd(smmu.va, 0x24);
			const uint32_t pages = 1u << (((idr1 >> 28) & 7u) + 1u);
			if (pages <= 128u) {
				if (gSmmuSlot != 0xFFFFFFFFu) {
					const uint64_t cb = static_cast<uint64_t>(pages + gSmmuBank) * 4096u;
					if (cb + 0x58u + 4u <= kAppsSmmuSpan) {
						cbfsr = rd(smmu.va, static_cast<uint32_t>(cb + 0x58u));
						cbbank = gSmmuBank;
					}
				}
				if (gS1Ready && gS1Bank != 0xFFFFFFFFu) {
					const uint64_t cb1 = static_cast<uint64_t>(pages + gS1Bank) * 4096u;
					if (cb1 + 0x58u + 4u <= kAppsSmmuSpan) {
						s1fsr = rd(smmu.va, static_cast<uint32_t>(cb1 + 0x58u));
						s1bank = gS1Bank;
					}
				}
			}
			unmapWindow(smmu);
		}
	}
	/* A device is free to report a BHI offset near the end of the page, and rd() does not bounds-check.
	 * The stage's own gate above still admits a bhi large enough that these four extra words would read
	 * past the mapping, so the row refuses itself rather than the transfer being refused: the doorbell
	 * path is not this row's to change. */
	if (bhi + kBhiDescribeEnd > kMhiWindowSpan) {
		snprintf(line, sizeof(line),
		    "[dby-pcie] m6q bhi=%08x leaves no room for the identity registers in one page, not read (where=%s)",
		    bhi, where);
		row(line);
		return;
	}
	snprintf(line, sizeof(line),
	    "[dby-pcie] m6q bhiver=%08x:%08x serial=%08x numseg=%08x msmhwid=%08x %08x %08x %08x %08x "
	    "oempkhash=%08x %08x %08x %08x cbfsr=%08x cbbank=%x s1fsr=%08x s1bank=%x where=%s",
	    rd(bar.va, bhi + kBhiVersionMinor), rd(bar.va, bhi + kBhiVersionMajor),
	    rd(bar.va, bhi + kBhiSerialNum), rd(bar.va, bhi + kBhiNumSeg),
	    rd(bar.va, bhi + kBhiMsmHwId), rd(bar.va, bhi + kBhiMsmHwId + 4u),
	    rd(bar.va, bhi + kBhiMsmHwId + 8u), rd(bar.va, bhi + kBhiMsmHwId + 12u),
	    rd(bar.va, bhi + kBhiMsmHwId + 16u),
	    rd(bar.va, bhi + kBhiOemPkHash), rd(bar.va, bhi + kBhiOemPkHash + 4u),
	    rd(bar.va, bhi + kBhiOemPkHash + 8u), rd(bar.va, bhi + kBhiOemPkHash + 12u),
	    cbfsr, cbbank, s1fsr, s1bank, where);
	row(line);
}

/* ---- M6w: the endpoint's MSI capability -------------------------------------------------------
 *
 * The one step of the vendor's bring-up this probe has never taken.  ath11k arms the endpoint's
 * interrupts before it hands the PBL its firmware - ath11k_pci_power_up() calls
 * ath11k_pci_msi_enable() at drivers/net/wireless/ath/ath11k/pci.c:810 and only then
 * ath11k_mhi_start() at :812, which is where the whole BHI/BHIe download lives - and the "enable"
 * that function performs is nothing but the Enable bit of the MSI capability's Message Control word
 * in configuration space.  Every boot this probe has made wrote to BAR0, to GCC, to the pads and to
 * the SMMU; not one of them ever touched that word.  So "the PBL wants a vector it can raise before
 * it will accept an image" is the only hypothesis in this line's record that hardware has not
 * already answered.
 *
 * Why it is not absurd on its face: on ARM64 an endpoint's MSI capability normally holds a GIC ITS
 * doorbell - address = the ITS GITS_TRANSLATER page, data = the event id - and a boot loader that
 * has to report progress (this one latches BHI_ERRDBG1/3 before it rejects an image) may well
 * refuse to start with no way to report.  The QCA6390 is an ordinary PCIe endpoint on this bridge
 * (M4 read vendor 0x17cb through the CFG0 window), so the word is reachable, and the read-only half
 * of this block costs one mapping of a window M4 has already armed and left armed.
 *
 * Eight switches, all of them absent by default.  Until 2026-12-03 none of them could live in
 * board.toml because its budget was spent; the A2 cut in board.toml paid for one of them -
 * dby-msi-enable=3 costs 17 bytes and the line lands at 994/1000 - so it is that level, and not a
 * second switch, that F1 is meant to run on.  The other seven stay in the payload's own unixnu.toml
 * when a round needs them.
 *
 *   dby-msi-enable=1   read-only: the same two rows the default boot prints, plus one line saying
 *                      that arming needs =2 or =3.  Nothing in configuration space is written.
 *   dby-msi-enable=2   an arming level.  It aims the vector at a target this probe can name - the
 *                      scratch page, or an explicit address inside the probe's own arena - then
 *                      masks it, sets Enable and (unless asked to keep the mask) unmasks it.  A
 *                      level-2 boot still has to name that target; nothing is implied at =2.
 *   dby-msi-enable=3   = 2 + the probe's own sink page + the root complex's iMSI receiver: with no
 *                      target named it aims at the same arena tail page dby-msi-scratch=1 prepares,
 *                      through the same branch and the same variables (one sink page, never a second
 *                      one), then DBI 0x820/0x824 take the same address, 0x82c is cleared and 0x828
 *                      is enabled, so an inbound write that matches is consumed by the receiver
 *                      instead of reaching that page.  Self-sufficient on purpose: dby-msi-enable=3
 *                      alone arms both halves, which is what makes it affordable - 17 bytes for the
 *                      level but not another 18 for dby-msi-scratch=1 beside it.  A third level
 *                      rather than a second argument because the line has no room for one:
 *                      board.toml's A2 budget leaves this level 994 bytes of the 1000 allowed.
 *   dby-msi-scratch=1  aim the vector at the arena's last page, zeroed first, and look for the magic
 *                      below in it after every handoff.  This is the form the experiment is meant to
 *                      be run in: a posted write into a page this probe owns has no side effect, and
 *                      the page answers "did the endpoint send one" directly - on a =2 boot.  With
 *                      =3 the receiver consumes the match, so the page falls silent and the 0x830
 *                      row is the answer instead (see the F1 block below).
 *   dby-msi-addr=<hex>        Message Address Low for the explicit form; it has to fall inside the
 *                             arena, and zero reads as absent.
 *   dby-msi-addrhi=<hex>      Message Address High, only on a capability whose Message Control bit 7
 *                             says it carries a 64-bit address.
 *   dby-msi-data=<hex>        Message Data for the explicit form; zero reads as absent, so that form
 *                             needs a non-zero data word.
 *   dby-msi-mask=1            set Enable but keep the vector masked: "did the enable bit take"
 *                             without letting the endpoint write anywhere.
 *
 * A word whose argument is absent is not written.  Zero also reads as absent, which is the convention
 * the SMMU arguments already use - PE_parse_boot_argn cannot tell a present zero from a missing
 * argument.  The Message Address that is already in configuration space is never a target: a value a
 * previous OS left there is exactly the address this block must not fire into, so a boot that asks to
 * arm without naming a target is refused with a row and no store.
 *
 * With no argument given this block only reads: one row (two when the capability advertises
 * per-vector masking, because its Mask/Pending pair is a field this row was asked to report) and not
 * one store. */
constexpr uint32_t kCfgCommandStatus = 0x04;      /* command in the low half, status in the high half */
constexpr uint32_t kCfgStatusCapList = 1u << 20;  /* status bit 4: a capability list follows the header */
constexpr uint32_t kCfgCapabilityPtr = 0x34;      /* type-0 header: first capability's offset, low byte */
constexpr uint32_t kCfgCapFirst = 0x40;           /* the type-0 header ends here; nothing below it */
constexpr uint32_t kCfgCapIdMsi = 0x05;           /* PCI_CAP_ID_MSI */
constexpr unsigned kCfgCapWalkLimit = 48;         /* bounded: a cycle or a garbage pointer is a reading */
constexpr uint32_t kMsiCtrl = 0x02;               /* Message Control, the 16-bit word at cap + 2 */
/* Message Address Low, an offset INSIDE the MSI capability (cap + 0x04).  Not the same register as the
 * root complex's kImiAddrLo below, which is 0x820 - a DBI offset: the two names differ by one letter and
 * name registers in two different address spaces. */
constexpr uint32_t kMsiAddrLow = 0x04;
constexpr uint32_t kMsiAddrHigh = 0x08;           /* present only in the 64-bit layout */
constexpr uint32_t kMsiData = 0x08;               /* 32-bit layout: Message Data at cap + 0x08 */
constexpr uint32_t kMsiData64 = 0x0C;
constexpr uint32_t kMsiMask = 0x0C;               /* 32-bit layout: Mask at cap + 0x0C */
constexpr uint32_t kMsiMask64 = 0x10;
constexpr uint32_t kMsiCtrlEnable = 1u << 0;
constexpr uint32_t kMsiCtrlMmeShift = 1;          /* Multiple Message Enable, bits 3:1 */
constexpr uint32_t kMsiCtrl64Bit = 1u << 7;
constexpr uint32_t kMsiCtrlPvm = 1u << 8;         /* per-vector masking capable */
constexpr uint32_t kMsiCtrlFunctionMask = 1u << 12;   /* Message Control bit 12: Function Mask (PVM only) */
/* Command[1] gates the HOST's decodes into the endpoint; it does not gate the endpoint's own writes.
 * Command[2] does, and an MSI is the endpoint's own write, so Command[2] is the guard. */
constexpr uint32_t kCfgCommandMemory = 1u << 1;
constexpr uint32_t kCfgCommandBusMaster = 1u << 2;
constexpr uint32_t kMsiScratchPageBytes = 0x1000;
/* Message Data is a 16-bit field, so the word that can land in the scratch page is the low half of
 * this value, zero-extended by the endpoint's 32-bit MSI write.  The poll compares that half and
 * prints the whole word it found. */
constexpr uint32_t kMsiScratchMagic = 0xDB9A6390u;

/* The endpoint's configuration space decodes in four-byte units, so every access below is one
 * 32-bit read at a four-byte-aligned offset and the byte and word reads are extracts of it.  The
 * capability walk is the only caller that needs a one-byte read, and it reads the dword the byte
 * lives in rather than inventing a narrower decode the CFG0 region does not have. */
inline uint32_t cfgRead(Window &w, uint32_t off) {return rd(w.va, off);}
inline uint32_t cfgRead8(Window &w, uint32_t off) {return (rd(w.va, off & ~3u) >> ((off & 3u) * 8)) & 0xFFu;}
inline uint32_t cfgRead16(Window &w, uint32_t off) {return (rd(w.va, off & ~3u) >> ((off & 2u) * 8)) & 0xFFFFu;}

/* The same store and the same dsb sy the MMIO helper performs, under a name that says which space
 * it lands in: configuration space is reachable only through this one window, and the endpoint has
 * to see the store before the next read of any kind. */
inline void cfgWrite(Window &w, uint32_t off, uint32_t value)
{
	w.va[off / 4] = value;
	__asm__ volatile("dsb sy" ::: "memory");
}

/* A 16-bit word (Message Control) shares its dword with the capability's own id and next bytes, so
 * it is written as a read-modify-write of that dword.  A plain four-byte store at cap + 2 would
 * round down to cap and overwrite the capability id with the low half of the control word. */
inline void cfgWrite16(Window &w, uint32_t off, uint32_t value)
{
	const uint32_t shift = (off & 2u) * 8;
	const uint32_t keep = rd(w.va, off & ~3u);
	cfgWrite(w, off & ~3u, (keep & ~(0xFFFFu << shift)) | ((value & 0xFFFFu) << shift));
}

/* ---- the scratch page the MSI experiment aims at ----------------------------------------------
 *
 * MSI is a posted memory write: the endpoint writes its Message Data to the Message Address.  Aimed
 * at a page this probe owns, that write lands in memory nobody reads, so the experiment has no side
 * effect - and the page is also the detector: if the endpoint raises the vector the magic appears in
 * it, and if it never does the page stays as it was zeroed.  The page is the arena's last one
 * (stage5a allocates 32 MiB physically contiguous below 4 GiB and keeps the descriptor in
 * gDmaArena, DbyPcie.cpp:1561-1578); the image and the BHIe segments live at the arena's start, and
 * msiScratchPrepare() refuses a page that is not beyond the region the endpoint is handed.  Both the
 * zeroing and the poll go through a separate uncached mapping of that physical page - the same
 * kIOMapInhibitCache alias imageCheck() uses (DbyPcie.cpp:4333) - so nothing here depends on a
 * cache operation having been performed in the right order, and a poll reads DRAM. */
uint64_t gMsiScratchPa;      /* the scratch page's physical address; 0 until an experiment arms */
uint32_t gMsiCapOff;         /* the MSI capability's offset in configuration space */
bool gMsiArmed;              /* this probe set the Enable bit and has not cleared it yet */
bool gMsiScratchTarget;      /* the armed vector points at the scratch page */
/* A store went to the root complex's iMSI receiver.  Deliberately NOT gMsiArmed: the endpoint can refuse
 * its own Enable write, and on that boot gMsiArmed is false while 0x828 is already armed - cleanup keyed
 * on the endpoint's flag would miss exactly the vector that must not survive the probe. */
bool gImiProgrammed;
/* Set by dby_pcie_msi_target once the stack arms the receiver; msiClose() then leaves it alone. */
bool gWifiStackArmed;

bool msiScratchPrepare(uint32_t mapBytes)
{
	char line[160];
	if (!gDmaArena || !gDmaArenaPa || gDmaArenaBytes < 2u * kMsiScratchPageBytes) {
		row("[dby-pcie] m6wc scratch refused: no arena to take a page from");
		return false;
	}
	const uint32_t off = gDmaArenaBytes - kMsiScratchPageBytes;
	/* Beyond everything the endpoint is handed: the image is copied at offset 0 (stage6c) and the
	 * BHIe segments and vector table end at layout.endOff, which is the mapBytes the caller passed. */
	if (off < mapBytes) {
		snprintf(line, sizeof(line),
			"[dby-pcie] m6wc scratch refused: arena tail %x is inside the %x bytes the endpoint gets",
			off, mapBytes);
		row(line);
		return false;
	}
	Window page = {};
	if (!mapWindow(page, gDmaArenaPa + off, kMsiScratchPageBytes)) {
		row("[dby-pcie] m6wc scratch refused: its uncached alias did not map");
		return false;
	}
	for (uint32_t i = 0; i < kMsiScratchPageBytes / 4u; i++) page.va[i] = 0;
	__asm__ volatile("dsb sy" ::: "memory");
	unmapWindow(page);
	gMsiScratchPa = gDmaArenaPa + off;
	snprintf(line, sizeof(line), "[dby-pcie] m6wc scratch pa=%llx off=%x arena=%llx:%x zeroed=1",
		gMsiScratchPa, off, gDmaArenaPa, gDmaArenaBytes);
	row(line);
	return true;
}

/* One read of the scratch page.  Called after every handoff - the only windows in which the endpoint
 * could have raised the vector - and once more before the Enable bit is cleared. */
void msiScratchPoll(const char *when)
{
	if (!gMsiArmed || !gMsiScratchTarget || !gMsiScratchPa) return;
	char line[160];
	Window page = {};
	if (!mapWindow(page, gMsiScratchPa, kMsiScratchPageBytes)) {
		row("[dby-pcie] m6wc msi poll: the scratch page did not map");
		return;
	}
	__asm__ volatile("dsb sy" ::: "memory");
	uint32_t found = 0xFFFFFFFFu, word = 0;
	for (uint32_t i = 0; i < kMsiScratchPageBytes / 4u; i++) {
		const uint32_t seen = page.va[i];
		if ((seen & 0xFFFFu) == (kMsiScratchMagic & 0xFFFFu)) {found = i; word = seen; break;}
	}
	const uint32_t first = page.va[0];
	unmapWindow(page);
	if (found != 0xFFFFFFFFu) {
		snprintf(line, sizeof(line), "[dby-pcie] m6wc msi HIT data=%08x addr=%llx off=%x when=%s",
			word, gMsiScratchPa + static_cast<uint64_t>(found) * 4u, found * 4u, when);
		row(line);
	} else {
		snprintf(line, sizeof(line),
			"[dby-pcie] m6wc msi no hit (page=%llx want=%04x word0=%08x when=%s)",
			gMsiScratchPa, kMsiScratchMagic & 0xFFFFu, first, when);
		row(line);
	}
}

/* The receiver's half of the same contract lives with its own registers, below, and is declared here
 * because msiClose() is the one place that decides nothing may be left armed. */
static void imsiClose(void);

/* Clear the Enable bit this probe set and read the word back, then hand the root complex's receiver to
 * imsiClose().  The experiment ends here rather than at the handoff to XNU: a vector left armed would be
 * an interrupt nothing in this tree can handle, and that sentence covers both halves - an MSI capability
 * with Enable set and an iMSI controller with 0x828 armed are two ways to leave exactly that.  The two
 * halves are cleared under separate flags, which is the whole reason this function no longer returns
 * early: the endpoint may refuse its Enable write, and that boot still needs the receiver cleared. */
void msiClose(void)
{
	char line[160];
	/* F2-b: once the Wi-Fi stack owns the receiver, this function must not disarm it.  The census runs
	 * it at the end of dby_pcie_probe (t>=26 s) and the stack arms at t>=29 s, so today the order is
	 * enough - but "enough today" is not a contract, and a second caller would silently kill the
	 * module's interrupt path.  The flag turns the timing into a rule. */
	if (gWifiStackArmed) return;
	if (gMsiArmed) {
		Window conf = {};
		if (!mapWindow(conf, kConfWindow, kConfWindowSpan)) {
			row("[dby-pcie] m6wc msi close: cfg window did not map, enable left set");
		} else {
			const uint32_t mc = cfgRead16(conf, gMsiCapOff + kMsiCtrl);
			cfgWrite16(conf, gMsiCapOff + kMsiCtrl, mc & ~(kMsiCtrlEnable | kMsiCtrlFunctionMask));
			const uint32_t after = cfgRead16(conf, gMsiCapOff + kMsiCtrl);
			snprintf(line, sizeof(line), "[dby-pcie] m6wc msi closed mc=%04x readback=%04x", mc, after);
			row(line);
			unmapWindow(conf);
			gMsiArmed = false;
		}
	}
	if (gImiProgrammed) imsiClose();
}

/* ---- F1: the DesignWare iMSI receiver on the root-complex side -------------------------------------
 *
 * Everything above this block aims the ENDPOINT's MSI capability: Message Address, Message Data, Enable.
 * What reads that posted write is a receiver in the root complex, and on this core it is DesignWare's iMSI
 * block, sitting in the same DBI space the link training already uses.  An inbound write to MSI_ADDR(i)
 * sets bit <data> of controller i and raises an SPI; the geometry below is the same-chip port's, taken
 * verbatim from gts7xlwifi package/T970WifiStack.cpp:81-82 (kMsiAddrLo 0x820, kMsiAddrHi 0x824,
 * kMsiEnable0 0x828, kMsiMask0 0x82c, kMsiStatus0 0x830) and the store order from its msiAttach() at
 * :879-891.  The SPI the receiver raises in that port is 141; that number is F2/F3's business, not this
 * step's, and no interrupt is attached here.
 *
 * Why this is needed at all: this probe has only ever programmed the endpoint half, so the m6w rows say
 * "the capability is aimed" and cannot say "a vector will fire" - with the receiver unprogrammed the
 * endpoint's write lands in the sink page and stops there.  dby-msi-enable=3 programs the receiver against
 * the SAME address the capability was just handed, and that is what changes what the sink page can prove:
 * once 0x820 holds it, an inbound write that matches is consumed by the receiver, so a "no hit" row can no
 * longer separate "the endpoint never wrote" from "it wrote and the receiver took it".  From then on the
 * reading that says the endpoint sent something is the receiver's own status register at 0x830, which
 * imsiStatusPoll() prints once after the handoff; the sink poll keeps its witness value only on a boot
 * that armed at level 2 and left 0x820 alone.
 *
 * The gate is dby-msi-enable=3 rather than an argument of its own because the payload's argument line is
 * full: 990 of the 1000 bytes the builder allows are spent, and the standalone receiver argument this
 * replaces would have cost 19 more - a 1009-byte line, which the builder refuses.
 * dby-msi-enable itself is still parsed with the integer branch of PE_parse_boot_argn in msiCapability(),
 * for the reason bhiSliceBytes() records - only an argument NAME beginning with an underscore forces a
 * string copy, so a 32-bit value lands straight in a four-byte buffer.
 *
 * This step writes registers and reads them back only: armcpu_spi_attach() is F2/F3, so nothing here can
 * produce an interrupt nothing in this tree handles.  A receiver left enabled would be one, so msiClose()
 * clears 0x828 through imsiClose(), under the flag the arming store set. */
/* DBI offsets, NOT capability offsets: kImiAddrLo (0x820) is the root complex's controller-0 message
 * address while kMsiAddrLow (0x04) above is the endpoint's Message Address inside its MSI capability.
 * The names differ by one letter and the two registers live in two different windows. */
constexpr uint32_t kImiAddrLo = 0x820;    /* controller-0 message address, low word */
/* The HIGH HALF OF THE SAME ADDRESS, not a second controller's register: gts7xlwifi writes
 * sinkIova() >> 32 here (T970WifiStack.cpp:883) beside the low word, the way a 64-bit address is
 * programmed.  This unit's MSI capability is the 32-bit form, so the low word is all the endpoint can
 * carry and this half is always written zero - which is why the arming block refuses a target above
 * 4 GiB rather than truncating one into 0x820. */
constexpr uint32_t kImiAddrHi = 0x824;    /* high half of the same 64-bit address */
constexpr uint32_t kImiMask0 = 0x82C;     /* controller-0 vector mask: 0 lets every data byte through */
constexpr uint32_t kImiEnable0 = 0x828;   /* controller-0 enable: all ones arms all 32 vectors */
/* Read-only here, write-one-to-clear.  With 0x820 holding the sink address this is the only register
 * that can witness "an inbound write was matched", because the match is consumed at the receiver and
 * never reaches the sink page; imsiStatusPoll() reads it once after the handoff for that reason. */
constexpr uint32_t kImiStatus0 = 0x830;   /* controller-0 status: the match witness */

/* Programs the receiver's controller-0 window against sinkPa and proves every store by reading it back.
 * Returns 0 when all four registers hold what was written, -1/-2/-3/-4 naming the first one that did not
 * (address low, address high, mask, enable), and -10 when the DBI window would not map.  0x830 is a status
 * register rather than a programmed value: it is reported and never tested, because a vector already
 * pending from an earlier boot is an observation, not a mismatch.
 *
 * Two rows, because the four values the registers held before the stores do not fit beside the four they
 * hold after and still leave the mirror cell under its 119-character cut (the program row alone measures
 * 103).  The pre row is what separates "the store never landed" from "the implementation masked it": a
 * read-back equal to the value written proves nothing on its own if the register ignores its input and
 * reads a constant, and that case is exactly pre == post.  It is printed before the stores so the
 * console order is what the hardware saw.
 *
 * 0x824 is written zero because it is the high half of the same address and this unit's MSI capability
 * cannot carry one - the caller refuses a target above 4 GiB before it gets here (msiCapability()). */
static int imsiProgram(uint32_t sinkPa)
{
	char line[160];
	Window dbi = {};
	if (!mapWindow(dbi, kDbi, kDbiSpan)) {
		row("[dby-pcie] m6wb imsi: dbi window did not map, receiver untouched");
		return -10;
	}
	const uint32_t preLo = rd(dbi.va, kImiAddrLo);
	const uint32_t preHi = rd(dbi.va, kImiAddrHi);
	const uint32_t preMask = rd(dbi.va, kImiMask0);
	const uint32_t preEn = rd(dbi.va, kImiEnable0);
	snprintf(line, sizeof(line),
	    "[dby-pcie] m6wi imsi pre_lo=%08x pre_hi=%08x pre_mask=%08x pre_en=%08x",
	    preLo, preHi, preMask, preEn);
	row(line);
	/* Armed from the first store, not from gMsiArmed: the receiver is enabled on this boot even if the
	 * endpoint refused its own Enable write, and msiClose() has to clear 0x828 in that case too. */
	gImiProgrammed = true;
	wr(dbi.va, kImiAddrLo, sinkPa);
	wr(dbi.va, kImiAddrHi, 0);
	wr(dbi.va, kImiMask0, 0);
	wr(dbi.va, kImiEnable0, 0xFFFFFFFFu);
	/* wr() already ends each store in dsb sy; this is the explicit barrier after the four of them that
	 * msiAttach() takes, kept so the order the device sees is the order that port established. */
	__asm__ volatile("dsb sy" ::: "memory");
	const uint32_t lo = rd(dbi.va, kImiAddrLo);
	const uint32_t hi = rd(dbi.va, kImiAddrHi);
	const uint32_t mask = rd(dbi.va, kImiMask0);
	const uint32_t en = rd(dbi.va, kImiEnable0);
	const uint32_t st = rd(dbi.va, kImiStatus0);
	unmapWindow(dbi);
	int rc = 0;
	if (lo != sinkPa) rc = -1;
	else if (hi != 0u) rc = -2;
	else if (mask != 0u) rc = -3;
	else if (en != 0xFFFFFFFFu) rc = -4;
	snprintf(line, sizeof(line),
	    "[dby-pcie] m6wi imsi sink=%08x lo=%08x hi=%08x mask=%08x en=%08x st=%08x rc=%d",
	    sinkPa, lo, hi, mask, en, st, rc);
	row(line);
	return rc;
}

/* Clear the receiver's enable and read it back: the half of msiClose() whose registers live in DBI space,
 * and the reason that function takes a forward declaration.  Keyed on gImiProgrammed and never on
 * gMsiArmed, because the endpoint may have refused its own Enable write - on that boot gMsiArmed is
 * false while 0x828 already holds 0xffffffff, and a cleanup keyed on the endpoint's flag would leave
 * exactly the interrupt this tree cannot handle.  The same register is dropped the same way when
 * gts7xlwifi gives up on its vector (T970WifiStack.cpp:874). */
static void imsiClose(void)
{
	char line[160];
	Window dbi = {};
	if (!mapWindow(dbi, kDbi, kDbiSpan)) {
		row("[dby-pcie] m6wc imsi close: dbi window did not map, receiver left enabled");
		return;
	}
	const uint32_t was = rd(dbi.va, kImiEnable0);
	wr(dbi.va, kImiEnable0, 0u);
	const uint32_t after = rd(dbi.va, kImiEnable0);
	snprintf(line, sizeof(line), "[dby-pcie] m6wc imsi closed was=%08x readback=%08x", was, after);
	row(line);
	unmapWindow(dbi);
	gImiProgrammed = false;
}

/* One read of the receiver's status, the reading that replaces the scratch page as the witness once the
 * receiver is programmed: with 0x820 holding the sink address a matching inbound write is consumed by
 * the receiver, so on that boot "m6wc msi no hit" cannot separate "the endpoint never wrote" from "it
 * wrote and the receiver took it".  0x830 latches per vector until written one back, so one read after
 * the last handoff covers every window before it, including the BHI transfer's.  Gated on
 * gImiProgrammed: a boot that did not program the receiver adds no row. */
void imsiStatusPoll(const char *when)
{
	if (!gImiProgrammed) return;
	char line[160];
	Window dbi = {};
	if (!mapWindow(dbi, kDbi, kDbiSpan)) {
		row("[dby-pcie] m6wi imsi status: dbi window did not map");
		return;
	}
	const uint32_t st = rd(dbi.va, kImiStatus0);
	unmapWindow(dbi);
	snprintf(line, sizeof(line), "[dby-pcie] m6wi imsi sts=%08x when=%s", st, when);
	row(line);
}

/* One traversal of the capability list, one row of state, and - when asked for - the arming sequence.
 * Called from bhiHandoff() before the doorbell, once per boot, with mapBytes = the end of the region
 * the endpoint is handed: the scratch page must lie beyond it.  See the block comment above for what
 * each boot argument does and why the default path writes nothing. */
void msiCapability(uint32_t mapBytes)
{
	char line[160];
	uint32_t level = 0;
	(void)PE_parse_boot_argn("dby-msi-enable", &level, sizeof level);

	Window conf = {};
	if (!mapWindow(conf, kConfWindow, kConfWindowSpan)) {
		row("[dby-pcie] m6wa cfg window did not map, msi capability not read");
		return;
	}
	const uint32_t cmdSts = cfgRead(conf, kCfgCommandStatus);
	const uint32_t cmd = cmdSts & 0xFFFFu;

	/* Walk the list the type-0 header points at.  A device with no list, and a device whose list
	 * does not contain an MSI capability, are different answers and the row names which one it was.
	 * The pointer has to be dword-aligned and inside the header for the walk to continue: every
	 * four-byte read below assumes it, and a pointer that is neither is garbage rather than a
	 * capability, so it ends the walk where it stands. */
	uint32_t msi = 0;
	unsigned walked = 0;
	if ((cmdSts & kCfgStatusCapList) != 0) {
		uint32_t ptr = cfgRead8(conf, kCfgCapabilityPtr);
		while (walked < kCfgCapWalkLimit && ptr >= kCfgCapFirst && (ptr & 3u) == 0) {
			if (cfgRead8(conf, ptr) == kCfgCapIdMsi) {msi = ptr; break;}
			const uint32_t next = cfgRead8(conf, ptr + 1u);
			if (next == 0 || next == ptr) break;
			ptr = next;
			walked++;
		}
	}
	if (msi == 0) {
		snprintf(line, sizeof(line), "[dby-pcie] m6wa no msi capability sts=%04x cmd=%04x walked=%u",
		    (cmdSts >> 16) & 0xFFFFu, cmd, walked);
		row(line);
		unmapWindow(conf);
		return;
	}

	const uint32_t mc = cfgRead16(conf, msi + kMsiCtrl);
	const uint32_t addrLow = cfgRead(conf, msi + kMsiAddrLow);
	const bool is64 = (mc & kMsiCtrl64Bit) != 0;
	const uint32_t addrHigh = is64 ? cfgRead(conf, msi + kMsiAddrHigh) : 0u;
	const bool pvm = (mc & kMsiCtrlPvm) != 0;
	const uint32_t dataAt = msi + (is64 ? kMsiData64 : kMsiData);
	/* One row, because that is the whole read-only cost of this block on a boot that asks for
	 * nothing: the offset and its two list bytes, the Message Control word with the four fields that
	 * live in it, the command word (Command[2] is what lets the endpoint's own writes out; Command[1]
	 * gates the host's decodes and is not the MSI gate), and the vector the endpoint would raise if
	 * it were enabled. */
	snprintf(line, sizeof(line),
	    "[dby-pcie] m6wa msi at=%02x next=%02x mc=%04x en=%u mme=%u b64=%u pvm=%u cmd=%04x "
	    "al=%08x ah=%08x d=%04x",
	    msi, cfgRead8(conf, msi + 1u), mc, mc & kMsiCtrlEnable,
	    (mc >> kMsiCtrlMmeShift) & 7u, is64 ? 1u : 0u, pvm ? 1u : 0u, cmd,
	    addrLow, addrHigh, cfgRead16(conf, dataAt));
	row(line);
	/* Memory Space Enable is not the MSI gate: it gates the host's decodes into the endpoint, while
	 * the endpoint's own posted writes are gated by Command[2].  When it is clear the row above still
	 * reads as "the vector is aimed", and this line is what stops that being read as "MSI is safe". */
	if ((cmd & kCfgCommandMemory) == 0) {
		row("[dby-pcie] m6wa memory space off: that gates host decodes, not the endpoint's MSI write");
	}

	/* The Mask/Pending pair exists only when the capability advertises per-vector masking, and it is
	 * printed only then: two zeros on a capability without it would read as a measurement. */
	if (pvm) {
		const uint32_t maskAt = msi + (is64 ? kMsiMask64 : kMsiMask);
		snprintf(line, sizeof(line), "[dby-pcie] m6wa msi mask=%08x pend=%08x",
		    cfgRead(conf, maskAt), cfgRead(conf, maskAt + 4u));
		row(line);
	}

	/* ---- the arming half ---------------------------------------------------------------------
	 *
	 * Level 0 (no argument) and level 1 are read-only; level 1 exists so a boot can ask "what would
	 * you write" and get the same rows back with not one store.  Only level 2 and level 3 arm, and
	 * only a target this probe can name: the scratch page (dby-msi-scratch=1, the form the experiment
	 * is meant to run in) or an explicit address that has to fall inside the probe's own arena.  A
	 * target read out of the endpoint's configuration space is never used - a stale Message Address
	 * left by a previous OS is exactly the "address to be tried" the previous version of this block
	 * invited, and a posted write into unknown DRAM is the one outcome this experiment must not be
	 * able to produce.
	 *
	 * Level 3 is the one exception to "the target has to be named", and it costs nothing: the page
	 * dby-msi-scratch=1 would prepare is that target, taken through this branch's own statements, so a
	 * boot that says only dby-msi-enable=3 arms both halves with one argument instead of two.  Level 2
	 * keeps the old rule exactly - no target named is still refused with the two rows below - because
	 * that rule is what stops this block from firing a vector at whatever address the configuration
	 * space happened to hold.  The armed row's src= field names the form that was used: src=scratch
	 * for dby-msi-scratch=1, src=own-sink for level 3's implied page, src=addr for dby-msi-addr=.
	 *
	 * The two command bits are not interchangeable.  Command[1] (memory space) gates the HOST's
	 * decodes into the endpoint; Command[2] (bus master) is what lets the endpoint's own writes - the
	 * MSI posted write included - leave it.  The guard below is therefore Command[2], and the row
	 * names the bit that refused.
	 *
	 * The stores follow the order the hardware needs: address and data first, then - on a capability
	 * that advertises per-vector masking - Function Mask, then Enable, then (unless the caller asked
	 * to keep the mask) the unmask.  Enabling before the target is in place is how the previous
	 * version could fire a vector at whatever address the configuration space happened to hold. */
	if (level != 0) {
		uint32_t wantLow = 0, wantHigh = 0, wantData = 0, scratchArg = 0, maskArg = 0;
		(void)PE_parse_boot_argn("dby-msi-addr", &wantLow, sizeof wantLow);
		(void)PE_parse_boot_argn("dby-msi-addrhi", &wantHigh, sizeof wantHigh);
		(void)PE_parse_boot_argn("dby-msi-data", &wantData, sizeof wantData);
		(void)PE_parse_boot_argn("dby-msi-scratch", &scratchArg, sizeof scratchArg);
		(void)PE_parse_boot_argn("dby-msi-mask", &maskArg, sizeof maskArg);

		uint32_t targetLow = 0, targetHigh = 0, targetData = 0;
		bool scratch = false, implied = false, ready = false;
		if (level != 2 && level != 3) {
			snprintf(line, sizeof(line),
				"[dby-pcie] m6wb msi not armed: dby-msi-enable=%u is read-only, arming is =2 or =3", level);
			row(line);
			row("[dby-pcie] m6wb no store was made, the capability keeps what it held");
		} else if (scratchArg == 0 && wantLow == 0 && level != 3) {
			/* Level 2 only.  Level 3 falls through to the scratch branch below when it was given no
			 * target argument at all, where "= 2 + own sink + RC-side iMSI" is assembled; the paragraph
			 * above says why that is not a second page. */
			row("[dby-pcie] m6wb msi not armed: no target given (dby-msi-scratch=1 or dby-msi-addr=)");
			row("[dby-pcie] m6wb the configuration space's own address is never used as a target");
		} else if ((cmd & kCfgCommandBusMaster) == 0) {
			snprintf(line, sizeof(line),
				"[dby-pcie] m6wb msi not armed: command %04x has bus master off, so the endpoint's "
				"own writes cannot leave it", cmd);
			row(line);
		} else if (scratchArg != 0 ||
			(level == 3 && wantLow == 0 && wantHigh == 0 && wantData == 0)) {
			/* One branch for both forms of "the probe's own page": dby-msi-scratch=1 names it and level 3
			 * implies it, but only when level 3 was given no target argument at all - a boot that passed
			 * one half of an explicit target is asking for the explicit form and is answered by the branch
			 * below, rather than having that argument silently ignored in favour of the sink.  Same
			 * prepare call, same page, same three target values: there is no second sink.  The implied
			 * flag is what the armed row reports, and the "no target given" refusal above still catches
			 * that case at level 2, so implied is only reachable at level 3. */
			if (msiScratchPrepare(mapBytes)) {
				if (!is64 && (gMsiScratchPa >> 32) != 0) {
					/* The arena is allocated below 4 GiB on purpose (stage5a's physical mask), so this
					 * is a guard against a future change rather than an expected answer: a 32-bit
					 * Message Address cannot name the page, and writing its low half would aim the
					 * vector at something else entirely. */
					row("[dby-pcie] m6wb msi not armed: scratch page above 4 GiB, this capability is 32-bit");
				} else {
					targetLow = static_cast<uint32_t>(gMsiScratchPa & 0xFFFFFFFFu);
					targetHigh = static_cast<uint32_t>(gMsiScratchPa >> 32);
					targetData = kMsiScratchMagic & 0xFFFFu;
					scratch = true;
					implied = (scratchArg == 0);   /* level 3 named no page: the sink is its own */
					ready = true;
				}
			} else if (level == 3) {
				/* Only the implied form needs this: a named-page boot already read the m6wc rows above
				 * and knows which switch it passed, while a "=3" boot has nothing else to go on. */
				row("[dby-pcie] m6wb msi not armed: level 3's own sink page was refused (see m6wc)");
			}
		} else {
			/* An explicit address is accepted only inside the arena this probe owns: outside it the
			 * probe cannot say what the four bytes would land on, and "somewhere in DRAM" is not a
			 * target a diagnostic may choose. */
			const uint64_t want = static_cast<uint64_t>(wantLow) |
				(static_cast<uint64_t>(wantHigh) << 32);
			const uint64_t last = gDmaArenaPa + gDmaArenaBytes;
			if (!is64 && wantHigh != 0) {
				row("[dby-pcie] m6wb msi not armed: this capability is 32-bit, addrhi cannot be written");
			} else if (wantData == 0) {
				row("[dby-pcie] m6wb msi not armed: dby-msi-data= is required and zero reads as absent");
			} else if (!gDmaArena || !gDmaArenaPa || want < gDmaArenaPa || want + 4u > last ||
				(want & 3u) != 0) {
				snprintf(line, sizeof(line),
					"[dby-pcie] m6wb msi not armed: %08x:%08x is outside the arena %llx:%x",
					wantHigh, wantLow, gDmaArenaPa, gDmaArenaBytes);
				row(line);
			} else {
				targetLow = wantLow;
				targetHigh = wantHigh;
				targetData = wantData;
				ready = true;
			}
		}

		if (ready) {
			uint32_t wrote = 0;
			if (targetLow != addrLow) {cfgWrite(conf, msi + kMsiAddrLow, targetLow); wrote |= 1u;}
			if (is64 && targetHigh != addrHigh) {
				cfgWrite(conf, msi + kMsiAddrHigh, targetHigh); wrote |= 2u;
			}
			if (targetData != cfgRead16(conf, dataAt)) {
				cfgWrite16(conf, dataAt, targetData); wrote |= 4u;
			}
			uint32_t mcNow = cfgRead16(conf, msi + kMsiCtrl);
			if (pvm) {
				/* Mask first: with Function Mask set the endpoint may be enabled and still cannot
				 * raise anything, which is what makes "the enable bit took" a separate reading from
				 * "the endpoint had something to report". */
				if ((mcNow & kMsiCtrlFunctionMask) == 0) {
					cfgWrite16(conf, msi + kMsiCtrl, mcNow | kMsiCtrlFunctionMask);
					mcNow = cfgRead16(conf, msi + kMsiCtrl);
					snprintf(line, sizeof(line), "[dby-pcie] m6wb msi masked mc=%04x readback=%04x",
						mc, mcNow);
					row(line);
				}
				if ((mcNow & kMsiCtrlEnable) == 0) {
					cfgWrite16(conf, msi + kMsiCtrl, mcNow | kMsiCtrlEnable);
					mcNow = cfgRead16(conf, msi + kMsiCtrl);
				}
				if (maskArg == 0 && (mcNow & kMsiCtrlFunctionMask) != 0) {
					cfgWrite16(conf, msi + kMsiCtrl, mcNow & ~kMsiCtrlFunctionMask);
					mcNow = cfgRead16(conf, msi + kMsiCtrl);
				}
			} else if ((mcNow & kMsiCtrlEnable) == 0) {
				cfgWrite16(conf, msi + kMsiCtrl, mcNow | kMsiCtrlEnable);
				mcNow = cfgRead16(conf, msi + kMsiCtrl);
			}
			snprintf(line, sizeof(line),
				"[dby-pcie] m6wb msi armed src=%s pre=%u en=%u fm=%u mc=%04x al=%08x ah=%08x "
				"d=%04x wrote=%x",
				scratch ? (implied ? "own-sink" : "scratch") : "addr", mc & kMsiCtrlEnable,
				mcNow & kMsiCtrlEnable,
				(mcNow >> 12) & 1u, mcNow, cfgRead(conf, msi + kMsiAddrLow),
				is64 ? cfgRead(conf, msi + kMsiAddrHigh) : 0u, cfgRead16(conf, dataAt), wrote);
			row(line);
			gMsiCapOff = msi;
			gMsiArmed = (mcNow & kMsiCtrlEnable) != 0;
			gMsiScratchTarget = scratch;
		}

		/* F1: the RC side, programmed only after the capability above holds the same address, and only
		 * at level 3.  The sink is written with the identical bits, so the receiver is aimed at the
		 * vector the endpoint was just given, and the row below checks that equality by reading both
		 * registers rather than by the fact that one variable fed both writers.
		 *
		 * From here on the scratch page stops being the witness it is on a =2 boot: an inbound write
		 * that matches 0x820 is consumed by the receiver, so a "no hit" row cannot separate "the
		 * endpoint never wrote" from "it wrote and the receiver took it".  What says the receiver
		 * works is the 0x830 row imsiStatusPoll() prints after the handoff; the sink page stays evidence
		 * only on a boot that armed at level 2 and left 0x820 alone.  On a level-3 boot the m6wc poll
		 * still prints - gMsiScratchTarget is true for the implied sink as much as for a named
		 * dby-msi-scratch=1 - and its "no hit" row is the ambiguous one this paragraph describes, not a
		 * reading of the endpoint.
		 *
		 * A target above 4 GiB is refused here rather than truncated.  0x824 is the high half of the
		 * same 64-bit address, not a second controller's register (gts7xlwifi writes sinkIova() >> 32
		 * there, T970WifiStack.cpp:883), but this unit's MSI capability is the 32-bit form (Message
		 * Control bit 7 clear), so the address the endpoint was handed cannot carry a high word at all:
		 * writing 0x824 would give the receiver a zero to compare against, and the low half of a
		 * different address is a different address wearing the same digits. */
		if (ready && level == 3) {
			const uint32_t capLow = cfgRead(conf, msi + kMsiAddrLow);
			const uint32_t capHigh = is64 ? cfgRead(conf, msi + kMsiAddrHigh) : 0u;
			if (targetHigh != 0) {
				snprintf(line, sizeof(line),
				    "[dby-pcie] m6wb imsi not programmed: target %08x:%08x is above 4 GiB",
				    targetHigh, targetLow);
				row(line);
			} else {
				const int irc = imsiProgram(targetLow);
				snprintf(line, sizeof(line),
				    "[dby-pcie] m6wb imsi sink=%08x cap=%08x:%08x match=%u rc=%d",
				    targetLow, capLow, capHigh,
				    (capLow == targetLow && capHigh == 0u) ? 1u : 0u, irc);
				row(line);
			}
		}
	}
	unmapWindow(conf);
}

/* P0 (dby-bhi-allones): what the wait does with a status register that reads all ones.
 *
 * The same-chip port that reaches mission mode never treats 0xffffffff as an answer: its step function
 * returns to the caller with the phase unchanged and is polled again (UniXNU-j716f
 * package/wireless/J716fMhiBoot.c:114, before the (bhi >> 30) == 3 test), and while it waits it rewrites
 * the endpoint's BAR0 and command register about every 200 ms with the comment "Recover BAR0/CMD if
 * QCA6390 PCIe core reset during SBL transition" (J716fWcnProbe.cpp:1966-1975).  This probe did
 * neither: m6k re-armed the endpoint once, before the doorbell, and the loop below ended the wait on the
 * first read whose bits 31:30 are 3 - which is exactly what an all-ones read is.  The boots that printed
 * waited=414000us sts=ffffffff therefore record where the block stopped answering, not a verdict the
 * device gave.
 *
 * Default 0: P0 is PAUSED, not in force.  Its review (notes/review-p0-allones-2026-12-03.md) returned
 * conditionally-viable with four must-fix defects (the endpointRearm comparison is always false because
 * BAR0's low four bits are the read-only type field; the verdict has no timeout state; a wording claim
 * the code does not check; the 64-bit BAR high half is never read or written), and none of them is fixed.
 * F1 must carry ONE variable, so the wait behaves exactly as before on a default boot and the all-ones
 * experiment is only reachable by naming dby-bhi-allones=1 explicitly on a boot of its own.  P0 is
 * paused, not gated: only dby-bhi-allones=1 can enable it, and this round's BHI rows must be
 * byte-identical to the 1742 payload F1 is measured against - which is why the extra verdict field and
 * the all-ones-only failure branch this block used to add are removed rather than merely gated.
 * Parsed with the integer branch for the reason bhiSliceBytes() records. */
uint32_t bhiAllOnesArg(void)
{
	uint32_t value = 0;
	if (!PE_parse_boot_argn("dby-bhi-allones", &value, sizeof value)) return 0;
	return value;
}

/* Put the endpoint's address window back: BAR0 and the command register's memory-space + bus-master
 * bits.  The same two writes M4 and m6k already perform, with the same treatment of the command/status
 * word - its low half carries write-one-to-clear status bits, so the status half is carried back
 * exactly as it was read rather than dropped to zero.  The config window is mapped on every call
 * because this runs from the poll loop, whose own window is the register block: one mapping per use
 * keeps the two apart, and nothing here touches the doorbell sequence or the device's reset state. */
static bool endpointRearm(uint32_t *bar0Out, uint32_t *cmdOut)
{
	Window conf = {};
	if (!mapWindow(conf, kConfWindow, kConfWindowSpan)) return false;
	const uint32_t cmdBefore = rd(conf.va, kCfgCommand);
	wr(conf.va, kCfgBar0, kCfgBar0Value);
	wr(conf.va, kCfgCommand, (cmdBefore & 0xFFFF0000u) | ((cmdBefore & 0xFFFFu) | kCfgCommandMemMaster));
	const uint32_t bar0Now = rd(conf.va, kCfgBar0);
	const uint32_t cmdNow = rd(conf.va, kCfgCommand);
	unmapWindow(conf);
	if (bar0Out) *bar0Out = bar0Now;
	if (cmdOut) *cmdOut = cmdNow & 0xFFFFu;
	return bar0Now == kCfgBar0Value && (cmdNow & kCfgCommandMemMaster) == kCfgCommandMemMaster;
}

/* The FIRST transfer only: ath11k's model gives BHI the boot loader and BHIe everything after it
 * (drivers/net/wireless/ath/ath11k/mhi.c:384-386), so this is called with the contract's offer -
 * min(sbl_size, image length) - and never with the whole file.  mapBytes is how much of the arena the
 * endpoint must be able to READ once both doorbells have rung: the iATU inbound window below is
 * programmed from it, and a window sized to the first transfer alone would leave the BHIe segments
 * outside it, which on the device side is indistinguishable from a doorbell nobody answered.
 * Returns 0 on a completed transfer, -1 on a refusal (nothing was measured), 10 when the device
 * reported an error or the block stopped answering. */
int bhiHandoff(uint64_t pa, uint32_t bytes, uint32_t mapBytes, uint32_t *eeOut, unsigned *waitedOut)
{
	/* 160 rather than the usual 120: the wrote/read-back row below carries three address halves plus
	 * sid= and dbReadBack=, which is 137 characters with this unit's own values.  At 120 the snprintf
	 * would have cut the tail silently - and the tail is the read-back, i.e. the only part of that row
	 * that is evidence rather than a restatement of what was written. */
	char line[160];
	/* 0xFF rather than PBL: on the refusal paths below nothing was measured, and a caller printing this
	 * value must not be able to read it as "the endpoint is in PBL". */
	*eeOut = 0xFFu;
	*waitedOut = 0;
	gBhiOutcome = BhiOutcome();
	/* Wake the subsystem before anything is read from or written to its boot host interface: M6k's rows
	 * are the state the handoff starts from, so they come first.  A refusal there means the block is not
	 * readable any more, and the honest answer to the caller is the same as for an offset outside the
	 * window: nothing was measured, nothing was written. */
	if (stage6k() != 0) return -1;
	if (bytes == 0) {
		row("[dby-pcie] bhi image length is zero, refused");
		return -1;
	}
	/* No alignment rule here, and that is a correction rather than a relaxation: mainline writes
	 * BHI_IMGSIZE as mhi_buf->len with no rounding and no check at all (drivers/bus/mhi/host/boot.c:279),
	 * so the "not a multiple of four, refused" test this probe used to apply was a local invention that
	 * then read as a hardware requirement in this record.  A byte count is a byte count; whether the
	 * endpoint likes the offer is what its own status field reports. */
	Window bar = {};
	if (!mapWindow(bar, kMemWindow, kMhiWindowSpan)) {
		row("[dby-pcie] bhi bar0 map failed");
		return -1;
	}
	if (kRetrainBeforeBhi) {
		/* The chip reset itself: bring the link back with the host-side registers alone.  Off by default;
		 * see kRetrainBeforeBhi for what a PERST# assertion does to the endpoint's BAR0. */
		Window north = {}, parfForTrain = {}, dbiForTrain = {};
		if (mapWindow(north, kTile[kPinTile[0]], kTileSpan) &&
		    mapWindow(parfForTrain, kParf, kParfSpan) &&
		    mapWindow(dbiForTrain, kDbi, kDbiSpan)) {
			const bool back = retrainLink(north, parfForTrain, dbiForTrain);
			if (!back) {
				unmapWindow(north);
				unmapWindow(parfForTrain);
				unmapWindow(dbiForTrain);
				unmapWindow(bar);
				row("[dby-pcie] m6g link did not come back after the soc reset");
				return -1;
			}
			unmapWindow(north);
			unmapWindow(parfForTrain);
			unmapWindow(dbiForTrain);
		}
	}
	/* Read the block as it stands, before anything is written to it.  This row used to describe a block the
	 * probe had just reset; with kRetrainBeforeBhi off nothing has touched the endpoint since M4 armed it, so
	 * these numbers are the state the handoff starts from and the reference the next row's write-backs are
	 * compared against.  The last boots also ended with the link DOWN (elbi=0x5101, up=0, dbi=0) after the
	 * firmware listing, so a later read of the same registers is worth having on the way out as well. */
	const uint32_t regLenAfter = rd(bar.va, kMhiRegLen);
	const uint32_t bhi = rd(bar.va, kMhiBhiOff);
	const uint32_t bhieAfter = rd(bar.va, kMhiBhieOff);
	const uint32_t ctrlAfter = rd(bar.va, kMhiCtrl);
	/* The offset comes from the device.  Measured 0x100 is safe; anything that would put the LAST register
	 * we touch outside the mapped BAR0 page is refused rather than written.  The bound is kBhiErrDbg3, the
	 * furthest one: it used to be kBhiErrCode, which stopped matching the reads once the error-debug
	 * registers joined them (a device-reported bhi in 0xFC4..0xFCC would have read up to twelve bytes past
	 * the mapping, and rd() does not bounds-check). */
	if (bhi > kMhiWindowSpan || bhi + kBhiErrDbg3 + 4u > kMhiWindowSpan) {
		snprintf(line, sizeof(line), "[dby-pcie] m6h bhi=%08x bhie=%08x ctrl=%08x", bhi, bhieAfter, ctrlAfter);
		row(line);
		snprintf(line, sizeof(line), "[dby-pcie] bhi offset %08x outside the mapped window, refused", bhi);
		row(line);
		unmapWindow(bar);
		return -1;
	}
	/* BHI_EXECENV says which boot stage the device is in, and both references refuse to start a download
	 * unless it is PBL (0) or EDL (6): the working same-chip port in mhi_boot_begin()
	 * (UniXNU-gts7xlwifi package/MhiBoot.inc) and mainline in MHI_FW_LOAD_CAPABLE(ee)
	 * (drivers/bus/mhi/host/internal.h:78, checked at host/boot.c:514-515).  Until this change the probe
	 * read it here only to print it and then reported 0 for itself when the read failed, so a device
	 * sitting in another stage looked exactly like a device that ignored a correct doorbell; the gate
	 * right below the row is what separates those two answers.  MHI_STATUS is printed beside it for the
	 * same reason the sibling treats 0xffffffff there as "not answering" rather than as a status. */
	const uint32_t execBefore = rd(bar.va, bhi + kBhiExecEnv);
	const uint32_t stsBefore = rd(bar.va, kMhiStatus);
	snprintf(line, sizeof(line),
	    "[dby-pcie] m6h before handoff reglen=%08x bhi=%08x bhie=%08x ctrl=%08x sts=%08x ee=%08x",
	    regLenAfter, bhi, bhieAfter, ctrlAfter, stsBefore, execBefore);
	row(line);
	/* The download gate, and it exists because of what this probe could not tell apart before: mainline
	 * checks MHI_FW_LOAD_CAPABLE(ee) = {PBL 0, EDL 6} before it looks at the firmware at all - "wait for
	 * ready on pass through or any other execution environment" (drivers/bus/mhi/host/boot.c:514-515,
	 * predicate at host/internal.h:78) - and an endpoint in any other environment is not a device that
	 * ignored a doorbell, it is a device that was never going to take one.  Reading the environment and
	 * printing it (what this probe did until now) leaves those two rows identical.  Nothing is written
	 * below this point on the refusal path, so the w0 row's ee_before= says why it stopped. */
	gBhiOutcome.eeBefore = execBefore & 0xFFu;
	if (gBhiOutcome.eeBefore != kMhiEePbl && gBhiOutcome.eeBefore != kMhiEeEdl) {
		snprintf(line, sizeof(line),
		    "[dby-pcie] bhi ee=%08x is neither PBL nor EDL, no image handed over", execBefore);
		row(line);
		unmapWindow(bar);
		return -1;
	}
	/* Give the endpoint a window for the read the doorbell asks for.  Before this, every access on this
	 * link went host to device (outbound MEM and CFG0); the first device-initiated memory read is MHI's
	 * boot loader fetching the image, and this controller has inbound regions for exactly that.  The row
	 * prints the region as it stood BEFORE it was programmed, because "the firmware already mapped it" and
	 * "nobody had" are different answers and the second one is the reason the doorbell did nothing.
	 *
	 * Three limits, each from a review of the first version of this block:
	 *  - the identity mapping is only an identity below 4 GiB.  LOWER/UPPER_BASE and TARGET are written
	 *    with an upper word of zero, so an arena above 4 GiB would be mapped to a different address while
	 *    both read-backs still matched what was asked.  Refused rather than programmed.
	 *  - the viewport layout is not attempted at all.  In that layout the direction is bit 31 of the
	 *    viewport index, and this probe has never set it: if this core ignored it, the write would land on
	 *    OUTBOUND region 1 - the CFG0 window M4 programmed - and the read-back would still agree, because
	 *    those CSRs echo what they were given.  This unit answered the unrolled layout in M4, so the
	 *    branch that matters is the one taken here.
	 *  - CTRL1 and LIMIT are snapshotted with CTRL2, base and target, so a collision with something the
	 *    firmware had programmed is visible in full rather than half.
	 */
	{
		Window atuIn = {}, dbiIn = {};
		/* The window has to reach the last byte the endpoint reads, and for a two-stage download that
		 * is the end of the BHIe regions rather than the end of the BHI slice: reach is mapBytes or
		 * bytes, whichever is larger, so the caller cannot shrink the window by asking for a short
		 * first transfer. */
		const uint32_t reach = mapBytes < bytes ? bytes : mapBytes;
		const uint64_t lastByte = pa + static_cast<uint64_t>(reach) - 1ull;
		if (gAtuViewport) {
			row("[dby-pcie] m6j inbound skipped: viewport layout, direction bit unverified on this core");
		} else if ((pa >> 32) != 0 || lastByte > 0xFFFFFFFFull) {
			snprintf(line, sizeof(line),
			    "[dby-pcie] m6j inbound needs an address below 4 GiB (pa=%llx last=%llx), skipped",
			    pa, lastByte);
			row(line);
		} else if (mapWindow(atuIn, kAtuWindow, kAtuWindowSpan) && mapWindow(dbiIn, kDbi, kDbiSpan)) {
			const uint32_t at = kAtuInboundOffset + 1u * kAtuRegionStride;
			const uint32_t beforeCtrl1 = rd(atuIn.va, at + kAtuCtrl1);
			const uint32_t beforeCtrl2 = rd(atuIn.va, at + kAtuCtrl2);
			const uint32_t beforeBase = rd(atuIn.va, at + kAtuLowerBase);
			const uint32_t beforeLimit = rd(atuIn.va, at + kAtuLimit);
			const uint32_t beforeTarget = rd(atuIn.va, at + kAtuLowerTarget);
			snprintf(line, sizeof(line),
			    "[dby-pcie] m6j inbound r1 unrolled before c1=%08x c2=%08x base=%08x lim=%08x tgt=%08x",
			    beforeCtrl1, beforeCtrl2, beforeBase, beforeLimit, beforeTarget);
			row(line);
			const uint32_t low = static_cast<uint32_t>(pa & 0xFFFFFFFFu);
			/* The span is rounded up to a power of two that still fits the arena.  The DWC inbound region
			 * takes a base and a limit, and a span that is not a power of two is not something its address
			 * match is specified for; the 266,684-byte image did transfer through one, so this is not a
			 * proven failure, but a window that cannot be mis-matched is worth more here than three bytes
			 * of accuracy in a diagnostic row. */
			uint32_t span = 0x1000u;
			while (span < reach && span < gDmaArenaBytes) span <<= 1;
			if (span > gDmaArenaBytes) span = gDmaArenaBytes;
			const bool mapped = atuProgramInbound(atuIn, dbiIn, false, 1, low, span, low);
			snprintf(line, sizeof(line),
			    "[dby-pcie] m6j inbound r1 mapped=%u c2=%08x base=%08x lim=%08x tgt=%08x",
			    mapped ? 1u : 0u, rd(atuIn.va, at + kAtuCtrl2), rd(atuIn.va, at + kAtuLowerBase),
			    rd(atuIn.va, at + kAtuLimit), rd(atuIn.va, at + kAtuLowerTarget));
			row(line);
		} else {
			row("[dby-pcie] m6j inbound window did not map, endpoint left without one");
		}
		unmapWindow(atuIn);
		unmapWindow(dbiIn);
	}
	/* The SMMU's fault registers are sticky, so the only useful reading is a difference: snapshot them
	 * before the doorbell and compare with the row read after the poll.  Nothing is cleared - the same SMMU
	 * serves the audio and touch streams, and acknowledging their faults here would hide them from whoever
	 * owns them. */
	{
		Window smmu = {};
		if (mapWindow(smmu, kAppsSmmu, kAppsSmmuSpan)) {
			snprintf(line, sizeof(line), "[dby-pcie] m6n smmu before fsr48=%08x r40=%08x synr50=%08x synr54=%08x",
			    rd(smmu.va, static_cast<uint32_t>(kSmmuFaultStatus)),
			    rd(smmu.va, static_cast<uint32_t>(kSmmuFaultAddress)),
			    rd(smmu.va, static_cast<uint32_t>(kSmmuFaultSynr0)),
			    rd(smmu.va, static_cast<uint32_t>(kSmmuFaultSynr1)));
			row(line);
		}
		unmapWindow(smmu);
	}
	/* ---- m6w: the endpoint's MSI capability, before the doorbell ---------------------------------
	 *
	 * The vendor's order is msi_enable then mhi_start (ath11k pci.c:810 then :812), i.e. the vector is
	 * armed BEFORE the firmware download, and this function is where every download in this probe
	 * starts.  Nothing in the ladder had ever touched the capability - M4 reads the header's vendor
	 * and class words and stops - so this is the last step of the vendor's sequence that this line's
	 * record had not reproduced.  It is placed between m6k and m6s because it describes a property of
	 * the endpoint rather than of the clock tree: m6k has just re-armed the block, and m6s describes
	 * the state the doorbell is rung from, which this row is not.
	 *
	 * This function is entered from more than one stage of the ladder (the BHI offer, then the BHIe
	 * segments), and configuration space is not touched by anything between them, so the first entry
	 * reads the capability - and arms it if the boot argument asked - and later entries print nothing
	 * rather than repeat a row that cannot have changed.  msiCapability() maps and unmaps the CFG0
	 * window itself; the window M4 armed is left exactly as M4 left it.
	 */
	{
		static bool msiDone;
		if (!msiDone) {msiDone = true; msiCapability(mapBytes);}
	}
	/* ---- m6s: whether the clock and reset state is visible, not merely voted -------------------
	 *
	 * The m6k rows say the subsystem was voted and the power domain reported on, and neither of those is
	 * the same statement as "the reference clock is running and the resets are released".  This pair of
	 * rows is read-only and answers the narrower question with the registers the repo can name:
	 *
	 * 1. m6s reads GCC's own enable and halt bits for the WLAN branch at the moment of the doorbell.
	 *    GCC_PCIE_WIFI_CLKREF_EN is mainline gcc-sm8250.c:1907-1918 - enable_reg 0x8c004, enable_mask
	 *    BIT(0), and halt_reg the SAME word under halt_check BRANCH_HALT, so bit 0 is the enable this
	 *    probe writes as kClkref and the same word doubles as the branch's halt/status register.  Which
	 *    bit of that word means "halted" is defined in drivers/clk/qcom/clk-branch.h, a file this
	 *    repository does not vendor, so the row prints the word and masks out nothing: the enable bit is
	 *    the only field the vendored source names.  The device tree calls the same leaf pcie_0_ldo and
	 *    lists it as one of PCIe0's eleven clocks
	 *    (UniXNU-alioth-K40/docs/wifi-qca6390-board.md:22-25).  Beside it: the PHY's reference
	 *    generator root (0x6f014, m3 writes 0x2 there), the GDSC's PWR_ON, and the two block resets
	 *    (0 is released).  Every one of them is a read.
	 *
	 * It comes before m6q's pre half because it describes the state the doorbell is rung from; m6q
	 * then describes the endpoint itself.  GCC is mapped only for the duration of the row.
	 *
	 * There was an m6t beside it - one read of WLAON_SOC_RESET_CAUSE (0x1f8060c), ath11k's read-clear
	 * reset cause (pci.h:17, pci.c:229-233) - and it is gone because hardware answered: on the
	 * 2026-12-03 00:2x boot the rows printed up to and including this one and then NOTHING did, no
	 * m6q pre, no handoff, no doorbell, while the rest of the system kept running (battery, buttons,
	 * launchd).  No panic and no trap, so the probe thread is stopped inside that access rather than
	 * faulting.  The access was regRd() against this function's BAR0 mapping, and that is the defect:
	 * regRd() addresses the 0x310c window and up to 0x80000 + 0x7ffff, while the mapping here is
	 * kMhiWindowSpan = 0x1000, so both the selector store and the payload read landed outside it.
	 * m6k's rows read the same WLAON block earlier in the same boot and printed it, so the block was
	 * not the problem - the mapping was.  Anyone bringing this back has to map the 1 MiB the way
	 * stage6k does before reading a WLAON register from here.
	 *
	 * The PMIC side (the working same-chip port's sleep-clock pin) has no counterpart in this row and
	 * that is deliberate: package/DbyPcie.cpp has no SPMI transport, and the four WLAN clock outputs
	 * this board does vote - rfclka1, rfclka3, lnbclka2 and lnbclka3 - are RPMh VRM resources
	 * (drivers/clk/qcom/clk-rpmh.c:363-367), whose vote is not readable back through the RSC.  The m6k
	 * row already reports whether each was found and voted; there is no register here that says whether
	 * the output is on, so no row claims to know. */
	{
		Window gccNow = {};
		if (mapWindow(gccNow, kGcc, kGccSpan)) {
			const uint32_t clkrefNow = rd(gccNow.va, kClkref);
			const uint32_t refgenNow = rd(gccNow.va, kRefgen);
			const uint32_t gdscrNow = rd(gccNow.va, kGdscr);
			const uint32_t bcrNow = rd(gccNow.va, kPcieBcr);
			const uint32_t phyBcrNow = rd(gccNow.va, kPciePhyBcr);
			const uint32_t refgenRootNow = rd(gccNow.va, kGccRefgenRootEn);
			snprintf(line, sizeof(line),
			    "[dby-pcie] m6s clkref on=%u refgen=%08x gdsc=%08x pwron=%u bcr=%08x phybcr=%08x root=%08x",
			    clkrefNow & 1u, refgenNow, gdscrNow, (gdscrNow & kGdscPwrOn) ? 1u : 0u,
			    bcrNow, phyBcrNow, refgenRootNow);
			row(line);
			unmapWindow(gccNow);
		} else {
			row("[dby-pcie] m6s gcc window did not map, clock state not read");
		}
	}
	/* ---- m6s2 / m6t: are the WLAN clock branches running, and does the always-on block record a reset?
	 *
	 * m6s above answers the coarse question with five words; this block asks the question the failure has
	 * not been able to answer: does the WLAN side's clock tree report on, and does the always-on block
	 * record a reset?  Everything here is a read except m6t's read-clear, which its row names.
	 *
	 * m6s2 walks kGccBranches[] - the ten branches m2 votes plus GCC_PCIE_WIFI_CLKREF_EN (0x8c004, the
	 * device tree's pcie_0_ldo) - and prints for each one: on= the branch's enable bit as it stands now,
	 * halt= CBCR_CLK_OFF (bit 31) of the branch's own halt register as it stands now (1 = off/halted,
	 * 0 = running; clk_branch2_check_halt() in drivers/clk/qcom/clk-branch.c waits for exactly this bit to
	 * clear on enable), and reg= the whole enable register, so the six rows that share 0x52008 repeat the
	 * same word m2 wrote.  The halt register's own value is not printed - the bit is the field this row
	 * was asked for - which is why kGccBranches[] names every halt_reg in the source rather than leaving
	 * it to be inferred from the row.  gcc_pcie_0_pipe_clk is BRANCH_HALT_SKIP: mainline defines no halt
	 * bit for it, so its halt= field is the same bit read from 0x6b02c and is not a verdict.
	 *
	 * m6t is one read of WLAON_SOC_RESET_CAUSE (0x1f8060c) through the 1 MiB BAR0 mapping - the same
	 * window stage6k and m6l use - because regRd() reaches it as a selector store at +0x310c followed by
	 * the data read at +0x8060c, and both are outside this function's 4 KiB bhi window.  That mismatch is
	 * what stopped the 2026-12-03 00:2x boot inside the previous m6t, not the device: the access was
	 * outside its mapping.  Here the two offsets are range-checked against kMemWindowSpan BEFORE either
	 * is touched; an offset outside the mapping skips the read with a "no room" row instead of reading
	 * past it.  The read is one-shot per boot (static latch): this function runs twice, and a read-clear
	 * register read a second time would report what the first read consumed as a hardware answer.  The
	 * first pass prints the value with "read-clear consumed"; a later pass prints that it was consumed
	 * earlier instead of a zero that would read as "no reset cause". */
	{
		Window gccNow = {};
		if (mapWindow(gccNow, kGcc, kGccSpan)) {
			for (unsigned i = 0; i < kGccBranchCount; i++) {
				const GccBranchClock &b = kGccBranches[i];
				const uint32_t enableWord = rd(gccNow.va, b.enable_reg);
				const uint32_t haltWord = rd(gccNow.va, b.halt_reg);
				snprintf(line, sizeof(line), "[dby-pcie] m6s2 clk %s on=%u halt=%u reg=%08x",
				    b.name, (enableWord >> b.enable_bit) & 1u, (haltWord >> 31) & 1u,
				    enableWord);
				row(line);
			}
			unmapWindow(gccNow);
		} else {
			row("[dby-pcie] m6s2 gcc window did not map, branch clocks not read");
		}
		/* See the block comment above: read-clear, once per boot. */
		static bool causeConsumed;
		if (causeConsumed) {
			row("[dby-pcie] m6t soc_reset_cause not read: read-clear consumed earlier this boot");
		} else {
			Window wlaon = {};
			const uint32_t selOffset = kPcieWindowSel;
			const uint32_t dataOffset =
			    kPcieWindowStart + (kWlaonSocResetCause & kPcieWindowRangeMask);
			if (!mapWindow(wlaon, kMemWindow, kMemWindowSpan)) {
				row("[dby-pcie] m6t wlaon window did not map, cause not read");
			} else {
				/* Compare against the length the mapping actually has, not against the constant the
				 * mapping was requested with.  With two constants on both sides the compiler folds the
				 * test to false and deletes the row - the 0342 build did exactly that - and a guard that
				 * cannot be reached is not a guard.  getLength() is a runtime value, so the check and its
				 * row stay in the binary and still say no room if the map came back short. */
				const uint64_t mappedSpan =
				    wlaon.map ? static_cast<uint64_t>(wlaon.map->getLength()) : 0;
				if (selOffset + 4u > mappedSpan || dataOffset + 4u > mappedSpan) {
					/* Never index outside the mapping: the previous version of this read did, and
					 * that is the whole difference between that boot and this one. */
					row("[dby-pcie] m6t no room for 0x310c/0x8060c in the window, not read");
				} else {
					const uint32_t cause = regRd(wlaon.va, kWlaonSocResetCause);
					snprintf(line, sizeof(line),
					    "[dby-pcie] m6t soc_reset_cause=%08x read-clear consumed", cause);
					row(line);
					causeConsumed = true;
				}
				unmapWindow(wlaon);
			}
		}
	}
	/* What the endpoint says it is, before anything is written to it: the pre half of m6q.  The row is
	 * read-only (see m6qRow) and comes after the M6k wake-up on purpose - the question it answers is
	 * what this block is once the subsystem has been powered and reset, not what a dark block reads. */
	m6qRow(bar, bhi, "pre");
	/* m6x: the four error registers as they stand BEFORE the handoff writes anything, and the one row that
	 * can say whether the block arrived already carrying an error - the reads after the doorbell cannot,
	 * because by then BHI_STATUS has been cleared and the transfer has run.  pass= numbers the entry: this
	 * function runs more than once per boot, so without it a second pass's pre row would be read against
	 * the first pass's post row.  Four reads and no writes; all four offsets sit inside the window the gate
	 * above already bounds by kBhiErrDbg3, its furthest register. */
	{
		static unsigned prePass;
		prePass++;
		const uint32_t errPre = rd(bar.va, bhi + kBhiErrCode);
		const uint32_t dbg1Pre = rd(bar.va, bhi + kBhiErrDbg1);
		const uint32_t dbg2Pre = rd(bar.va, bhi + kBhiErrDbg2);
		const uint32_t dbg3Pre = rd(bar.va, bhi + kBhiErrDbg3);
		snprintf(line, sizeof(line),
		    "[dby-pcie] m6x pre pass=%u err=%08x dbg1=%08x dbg2=%08x dbg3=%08x",
		    prePass, errPre, dbg1Pre, dbg2Pre, dbg3Pre);
		row(line);
	}
	row("[dby-pcie] bhi handoff begin");
	/* One sequence number for this boot, generated here and reused by the BHIe doorbell below:
	 * see bhiSeqNum(). */
	const uint32_t seq = bhiSeqNum();
	wr(bar.va, bhi + kBhiStatusReg, 0);
	/* m6r: the store above is the first write of the handoff and the one the sequence depends on - the
	 * device is asked to drop the previous transfer's result before the descriptor is loaded.  Until now
	 * nothing checked that the register file accepts a store at all: BHI_STATUS was read again only
	 * after the doorbell (in the poll below and in m6q's post half), by which time the device's own
	 * answer has overwritten it and a write the block had ignored would look identical to a write that
	 * landed.  This reads it back once, immediately, and because the value depends on the device it is
	 * reported as wrote=/read= rather than asserted: read=00000000 means the store reached the register
	 * file, and read=ffffffff means the block is not there to take it.  No value is compared and nothing
	 * is retried - the sequence that follows is byte for byte the one that followed before this row,
	 * which is why the row sits inside the write sequence instead of changing it. */
	{
		const uint32_t sts0 = rd(bar.va, bhi + kBhiStatusReg);
		snprintf(line, sizeof(line), "[dby-pcie] m6r sts0 wrote=0 read=%08x", sts0);
		row(line);
	}
	wr(bar.va, bhi + kBhiImgAddrHigh, static_cast<uint32_t>(pa >> 32));
	wr(bar.va, bhi + kBhiImgAddrLow, static_cast<uint32_t>(pa & 0xFFFFFFFFu));
	wr(bar.va, bhi + kBhiImgSize, bytes);
	/* The interrupt vector is written as ZERO from the 2026-11-23 16:30 boot on, and the comment that used to
	 * sit here argued the opposite.  The history is worth one sentence, because it is why the value moved: the
	 * working same-chip port's start_sbl() does write a vector here ("a reset clears it"), which read as a
	 * requirement, so this probe wrote 1 - but the only value that port's caller ever passes is 0
	 * (T970WifiProbe.cpp:747), and mainline's mhi_fw_load_bhi() does not write BHI_INTVEC at all.  Nothing in
	 * the register file changes with it: BHI_INTVEC is not read back and not compared, and the probe learns
	 * the transfer's outcome by polling BHI_STATUS and MHI_STATUS, not by waiting for an interrupt this
	 * controller never enables.  The row still prints vec=, so this boot says which value it used. */
	wr(bar.va, bhi + kBhiIntVec, kBhiMsiVector);
	/* A2: the wall clock this doorbell is measured with.  waited= below is an accumulation of
	 * IODelay(kBhiPollStepUs) steps - a floor on the time the endpoint took, not the time it took - and
	 * each turn of the loop costs two BAR0 reads on top of the step it charges, which is why the printed
	 * figure came out below the boot's own wall clock.  This pair of mach_absolute_time() calls brackets
	 * the same interval and the status row converts it with the timebase the platform reports.
	 *
	 * The window contains exactly one row() - the read-back row below, whose row() call paces the serial
	 * for 3 ms - so doorbell-to-status is wall_ns/1000 minus that known constant.  It is stated here and not
	 * subtracted, because subtracting a figure the row cannot see would be this probe inventing the
	 * number it reports. */
	const uint64_t dbTick0 = mach_absolute_time();
	wr(bar.va, bhi + kBhiImgTxDb, seq & kBhiTxDbSeqNumMask);

	/* Read back what was just written.  Two boots now have shown BHI_STATUS reading zero after a clear
	 * and a doorbell, so the first question is not what the device did but whether these writes reach
	 * BAR0: address, size and doorbell reading back as written means the window works and the endpoint
	 * is not answering; reading zero means the writes are being dropped and the fault is on our side of
	 * the link. */
	const uint32_t rbLow = rd(bar.va, bhi + kBhiImgAddrLow);
	const uint32_t rbHigh = rd(bar.va, bhi + kBhiImgAddrHigh);
	const uint32_t rbSize = rd(bar.va, bhi + kBhiImgSize);
	const uint32_t rbDb = rd(bar.va, bhi + kBhiImgTxDb);
	/* seq= is the sequence number this boot WROTE into the doorbell and dbReadBack= is what the
	 * register answered.  Until 2026-12-02 the field that is now seq= printed a constant, in the same
	 * row as the read-back, which is how the record came to say "the endpoint's read-back differs from
	 * what was written" while the line it cites shows the two values equal: the field a reader took for
	 * the answer was a constant.  The value is now per boot (bhiSeqNum()), so the pair answers a real
	 * question - did the store land, and did THIS boot's number go in.  The mask is GENMASK(29, 0). */
	snprintf(line, sizeof(line),
	    "[dby-pcie] bhi wrote addr=%08x:%08x size=%08x vec=%u seq=%08x | read back %08x:%08x %08x dbReadBack=%08x",
	    static_cast<uint32_t>(pa >> 32), static_cast<uint32_t>(pa & 0xFFFFFFFFu), bytes, kBhiMsiVector,
	    seq, rbHigh, rbLow, rbSize, rbDb);
	row(line);

	unsigned waited = 0;
	uint32_t status = rd(bar.va, bhi + kBhiStatusReg);
	uint32_t exec = rd(bar.va, bhi + kBhiExecEnv);
	/* A2: BHI_STATUS as the poll saw it change, up to four values.  The break condition below cannot tell
	 * the two answers apart on its own: 0xffffffff >> 30 is 3, so a block that stopped answering ends the
	 * wait through the same branch as a device that reported an error, and the row then reads as "the
	 * device answered error" when the truth is "the device read all ones".  The sequence does not change
	 * the loop - it reads no register the loop was not already reading, and the break condition is
	 * untouched - it only lets a reader see 0 -> 00000002 (a real answer) or 0 -> ffffffff (a block that
	 * vanished).  The first four transitions are kept, in order; four values in tr= therefore mean "four
	 * recorded", not "four happened", and the row stays one fixed width either way. */
	uint32_t trVal[4] = {0, 0, 0, 0};
	unsigned trCount = 0;
	uint32_t trPrev = status;
	/* P0 state: the gate, how many times the endpoint was put back, and how long since the last time. */
	const uint32_t allOnesFix = bhiAllOnesArg();
	constexpr unsigned kAllOnesRearmUs = 200000u;   /* the sibling's ~200 ms re-arm period */
	unsigned rearmCount = 0;
	unsigned sinceRearmUs = 0;
	/* drivers/bus/mhi/common.h puts the transfer status in BHI_STATUS bits 31:30 (BHI_STATUS_MASK is
	 * GENMASK(31, 30), with SUCCESS 0x02 and ERROR 0x03 as the shifted field values).  Polling bits 1:0 -
	 * what the first version did - reads zero forever however the device answers, which is exactly the
	 * hardware result: sts=00000000 xfer=0 for 300 ms. */
	while (waited < kBhiPollUs) {
		status = rd(bar.va, bhi + kBhiStatusReg);
		exec = rd(bar.va, bhi + kBhiExecEnv);
		/* P0: all ones is not a verdict - see bhiAllOnesArg().  The read is still recorded in tr= like
		 * any other transition (that is what lets the row say the block went all ones before it says what
		 * came after), but it does not end the wait, and the endpoint is put back on its address window
		 * before the next read.  The re-arm is what the same-chip port does every ~200 ms while it waits;
		 * everything else in the sequence - the offer, the doorbell, the register order - is untouched. */
		if (allOnesFix && status == 0xFFFFFFFFu) {
			if (status != trPrev) {
				if (trCount < 4u) trVal[trCount++] = status;
				trPrev = status;
			}
			if (rearmCount == 0 || sinceRearmUs >= kAllOnesRearmUs) {
				uint32_t bar0Now = 0, cmdNow = 0;
				const bool ok = endpointRearm(&bar0Now, &cmdNow);
				rearmCount++;
				snprintf(line, sizeof(line),
				    "[dby-pcie] m6p allones sts=ffffffff t=%uus rearm=%u bar0=%08x cmd=%08x%s",
				    waited, rearmCount, bar0Now, cmdNow, ok ? "" : " (config access failed)");
				row(line);
				sinceRearmUs = 0;
			}
			IODelay(kBhiPollStepUs);
			waited += kBhiPollStepUs;
			sinceRearmUs += kBhiPollStepUs;
			continue;
		}
		if (status != trPrev) {
			if (trCount < 4u) trVal[trCount++] = status;
			trPrev = status;
		}
		const uint32_t xfer = (status >> 30) & 0x3u;
		if (xfer == 2u || xfer == 3u) break;          /* success or error: both end the wait */
		IODelay(kBhiPollStepUs);
		waited += kBhiPollStepUs;
	}
	const uint32_t xfer = (status >> 30) & 0x3u;
	const uint32_t ee = exec & 0xFFu;
	/* A2: the other end of the wall clock, taken before the error-debug reads below rather than after them,
	 * so the interval stops where the status stopped being read. */
	const uint64_t dbTick1 = mach_absolute_time();
	const uint32_t err = rd(bar.va, bhi + kBhiErrCode);
	/* The error-debug registers are read next and unconditionally, because the block does not stay
	 * readable after a failure: the 21:19 boot's status read back all ones, which is the endpoint having
	 * reset itself, so anything read a row later would be gone.  They mean nothing on a successful
	 * transfer, so they are reported beside the status rather than in a row of their own. */
	const uint32_t dbg1 = rd(bar.va, bhi + kBhiErrDbg1);
	const uint32_t dbg2 = rd(bar.va, bhi + kBhiErrDbg2);
	const uint32_t dbg3 = rd(bar.va, bhi + kBhiErrDbg3);
	const uint32_t stsAgain = rd(bar.va, bhi + kBhiStatusReg);
	const uint32_t regLenNow = rd(bar.va, kMhiRegLen);
	const uint32_t ctrlNow = rd(bar.va, kMhiCtrl);
	/* A2: wall_ns=, tb= and tr= on the same row as waited=, so the accumulated figure and the measured
	 * one are subtractable without a second row (and without a second row's 3 ms).  wall_ns is the
	 * mach_absolute_time() delta through the reported timebase; tb= repeats the numer/denom actually used,
	 * so the conversion can be checked here; tr= is the BHI_STATUS transition sequence from the loop. */
	uint32_t tbNumer = 0, tbDenom = 0;
	machTimebase(&tbNumer, &tbDenom);
	char trText[48] = "-";
	if (trCount) {
		unsigned at = 0;
		for (unsigned i = 0; i < trCount; i++) {
			at += static_cast<unsigned>(snprintf(trText + at, sizeof(trText) - at,
			    i ? ",%08x" : "%08x", trVal[i]));
		}
	}
	snprintf(line, sizeof(line),
	    "[dby-pcie] bhi sts=%08x xfer=%u exec=%08x ee=%u err=%08x waited=%uus wall_ns=%llu tb=%u/%u tr=%s",
	    status, xfer, exec, ee, err, waited,
	    static_cast<unsigned long long>(machTicksToNs(dbTick1 - dbTick0)), tbNumer, tbDenom, trText);
	row(line);
	/* m6s2's control half: the three identity registers again, immediately after the poll above and
	 * through the same page m6q's pre half read them from.  The question is not what the part is - m6q
	 * answers that twice - but whether the block still answers at this address after the doorbell.  It
	 * is a read, not a comparison: no value is tested, nothing is retried, and the BHI write sequence is
	 * untouched.  An all-ones answer here means the block stopped answering, which is what the rows that
	 * follow would otherwise have to be read through.  The offset gate is m6qRow()'s, repeated because a
	 * device-reported bhi is what it is: a value that can land near the end of the page. */
	{
		if (bhi + kBhiSerialNum + 4u > kMhiWindowSpan) {
			row("[dby-pcie] m6s2 bhi identity outside the mapped page, not read");
		} else {
			snprintf(line, sizeof(line), "[dby-pcie] m6s2 bhi ver=%08x:%08x serial=%08x",
			    rd(bar.va, bhi + kBhiVersionMinor), rd(bar.va, bhi + kBhiVersionMajor),
			    rd(bar.va, bhi + kBhiSerialNum));
			row(line);
		}
	}
	/* The same registers again, immediately after the status row and before anything else touches the
	 * block: on the 2026-12-02 boots the block reads all ones once the transfer has failed, so a snapshot
	 * taken even one row later is a different block.  This is the post half of m6q; see m6qRow for why
	 * neither the identity registers nor CB_FSR are cleared. */
	m6qRow(bar, bhi, "post");
	snprintf(line, sizeof(line), "[dby-pcie] bhi dbg %08x %08x %08x sts2=%08x reglen=%08x ctrl=%08x",
	    dbg1, dbg2, dbg3, stsAgain, regLenNow, ctrlNow);
	row(line);
	/* What the MHI block says about itself once the transfer is over, and it is read for a reason that has
	 * been overlooked for a week of boots: every reading in this record so far came from the BOOT HOST
	 * INTERFACE (bhi+0x08..0x3c), and when the loader takes over it stops answering there - which is exactly
	 * what the rows show (BHI_STATUS all ones, EXECENV 0, ERRCODE parked at a constant).  Whether the loader
	 * actually started is a different question, and MHI_STATUS answers it: bit 0 is READY and bits 15:8 are
	 * the state.  A device that reports BHI_STATUS all ones and MHI_STATUS READY is a device that has moved
	 * on, not a device that failed. */
	const uint32_t mhiStatusNow = rd(bar.va, kMhiStatus);
	const uint32_t execAgain = rd(bar.va, bhi + kBhiExecEnv);
	/* All ones is the reset block, not a status - and its bit 0 would otherwise read as "READY" and turn
	 * this row into the opposite of its own purpose.  The same idiom is used for a device-reported offset
	 * and for the registration value earlier in this file. */
	const bool blockAnswers = mhiStatusNow != 0xFFFFFFFFu;
	snprintf(line, sizeof(line), "[dby-pcie] bhi post mhi_sts=%08x state=%u ready=%u exec=%08x",
	    mhiStatusNow, (mhiStatusNow >> kMhiStateShift) & 0xFFu,
	    (blockAnswers && (mhiStatusNow & kMhiStatusReady)) ? 1u : 0u, execAgain);
	row(line);
	if (!blockAnswers) {
		row("[dby-pcie] bhi post the block does not answer (all ones), no ready claim");
	} else {
		/* And give it time: the loader may set READY a little after the interface stops answering. */
		unsigned readyWaited = 0;
		uint32_t mhiStatusLater = mhiStatusNow;
		while ((mhiStatusLater & kMhiStatusReady) == 0 && readyWaited < kMhiReadyPollUs) {
			IODelay(kMhiReadyPollStepUs);
			readyWaited += kMhiReadyPollStepUs;
			mhiStatusLater = rd(bar.va, kMhiStatus);
			if (mhiStatusLater == 0xFFFFFFFFu) break;
		}
		if (mhiStatusLater != 0xFFFFFFFFu && (mhiStatusLater & kMhiStatusReady) != 0) {
			snprintf(line, sizeof(line), "[dby-pcie] bhi ready after %uus mhi_sts=%08x state=%u ee=%08x",
			    readyWaited, mhiStatusLater, (mhiStatusLater >> kMhiStateShift) & 0xFFu,
			    rd(bar.va, bhi + kBhiExecEnv));
			row(line);
		}
	}
	/* Did the endpoint's own reads of the image fault on the way?  Read-only, and the row is the difference
	 * between two explanations that look identical in every other register: a device that read the image and
	 * rejected it, and a device that never managed to read it at all. */
	{
		Window smmu = {};
		if (mapWindow(smmu, kAppsSmmu, kAppsSmmuSpan)) {
			snprintf(line, sizeof(line), "[dby-pcie] m6n smmu after fsr48=%08x r40=%08x synr50=%08x synr54=%08x",
			    rd(smmu.va, static_cast<uint32_t>(kSmmuFaultStatus)),
			    rd(smmu.va, static_cast<uint32_t>(kSmmuFaultAddress)),
			    rd(smmu.va, static_cast<uint32_t>(kSmmuFaultSynr0)),
			    rd(smmu.va, static_cast<uint32_t>(kSmmuFaultSynr1)));
			row(line);
		} else {
			row("[dby-pcie] m6n the SMMU window did not map, fault state unknown");
		}
		unmapWindow(smmu);
	}
	/* Only when the device reported an error: on the success path the log belongs to a boot it has already
	 * moved past, and on the silent path there is nothing to explain yet. */
	if (xfer == 3u) pblLog();
	unmapWindow(bar);
	/* The transfer is over and the endpoint's window on this boot is closed, so this is one of the
	 * two moments at which it could have raised the vector.  Read the scratch page once; the row says
	 * hit or no hit. */
	msiScratchPoll("bhi");
	*eeOut = ee;
	*waitedOut = waited;
	/* Snapshot for the w0 row before this frame's window goes away.  Every value here was read above. */
	gBhiOutcome.status = status;
	gBhiOutcome.xfer = xfer;
	gBhiOutcome.err = err;
	gBhiOutcome.dbg1 = dbg1;
	gBhiOutcome.dbg2 = dbg2;
	gBhiOutcome.dbg3 = dbg3;
	gBhiOutcome.ee = ee;
	gBhiOutcome.offered = bytes;
	gBhiOutcome.measured = true;
	if (xfer == 2u) return 0;
	if (xfer == 3u) {
		row("[dby-pcie] bhi reported a transfer error");
		return 10;
	}
	row("[dby-pcie] bhi did not complete; a retry needs an MHI reset, not another doorbell");
	return 10;
}

/* ---- the second stage: the vector table BHIe hands to the SBL --------------------------------------
 *
 * ath11k's model for QCA6390 is fbc_download, and that is what makes a two-stage download the contract
 * rather than an optimisation: the BHI transfer carries sbl_size = 512 KiB and no more
 * (drivers/net/wireless/ath/ath11k/mhi.c:384-386 with the clamp in boot.c:547-551), everything after it
 * is described by a vector table - struct bhi_vec_entry { __le64 dma_addr; __le64 size; }, 16 bytes a
 * row (drivers/bus/mhi/host/internal.h:27-30) - that is built while the device is still in the BHI
 * stage (mhi_alloc_bhie_table() and mhi_firmware_copy_bhie(), boot.c:368-442) and rung over once the
 * device reports the SBL (mhi_download_amss_image(), boot.c:624-636, reached from
 * DEV_ST_TRANSITION_SBL in host/pm.c:820-831).  The two doorbells are in different register blocks -
 * BHI at BAR0+bhi, BHIe at BAR0+bhie - which is why none of the offsets above is reused here.
 *
 * Every step below gets its own row because each one fails differently: no SBL means the table was never
 * asked for; a table that was rung and answered 0x03 is the device rejecting what it read; an answer of
 * 0 after 20 s is silence, which is not an error code. */

/* The arena layout the stage uses, computed in one place so the inbound window programmed in
 * bhiHandoff() and this function cannot disagree about where the two extra regions end.  The image
 * itself stays where BHI read it - imageCheck() verified those bytes through the device's own view - so
 * the remainder is copied into a region of its own and the table after that: the table has to name
 * already-cleaned DMA-visible buffers, and copying keeps the verified head of the image untouched.
 * Every offset is a byte offset into the arena whose physical base is gDmaArenaPa. */
struct BhieLayout {
	uint32_t rest;    /* bytes the SBL does not carry: image length minus the BHI offer */
	uint32_t segOff;  /* arena offset of the copy */
	uint32_t vecOff;  /* arena offset of the vector table */
	uint32_t count;   /* one entry per kBhieSegBytes segment */
	uint32_t endOff;  /* first arena offset past both regions */
};

/* False when there is nothing left to hand over, or when the two regions do not fit the arena.  A caller
 * that gets false must not ring the doorbell: a table that names memory outside the arena would be read
 * by the endpoint as a fault, which looks exactly like a device that ignored the ring.
 *
 * Two properties a caller may rely on and one it may not:
 *  - false leaves nothing usable - the fields are filled while the end is being checked, and endOff keeps
 *    its previous value.  Reusing one BhieLayout across calls without clearing it is how a caller reads a
 *    stale table (the 2026-12-02 host test hit exactly that); test the return value first.
 *  - the largest image this accepts with a 512 KiB cut is bounded by the arena, about 16.25 MiB, and the
 *    unit's own image is 4,352,144 bytes, so the headroom is roughly 3.9x.  Beyond it the caller prints
 *    bhie=layout and the endpoint keeps the BHI slice only - a refusal, not a silent partial download.
 *  - bytes is clamped against the arena below because segOff is computed from it: a value near 2^32 wraps
 *    the offset to something small and would pass the end check.  That length is not reachable from this
 *    unit's partition (the file is 4.3 MB) but the guard costs one comparison. */
bool bhieLayout(uint32_t bytes, uint32_t cut, BhieLayout &l)
{
	if (bytes <= cut || bytes > kDmaArenaBytes) return false;
	l.rest = bytes - cut;
	l.count = (l.rest + kBhieSegBytes - 1u) / kBhieSegBytes;
	l.segOff = (bytes + 63u) & ~63u;                       /* cache-line aligned: the copy is cleaned by VA */
	l.vecOff = (l.segOff + l.rest + 63u) & ~63u;
	const uint64_t end = static_cast<uint64_t>(l.vecOff) +
	    static_cast<uint64_t>(l.count) * kBhieVecEntryBytes;
	if (end > kDmaArenaBytes) return false;
	l.endOff = static_cast<uint32_t>(end);
	return true;
}

/* Returns 0 when the table was handed over and the device reported completion, -1 when this side
 * refused before ringing, -2 when the device reported an error, -3 when it never answered. */
int bhieHandoff(uint8_t *dst, uint64_t pa, uint32_t bytes, uint32_t cut)
{
	char line[160];
	BhieLayout l = {};
	if (!bhieLayout(bytes, cut, l)) {
		row("[dby-pcie] bhie the remainder does not fit the arena, no vector table offered");
		gBhiOutcome.bhie = "layout";
		return -1;
	}
	Window bar = {};
	if (!mapWindow(bar, kMemWindow, kMhiWindowSpan)) {
		row("[dby-pcie] bhie bar0 map failed, no vector table offered");
		gBhiOutcome.bhie = "nomap";
		return -1;
	}
	const uint32_t bhi = rd(bar.va, kMhiBhiOff);
	const uint32_t bhie = rd(bar.va, kMhiBhieOff);
	/* Both block offsets come from the device - MHIBHIOFF at BAR0+0x28 and MHIBHIEOFF at +0x2c, which
	 * read 0x100 and 0x224 on this unit - and the bound is the furthest register either stage touches,
	 * TXVECSTATUS 0x44 inside the BHIe block.  All ones is the reset block, not an offset, and the
	 * comparison below rejects it. */
	if (bhie > kMhiWindowSpan ||
	    static_cast<uint64_t>(bhie) + kBhieTxVecStatus + 4u > kMhiWindowSpan ||
	    bhi > kMhiWindowSpan ||
	    static_cast<uint64_t>(bhi) + kBhiExecEnv + 4u > kMhiWindowSpan) {
		snprintf(line, sizeof(line),
		    "[dby-pcie] bhie bhi=%08x bhie=%08x outside the mapped window, refused", bhi, bhie);
		row(line);
		gBhiOutcome.bhie = "layout";
		unmapWindow(bar);
		return -1;
	}
	/* Step 1: the SBL.  The table is only valid in the second boot stage (host/internal.h:78-80 and
	 * pm.c:820-831), so the ring below waits for it.  The timeout is the controller's own, 20 s. */
	uint32_t ee = rd(bar.va, bhi + kBhiExecEnv) & 0xFFu;
	snprintf(line, sizeof(line), "[dby-pcie] bhie waiting for sbl ee=%u", ee);
	row(line);
	unsigned waited = 0;
	while (ee != kMhiEeSbl && !mhiInMissionMode(ee) && waited < kBhiePollUs) {
		IODelay(kBhiePollStepUs);
		waited += kBhiePollStepUs;
		ee = rd(bar.va, bhi + kBhiExecEnv) & 0xFFu;
	}
	gBhiOutcome.ee = ee;
	if (ee != kMhiEeSbl) {
		if (mhiInMissionMode(ee)) {
			snprintf(line, sizeof(line),
			    "[dby-pcie] bhie the endpoint passed the sbl on its own (ee=%u), no table offered",
			    ee);
			row(line);
			gBhiOutcome.bhie = "mission";
		} else {
			snprintf(line, sizeof(line),
			    "[dby-pcie] bhie no sbl in %u us (ee=%u), no vector table offered", waited, ee);
			row(line);
			gBhiOutcome.bhie = "ee";
		}
		unmapWindow(bar);
		return -1;
	}
	snprintf(line, sizeof(line), "[dby-pcie] bhie sbl ee=%u waited=%uus", ee, waited);
	row(line);
	/* READY is the endpoint saying its MHI block is up (MHI_STATUS bit 0, kMhiStatusReady).  The same-
	 * chip analysis of v6.17 (dby-w09-dev/notes/S1-er0-necessity.md) found no code-level requirement that
	 * MHICFG or M0 precede the BHIE ring, but it did recommend gating on READY so a table is never rung at
	 * a block that has not finished coming up; the wait is the controller's own 20 s budget and its own
	 * 500 us step, so a READY that never arrives reads as noready instead of as a silent 0x03 later. */
	unsigned rdyWaited = 0;
	uint32_t mhiSt = rd(bar.va, kMhiStatus);
	while (!(mhiSt & kMhiStatusReady) && rdyWaited < kBhiePollUs) {
		IODelay(kBhiePollStepUs);
		rdyWaited += kBhiePollStepUs;
		mhiSt = rd(bar.va, kMhiStatus);
	}
	if (!(mhiSt & kMhiStatusReady)) {
		snprintf(line, sizeof(line),
		    "[dby-pcie] bhie no mhi ready in %u us (mhistatus=%08x), no vector table offered",
		    rdyWaited, mhiSt);
		row(line);
		gBhiOutcome.bhie = "noready";
		unmapWindow(bar);
		return -1;
	}
	uint8_t *arena = static_cast<uint8_t *>(gDmaArena->getBytesNoCopy());
	if (!arena) {
		row("[dby-pcie] bhie no arena, no vector table offered");
		gBhiOutcome.bhie = "nomap";
		unmapWindow(bar);
		return -1;
	}
	/* Step 2: the remainder, copied into the arena at the offset the inbound window below already
	 * covers.  dst is the image BHI read its slice from, so the copy starts at the offer's end. */
	memcpy(arena + l.segOff, dst + cut, l.rest);
	/* Step 3: the table.  Each entry is the PHYSICAL address of one segment and that segment's byte
	 * count; the last segment is short unless the length divides exactly.  bhi_vec_entry is two
	 * little-endian 64-bit fields and this is a little-endian kernel, so two 64-bit stores are the
	 * struct verbatim. */
	uint64_t *vec = reinterpret_cast<uint64_t *>(arena + l.vecOff);
	for (uint32_t i = 0; i < l.count; i++) {
		const uint32_t off = i * kBhieSegBytes;
		const uint32_t left = l.rest - off;
		const uint32_t len = left < kBhieSegBytes ? left : kBhieSegBytes;
		vec[2u * i] = pa + l.segOff + off;
		vec[2u * i + 1u] = len;
	}
	/* Both regions were just written through the CPU's write-back mapping and the device reads the same
	 * physical memory: clean and invalidate, the sequence the BHI image already gets.  A dirty line left
	 * behind here is a segment the endpoint reads as the previous contents of the arena. */
	for (uint64_t c = (reinterpret_cast<uint64_t>(arena) + l.segOff) & ~63ull;
	     c < reinterpret_cast<uint64_t>(arena) + l.endOff; c += 64ull) {
		__asm__ volatile("dc civac, %0" :: "r"(c) : "memory");
	}
	__asm__ volatile("dsb sy" ::: "memory");
	/* Step 4: the doorbell.  Write order from mhi_fw_load_bhie(): ADDR_HIGH, ADDR_LOW, SIZE, DB
	 * (drivers/bus/mhi/host/boot.c:228-237).  Unlike BHI there is no status clear first - boot.c writes
	 * TXVECSTATUS nowhere - so the poll below can meet a value the device left behind. */
	const uint64_t tablePa = pa + l.vecOff;
	const uint32_t seq = bhiSeqNum();
	wr(bar.va, bhie + kBhieTxVecAddrHigh, static_cast<uint32_t>(tablePa >> 32));
	wr(bar.va, bhie + kBhieTxVecAddrLow, static_cast<uint32_t>(tablePa & 0xFFFFFFFFu));
	wr(bar.va, bhie + kBhieTxVecSize, l.count * kBhieVecEntryBytes);
	wr(bar.va, bhie + kBhieTxVecDb, seq & kBhiTxDbSeqNumMask);
	snprintf(line, sizeof(line),
	    "[dby-pcie] bhie wrote addr=%08x:%08x size=%u segs=%u db=%08x seg=%08x rest=%u",
	    static_cast<uint32_t>(tablePa >> 32), static_cast<uint32_t>(tablePa & 0xFFFFFFFFu),
	    l.count * kBhieVecEntryBytes, l.count, seq, static_cast<uint32_t>(pa + l.segOff), l.rest);
	row(line);
	/* Step 5: the answer.  Bits 31:30 are the transfer field - 0x02 complete, 0x03 error
	 * (common.h:91-95) - and bits 29:0 echo the sequence number this boot rang with, which is printed
	 * beside the field rather than compared: mainline does not check it either (boot.c:251-253). */
	unsigned answered = 0;
	uint32_t st = rd(bar.va, bhie + kBhieTxVecStatus);
	uint32_t xfer = (st >> 30) & 0x3u;
	while (xfer == 0u && answered < kBhiePollUs) {
		IODelay(kBhiePollStepUs);
		answered += kBhiePollStepUs;
		st = rd(bar.va, bhie + kBhieTxVecStatus);
		xfer = (st >> 30) & 0x3u;
	}
	/* The environment is read once more here, after the answer: the w0 row's ee_after is then the state
	 * the end of the download left the endpoint in, which is what separates "the table was taken and the
	 * device moved on" from "the table was taken and nothing followed". */
	const uint32_t eeNow = rd(bar.va, bhi + kBhiExecEnv) & 0xFFu;
	gBhiOutcome.ee = eeNow;
	const uint32_t echoSeq = st & kBhiTxDbSeqNumMask;
	snprintf(line, sizeof(line), "[dby-pcie] bhie sts=%08x xfer=%u seq=%08x ee=%u waited=%uus",
	    st, xfer, echoSeq, eeNow, answered);
	row(line);
	/* A transfer field of 2 with a sequence that is not this boot's, answered without a single poll, is
	 * an answer the device left behind - upstream does not pre-clear TXVECSTATUS either (boot.c writes it
	 * nowhere), so the same 15-scenario host model that found this (notes/S2-BHIE-mock-test.md F2) says the
	 * value is only trustworthy next to the echo.  The row above prints both; this one says it out loud so
	 * a reader does not have to compare two hex strings to notice. */
	if (xfer == kBhieStatusXferCompl && echoSeq != seq && answered == 0u) {
		snprintf(line, sizeof(line),
		    "[dby-pcie] bhie the completion looks stale: seq_echo=%08x expected=%08x waited=0us",
		    echoSeq, seq);
		row(line);
	}
	if (xfer == kBhieStatusError) {
		snprintf(line, sizeof(line),
		    "[dby-pcie] bhie the endpoint rejected the vector table: sts=%08x seq_echo=%08x expected=%08x",
		    st, echoSeq, seq);
		row(line);
	}
	unmapWindow(bar);
	if (xfer == kBhieStatusXferCompl) {
		gBhiOutcome.bhie = "ok";
		return 0;
	}
	if (xfer == kBhieStatusError) {
		gBhiOutcome.bhie = "err";
		return -2;
	}
	gBhiOutcome.bhie = "timeout";
	return -3;
}

struct FatLister {char *row; size_t used; unsigned count;};

void fatEmit(void *context, const char *name, int directory, uint32_t size)
{
	(void)size;   /* the listing only needs the names */
	struct FatLister *l = static_cast<struct FatLister *>(context);
	const size_t room = 119 - l->used;
	if (room < 16) return;
	char item[48];
	int n = snprintf(item, sizeof(item), "%s%s%s", directory ? "/" : "", name, directory ? "/" : "");
	if (n > 0 && static_cast<size_t>(n) < room - 1) {
		memcpy(l->row + l->used, item, static_cast<size_t>(n));
		l->used += static_cast<size_t>(n);
		l->row[l->used++] = ' ';
		l->row[l->used] = '\0';
		l->count++;
	}
}

struct PartitionReader {uint32_t lun; uint64_t first; uint64_t blocks;};
int partitionRead(void *context, uint64_t offset, void *to, size_t length)
{
	struct PartitionReader *p = static_cast<struct PartitionReader *>(context);
	/* This is the only fence between the walkers and the device: FatVolume's own bounds check covers
	 * files it opened, and fat16Find reads directory sectors directly.  Anything past the partition is a
	 * refusal, not a read. */
	if (offset > p->blocks * 4096u || length > p->blocks * 4096u - offset) return -1;
	uint8_t *at = static_cast<uint8_t *>(to);
	while (length) {
		const uint64_t lba = p->first + offset / 4096u;
		const size_t inBlock = static_cast<size_t>(offset % 4096u);
		const size_t chunk = (length < 4096u - inBlock) ? length : 4096u - inBlock;
		uint8_t block[4096];
		/* 1 = success (NativeUfs.cpp), the opposite of this file's own 0-is-success convention. */
		if (native_ufs_part_read(p->lun, lba, 1, block) != 1) return -1;
		memcpy(at, block + inBlock, chunk);
		at += chunk;
		offset += chunk;
		length -= chunk;
	}
	return 0;
}

/* Walk one directory of a mounted volume and hand every name to emit.  FatVolume opens files, not
 * directories, so the directory is walked here: root for the empty path, otherwise fat_open() gives the
 * first cluster and the chain is followed through the volume's own allocation table with the same
 * bounds the reader uses (a damaged volume ends the walk, never loops). */
int fatList(FatVolume *v, const char *path, void (*emit)(void *, const char *, int, uint32_t), void *context)
{
	uint32_t cluster = 0;
	int isRoot = 1;
	if (path && path[0]) {
		FatFile dir = {};
		if (fat_open(v, path, &dir) != FatOk) return FatNotFound;
		if (!dir.directory) return FatNotDirectory;
		cluster = dir.first_cluster;
		isRoot = 0;
	}
	const uint32_t perCluster = v->cluster_bytes / 32u;
	unsigned guard = 0;
	for (;;) {
		uint64_t offset = 0;
		uint32_t entries = 0;
		if (isRoot && !v->fat32) {
			offset = v->root_offset;
			entries = v->root_entries;
		} else {
			if (cluster < 2) return FatDamaged;
			const uint32_t index = (isRoot && v->fat32) ? v->root_cluster : cluster;
			if (index < 2) return FatDamaged;
			offset = v->data_offset + static_cast<uint64_t>(index - 2) * v->cluster_bytes;
			entries = perCluster;
		}
		for (uint32_t i = 0; i < entries; i++) {
			uint8_t entry[32];
			if (v->read(v->context, offset + i * 32u, entry, sizeof(entry)) != 0) return FatReadError;
			if (entry[0] == 0x00) return FatOk;                 /* end of directory */
			if (entry[0] == 0xE5) continue;                     /* deleted */
			const uint8_t attr = entry[11];
			if (attr == 0x0F || (attr & 0x08)) continue;        /* LFN entry, volume label */
			char name[13];
			unsigned n = 0;
			for (unsigned c = 0; c < 8 && entry[c] != ' '; c++) name[n++] = static_cast<char>(entry[c]);
			if ((attr & 0x10) == 0 && entry[8] != ' ') {
				name[n++] = '.';
				for (unsigned c = 8; c < 11 && entry[c] != ' '; c++) name[n++] = static_cast<char>(entry[c]);
			}
			name[n] = '\0';
			const uint32_t size = static_cast<uint32_t>(entry[28]) | (static_cast<uint32_t>(entry[29]) << 8) |
			    (static_cast<uint32_t>(entry[30]) << 16) | (static_cast<uint32_t>(entry[31]) << 24);
			emit(context, name, (attr & 0x10) ? 1 : 0, size);
			if (++guard > 512) return FatOk;                    /* one screen is enough to see a layout */
		}
		if (isRoot && !v->fat32) return FatOk;                  /* the FAT16 root is one fixed run */
		/* next cluster of the chain */
		uint8_t fat[32];
		uint64_t at;
		if (v->fat32) at = v->fat_offset + static_cast<uint64_t>(cluster) * 4u;
		else at = v->fat_offset + static_cast<uint64_t>(cluster) * 2u;
		if (v->read(v->context, at, fat, sizeof(fat)) != 0) return FatReadError;
		uint32_t next;
		if (v->fat32) next = (static_cast<uint32_t>(fat[0]) | (static_cast<uint32_t>(fat[1]) << 8) |
		    (static_cast<uint32_t>(fat[2]) << 16) | (static_cast<uint32_t>(fat[3]) << 24)) & 0x0FFFFFFFu;
		else next = static_cast<uint32_t>(fat[0]) | (static_cast<uint32_t>(fat[1]) << 8);
		if (v->fat32 ? next >= 0x0FFFFFF8u : next >= 0xFFF8u) return FatOk;
		if (next < 2 || next > (v->fat32 ? v->clusters + 1u : 0xFFF6u)) return FatDamaged;
		cluster = next;
	}
}


int stage6b(uint64_t *arenaPa, uint32_t *imageBytes, uint32_t *eeAfter)
{
	*arenaPa = 0; *imageBytes = 0; *eeAfter = 0;
	char line[120];

	if (!gDmaArena || !gDmaArenaPa) {
		row("[dby-pcie] m6b no arena (M5 did not allocate one)");
		return 9;
	}

	/* 1. the image, out of the tablet's own firmware partition.  The candidate names are the vendor's
	 * (image/qca6390/m3.bin) and the flat variants a converged firmware volume sometimes carries; M7a's
	 * listing is what turns this list into a fact. */
	if (!native_ufs_part_find || !native_ufs_part_read) {
		row("[dby-pcie] m6b ufs hooks not linked");
		return 9;
	}
	static const char *const kVolumes[] = {"firmware", "firmware_a", "firmware_b", "modem"};
	struct PartitionReader part = {};
	const char *volume = nullptr;
	for (unsigned i = 0; i < sizeof(kVolumes) / sizeof(kVolumes[0]); i++) {
		uint32_t lun = 0;
		uint64_t first = 0, blocks = 0;
		if (native_ufs_part_find(kVolumes[i], &lun, &first, &blocks) == 1 && blocks) {
			volume = kVolumes[i];
			part.lun = lun; part.first = first; part.blocks = blocks;
			break;
		}
	}
	if (!volume) {
		row("[dby-pcie] m6b no firmware partition");
		return 9;
	}
	FatVolume fat = {};
	if (fat_mount(&fat, part.blocks * 4096u, partitionRead, &part) != FatOk) {
		row("[dby-pcie] m6b firmware volume does not mount");
		return 9;
	}

	static const char *const kImages[] = {
	    "image/qca6390/m3.bin", "image/qca6390/M3.BIN", "image/m3.bin", "qca6390/m3.bin",
	    "M3.BIN", "m3.bin",
	};
	FatFile file = {};
	const char *chosen = nullptr;
	for (unsigned i = 0; i < sizeof(kImages) / sizeof(kImages[0]); i++) {
		if (fat_open(&fat, kImages[i], &file) == FatOk && file.size > 0 && file.size <= gDmaArenaBytes) {
			chosen = kImages[i];
			break;
		}
	}
	if (!chosen) {
		snprintf(line, sizeof(line), "[dby-pcie] m6b no sbl image in %s (tried %u names)", volume,
		    static_cast<unsigned>(sizeof(kImages) / sizeof(kImages[0])));
		row(line);
		return 9;
	}

	uint8_t *dst = static_cast<uint8_t *>(gDmaArena->getBytesNoCopy());
	if (!dst || fat_read(&fat, &file, 0, dst, file.size) != FatOk) {
		row("[dby-pcie] m6b image read failed");
		return 9;
	}
	snprintf(line, sizeof(line), "[dby-pcie] m6b sbl %s bytes=%u pa=%llx", chosen, file.size, gDmaArenaPa);
	row(line);

	/* 2. clean the image out of the data cache before the endpoint reads it. */
	for (uint64_t at = reinterpret_cast<uint64_t>(dst) & ~63ull;
	     at < reinterpret_cast<uint64_t>(dst) + file.size; at += 64ull) {
		__asm__ volatile("dc cvac, %0" :: "r"(at) : "memory");
	}
	__asm__ volatile("dsb sy" ::: "memory");

	unsigned waited = 0;
	uint32_t ee = kMhiEePbl;
	/* The whole file IS the BHI slice here: on this unit m3.bin is 266,684 bytes and amss.bin is not
	 * longer than 524,288 either, so this stage asks for nothing the contract forbids.  No vector table
	 * follows it here, so mapBytes is the same number. */
	const int bhiRc = bhiHandoff(gDmaArenaPa, static_cast<uint32_t>(file.size),
	    static_cast<uint32_t>(file.size), &ee, &waited);
	if (bhiRc < 0) return 9;

	*arenaPa = gDmaArenaPa;
	*imageBytes = static_cast<uint32_t>(file.size);
	*eeAfter = ee;
	if (ee == kMhiEePbl) {
		row("[dby-pcie] m6b endpoint stayed in PBL, the sbl handshake did not take");
		return 10;
	}
	return 0;
}


/* ---- M7b: the partition table itself -------------------------------------------------------------
 *
 * M7a's result on hardware was decisive and negative: this tablet has no partition named "firmware",
 * "firmware_a" or "firmware_b" (the only name that answered was "modem", LUN 4), and the modem volume
 * is not FAT (fat_mount answered FatNotFat).  So the firmware is somewhere whose name nobody has read
 * yet, and the partition table is what knows.  This stage reads the GPT through the driver's own
 * absolute-block hook and prints the names it finds, which turns "which partition holds qca6390" from a
 * guess into a reading.
 *
 * Read-only: one hook, two blocks, no writes.  The GPT's own layout is the UEFI one - a protective MBR
 * in the first 512 bytes with the header at LBA 1 and the entry array at the LBA the header names, all
 * in 512-byte units even on a 4096-byte-block device (this board's own userdata note records exactly
 * that: header at byte 512, entries 128 bytes each). */


/* ---- M7a: what firmware this tablet actually ships -----------------------------------------------
 *
 * Everything above the link is proven, and M6a showed the endpoint sitting in PBL waiting for firmware -
 * but this port has never read the tablet's own firmware partition, so the vendor's file names are still
 * a guess.  This stage removes the guess without flashing anything and without EDL: the board already
 * carries a read-only FAT reader and the two UFS hooks package/AdspFirmware.c uses to take the ADSP
 * image out of a partition in place, so the same route can simply list what is there.
 *
 * It mounts the partitions whose names this board's own code already knows (the audio reader looks for
 * "modem"), lists the root and then /image, and prints up to eight names per row.  Read-only: no
 * install, no copy, nothing written to any volume.
 *
 * Returns 0 when a partition mounted and listed, 8 when none did. */
int stage7a(void)
{
	char line[120], line2[120];
	if (!native_ufs_part_find || !native_ufs_part_read) {
		row("[dby-pcie] m7 ufs partition hooks are not linked (ShengUfs provides them)");
		return 8;
	}
	static const char *const kVolumes[] = {"firmware", "firmware_a", "firmware_b", "modem"};
	struct PartitionReader part = {};
	const char *chosen = nullptr;
	for (unsigned i = 0; i < sizeof(kVolumes) / sizeof(kVolumes[0]); i++) {
		uint32_t lun = 0;
		uint64_t first = 0, blocks = 0;
		if (native_ufs_part_find(kVolumes[i], &lun, &first, &blocks) == 0 && blocks) {
			chosen = kVolumes[i];
			part.lun = lun; part.first = first; part.blocks = blocks;
			break;
		}
	}
	if (!chosen) {
		row("[dby-pcie] m7 no firmware partition by any known name");
		return 8;
	}
	snprintf(line, sizeof(line), "[dby-pcie] m7 part=%s lun=%u first=%llu blocks=%llu", chosen, part.lun,
	    part.first, part.blocks);
	row(line);

	FatVolume volume = {};
	const int mounted = fat_mount(&volume, part.blocks * 4096u, partitionRead, &part);
	if (mounted != FatOk) {
		snprintf(line, sizeof(line), "[dby-pcie] m7 fat mount failed rc=%d", mounted);
		row(line);
		return 8;
	}
	snprintf(line, sizeof(line), "[dby-pcie] m7 fat32=%u cluster=%u clusters=%u",
	    volume.fat32, volume.cluster_bytes, volume.clusters);
	row(line);

	static const char *const kDirs[] = {"", "image", "image/qca6390", "image/wlan", "qca6390"};
	for (unsigned d = 0; d < sizeof(kDirs) / sizeof(kDirs[0]); d++) {
		struct FatLister list = {};
		line[0] = '\0';
		list.row = line;
		list.used = 0;
		const int listed = fatList(&volume, kDirs[d], fatEmit, &list);
		snprintf(line2, sizeof(line2), "[dby-pcie] m7 ls /%s n=%u %s", kDirs[d], list.count,
		    listed == FatOk ? "" : "(unreadable)");
		row(line2);
		if (list.count) row(line);
	}
	return 0;
}

int stage7b(void)
{
	/* Every LUN, not just LUN 0: M7a found a partition called modem on LUN 4, and native_ufs_abs_read
	 * can only reach LUN 0 while native_ufs_part_read takes the LUN - so the table that holds the
	 * firmware may be a different LUN's, and reading only LUN 0 would have hidden it.  The GPT layout is
	 * the driver's, not the spec's: 4096-byte blocks, header at block 1 (its own reader refuses LBA 0
	 * and memcmps "EFI PART" at the start of a block), entry array at block `entriesLba` in the same
	 * 4096-byte units. */
	static uint8_t table[12288];
	static unsigned found;
	char line[120];
	char packed[120];
	unsigned lun;
	char flag;

	if (!native_ufs_part_read || !native_ufs_abs_read) {
		row("[dby-pcie] m7b ufs hooks not linked");
		return 8;
	}
	for (lun = 0; lun < 8; lun++) {
		/* LUN 0 goes through the absolute hook, which is the one the touch path uses; the rest only
		 * exists as a LUN-taking read.  Both are truthy-on-success. */
		const int read = lun == 0 ? native_ufs_abs_read(1, 3, table)
		    : native_ufs_part_read(lun, 1, 3, table);
		if (read != 1) continue;
		if (memcmp(table, "EFI PART", 8) != 0) continue;

		const uint8_t *header = table;
		const uint32_t entriesLba = static_cast<uint32_t>(header[72]) |
		    (static_cast<uint32_t>(header[73]) << 8) | (static_cast<uint32_t>(header[74]) << 16) |
		    (static_cast<uint32_t>(header[75]) << 24);
		const uint32_t numParts = static_cast<uint32_t>(header[80]) |
		    (static_cast<uint32_t>(header[81]) << 8) | (static_cast<uint32_t>(header[82]) << 16) |
		    (static_cast<uint32_t>(header[83]) << 24);
		const uint32_t entrySize = static_cast<uint32_t>(header[84]) |
		    (static_cast<uint32_t>(header[85]) << 8);
		snprintf(line, sizeof(line), "[dby-pcie] m7b lun=%u entries_lba=%u num=%u size=%u", lun,
		    entriesLba, numParts, entrySize);
		row(line);
		if (entrySize < 128 || numParts == 0 || numParts > 256 || entriesLba < 1) continue;
		const uint64_t arrayByte = (static_cast<uint64_t>(entriesLba) - 1u) * 4096u;
		if (arrayByte >= sizeof(table)) {
			snprintf(line, sizeof(line), "[dby-pcie] m7b lun=%u entries beyond the three blocks read", lun);
			row(line);
			continue;
		}
		found++;
		const uint8_t *entries = table + arrayByte;
		unsigned used = 0, printed = 0;
		packed[0] = '\0';
		for (uint32_t i = 0; i < numParts; i++) {
			const uint8_t *e = entries + static_cast<uint64_t>(i) * entrySize;
			if (arrayByte + static_cast<uint64_t>(i + 1) * entrySize > sizeof(table)) break;
			bool inUse = false;
			for (unsigned c = 0; c < 16; c++) if (e[c]) {inUse = true; break;}
			if (!inUse) continue;
			char name[40];
			unsigned n = 0;
			for (unsigned c = 0; c < 72 && n < 36; c += 2) {
				const uint16_t ch = static_cast<uint16_t>(static_cast<uint16_t>(e[56 + c]) |
				    static_cast<uint16_t>(static_cast<uint16_t>(e[57 + c]) << 8));
				if (!ch) break;
				name[n++] = (ch >= 32 && ch < 127) ? static_cast<char>(ch) : '?';
			}
			name[n] = '\0';
			if (!n) continue;
			/* Classify the partition's first block: the firmware is somewhere the GPT knows, and
			 * "which of these is a filesystem we can mount" is cheaper to read than to reason about.
			 * F = FAT (boot sector's media tag), e = ext4 magic, M = a Qualcomm MBN header, ? = none. */
			uint64_t firstLba = 0;
			memcpy(&firstLba, e + 32, 8);
			char kind = '?';
			if (firstLba) {
				static uint8_t probe[4096];
				const int got = native_ufs_part_read(lun, firstLba, 1, probe);
				if (got == 1) {
					if ((probe[3] == 'M' && probe[4] == 'S') ||
					    (probe[82] == 'F' && probe[83] == 'A' && probe[84] == 'T')) kind = 'F';
					else if (probe[1080] == 0x53 && probe[1081] == 0xEF) kind = 'e';
					else if (probe[0] == 0xD1 && probe[1] == 0xDC) kind = 'M';
				}
			}
			char item[64];
			const int wrote = snprintf(item, sizeof(item), "%u=%s%c ", i, name, kind);
			if (wrote <= 0) continue;
			if (used + static_cast<unsigned>(wrote) + 12u < 112u) {
				memcpy(packed + used, item, static_cast<size_t>(wrote));
				used += static_cast<unsigned>(wrote);
				packed[used] = '\0';
			} else {
				snprintf(line, sizeof(line), "[dby-pcie] m7b %s", packed);
				row(line);
				snprintf(packed, sizeof(packed), "%s", item);
				used = static_cast<unsigned>(strlen(packed));
			}
			printed++;
		}
		if (used) {
			snprintf(line, sizeof(line), "[dby-pcie] m7b %s", packed);
			row(line);
		}
		if (!printed) {
			snprintf(line, sizeof(line), "[dby-pcie] m7b lun=%u has no named entries", lun);
			row(line);
		}
	}
	flag = found ? 0 : 8;
	if (!found) row("[dby-pcie] m7b no gpt on any lun 0..7");
	return flag;
}


/* ---- M7d: what is inside the two FAT partitions -----------------------------------------------
 *
 * M7b's classifier answered the question the last three rounds could not: modem (LUN 4 entry 3) and
 * bluetooth (entry 4) both begin with a FAT boot sector, while everything else is ext4, an MBN header or
 * nothing.  fat_mount refuses them anyway (rc -2, FatNotFat) because package/FatVolume.h is deliberately
 * a FAT12-refusing, 4085-cluster-minimum reader for the ADSP image - so this stage reads the two volumes
 * the way their own geometry says: parse the BPB, then walk the root directory, which on FAT12 and FAT16
 * is a fixed run that needs no allocation table at all.  Nothing is mounted and nothing is written.
 *
 * This is the listing that decides whether the wireless firmware ships inside one of these containers
 * (bluetooth is the plausible one - the same part carries both radios) or whether it is genuinely
 * absent from this unit.
 *
 * Returns 0 when at least one of the two volumes listed, 11 when neither did. */
struct Fat16Geom {
	uint32_t bps, spc, reserved, fats, rootEntries, fatSectors;
	uint64_t rootOffset, fatOffset, dataOffset;
};

/* One directory of a FAT12/FAT16 volume, with long names assembled and `depth` levels of descent.
 * The root is the fixed region the BPB describes; every subdirectory is a cluster chain followed
 * through the 16-bit allocation table.  Names are printed as they are found - the long name when the
 * 0x0F entries that precede an entry assemble into one, else the 8.3 name - and at most kPerDir of
 * them, because modem/image holds 366 files and a row per file would spend the whole census on it;
 * the `n=` row carries the true count. */
constexpr unsigned kPerDir = 16;

void fatEmitRow(const char *path, char *packed, unsigned *used, const char *item)
{
	if (!*used) return;
	char line[120];
	snprintf(line, sizeof(line), "[dby-pcie] m7d %s %s", path, packed);
	row(line);
	(void)item;
	*used = 0;
	packed[0] = '\0';
}

unsigned listFat16Dir(const struct PartitionReader *part, const struct Fat16Geom *g, uint32_t startCluster,
    int depth, const char *path)
{
	char packed[120];
	unsigned used = 0, shown = 0, total = 0;
	packed[0] = '\0';
	char longName[261];
	unsigned longLen = 0;
	bool haveLong = false;
	uint32_t cluster = startCluster;
	unsigned hops = 0;

	for (;;) {
		uint64_t base;
		uint32_t entries;
		if (cluster == 0) {
			base = g->rootOffset;
			entries = g->rootEntries;
		} else {
			if (cluster < 2 || cluster >= 0xFFF8u) break;
			base = g->dataOffset + static_cast<uint64_t>(cluster - 2u) *
			    static_cast<uint64_t>(g->bps * g->spc);
			entries = (g->bps * g->spc) / 32u;
		}
		for (uint32_t i = 0; i < entries; i++) {
			uint8_t entry[32];
			if (partitionRead(const_cast<struct PartitionReader *>(part), base + i * 32u, entry,
			    sizeof(entry)) != 0) return shown;
			if (entry[0] == 0x00) {cluster = 0xFFFFu; break;}
			if (entry[0] == 0xE5) {longLen = 0; haveLong = false; continue;}
			const uint8_t attr = entry[11];
			if (attr == 0x0F) {
				const unsigned seq = entry[0] & 0x3Fu;
				if (seq >= 1 && seq <= 20) {
					const unsigned at = (seq - 1u) * 13u;
					if (at + 13u < sizeof(longName)) {
						for (unsigned c = 0; c < 13; c++) {
							unsigned src;
							if (c < 5) src = 1 + c * 2;
							else if (c < 11) src = 14 + (c - 5) * 2;
							else src = 28 + (c - 11) * 2;
							const uint16_t ch = static_cast<uint16_t>(entry[src]) |
							    static_cast<uint16_t>(static_cast<uint16_t>(entry[src + 1]) << 8);
							longName[at + c] = (ch == 0xFFFF || ch == 0) ? '\0'
							    : ((ch >= 32 && ch < 127) ? static_cast<char>(ch) : '?');
						}
						if (at + 13u > longLen) longLen = at + 13u;
						haveLong = true;
					}
				}
				continue;
			}
			if (attr & 0x08) {longLen = 0; haveLong = false; continue;}
			char name[13];
			unsigned n = 0;
			for (unsigned c = 0; c < 8 && entry[c] != ' '; c++) name[n++] = static_cast<char>(entry[c]);
			if ((attr & 0x10) == 0 && entry[8] != ' ') {
				name[n++] = '.';
				for (unsigned c = 8; c < 11 && entry[c] != ' '; c++) name[n++] = static_cast<char>(entry[c]);
			}
			name[n] = '\0';
			const char *shownName = name;
			if (haveLong && longLen) {
				longName[longLen] = '\0';
				unsigned l = 0;
				while (l < longLen && longName[l]) l++;
				if (l) shownName = longName;
			}
			longLen = 0;
			haveLong = false;
			if (!n) continue;
			if (strcmp(shownName, ".") == 0 || strcmp(shownName, "..") == 0) continue;
			total++;
			const uint32_t firstCluster = static_cast<uint32_t>(entry[26]) |
			    (static_cast<uint32_t>(entry[27]) << 8);
			/* descend before the cap so a directory with many files still gets its subdirectories
			 * visited; only the printing is capped. */
			if ((attr & 0x10) && depth > 0 && firstCluster >= 2) {
				char sub[160];
				snprintf(sub, sizeof(sub), "%s/%s", path, shownName);
				char line[120];
				fatEmitRow(path, packed, &used, "");
				const unsigned inn = listFat16Dir(part, g, firstCluster, depth - 1, sub);
				snprintf(line, sizeof(line), "[dby-pcie] m7d %s n=%u", sub, inn);
				row(line);
				continue;
			}
			if (shown >= kPerDir) continue;
			char item[64];
			const int wrote = snprintf(item, sizeof(item), "%s%s ", (attr & 0x10) ? "/" : "", shownName);
			if (wrote <= 0) continue;
			if (used + static_cast<unsigned>(wrote) + 8u < 112u) {
				memcpy(packed + used, item, static_cast<size_t>(wrote));
				used += static_cast<unsigned>(wrote);
				packed[used] = '\0';
			} else {
				char line[120];
				snprintf(line, sizeof(line), "[dby-pcie] m7d %s %s", path, packed);
				row(line);
				snprintf(packed, sizeof(packed), "%s", item);
				used = static_cast<unsigned>(strlen(packed));
			}
			shown++;
		}
		if (cluster == 0 && !startCluster) break;               /* FAT16 fixed root is one run */
		if (cluster >= 0xFFF8u) break;
		if (hops++ > 2048) break;
		uint8_t fatEntry[2];
		if (partitionRead(const_cast<struct PartitionReader *>(part), g->fatOffset +
		    static_cast<uint64_t>(cluster) * 2u, fatEntry, sizeof(fatEntry)) != 0) break;
		const uint32_t next = static_cast<uint32_t>(fatEntry[0]) | (static_cast<uint32_t>(fatEntry[1]) << 8);
		if (next == cluster) break;
		cluster = next;
	}
	if (used) {
		char line[120];
		snprintf(line, sizeof(line), "[dby-pcie] m7d %s %s", path, packed);
		row(line);
	}
	if (total > shown) {
		char line[120];
		snprintf(line, sizeof(line), "[dby-pcie] m7d %s shown=%u of %u", path, shown, total);
		row(line);
	}
	return total;
}

int stage7d(void)
{
	row("[dby-pcie] m7d enter");
	static const struct {uint32_t lun, index; const char *name;} kParts[] = {
	    {4, 3, "modem"}, {4, 4, "bluetooth"},
	};
	char line[120];
	unsigned listed = 0;

	for (unsigned pidx = 0; pidx < sizeof(kParts) / sizeof(kParts[0]); pidx++) {
		const uint32_t lun = kParts[pidx].lun;
		static uint8_t table[12288];
		if (native_ufs_part_read(lun, 1, 3, table) != 1 || memcmp(table, "EFI PART", 8) != 0) {
			snprintf(line, sizeof(line), "[dby-pcie] m7d %s: no gpt on lun %u", kParts[pidx].name, lun);
			row(line);
			continue;
		}
		const uint32_t entriesLba = static_cast<uint32_t>(table[72]) |
		    (static_cast<uint32_t>(table[73]) << 8) | (static_cast<uint32_t>(table[74]) << 16) |
		    (static_cast<uint32_t>(table[75]) << 24);
		const uint32_t entrySize = static_cast<uint32_t>(table[84]) | (static_cast<uint32_t>(table[85]) << 8);
		const uint64_t arrayByte = (static_cast<uint64_t>(entriesLba) - 1u) * 4096u;
		if (entrySize < 128 || arrayByte >= sizeof(table)) continue;
		const uint8_t *e = table + arrayByte + static_cast<uint64_t>(kParts[pidx].index) * entrySize;
		uint64_t firstLba = 0, lastLba = 0;
		memcpy(&firstLba, e + 32, 8);
		memcpy(&lastLba, e + 40, 8);
		char ename[40];
		unsigned en = 0;
		for (unsigned c = 0; c < 72 && en < 36; c += 2) {
			const uint16_t ch = static_cast<uint16_t>(static_cast<uint16_t>(e[56 + c]) |
			    static_cast<uint16_t>(static_cast<uint16_t>(e[57 + c]) << 8));
			if (!ch) break;
			ename[en++] = (ch >= 32 && ch < 127) ? static_cast<char>(ch) : '?';
		}
		ename[en] = '\0';
		if (!firstLba || lastLba < firstLba || strcmp(ename, kParts[pidx].name) != 0) continue;

		struct PartitionReader part = {};
		part.lun = lun;
		part.first = firstLba;
		part.blocks = lastLba - firstLba + 1;

		uint8_t boot[512];
		if (partitionRead(&part, 0, boot, sizeof(boot)) != 0) continue;
		struct Fat16Geom g = {};
		g.bps = static_cast<uint32_t>(boot[11]) | (static_cast<uint32_t>(boot[12]) << 8);
		g.spc = boot[13];
		g.reserved = static_cast<uint32_t>(boot[14]) | (static_cast<uint32_t>(boot[15]) << 8);
		g.fats = boot[16];
		g.rootEntries = static_cast<uint32_t>(boot[17]) | (static_cast<uint32_t>(boot[18]) << 8);
		g.fatSectors = static_cast<uint32_t>(boot[22]) | (static_cast<uint32_t>(boot[23]) << 8);
		if (g.bps < 512 || g.bps > 4096 || (g.bps & (g.bps - 1u)) || !g.spc || g.spc > 128 ||
		    (g.spc & (g.spc - 1u)) || !g.reserved || !g.fats || g.fats > 2 || !g.rootEntries ||
		    g.rootEntries > 512 || !g.fatSectors) {
			snprintf(line, sizeof(line), "[dby-pcie] m7d %s: bpb bps=%u spc=%u res=%u fats=%u root=%u fat=%u",
			    kParts[pidx].name, g.bps, g.spc, g.reserved, g.fats, g.rootEntries, g.fatSectors);
			row(line);
			continue;
		}
		g.rootOffset = static_cast<uint64_t>(g.reserved + g.fats * g.fatSectors) * g.bps;
		g.fatOffset = static_cast<uint64_t>(g.reserved) * g.bps;
		g.dataOffset = g.rootOffset + static_cast<uint64_t>(g.rootEntries) * 32u;
		snprintf(line, sizeof(line), "[dby-pcie] m7d %s first=%llu root=%llu entries=%u cluster=%u",
		    kParts[pidx].name, firstLba, g.rootOffset, g.rootEntries, g.bps * g.spc);
		row(line);

		const unsigned n = listFat16Dir(&part, &g, 0, 2, kParts[pidx].name);
		snprintf(line, sizeof(line), "[dby-pcie] m7d %s total=%u", kParts[pidx].name, n);
		row(line);
		if (n) listed++;
	}
	return listed ? 0 : 11;
}


/* One directory level: find `name` (long name first, then 8.3, case-insensitive) and return its first
 * cluster and size.  `startCluster` 0 means the fixed FAT16 root.  This is the read path the listing
 * stage only printed. */
bool fat16Find(const struct PartitionReader *part, const struct Fat16Geom *g, uint32_t startCluster,
    const char *name, uint32_t *firstCluster, uint32_t *bytes, bool *isDir)
{
	char longName[261];
	unsigned longLen = 0;
	bool haveLong = false;
	uint32_t cluster = startCluster;
	unsigned hops = 0;
	for (;;) {
		uint64_t base;
		uint32_t entries;
		if (cluster == 0) {
			base = g->rootOffset;
			entries = g->rootEntries;
		} else {
			if (cluster < 2 || cluster >= 0xFFF8u) return false;
			base = g->dataOffset + static_cast<uint64_t>(cluster - 2u) * static_cast<uint64_t>(g->bps * g->spc);
			entries = (g->bps * g->spc) / 32u;
		}
		for (uint32_t i = 0; i < entries; i++) {
			uint8_t entry[32];
			if (partitionRead(const_cast<struct PartitionReader *>(part), base + i * 32u, entry,
			    sizeof(entry)) != 0) return false;
			if (entry[0] == 0x00) return false;
			if (entry[0] == 0xE5) {longLen = 0; haveLong = false; continue;}
			const uint8_t attr = entry[11];
			if (attr == 0x0F) {
				const unsigned seq = entry[0] & 0x3Fu;
				if (seq >= 1 && seq <= 20) {
					const unsigned at2 = (seq - 1u) * 13u;
					if (at2 + 13u <= sizeof(longName)) {
						for (unsigned c = 0; c < 13; c++) {
							unsigned src;
							if (c < 5) src = 1 + c * 2;
							else if (c < 11) src = 14 + (c - 5) * 2;
							else src = 28 + (c - 11) * 2;
							const uint16_t ch = static_cast<uint16_t>(entry[src]) |
							    static_cast<uint16_t>(static_cast<uint16_t>(entry[src + 1]) << 8);
							longName[at2 + c] = (ch == 0xFFFF || ch == 0) ? '\0'
							    : ((ch >= 32 && ch < 127) ? static_cast<char>(ch) : '?');
						}
						if (at2 + 13u > longLen) longLen = at2 + 13u;
						haveLong = true;
					}
				}
				continue;
			}
			if (attr & 0x08) {longLen = 0; haveLong = false; continue;}
			char shortName[13];
			unsigned n = 0;
			for (unsigned c = 0; c < 8 && entry[c] != ' '; c++) shortName[n++] = static_cast<char>(entry[c]);
			if ((attr & 0x10) == 0 && entry[8] != ' ') {
				shortName[n++] = '.';
				for (unsigned c = 8; c < 11 && entry[c] != ' '; c++) shortName[n++] = static_cast<char>(entry[c]);
			}
			shortName[n] = '\0';
			bool match = false;
			if (haveLong && longLen) {
				longName[longLen] = '\0';
				unsigned l = 0;
				while (l < longLen && longName[l]) l++;
				longName[l] = '\0';
				match = l > 0 && strcasecmp(longName, name) == 0;
			}
			if (!match) match = strcasecmp(shortName, name) == 0;
			longLen = 0;
			haveLong = false;
			if (!match) continue;
			*firstCluster = static_cast<uint32_t>(entry[26]) | (static_cast<uint32_t>(entry[27]) << 8);
			*bytes = static_cast<uint32_t>(entry[28]) | (static_cast<uint32_t>(entry[29]) << 8) |
			    (static_cast<uint32_t>(entry[30]) << 16) | (static_cast<uint32_t>(entry[31]) << 24);
			if (isDir) *isDir = (attr & 0x10) != 0;
			return true;
		}
		if (cluster == 0) return false;                    /* the fixed root is one run */
		if (hops++ > 2048) return false;
		uint8_t fatEntry[2];
		if (partitionRead(const_cast<struct PartitionReader *>(part), g->fatOffset +
		    static_cast<uint64_t>(cluster) * 2u, fatEntry, sizeof(fatEntry)) != 0) return false;
		const uint32_t next = static_cast<uint32_t>(fatEntry[0]) | (static_cast<uint32_t>(fatEntry[1]) << 8);
		if (next == cluster) return false;
		cluster = next;
	}
}

/* ---- M6c: the image the tablet actually ships, handed to BHI ------------------------------------
 *
 * The recursive listing settled where the wireless firmware lives on this unit: modem (LUN 4) ->
 * /image/qca6390 -> amss20.bin, alongside Data.msc and the bdwlan.e01..e0e board files.  It is inside a
 * 4Kn FAT16 volume that package/FatVolume.h refuses (its reader is FAT12-free with a cluster floor),
 * which is why this stage carries its own geometry and chain walker: find the path by name with long
 * names assembled, follow the cluster chain into the arena M5 allocated, clean the range, and ring the
 * boot host interface.
 *
 * Read-only on the volume side; the only writes are the BHI registers.  Returns 0 when the endpoint
 * left PBL, 12 when the image could not be read, 10 when BHI did not take it. */
/* One path component at a time, root first: the walker below only needs to descend, and every
 * directory in this volume is small. */
/* Walk a path one component at a time, carrying the directory's own cluster down: the first draft
 * restarted at the root for every component, which is why "image/qca6390/amss20.bin" was reported as
 * missing even though the listing had printed it.  A component that is not found prints which one and
 * where, so a wrong path is a reading rather than a shrug. */
bool fat16LookupAt(const struct PartitionReader *part, const struct Fat16Geom *g, uint32_t startCluster,
    const char *path, uint32_t *firstCluster, uint32_t *bytes, const char *fullPath)
{
	char component[64];
	const char *at = path;
	char *out = component;
	while (*at && *at != '/' && static_cast<size_t>(out - component) < sizeof(component) - 1) *out++ = *at++;
	*out = '\0';
	if (!component[0]) return false;

	uint32_t fc = 0, size = 0;
	bool dir = false;
	if (!fat16Find(part, g, startCluster, component, &fc, &size, &dir)) {
		char line[120];
		snprintf(line, sizeof(line), "[dby-pcie] m6c %s: component \"%s\" not found at cluster %u",
		    fullPath, component, startCluster);
		row(line);
		return false;
	}
	if (*at == '/') {
		if (!dir || fc < 2) {
			char line[120];
			snprintf(line, sizeof(line), "[dby-pcie] m6c %s: \"%s\" is not a directory", fullPath, component);
			row(line);
			return false;
		}
		return fat16LookupAt(part, g, fc, at + 1, firstCluster, bytes, fullPath);
	}
	*firstCluster = fc;
	*bytes = size;
	return true;
}

bool fat16Lookup(const struct PartitionReader *part, const struct Fat16Geom *g, const char *path,
    uint32_t *firstCluster, uint32_t *bytes)
{
	return fat16LookupAt(part, g, 0, path, firstCluster, bytes, path);
}

/* ---- M6e: why does the doorbell do nothing? ------------------------------------------------------
 *
 * The read-back row answered the first question: address, size and doorbell all read back exactly as
 * written, so the outbound window, BAR0 and the endpoint's decode are all fine.  What stays zero is
 * BHI_STATUS and BHI_EXECENV - the device never reacts.  Three preambles are plausible and the record
 * cannot settle which one this silicon wants, so this stage tries them in one boot, in the order that
 * costs least, and prints what each did:
 *
 *   1. plain: clear BHI_STATUS and ring, which is what the last two boots already did (control).
 *   2. MHI_CTRL enable (bit 0): mainline does not touch it for a BHI download, but the opinion in this
 *      repository's own record disagrees with the silicon often enough to be worth one test.
 *   3. SOC reset request: drivers/bus/mhi/host/internal.h defines MHI_SOC_RESET_REQ_OFFSET 0xb0 and
 *      MHI_SOC_RESET_REQ bit 0, which mhi_soc_reset() writes through the BHI window before a download.
 *
 * Each attempt clears BHI_STATUS first, so an attempt that works cannot be confused with one that
 * inherited the previous attempt's state.  The row per attempt carries the status it ended with.
 *
 * Returns the number of the attempt that made BHI_STATUS move, or 0 when none did. */


/* The runtime slice switch, read once where the offer is computed.  PE_parse_boot_argn's numeric branch
 * stores a 32-bit value straight into a four-byte buffer (pexpert, getval: only an argument NAME beginning
 * with an underscore forces a string copy - that difference cost this repository a flash cycle on
 * 2026-11-15, porting.toml:495 - and a purely numeric value takes the integer branch), so this argument
 * needs neither a string buffer nor a conversion here.  0 means "no slice asked for". */
uint32_t bhiSliceBytes(void)
{
	uint32_t value = 0;
	if (!PE_parse_boot_argn("dby-bhi-slice", &value, sizeof value)) return 0;
	return value;
}

/* dby-bhi-rewrite=<n>, an EXPERIMENT rather than part of the contract: with n set, the offer is read out
 * of the modem volume a SECOND time through the arena's own mapping (the cached kernel VA
 * getBytesNoCopy() returns, not a write-combine alias - see stage6c) immediately before the handoff, and
 * the range is cleaned again.  Nothing else changes: same bytes, same address, same length, same
 * doorbell, so a boot that differs only by this argument answers one question - does handing the device a
 * freshly rewritten copy of the same bytes change its verdict?
 *
 * Where the question comes from: the same-chip port's W0 record.  int15 compared its stage 6 with a
 * passing stage 5 and found the only remaining difference in the SMMU's VMID; int16b changed that and
 * still got ef128100 (dby-w09-wifi-bt/_research/raw2/g_wifi-sources.md:121-123); int17a - the same
 * sequence plus "the boot loader rewritten through the cache and cleaned before BHI" - is the run that
 * reported "past the PBL", READY at 562 ms and then MISSION MODE (:131-133).  That port's diagnosis was
 * a write-combine path that does not reach DRAM reliably while the pages also have cacheable mappings.
 *
 * This board copies through a cacheable mapping already, so the expected answer here is "nothing changes"
 * - which is exactly what makes the boot worth spending: it falsifies "our image never reached DRAM the
 * way the passing sibling run's did" for this port, leaving the difference somewhere else.  If instead the
 * verdict moves, the copy path is the suspect and the first thing to compare is the row this prints
 * against the m6i row taken before it.
 *
 * Parsed with the integer branch of PE_parse_boot_argn for the reason bhiSliceBytes() records, and NOT
 * added to board.toml: the payload's own unixnu.toml carries it (notes/HANDOFF-2026-12-03-w0.md section 6). */
uint32_t bhiRewriteArg(void)
{
	uint32_t value = 0;
	if (!PE_parse_boot_argn("dby-bhi-rewrite", &value, sizeof value)) return 0;
	return value;
}

/* The result of comparing the image the CPU wrote against the same DRAM seen through the uncached alias
 * the endpoint reads.  Pages are the 4 KiB unit the report is asked for. */
struct ImageCheck {
	uint32_t pages;        /* pages the compared range covers */
	uint32_t good;         /* pages with no differing word */
	uint32_t bad;          /* pages with at least one differing word */
	uint32_t unmapped;     /* pages the alias could not map (page-by-page fallback only) */
	bool span;             /* the whole range mapped in one call */
	bool found;            /* a first difference was seen; the four fields below then mean something */
	uint32_t firstPage, firstOff, firstSeen, firstExpect;
	uint32_t head[4];      /* the first four words as the DEVICE would read them */
};

/* Compare, page by page, what the CPU believes it wrote with what a second uncached mapping of the same
 * physical memory answers.  Whole image, not the first page: the version this replaces checked the first
 * 4,096 of 4,352,144 bytes, and its "match" was quoted in the record as "the whole image is in DRAM".
 *
 * Two attempts, because one opaque map of a multi-megabyte range is exactly the kind of call that can fail
 * where a page-sized one does not: the whole range first, then one page at a time with the pages that did
 * not map counted separately - a page that could not be looked at is not a page that differs.  Nothing
 * here writes, and a failed map is a row, never a panic: this sits on the doorbell's path and an
 * unverified image is still worth handing over if the alternative is a probe that ends. */
void imageCheck(const uint32_t *cpu, uint64_t pa, uint32_t cmpBytes, ImageCheck &r)
{
	r.pages = (cmpBytes + 0xFFFu) >> 12;
	Window whole = {};
	if (mapWindow(whole, pa, cmpBytes)) {
		r.span = true;
		for (unsigned i = 0; i < 4 && (i + 1u) * 4u <= cmpBytes; i++) r.head[i] = rd(whole.va, i * 4u);
		for (uint32_t page = 0; page < r.pages; page++) {
			const uint32_t base = page << 12;
			const uint32_t end = (cmpBytes - base < 0x1000u) ? cmpBytes : base + 0x1000u;
			bool differ = false;
			for (uint32_t off = base; off < end; off += 4u) {
				const uint32_t seen = rd(whole.va, off);
				if (seen != cpu[off >> 2]) {
					differ = true;
					if (!r.found) {
						r.found = true;
						r.firstPage = page;
						r.firstOff = off;
						r.firstSeen = seen;
						r.firstExpect = cpu[off >> 2];
					}
					/* One difference per page is enough: the summary counts pages, and the
					 * worst case - every word differing - is what makes this a page report
					 * rather than a byte report on a 1,063-page image. */
					break;
				}
			}
			if (differ) r.bad++; else r.good++;
		}
		unmapWindow(whole);
		return;
	}
	for (uint32_t page = 0; page < r.pages; page++) {
		const uint32_t base = page << 12;
		const uint32_t end = (cmpBytes - base < 0x1000u) ? cmpBytes : base + 0x1000u;
		Window one = {};
		if (!mapWindow(one, pa + base, end - base)) {
			r.unmapped++;
			continue;
		}
		if (page == 0u) {
			for (unsigned i = 0; i < 4 && (i + 1u) * 4u <= end; i++) r.head[i] = rd(one.va, i * 4u);
		}
		bool differ = false;
		for (uint32_t off = base; off < end; off += 4u) {
			const uint32_t seen = rd(one.va, off - base);
			if (seen != cpu[off >> 2]) {
				differ = true;
				if (!r.found) {
					r.found = true;
					r.firstPage = page;
					r.firstOff = off;
					r.firstSeen = seen;
					r.firstExpect = cpu[off >> 2];
				}
				break;
			}
		}
		unmapWindow(one);
		if (differ) r.bad++; else r.good++;
	}
}

/* [bhi-diag] D3: the boot image as the CPU holds it against the same DRAM read through the uncached
 * alias the endpoint reads - imageCheck()'s kIOMapInhibitCache window, reused read-only.  MHI's boot.c
 * calls this once before the BHI doorbell and once after it; the board's pre-doorbell civac sits between
 * the two calls, so the pair answers two questions the failure row cannot: is the 512 KiB in DRAM at the
 * moment of the doorbell, and did the clean make the endpoint's view agree with the CPU's copy.
 *
 * Read-only: no store, no cache maintenance, no device address, no allocation the endpoint can see.  A
 * range the alias will not map is a printed row (nomap=1), never a panic and never a changed return code
 * - the caller's ret is untouched. */
extern "C" int dby_bhi_diag_cmp(const void *cpu, unsigned long long pa, unsigned int bytes, const char *tag)
{
	const char *t = tag ? tag : "?";
	if (!cpu || !bytes) {
		kprintf("[bhi-diag] d3 %s nomap=1 cpu=%p bytes=%u\n", t, cpu, bytes);
		return -1;
	}
	const volatile uint32_t *c = static_cast<const volatile uint32_t *>(cpu);
	const uint32_t words = bytes >> 2;
	uint32_t badWords = 0, firstOff = 0, firstSeen = 0, firstExpect = 0, unmapped = 0;
	uint32_t head[4] = {0, 0, 0, 0};
	bool found = false, span = false;
	Window whole = {};
	if (mapWindow(whole, pa, bytes)) {
		span = true;
		for (unsigned i = 0; i < 4u && i < words; i++) head[i] = rd(whole.va, i * 4u);
		for (uint32_t i = 0; i < words; i++) {
			const uint32_t seen = rd(whole.va, i * 4u);
			if (seen != c[i]) {
				badWords++;
				if (!found) { found = true; firstOff = i * 4u; firstSeen = seen; firstExpect = c[i]; }
			}
		}
		unmapWindow(whole);
	} else {
		const uint32_t pages = (bytes + 0xFFFu) >> 12;
		for (uint32_t page = 0; page < pages; page++) {
			const uint32_t base = page << 12;
			const uint32_t len = (bytes - base < 0x1000u) ? bytes - base : 0x1000u;
			Window one = {};
			if (!mapWindow(one, pa + base, len)) { unmapped++; continue; }
			if (page == 0u)
				for (unsigned i = 0; i < 4u && i < words; i++) head[i] = rd(one.va, i * 4u);
			for (uint32_t off = 0; off + 4u <= len; off += 4u) {
				const uint32_t seen = rd(one.va, off);
				if (seen != c[(base + off) >> 2]) {
					badWords++;
					if (!found) {
						found = true; firstOff = base + off;
						firstSeen = seen; firstExpect = c[(base + off) >> 2];
					}
				}
			}
			unmapWindow(one);
		}
	}
	kprintf("[bhi-diag] d3 %s pa=%llx bytes=%u words=%u span=%u nomap=%u bad_words=%u bad_bytes=%u first_off=%x seen=%08x expect=%08x head=%08x %08x %08x %08x\n",
		t, pa, bytes, words, span ? 1u : 0u, unmapped, badWords, badWords * 4u,
		found ? firstOff : 0u, found ? firstSeen : 0u, found ? firstExpect : 0u,
		head[0], head[1], head[2], head[3]);
	return static_cast<int>(badWords);
}

/* M6v: the comparison the record needs, and the one imageCheck() cannot make.
 *
 * imageCheck() reads the image twice - through the cached kernel VA it was written through, and through
 * the uncached alias the endpoint reads.  stage6c cleans AND invalidates that VA (dc civac, above) a few
 * lines before the comparison, so the cached side is refilled from DRAM and both sides are then the same
 * source: its "differ=0" says DRAM agrees with DRAM, not that the bytes the endpoint will read are the
 * bytes the firmware file holds.  That distinction is the whole W0 question, so this reads the range back
 * out of the modem volume through partitionRead(), following the volume's own cluster chain exactly as
 * the copy above did, and compares those bytes with the uncached alias: expect is the file, seen is what
 * the device would read.
 *
 * One page per partitionRead, because a page is the unit the report is read in and 4 KiB is one UFS block
 * (partitionRead splits on 4096-byte boundaries itself, so a page is one device read).  The allocation
 * table is walked one entry per cluster, as the copy walks it, and every read is counted: reads is pages
 * plus clusters minus one, so the row can be read as a cost as well as a verdict.  A range the volume
 * cannot be read back for gets its own row and is never a match.
 *
 * No argument gates this: it repairs a metric rather than adding an experiment, and the image bytes, the
 * cache state and the return codes of stage6c are untouched - every access here is a read of the volume
 * and a read of the alias. */
struct UfsCheck {
	uint32_t pages;      /* pages the reread was asked for */
	uint32_t same;       /* pages where the file and the alias agreed */
	uint32_t differ;     /* pages with at least one differing word */
	uint32_t reads;      /* partitionRead calls this check made */
	uint32_t firstBad;   /* page of the first difference, 0xFFFFFFFF when there is none */
	uint32_t firstOff, firstExpect, firstSeen;
};

void ufsVerify(const char *tag, struct PartitionReader &part, const struct Fat16Geom &g,
    uint32_t firstCluster, uint64_t arenaPa, uint32_t cmpBytes)
{
	char line[192];
	struct UfsCheck r = {};
	r.pages = (cmpBytes + 0xFFFu) >> 12;
	r.firstBad = 0xFFFFFFFFu;
	struct Window alias = {};
	if (!mapWindow(alias, arenaPa, cmpBytes)) {
		snprintf(line, sizeof(line), "[dby-pcie] m6v %simgchk the arena's uncached alias did not map", tag);
		row(line);
		return;
	}
	/* One page: the unit above, and one UFS block.  Static because this sits under stage6c's own frames
	 * and is called at most twice per pass. */
	static uint8_t file[4096];
	const uint32_t clusterBytes = g.bps * g.spc;
	uint32_t at = firstCluster, within = 0, hops = 0;
	bool complete = true;
	uint32_t failedPage = 0;
	for (uint32_t page = 0; page < r.pages && complete; page++) {
		const uint32_t base = page << 12;
		const uint32_t want = (cmpBytes - base < 0x1000u) ? cmpBytes - base : 0x1000u;
		uint32_t got = 0;
		bool differ = false;
		while (got < want) {
			if (at < 2u || at >= 0xFFF8u || hops > 4096u) {complete = false; break;}
			if (within == clusterBytes) {
				/* The chain decides where the next byte lives, not the LBA order. */
				uint8_t entry[2];
				if (partitionRead(&part, g.fatOffset + static_cast<uint64_t>(at) * 2u, entry,
				    sizeof(entry)) != 0) {complete = false; break;}
				r.reads++;
				const uint32_t next = static_cast<uint32_t>(entry[0]) |
				    (static_cast<uint32_t>(entry[1]) << 8);
				if (next == at) {complete = false; break;}
				at = next;
				within = 0;
				hops++;
				continue;
			}
			const uint64_t off = g.dataOffset + static_cast<uint64_t>(at - 2u) *
			    static_cast<uint64_t>(clusterBytes) + within;
			uint32_t piece = want - got;
			if (piece > clusterBytes - within) piece = clusterBytes - within;
			if (partitionRead(&part, off, file, piece) != 0) {complete = false; break;}
			r.reads++;
			if (!differ) {
				/* One differing word settles the page, which is the unit the row counts - but the read
				 * itself cannot be skipped: the chain has to keep advancing for the pages after it. */
				for (uint32_t i = 0; i < piece; i += 4u) {
					const uint32_t expect = static_cast<uint32_t>(file[i]) |
					    (static_cast<uint32_t>(file[i + 1u]) << 8) |
					    (static_cast<uint32_t>(file[i + 2u]) << 16) |
					    (static_cast<uint32_t>(file[i + 3u]) << 24);
					const uint32_t seen = rd(alias.va, base + got + i);
					if (expect != seen) {
						differ = true;
						if (r.firstBad == 0xFFFFFFFFu) {
							r.firstBad = page;
							r.firstOff = base + got + i;
							r.firstExpect = expect;
							r.firstSeen = seen;
						}
						break;
					}
				}
			}
			got += piece;
			within += piece;
		}
		if (!complete) {failedPage = page; break;}
		if (differ) r.differ++; else r.same++;
	}
	unmapWindow(alias);
	if (!complete) {
		/* Not a pass and not a verdict: the range was not read back, so nothing is claimed about it.  The
		 * caller keeps its return codes - an unverified image is still handed over (see imageCheck()). */
		snprintf(line, sizeof(line), "[dby-pcie] m6v %sreread failed at page=%u", tag, failedPage);
		row(line);
		snprintf(line, sizeof(line),
		    "[dby-pcie] m6v %simgchk aborted pages=%u of %u same=%u differ=%u reads=%u",
		    tag, r.same + r.differ, r.pages, r.same, r.differ, r.reads);
		row(line);
		return;
	}
	snprintf(line, sizeof(line),
	    "[dby-pcie] m6v %simgchk pages=%u same=%u differ=%u firstbad=%u off=0x%08x expect=%08x seen=%08x reads=%u",
	    tag, r.pages, r.same, r.differ, r.firstBad, r.firstOff, r.firstExpect, r.firstSeen, r.reads);
	row(line);
}

int stage6c(uint64_t *arenaPa, uint32_t *imageBytes, uint32_t *eeAfter)
{
	*arenaPa = 0; *imageBytes = 0; *eeAfter = 0;
	/* 192 rather than the usual 120: the m6i row below names four words, the compared length, the page
	 * counts and the verdict, which is 117 characters with a 8192-page image and leaves no margin at 120
	 * for a longer one.  The other rows in this function are unchanged and shorter than both. */
	char line[192];
	/* Entry marker: the stage-10 boot printed no m6c row at all while the rows on either side of the
	 * dispatch did print, so this separates "never called" from "called and returned without a row". */
	row("[dby-pcie] m6c enter");

	if (!gDmaArena || !gDmaArenaPa || !native_ufs_part_read) {
		row("[dby-pcie] m6c no arena or no ufs hooks");
		return 12;
	}

	/* The same GPT lookup M7d does: modem is entry 3 on LUN 4. */
	static uint8_t table[12288];
	if (native_ufs_part_read(4, 1, 3, table) != 1 || memcmp(table, "EFI PART", 8) != 0) {
		row("[dby-pcie] m6c no gpt on lun 4");
		return 12;
	}
	const uint32_t entriesLba = static_cast<uint32_t>(table[72]) |
	    (static_cast<uint32_t>(table[73]) << 8) | (static_cast<uint32_t>(table[74]) << 16) |
	    (static_cast<uint32_t>(table[75]) << 24);
	const uint32_t entrySize = static_cast<uint32_t>(table[84]) | (static_cast<uint32_t>(table[85]) << 8);
	const uint64_t arrayByte = (static_cast<uint64_t>(entriesLba) - 1u) * 4096u;
	if (entrySize < 128 || arrayByte >= sizeof(table)) {
		row("[dby-pcie] m6c gpt geometry unusable");
		return 12;
	}
	const uint8_t *e = table + arrayByte + 3u * entrySize;
	uint64_t firstLba = 0, lastLba = 0;
	memcpy(&firstLba, e + 32, 8);
	memcpy(&lastLba, e + 40, 8);
	if (!firstLba || lastLba < firstLba) {
		row("[dby-pcie] m6c modem entry has no extent");
		return 12;
	}

	struct PartitionReader part = {};
	part.lun = 4;
	part.first = firstLba;
	part.blocks = lastLba - firstLba + 1;

	uint8_t boot[512];
	if (partitionRead(&part, 0, boot, sizeof(boot)) != 0) {
		row("[dby-pcie] m6c boot sector unreadable");
		return 12;
	}
	struct Fat16Geom g = {};
	g.bps = static_cast<uint32_t>(boot[11]) | (static_cast<uint32_t>(boot[12]) << 8);
	g.spc = boot[13];
	g.reserved = static_cast<uint32_t>(boot[14]) | (static_cast<uint32_t>(boot[15]) << 8);
	g.fats = boot[16];
	g.rootEntries = static_cast<uint32_t>(boot[17]) | (static_cast<uint32_t>(boot[18]) << 8);
	g.fatSectors = static_cast<uint32_t>(boot[22]) | (static_cast<uint32_t>(boot[23]) << 8);
	if (g.bps < 512 || g.bps > 4096 || (g.bps & (g.bps - 1u)) || !g.spc || g.spc > 128 ||
	    (g.spc & (g.spc - 1u)) || !g.reserved || !g.fats || g.fats > 2 || !g.rootEntries ||
	    g.rootEntries > 512 || !g.fatSectors) {
		row("[dby-pcie] m6c modem volume geometry unusable");
		return 12;
	}
	g.rootOffset = static_cast<uint64_t>(g.reserved + g.fats * g.fatSectors) * g.bps;
	g.fatOffset = static_cast<uint64_t>(g.reserved) * g.bps;
	g.dataOffset = g.rootOffset + static_cast<uint64_t>(g.rootEntries) * 32u;

	/* amss20.bin first, because the whole point of this stage is the complete image: the BHI slice is its
	 * head and BHIe takes the rest, so the file has to be long enough for both stages to have something
	 * to do.  The order below is a preference, not a claim: the first name that resolves in the volume
	 * wins, and m3.bin and amss.bin stay behind it as fallbacks - both are shorter than one sbl_size, so
	 * for them the second stage correctly has nothing to hand over.
	 */
	static const char *const kPaths[] = {
	    "image/qca6390/amss20.bin", "image/qca6390/m3.bin", "image/qca6390/amss.bin",
	    "image/amss20.bin", "image/m3.bin",
	};
	uint32_t cluster = 0, bytes = 0;
	const char *chosen = nullptr;
	for (unsigned i = 0; i < sizeof(kPaths) / sizeof(kPaths[0]); i++) {
		if (fat16Lookup(&part, &g, kPaths[i], &cluster, &bytes) && cluster >= 2 && bytes > 0 &&
		    bytes <= gDmaArenaBytes) {
			chosen = kPaths[i];
			break;
		}
	}
	if (!chosen) {
		row("[dby-pcie] m6c image not found in modem/image/qca6390");
		return 12;
	}

	uint8_t *dst = static_cast<uint8_t *>(gDmaArena->getBytesNoCopy());
	if (!dst) return 12;
	/* A1: a second copy of the image as the CPU wrote it, taken chunk by chunk as the file is read, so that
	 * after the doorbell it can be compared with the first copy seen through the arena's uncached alias.
	 * That is the one question imageCheck() before the doorbell cannot ask: whether the endpoint wrote into
	 * the image it was given.  It costs one memcpy of the bytes just read - the reviewed estimate is about
	 * 0.3 ms for this unit's 4.3 MB image, against the ~182 ms the pre-doorbell device-view check of the
	 * whole image already spends (m6i; the same check over just the offer is ~21.7 ms) - and it is taken
	 * before bhiHandoff() is called, i.e. before M6k powers the endpoint, so it
	 * does not sit in the "device ready -> ring" window that the 60 ms power-up experiment changes.
	 *
	 * 16 MiB into the same arena instead of a new allocation: bhieLayout() puts the BHIe copy at
	 * (bytes + 63) & ~63 and the vector table above it, roughly 8.2 MB for this image, and the inbound
	 * window the endpoint is granted is that layout's own endOff - so the device cannot reach 16 MiB.  The
	 * last page belongs to the MSI scratch block.  The bound is compared against the length the allocation
	 * really has and against that runtime page count, not against constants the compiler can fold, for the
	 * reason m6t records at :2910-2917.  bytes rather than the offer: the offer is not computed until after
	 * this copy, and it is never larger than bytes, so a bound that holds for bytes holds for the offer. */
	constexpr uint32_t kShadowOff = 16u << 20;
	const uint32_t shadowNeed = (bytes + 63u) & ~63u;
	uint8_t *const shadow =
	    (kShadowOff + shadowNeed <= gDmaArenaBytes - kMsiScratchPageBytes) ? dst + kShadowOff : nullptr;
	unsigned copied = 0, hops = 0;
	uint32_t at = cluster;
	while (at >= 2 && at < 0xFFF8u && copied < bytes && hops < 4096) {
		const uint64_t off = g.dataOffset + static_cast<uint64_t>(at - 2u) *
		    static_cast<uint64_t>(g.bps * g.spc);
		const unsigned chunk = (bytes - copied < g.bps * g.spc) ? bytes - copied : g.bps * g.spc;
		if (partitionRead(&part, off, dst + copied, chunk) != 0) break;
		if (shadow) memcpy(shadow + copied, dst + copied, chunk);
		copied += chunk;
		uint8_t fatEntry[2];
		if (partitionRead(&part, g.fatOffset + static_cast<uint64_t>(at) * 2u, fatEntry, sizeof(fatEntry)) != 0) break;
		const uint32_t next = static_cast<uint32_t>(fatEntry[0]) | (static_cast<uint32_t>(fatEntry[1]) << 8);
		if (next == at) break;
		at = next;
		hops++;
	}
	snprintf(line, sizeof(line), "[dby-pcie] m6c %s bytes=%u copied=%u pa=%llx", chosen, bytes, copied,
	    gDmaArenaPa);
	row(line);
	if (copied != bytes) {
		row("[dby-pcie] m6c short read, image not handed to bhi");
		return 12;
	}

	/* Clean AND invalidate, not just clean.  The sibling port's record is explicit that the boot loader's
	 * page 1 differed in DRAM from the CPU's write-combine alias, and that rewriting through the cached
	 * mapping plus a clean-invalidate (dc civac) by VA was what made the handover work (T970WifiStack.cpp:
	 * preBhiImage()).  A write-combined line that is only cleaned can leave the device reading what is
	 * still in the cache, which is indistinguishable from a device that ignores its doorbell. */
	for (uint64_t c = reinterpret_cast<uint64_t>(dst) & ~63ull;
	     c < reinterpret_cast<uint64_t>(dst) + bytes; c += 64ull) {
		__asm__ volatile("dc civac, %0" :: "r"(c) : "memory");
	}
	__asm__ volatile("dsb sy" ::: "memory");

	/* The SOC-reset experiment is no longer run here: it belongs to the power-on sequence in stage6k, which
	 * runs during the handoff in the order the working same-chip port uses - and its earlier failure was a
	 * consequence of the subsystem being unpowered.  The rails and clocks are no longer part of that
	 * sequence: they are voted at the probe's entry, before the chip is enabled (wifiPowerVote). */
	/* What the device will actually read, checked the way the working same-chip port checks it: through a
	 * second, uncached mapping of the same physical memory, compared with the bytes the CPU wrote.  The
	 * comparison now covers the whole image and names the first page that differs instead of summing the
	 * first one, because the earlier row's "match" was read in the record as "the image in DRAM is right"
	 * while it only ever covered 4,096 of 4,352,144 bytes - and a cache sequence that did not do what its
	 * comment claims would be invisible, looking exactly like what the rows show: the device reads
	 * something, spends a fixed time on it and rejects it with the same verdict for every image. */
	/* The offer is the contract's now, not a choice: the first transfer carries at most one sbl_size of
	 * the image and the rest belongs to BHIe (drivers/net/wireless/ath/ath11k/mhi.c:384-386,
	 * drivers/bus/mhi/host/boot.c:528 with the clamp at :547-551).  dby-bhi-slice=<n> overrides it for
	 * an experiment, and an n above 524288 is an over-quote by definition.  Nothing is rounded here:
	 * BHI_IMGSIZE is a byte count and mainline writes it unrounded (boot.c:279), so a 3-byte slice is
	 * offered as 3 bytes and the endpoint's own status field decides whether it likes that. */
	const uint32_t sliceArg = bhiSliceBytes();
	uint32_t offer = sliceArg ? sliceArg : kBhiSblBytes;
	if (offer > bytes) offer = bytes;
	snprintf(line, sizeof(line), "[dby-pcie] m6c offer %s %u of %u bytes slice=%u",
	    sliceArg ? "slice" : "sbl", offer, bytes, sliceArg);
	row(line);

	/* Device-view verification of the whole image.  verify= is the token the w0 row carries: ok (every
	 * page compared equal), bad (a page differs; the row below names the first), partial (the whole-span
	 * map failed and some pages could not be looked at), nomap (no page could be mapped) or n/a. */
	const char *verify = "n/a";
	if (bytes >= 4u) {
		const uint32_t cmpBytes = bytes & ~3u;
		ImageCheck check = {};
		imageCheck(reinterpret_cast<const uint32_t *>(dst), gDmaArenaPa, cmpBytes, check);
		if (!check.span && check.unmapped == check.pages) {
			row("[dby-pcie] m6i the arena's uncached alias did not map, image not verified");
			verify = "nomap";
		} else {
			snprintf(line, sizeof(line),
			    "[dby-pcie] m6i dram %08x %08x %08x %08x cmp=%u pages=%u match=%u differ=%u unmapped=%u %s",
			    check.head[0], check.head[1], check.head[2], check.head[3], cmpBytes, check.pages,
			    check.good, check.bad, check.unmapped, check.bad ? "DIFFER" : "match");
			row(line);
			if (!check.span && check.unmapped) {
				snprintf(line, sizeof(line),
				    "[dby-pcie] m6i full-span map failed, compared page by page: %u of %u pages not mapped",
				    check.unmapped, check.pages);
				row(line);
			}
			/* partial, not ok: a page that could not be looked at is not a page that matched. */
			verify = check.bad ? "bad" : (check.unmapped ? "partial" : "ok");
			if (check.found) {
				/* The first difference and whether the device would have read it: a difference
				 * past the offered length is a host-side copy the endpoint never sees, one inside
				 * it is the whole W0 question answered in a single line. */
				snprintf(line, sizeof(line),
				    "[dby-pcie] m6i first bad page=%u off=0x%08x expect=%08x seen=%08x in_offer=%u",
				    check.firstPage, check.firstOff, check.firstExpect, check.firstSeen,
				    check.firstOff < offer ? 1u : 0u);
				row(line);
			}
		}
	}

	/* M6u: dby-bhi-rewrite.  The image is read out of the modem volume a second time and written through
	 * the SAME kernel VA the first copy used - the mapping getBytesNoCopy() hands out, which is the
	 * cacheable one (stage6c's copy above and this one are therefore the same access path; that is the
	 * point of the experiment, see bhiRewriteArg()).  Only the offered length is rewritten: the contract's
	 * first transfer is offer bytes and the rest belongs to BHIe, so rewriting the whole image would add a
	 * second variable to a boot that is supposed to have one.  With the argument absent nothing here runs -
	 * no partition read, no cache maintenance, no row. */
	if (bhiRewriteArg()) {
		const uint32_t cmpRewrite = bytes & ~3u;
		unsigned rwCopied = 0, rwHops = 0, rwReads = 0;
		uint32_t rwAt = cluster;
		while (rwAt >= 2 && rwAt < 0xFFF8u && rwCopied < offer && rwHops < 4096) {
			const uint64_t off = g.dataOffset + static_cast<uint64_t>(rwAt - 2u) *
			    static_cast<uint64_t>(g.bps * g.spc);
			const unsigned chunk = (offer - rwCopied < g.bps * g.spc) ? offer - rwCopied : g.bps * g.spc;
			if (partitionRead(&part, off, dst + rwCopied, chunk) != 0) break;
			rwCopied += chunk;
			rwReads++;
			uint8_t rwFatEntry[2];
			if (partitionRead(&part, g.fatOffset + static_cast<uint64_t>(rwAt) * 2u, rwFatEntry,
			    sizeof(rwFatEntry)) != 0) break;
			rwReads++;
			const uint32_t next = static_cast<uint32_t>(rwFatEntry[0]) |
			    (static_cast<uint32_t>(rwFatEntry[1]) << 8);
			if (next == rwAt) break;
			rwAt = next;
			rwHops++;
		}
		/* The same clean-and-invalidate the first copy got, over the part that was rewritten. */
		for (uint64_t c = reinterpret_cast<uint64_t>(dst) & ~63ull;
		     c < reinterpret_cast<uint64_t>(dst) + rwCopied; c += 64ull) {
			__asm__ volatile("dc civac, %0" :: "r"(c) : "memory");
		}
		__asm__ volatile("dsb sy" ::: "memory");
		snprintf(line, sizeof(line),
		    "[dby-pcie] m6u rewrite cached %u of %u bytes reads=%u hops=%u cleaned=%u %s",
		    rwCopied, offer, rwReads, rwHops, rwCopied, rwCopied == offer ? "complete" : "SHORT");
		row(line);
		/* The same device-view check the pre-rewrite row reports, over the same comparison length, so the
		 * two rows are read by subtracting them: an unchanged verdict means the rewrite put nothing new in
		 * DRAM, a moved page means the first copy was the one that did not land. */
		if (cmpRewrite >= 4u) {
			ImageCheck after = {};
			imageCheck(reinterpret_cast<const uint32_t *>(dst), gDmaArenaPa, cmpRewrite, after);
			snprintf(line, sizeof(line),
			    "[dby-pcie] m6i post-rewrite dram %08x %08x %08x %08x cmp=%u pages=%u match=%u differ=%u unmapped=%u %s",
			    after.head[0], after.head[1], after.head[2], after.head[3], cmpRewrite, after.pages,
			    after.good, after.bad, after.unmapped, after.bad ? "DIFFER" : "match");
			row(line);
			if (after.found) {
				snprintf(line, sizeof(line),
				    "[dby-pcie] m6i post-rewrite first bad page=%u off=0x%08x expect=%08x seen=%08x in_offer=%u",
				    after.firstPage, after.firstOff, after.firstExpect, after.firstSeen,
				    after.firstOff < offer ? 1u : 0u);
				row(line);
			}
		}
	}

	/* Everything the endpoint must be able to read once both doorbells have rung.  The BHI side is
	 * offer bytes; when the file is longer, BHIe also reads the copied remainder and the vector table,
	 * and the inbound window has to cover all of it - a window sized to the first transfer alone would
	 * leave those outside it, and the resulting fault on the device side looks exactly like a doorbell
	 * that was ignored. */
	BhieLayout layout = {};
	const bool wantBhie = bytes > offer;
	const bool layoutOk = wantBhie && bhieLayout(bytes, offer, layout);
	if (wantBhie && !layoutOk) {
		row("[dby-pcie] m6c the remainder does not fit the arena, only the bhi slice is offered");
	}
	const uint32_t windowBytes = layoutOk ? layout.endOff : offer;

	unsigned waited = 0;
	uint32_t ee = kMhiEePbl;
	const int rc = bhiHandoff(gDmaArenaPa, offer, windowBytes, &ee, &waited);
	/* A1: the image the doorbell was rung for, compared with itself as the device sees it.  The CPU side is
	 * the shadow taken above, before the doorbell and before the m6u rewrite; the device side is the arena
	 * base through the uncached alias imageCheck() uses.  Equal means the endpoint read its image and did
	 * not write into it - the assumption the M6v comment below states out loud - and a difference names the
	 * first page where it did.
	 *
	 * It runs after bhiHandoff() returns, so its ~25 ms lands where nothing is being timed.  Spent before
	 * the ring it would sit in the window between "the endpoint is ready" and "we ring", which is the very
	 * window a diagnostic must not push; that is the same rule the M6v block below is placed by.  One row,
	 * whatever the verdict: DIFFER carries the first differing page and both sides, match carries the counts.
	 * The shadow is skipped, with a row saying so, if it did not fit the arena above or if the inbound window
	 * the endpoint was granted reaches it - a diagnostic that guessed about either would be worse than none. */
	{
		const uint32_t cmpShadow = offer & ~3u;
		if (!shadow || windowBytes > kShadowOff || cmpShadow < 4u) {
			snprintf(line, sizeof(line),
			    "[dby-pcie] m6sh shadow skipped need=%u arena=%u window=%u cmp=%u shadow=%u",
			    shadowNeed, gDmaArenaBytes, windowBytes, cmpShadow, shadow ? 1u : 0u);
			row(line);
		} else {
			ImageCheck sh = {};
			imageCheck(reinterpret_cast<const uint32_t *>(shadow), gDmaArenaPa, cmpShadow, sh);
			if (sh.found) {
				snprintf(line, sizeof(line),
				    "[dby-pcie] m6sh shadow cmp=%u pages=%u match=%u differ=%u unmapped=%u DIFFER "
				    "first page=%u off=0x%08x expect=%08x seen=%08x",
				    cmpShadow, sh.pages, sh.good, sh.bad, sh.unmapped, sh.firstPage, sh.firstOff,
				    sh.firstExpect, sh.firstSeen);
			} else {
				snprintf(line, sizeof(line),
				    "[dby-pcie] m6sh shadow cmp=%u pages=%u match=%u differ=%u unmapped=%u match",
				    cmpShadow, sh.pages, sh.good, sh.bad, sh.unmapped);
			}
			row(line);
		}
	}
	/* M6v, after the doorbell instead of before it: the check itself does not change, only where it
	 * happens.  ufsVerify() reads the image back out of the modem volume and compares it with the same
	 * image seen through the arena's uncached alias - the comparison imageCheck() cannot make, because
	 * stage6c cleans AND invalidates the VA that check reads through (dc civac, above), which leaves its
	 * two sides reading DRAM.  Nothing in this file writes the arena between the copy above and this
	 * point: the m6u rewrite does, and it is gated on its own argument and runs before the handoff;
	 * bhiHandoff() is handed the arena's physical address and never its VA, and touches only BHI
	 * registers, the iATU and the endpoint's own state.  bhieHandoff(), which does write through dst,
	 * runs below this block and writes at layout.segOff = (bytes + 63) & ~63 and above - beyond the
	 * compared range.  So the bytes are the same bytes before and after the doorbell, while the
	 * doorbell's own timing stays exactly what the previous build had: the read costs the volume a full
	 * image pass, and spent before the ring it would land in the window between "the endpoint is ready"
	 * and "we ring", which is the very window the 60 ms power-up delay changes - a diagnostic must not
	 * push the experiment it is measuring.
	 *
	 * The one assumption this placement makes is stated rather than hidden: the endpoint reads the image
	 * and does not write into it.  If it ever did, this row is where that shows - expect is the file,
	 * seen is DRAM - which is why the row names both sides instead of printing a verdict alone.
	 *
	 * The compared length is the one the m6i row used, bytes & ~3u; the post-rewrite block compared the
	 * same expression, so the three rows stay subtractable.  A boot that ends early inside bhiHandoff()
	 * still reaches this block, because its refusals return to the caller; the only stage6c exits that
	 * skip it are the ones before the copy, and those skip the m6i rows too.
	 *
	 * Order is fixed: the image as copied, then the image as rewritten, so a reader diffs the two. */
	if (bytes >= 4u) {
		const uint32_t cmpM6v = bytes & ~3u;
		ufsVerify("", part, g, cluster, gDmaArenaPa, cmpM6v);
		if (bhiRewriteArg()) {
			/* The same argument, read a second time: the block that used it above has closed its scope,
			 * and parsing an integer boot argument again has no side effect on anything. */
			ufsVerify("post-rewrite ", part, g, cluster, gDmaArenaPa, cmpM6v);
		}
	}
	/* The second stage only runs on a completed first one, and only when there is something left: for a
	 * file that fits one transfer the vector table would describe nothing, and for a failed transfer the
	 * endpoint is in no state to read a table. */
	int bhieRc = 0;
	if (rc == 0) {
		if (layoutOk) {
			bhieRc = bhieHandoff(dst, gDmaArenaPa, bytes, offer);
		} else {
			gBhiOutcome.bhie = wantBhie ? "layout" : "none";
		}
	}
	*arenaPa = gDmaArenaPa;
	*imageBytes = bytes;
	*eeAfter = gBhiOutcome.measured ? gBhiOutcome.ee : ee;
	/* The one row the W0 evidence table is read from, so two boots are compared by pasting two lines.
	 * Names that could be read two ways are pinned here.  status is BHI_STATUS's transfer field
	 * ((status >> 30) & 3 - the value the poll waits on: 0 reset, 2 success, 3 error).  status_raw is the
	 * WHOLE BHI_STATUS word, so an all-ones answer - a block that stopped answering, which would read as
	 * a transfer error in the field alone - stays visible on the same line; it is called status_raw and
	 * not errcode because upstream's BHI_ERRCODE is the register at 0x30, which is what err= carries
	 * here, and one name for two registers is how a log gets misread.  dbg1..3 are BHI_ERRDBG1..3.
	 * ee_before is BHI_EXECENV before the download - the value the PBL/EDL gate reads, so 0 or 6 on
	 * every handoff this row reports as measured - ee_after is the last environment read (the BHIe
	 * stage's, when it ran), and bhie= is what that stage did: none, ok, err, timeout, layout, mission,
	 * nomap, ee, or n/a when no BHI transfer happened.  256 bytes because this line is about 185
	 * characters with a real answer, and the usual 120-byte row buffer would have cut dbg3, bhie and
	 * verify off the console without a word. */
	char summary[256];
	if (gBhiOutcome.measured) {
		snprintf(summary, sizeof(summary),
		    "[dby-pcie] w0 offer=%u slice=%u ee_before=%u ee_after=%u waited_us=%llu status=%u status_raw=%08x err=%08x dbg1=%08x dbg2=%08x dbg3=%08x bhie=%s verify=%s",
		    offer, sliceArg, gBhiOutcome.eeBefore, gBhiOutcome.ee,
		    static_cast<unsigned long long>(waited), gBhiOutcome.xfer,
		    gBhiOutcome.status, gBhiOutcome.err, gBhiOutcome.dbg1, gBhiOutcome.dbg2,
		    gBhiOutcome.dbg3, gBhiOutcome.bhie, verify);
	} else {
		/* Nothing was measured: the identifying fields and the reason, never zeros that a reader
		 * could take for a block answering a clean reset. */
		snprintf(summary, sizeof(summary),
		    "[dby-pcie] w0 offer=%u slice=%u ee_before=%u verify=%s bhi=refused",
		    offer, sliceArg, gBhiOutcome.eeBefore, verify);
	}
	row(summary);
	return rc != 0 ? rc : bhieRc;
}


/* ---- F2-b: what the board half of the Wi-Fi stack needs from this translation unit ------------
 *
 * The stage ladder above is statics; package/DbyWifiStack.cpp is a separate object, so the stack
 * gets a small explicit surface instead of a pile of extern declarations.  Every function below
 * only publishes state the ladder already built (arena, its SMMU stream, the BAR and CFG windows,
 * the MSI sink) plus the one piece of hardware work the stack cannot do from outside: reading a
 * firmware file out of the modem partition's FAT16 volume.  Nothing here runs unless the kernel
 * command line carries dby-wifi - dby_wifi_probe() returns on its first line without it.
 */

/* The firmware files are copied once per boot into the top of the arena and stay there: the
 * module's request_firmware keeps the pointer instead of copying (Ath12kWifi shim/src/lx_rt.c:538).
 * amss20.bin is 4,352,144 B and the board files add a few hundred KiB; the last page of the arena
 * is the MSI scratch (msiScratchPrepare) and is never handed out here. */
/* Kept in step with package/DbyWifiStack.cpp's kFwReserve: that file stops its heap at this
 * boundary, so the two constants must not drift. */
constexpr uint32_t kFwReserveBytes = 8u << 20;
constexpr uint32_t kFwSlots = 8;

struct FwSlot {
	char name[32];
	const uint8_t *data;
	size_t size;
	int tried;
};
FwSlot gFwSlot[kFwSlots];
uint32_t gFwNext;
IOLock *gFwLock;

IOMemoryMap *gBarMap;
volatile uint32_t *gBarVa;
IOMemoryMap *gCfgMap;
volatile uint32_t *gCfgVa;
IOLock *gCfgLock;
uint32_t gPcieCapOff = 0xFFFFFFFFu;

bool cfgWindowReady(void)
{
	if (gCfgVa) return true;
	Window w = {};
	if (!mapWindow(w, kConfWindow, kConfWindowSpan)) return false;
	gCfgMap = w.map;
	gCfgVa = w.va;
	return true;
}

/* nw_abi.h:31 puts the PCIe capability at offsets whose bit 31 is set, so it is located once per
 * boot the way pci_find_capability does: only if the status register advertises a capability list,
 * with the walk bounded at 32 entries. */
bool pcieCapFind(void)
{
	if (gPcieCapOff != 0xFFFFFFFFu) return true;
	if (!cfgWindowReady()) return false;
	Window w = {gCfgMap, gCfgVa};
	if ((cfgRead16(w, 0x06) & 0x10u) == 0) return false;
	uint32_t off = cfgRead8(w, 0x34) & 0xFCu;
	for (unsigned i = 0; i < 32 && off; i++) {
		const uint32_t id = cfgRead8(w, off);
		const uint32_t next = cfgRead8(w, off + 1);
		if (id == 0x10) {gPcieCapOff = off; return true;}
		off = next & 0xFCu;
	}
	return false;
}

/* Mounts the 4Kn FAT16 modem volume (LUN 4 GPT entry 3) using the same geometry parser as
 * stage6c: package/FatVolume.h refuses this volume because of its 4Kn cluster floor. */
bool modemMountFat16(struct PartitionReader &part, struct Fat16Geom &g)
{
	static uint8_t table[12288];
	if (native_ufs_part_read(4, 1, 3, table) != 1 || memcmp(table, "EFI PART", 8) != 0) return false;
	const uint32_t entriesLba = static_cast<uint32_t>(table[72]) |
	    (static_cast<uint32_t>(table[73]) << 8) | (static_cast<uint32_t>(table[74]) << 16) |
	    (static_cast<uint32_t>(table[75]) << 24);
	const uint32_t entrySize = static_cast<uint32_t>(table[84]) | (static_cast<uint32_t>(table[85]) << 8);
	const uint64_t arrayByte = (static_cast<uint64_t>(entriesLba) - 1u) * 4096u;
	if (entrySize < 128 || arrayByte >= sizeof(table)) return false;
	const uint8_t *e = table + arrayByte + 3u * entrySize;
	uint64_t firstLba = 0, lastLba = 0;
	memcpy(&firstLba, e + 32, 8);
	memcpy(&lastLba, e + 40, 8);
	if (!firstLba || lastLba < firstLba) return false;
	part.lun = 4;
	part.first = firstLba;
	part.blocks = lastLba - firstLba + 1;
	uint8_t boot[512];
	if (partitionRead(&part, 0, boot, sizeof(boot)) != 0) return false;
	g.bps = static_cast<uint32_t>(boot[11]) | (static_cast<uint32_t>(boot[12]) << 8);
	g.spc = boot[13];
	g.reserved = static_cast<uint32_t>(boot[14]) | (static_cast<uint32_t>(boot[15]) << 8);
	g.fats = boot[16];
	g.rootEntries = static_cast<uint32_t>(boot[17]) | (static_cast<uint32_t>(boot[18]) << 8);
	g.fatSectors = static_cast<uint32_t>(boot[22]) | (static_cast<uint32_t>(boot[23]) << 8);
	if (g.bps < 512 || g.bps > 4096 || (g.bps & (g.bps - 1u)) || !g.spc || g.spc > 128 ||
	    (g.spc & (g.spc - 1u)) || !g.reserved || !g.fats || g.fats > 2 || !g.rootEntries ||
	    g.rootEntries > 512 || !g.fatSectors) {
		return false;
	}
	g.rootOffset = static_cast<uint64_t>(g.reserved + g.fats * g.fatSectors) * g.bps;
	g.fatOffset = static_cast<uint64_t>(g.reserved) * g.bps;
	g.dataOffset = g.rootOffset + static_cast<uint64_t>(g.rootEntries) * 32u;
	return true;
}

/* Reads image/qca6390/<want> from the modem partition once per boot.  Returns 0 and a pointer that
 * stays valid, -1 when the file is not there (the caller may retry: the slot's tried flag is
 * cleared on failure). */
int fwLoad(const char *want, const uint8_t **data, size_t *size)
{
	FwSlot *slot = nullptr;
	for (unsigned i = 0; i < kFwSlots; i++) {
		if (gFwSlot[i].tried && !strcmp(gFwSlot[i].name, want)) {slot = &gFwSlot[i]; break;}
	}
	if (slot && slot->data) {*data = slot->data; *size = slot->size; return 0;}
	if (slot) return -1;
	for (unsigned i = 0; i < kFwSlots; i++) if (!gFwSlot[i].tried) {slot = &gFwSlot[i]; break;}
	if (!slot) return -1;
	snprintf(slot->name, sizeof(slot->name), "%s", want);
	slot->tried = 1;
	if (!native_ufs_part_read || !gDmaArena) {slot->tried = 0; return -1;}
	struct PartitionReader part = {};
	struct Fat16Geom g = {};
	if (!modemMountFat16(part, g)) {
		kprintf("[dby-wifi] fw %s: modem fat16 mount failed\n", want);
		slot->tried = 0;
		return -1;
	}
	char path[96];
	snprintf(path, sizeof(path), "image/qca6390/%s", want);
	uint32_t cluster = 0, bytes = 0;
	if (!fat16Lookup(&part, &g, path, &cluster, &bytes) || cluster < 2 || !bytes) {
		kprintf("[dby-wifi] fw %s: not found\n", want);
		slot->tried = 0;
		return -1;
	}
	const uint32_t need = (bytes + 0xFFFu) & ~0xFFFu;
	const uint32_t start = gFwNext ? gFwNext
	    : (gDmaArenaBytes > kFwReserveBytes + kMsiScratchPageBytes
	       ? gDmaArenaBytes - kFwReserveBytes : 0);
	if (!start || start + need > gDmaArenaBytes - kMsiScratchPageBytes) {
		kprintf("[dby-wifi] fw %s: no reserve (%u bytes)\n", want, bytes);
		slot->tried = 0;
		return -1;
	}
	uint8_t *arena = static_cast<uint8_t *>(gDmaArena->getBytesNoCopy());
	if (!arena) {slot->tried = 0; return -1;}
	uint8_t *const dst = arena + start;
	unsigned copied = 0, hops = 0;
	uint32_t at = cluster;
	while (at >= 2 && at < 0xFFF8u && copied < bytes && hops < 4096) {
		const uint64_t off = g.dataOffset + static_cast<uint64_t>(at - 2u) *
		    static_cast<uint64_t>(g.bps * g.spc);
		const unsigned chunk = (bytes - copied < g.bps * g.spc) ? bytes - copied : g.bps * g.spc;
		if (partitionRead(&part, off, dst + copied, chunk) != 0) break;
		copied += chunk;
		uint8_t fatEntry[2];
		if (partitionRead(&part, g.fatOffset + static_cast<uint64_t>(at) * 2u, fatEntry, sizeof(fatEntry)) != 0) break;
		const uint32_t next = static_cast<uint32_t>(fatEntry[0]) | (static_cast<uint32_t>(fatEntry[1]) << 8);
		if (next == at) break;
		at = next;
		hops++;
	}
	if (copied != bytes) {
		kprintf("[dby-wifi] fw %s: short read %u/%u\n", want, copied, bytes);
		slot->tried = 0;
		return -1;
	}
	gFwNext = start + need;
	slot->data = dst;
	slot->size = bytes;
	*data = slot->data;
	*size = slot->size;
	kprintf("[dby-wifi] fw %s: loaded %u bytes\n", want, bytes);
	return 0;
}

}  /* namespace */

/* ---- the low extent, asked from outside this file ------------------------------------------------
 *
 * Two questions with no side effects: no mapping, no register read, no allocation - safe under a
 * caller's lock, which is where the handoff lives.  Before this round the answer to both was "there is
 * no second extent", and that is still the answer on a boot whose stack allocated no low buffer. */
extern "C" int dby_s1_low_ready(void)
{
	return (kUseS1 && gS1Ready && gS1LowReady) ? 1 : 0;
}

/* The IOVA [pa, pa+size) is exposed at when that range lies inside the low window, 0 otherwise.  The
 * single-address form of the question nw_bhi_img_addr() answers, for a caller that holds a buffer's
 * physical base rather than a length to map. */
extern "C" uint64_t dby_s1_low_iova(uint64_t pa)
{
	if (!kUseS1 || !gS1Ready || !gS1LowReady || !gS1LowBytes) return 0;
	if (pa < gS1LowPa || pa - gS1LowPa >= gS1LowBytes) return 0;
	return gS1LowIova + (pa - gS1LowPa);
}

/* ---- [iova] what the endpoint is handed as the image address --------------------------------------
 *
 * The inbound window now has one owner and it is the probe: since round atuin-1207-1945,
 * dby_atu_inbound_check() writes an identity window over kS1Iova when (and only when) no enabled
 * inbound region covers it, so on a boot whose "cover=" row says 0 the endpoint's reads have a window
 * and on a boot that says 1 nothing was written.  Rounds 9 and 3 programmed the region from two
 * different call sites and neither state could be attributed (REVIEW.md F2/F3); one call site and one
 * gated write is what replaced that, and this section still writes nothing itself.
 *
 * The 0xa0000000 the working same-chip ports hand BHI comes from the SMMU now, not from the ATU: M5c
 * builds a real stage-1 mapping (dby_smmu_s1_map) for the endpoint's stream over the whole DMA arena,
 * so the address in BHI_IMGADDR is an IOVA while the buffer stays where the stack put it.  This section
 * is only the report: nw_bhi_img_addr() is the one place boot.c asks (prepare.sh substitutes the call),
 * and it answers the IOVA when M5c mapped the range and the physical address otherwise.  Nothing is
 * programmed here and no window is mapped: the mapping was built by the probe, before the stack owned
 * the handoff, because this function runs inside mhi_fw_load_bhi() with the pm_lock held. */
extern "C" int dby_bhi_iova_prepare(void)
{
	if (gAtuInboundRegion >= 0) {
		kprintf("[iova] inbound owner=probe r%d (identity over kS1Iova); the image report is the"
		    " stage-1 mapping when [s1] mapped\n", gAtuInboundRegion);
	} else {
		kprintf("[iova] inbound owner=unchanged (nothing written by this probe); the image report is"
		    " the stage-1 mapping when [s1] mapped\n");
	}
	return 0;
}

/* Runs inside mhi_fw_load_bhi() with the MHI pm_lock held.  Reads nothing and writes nothing: the
 * answer is that there is no window, and nw_bhi_img_addr() below hands the caller the physical address. */
extern "C" int dby_bhi_iova_setup(uint64_t pa, uint64_t size)
{
	if (gAtuInboundRegion >= 0) {
		kprintf("[atu] inbound owner=probe r%d (identity over kS1Iova), nothing written here"
		    " (pa=%llx size=%llx)\n", gAtuInboundRegion, pa, size);
	} else {
		kprintf("[atu] inbound owner=unchanged, nothing written here (pa=%llx size=%llx)\n", pa, size);
	}
	return -1;
}

/* The IOVA M5c mapped the buffer range to, or the physical address when M5c did not run or refused.
 * No mapping and no sleep: it runs with the MHI pm_lock held, the same place the board's pre-doorbell
 * civac runs.  The record kept here is also what dby_bhi_iova_image() hands back, so the stack's civac
 * and cache-inhibited rewrite keep acting on the real buffer rather than on the IOVA. */
extern "C" uint64_t nw_bhi_img_addr(uint64_t pa, uint64_t size)
{
	gS1ImageValid = false;
	gS1ImagePa = 0;
	gS1ImageBytes = 0;
	/* The low buffer's window first: its physical range is nowhere near the arena's, so the two
	 * tests are disjoint and the order is only about which row a reader sees.  A buffer inside the
	 * low window is answered in that window's IOVAs; the record still carries the real pa/size, so
	 * preBhiHook()'s civac keeps acting on the bytes the endpoint will read. */
	if (kUseS1 && gS1Ready && gS1LowReady && gS1LowBytes && size != 0 && size <= UINT64_MAX - pa &&
	    pa >= gS1LowPa && size <= gS1LowBytes && pa - gS1LowPa <= gS1LowBytes - size) {
		const uint64_t iova = gS1LowIova + (pa - gS1LowPa);
		gS1ImagePa = pa;
		gS1ImageBytes = size;
		gS1ImageValid = true;
		kprintf("[s1] img iova=%llx pa=%llx size=%llx (low window iova=%08llx pa=%llx size=%llx)\n",
		    iova, pa, size, gS1LowIova, gS1LowPa, gS1LowBytes);
		return iova;
	}
	if (kUseS1 && gS1Ready && gS1MappedBytes && size != 0 && size <= UINT64_MAX - pa &&
	    pa >= gS1MappedPa && size <= gS1MappedBytes &&
	    pa - gS1MappedPa <= gS1MappedBytes - size) {
		const uint64_t iova = kS1Iova + (pa - gS1MappedPa);
		gS1ImagePa = pa;
		gS1ImageBytes = size;
		gS1ImageValid = true;
		kprintf("[s1] img iova=%llx pa=%llx size=%llx (window iova=%08llx pa=%llx size=%x)\n", iova, pa,
		    size, kS1Iova, gS1MappedPa, static_cast<uint32_t>(gS1MappedBytes));
		/* kTestOutsideWindow: the record above already holds the real pa/size, so the stack's civac and
		 * cache-inhibited rewrite still act on the buffer; only the value handed to the endpoint moves,
		 * and it moves out of the window this mapping covers. */
		if (kTestOutsideWindow) {
			kprintf("[s1] TEST outside-window imgaddr=a2000000 mapped_window=a0000000+2000000\n");
			return kTestOutsideIova;
		}
		return iova;
	}
	kprintf("[s1] failed, fallback to physical imgaddr=%llx size=%llx\n", pa, size);
	return pa;
}

/* The same record, asked by preBhiHook() (package/DbyWifiStack.cpp): nonzero = the real buffer behind
 * the IOVA in BHI_IMGADDR, so the hook's civac and uncached rewrite act on the bytes the endpoint will
 * read.  0 = this call did not return an S1 IOVA; the register value is physical. */
extern "C" int dby_bhi_iova_image(uint64_t *pa, uint32_t *size)
{
	if (!gS1ImageValid) return 0;
	if (pa) *pa = gS1ImagePa;
	if (size) *size = static_cast<uint32_t>(gS1ImageBytes);
	return 1;
}

/* ---- F2-b accessors: extern "C" so package/DbyWifiStack.cpp can declare exactly these -------- */

extern "C" int dby_pcie_bar_map(void **va, uint64_t *len)
{
	if (!gBarVa) {
		Window w = {};
		if (!mapWindow(w, kMemWindow, kMemWindowSpan)) return -1;
		gBarMap = w.map;
		gBarVa = w.va;
	}
	/* The mapping is deliberately kept for the life of the boot (the module writes through it), so
	 * the descriptor is only held, never released; reading it here keeps that explicit. */
	(void)gBarMap;
	if (va) *va = reinterpret_cast<void *>(const_cast<uint32_t *>(gBarVa));
	if (len) *len = kMemWindowSpan;
	return 0;
}

extern "C" int dby_pcie_cfg_read(int off, int size, uint32_t *v)
{
	if (!cfgWindowReady() || !v) return -1;
	uint32_t at;
	if (off & static_cast<int>(0x80000000)) {
		if (!pcieCapFind()) return -1;
		at = gPcieCapOff + (static_cast<uint32_t>(off) & 0x7FFFFFFFu);
	} else {
		at = static_cast<uint32_t>(off);
	}
	if (at + static_cast<uint32_t>(size) > kConfWindowSpan) return -1;
	if (!gCfgLock) gCfgLock = IOLockAlloc();
	if (gCfgLock) IOLockLock(gCfgLock);
	Window w = {gCfgMap, gCfgVa};
	uint32_t value = 0;
	int rc = 0;
	switch (size) {
	case 4: value = cfgRead(w, at); break;
	case 2: value = cfgRead16(w, at); break;
	case 1: value = cfgRead8(w, at); break;
	default: rc = -1; break;
	}
	if (gCfgLock) IOLockUnlock(gCfgLock);
	if (rc == 0) *v = value;
	return rc;
}

extern "C" int dby_pcie_cfg_write(int off, int size, uint32_t value)
{
	if (!cfgWindowReady()) return -1;
	uint32_t at;
	if (off & static_cast<int>(0x80000000)) {
		if (!pcieCapFind()) return -1;
		at = gPcieCapOff + (static_cast<uint32_t>(off) & 0x7FFFFFFFu);
	} else {
		at = static_cast<uint32_t>(off);
	}
	if (at + static_cast<uint32_t>(size) > kConfWindowSpan) return -1;
	if (!gCfgLock) gCfgLock = IOLockAlloc();
	if (gCfgLock) IOLockLock(gCfgLock);
	Window w = {gCfgMap, gCfgVa};
	int rc = 0;
	switch (size) {
	case 4: cfgWrite(w, at, value); break;
	case 2: cfgWrite16(w, at, value); break;
	case 1: {
		/* The endpoint decodes four-byte units, so a byte write is a read-modify-write of the dword
		 * it lives in; the module can reach this through pci_write_config_byte. */
		const uint32_t shift = (at & 3u) * 8u;
		const uint32_t keep = rd(w.va, at & ~3u);
		cfgWrite(w, at & ~3u, (keep & ~(0xFFu << shift)) | ((value & 0xFFu) << shift));
		break;
	}
	default: rc = -1; break;
	}
	if (gCfgLock) IOLockUnlock(gCfgLock);
	return rc;
}

/* ---- [aspm] the endpoint's link power management, measured and cleared before the handoff ------
 *
 * Why: the BHI transfer dies about 721 ms after the doorbell with ERRCODE 0xef128100, and ath11k's
 * own answer to that class of failure is to turn L1 off before the image is offered: mainline
 * ath11k_pci_power_up() runs ath11k_pci_aspm_disable() (pci.c:823-826) - read LNKCTL, clear its
 * ASPM control field (bits 1:0: L0s 0x1, L1 0x2), remember the old value - and only then
 * ath11k_mhi_start().  This tree's compiled ath11k does the same (deps/linux/.../ath11k/pci.c:
 * 605-622, called at :826 through the shim's pcie_capability_clear_word -> nw_board->cfg_write ->
 * dby_pcie_cfg_write below), but no boot has ever read the field back, so "the endpoint had ASPM
 * off across the download" has been an assumption rather than a measurement.  This row is that
 * measurement, and on a boot where the endpoint still advertises L0s/L1 it is also the clear: the
 * one store here is exactly the one Linux makes, and it lands before the Wi-Fi stack's thread
 * exists, so the whole stack - not only the download - runs on a link with no L1.
 *
 * Device Control (capability + 0x08) is read for the record and NOT written.  Its bits 4:5 are not
 * L0s/L1 enables - the only ASPM switch this endpoint has is LNKCTL's field above - bit 4 is
 * Relaxed Ordering Enable and bit 5 is Max_Payload_Size[0], so clearing them would change the TLP
 * rules the rest of this boot depends on.  The word is printed because the m3 row's devctl= column
 * is the same dword, and the pair is what lets the next boot tell "ASPM was already off" apart from
 * "the store never landed".
 *
 * L1 Substates is the PCIe extended capability 0x001E.  This file does not walk the extended
 * capability list at all, and an endpoint cannot enter L1 - and therefore cannot enter L1.1/L1.2 -
 * while both LNKCTL ASPM control bits are clear, so nothing here touches that capability.
 *
 * Read-modify-write through the accessors the Wi-Fi stack itself uses (bit 31 of the offset selects
 * the PCIe capability, the same encoding pcie_capability_read_word passes), 16-bit, so cfgWrite16's
 * read-modify-write of the dword keeps the Link Status half intact.  No new mechanism.
 */
constexpr int kCfgPcieDevCtl = 0x80000008;    /* capability-relative Device Control (16-bit) */
constexpr int kCfgPcieLinkCtl = 0x80000010;   /* capability-relative Link Control (16-bit) */
constexpr uint32_t kLinkCtlAspm = 0x0003u;    /* LNKCTL bits 1:0 = ASPM control, L0s | L1 */

static void aspmShutoff(void)
{
	uint32_t linkBefore = 0xFFFFFFFFu, linkAfter = 0xFFFFFFFFu;
	uint32_t devBefore = 0xFFFFFFFFu, devAfter = 0xFFFFFFFFu;
	const bool linkRead = dby_pcie_cfg_read(kCfgPcieLinkCtl, 2, &linkBefore) == 0;
	(void)dby_pcie_cfg_read(kCfgPcieDevCtl, 2, &devBefore);
	/* Store only when the field is not already zero: a boot where something upstream did the job
	 * stays a pure observation, and a boot where the endpoint refuses the store reads back nonzero
	 * in the after= column instead of being papered over. */
	if (linkRead && (linkBefore & kLinkCtlAspm) != 0)
		(void)dby_pcie_cfg_write(kCfgPcieLinkCtl, 2, linkBefore & ~kLinkCtlAspm);
	(void)dby_pcie_cfg_read(kCfgPcieLinkCtl, 2, &linkAfter);
	(void)dby_pcie_cfg_read(kCfgPcieDevCtl, 2, &devAfter);
	char aspmRow[160];
	snprintf(aspmRow, sizeof aspmRow,
	    "[aspm] linkctl before=%04x after=%04x devctl before=%04x after=%04x",
	    linkBefore & 0xFFFFu, linkAfter & 0xFFFFu, devBefore & 0xFFFFu, devAfter & 0xFFFFu);
	row(aspmRow);
}

/* ---- [bme] the endpoint's Command and PM state: measured, and each enable bit is written only when it reads off --
 *
 * Why: the register block answers, the doorbell lands and STATUS reads back, yet the endpoint never
 * starts one memory read of the image the handoff offers it.  The one switch that separates those two
 * directions is Command[2] (Bus Master Enable, config 0x04 bit 2).  Command[1] (Memory Space Enable)
 * gates the host's decodes into the endpoint - it is what makes BAR0 answer at all - while Command[2]
 * is what lets the endpoint's own memory transactions leave it: BHI's image fetch, BHIe's segment
 * writes, and the MSI posted write.  A boot with bit 1 set and bit 2 clear is therefore exactly the
 * observation above: every CPU->device access works and the device reads nothing.
 *
 * This file already ORs both bits in on three paths (M4 stage4a, m6k's re-arm, endpointRearm), but no
 * boot has ever printed the word at the moment the handoff is about to be owned, so "bus master is on
 * across the download" has been an inference rather than a measurement.  This row is that measurement,
 * and the store is idempotent: it is made only when bit 2 reads back zero.
 *
 * The store is a 16-bit read-modify-write (cfgWrite16), so the status half of the same dword - its bits
 * are write-one-to-clear - is carried back exactly as it was read.  Only bits 1 and 2 of Command are
 * ever written.
 *
 * The PM state is measured and, when it is not D0, put back to D0.  A non-D0 endpoint does not have to
 * answer memory transactions either, so leaving it asleep would make "bus master is on" a reading taken
 * on an endpoint that is not listening.  That store is the 16-bit read-modify-write of PMCSR's bits 1:0
 * only - PME_Enable and the PM control/status byte are carried back exactly as they were read - and it
 * is made only when the read state is nonzero, so a boot that already sits in D0 stays a pure
 * observation with no write at all.  Device Control, LTR and L1SS are still untouched.
 *
 * Link Status (PCIe capability + 0x12) is read after that, read only: Link Status[3:0] is the current
 * link speed and [9:4] the current link width, and a link that came up narrow or slow is the one
 * reading that explains a silent endpoint no amount of enable-bit writing would fix.
 */
constexpr uint32_t kBmeStatus = 0x06;            /* Status, the high half of the 0x04 dword */
constexpr uint32_t kBmeStatusCapList = 1u << 4;  /* Status[4]: a capability list follows the header */
constexpr uint32_t kBmeCapPtr = 0x34;            /* type-0 header: first capability's offset, low byte */
constexpr uint32_t kBmeCapIdPower = 0x01;        /* PCI_CAP_ID_PM */
constexpr uint32_t kBmePmcsr = 0x04;             /* PM capability + 4: PMCSR, PowerState in bits 1:0 */
constexpr uint32_t kBmePmStateMask = 0x3u;       /* PMCSR bits 1:0: D0 reads 0 */
constexpr unsigned kBmeCapWalkLimit = 48;        /* bounded: a cycle or a garbage pointer is a reading */
constexpr int kBmeLinkStatus = 0x80000012;       /* capability-relative PCIe Link Status (16-bit) */
constexpr uint32_t kBmeLinkSpeedMask = 0x0000000Fu;   /* Link Status[3:0]: current link speed */
constexpr uint32_t kBmeLinkWidthShift = 4u;      /* Link Status[9:4]: current link width, six bits */
constexpr uint32_t kBmeLinkWidthMask = 0x0000003Fu;
constexpr unsigned kBmeD0WaitUs = 10000;         /* PCI PM 1.2: 10 ms after a PowerState store */

static void dby_pcie_busmaster_fix(void)
{
	char bmeRow[160];
	uint32_t cmd = 0;
	/* 16 bits, the width the field has: the accessor extracts it from the dword the endpoint decodes,
	 * and the store below goes back through the same path, so the pair is symmetric. */
	if (dby_pcie_cfg_read(kCfgCommand, 2, &cmd) != 0) {
		row("[bme] command unreadable, the config window is not up");
		return;
	}
	const uint32_t mse = (cmd & kCfgCommandMemory) != 0 ? 1u : 0u;
	const uint32_t bme = (cmd & kCfgCommandBusMaster) != 0 ? 1u : 0u;
	snprintf(bmeRow, sizeof bmeRow, "[bme] cmd before=%04x mse=%u bme=%u", cmd & 0xFFFFu, mse, bme);
	row(bmeRow);

	/* PMCSR, measured and written back to D0 only when it reads nonzero.  The capability list exists only
	 * when Status[4] says so, and the walk stops on
	 * a pointer that does not advance: a cycle is a reading here, not a hang. */
	uint32_t status = 0, capPtr = 0, pmOff = 0;
	bool pmFound = false;
	if (dby_pcie_cfg_read(kBmeStatus, 2, &status) != 0 || (status & kBmeStatusCapList) == 0) {
		row("[bme] pmcsr absent: status has no capability list");
	} else if (dby_pcie_cfg_read(kBmeCapPtr, 1, &capPtr) != 0) {
		row("[bme] pmcsr absent: the capability pointer is unreadable");
	} else {
		uint32_t at = capPtr & 0xFCu;
		for (unsigned step = 0; step < kBmeCapWalkLimit; step++) {
			if (at < 0x40u || at + 8u > 0x100u) break;
			uint32_t id = 0, next = 0;
			if (dby_pcie_cfg_read(static_cast<int>(at), 1, &id) != 0) break;
			if ((id & 0xFFu) == kBmeCapIdPower) {pmFound = true; pmOff = at; break;}
			if (dby_pcie_cfg_read(static_cast<int>(at + 1u), 1, &next) != 0) break;
			const uint32_t nx = next & 0xFCu;
			if (nx == 0 || nx <= at) break;
			at = nx;
		}
		if (!pmFound) row("[bme] pmcsr absent: no PM capability in the list");
	}
	if (pmFound) {
		uint32_t pmcsr = 0;
		if (dby_pcie_cfg_read(static_cast<int>(pmOff + kBmePmcsr), 2, &pmcsr) != 0) {
			row("[bme] pmcsr unreadable at the PM capability");
		} else {
			const uint32_t state = pmcsr & kBmePmStateMask;
			snprintf(bmeRow, sizeof bmeRow, "[bme] pmcsr=%04x state=%u", pmcsr & 0xFFFFu, state);
			row(bmeRow);
			if (state == 0) {
				row("[bme] pm already D0");
			} else {
				snprintf(bmeRow, sizeof bmeRow, "[bme] pm state=%u != D0, setting D0", state);
				row(bmeRow);
				/* bits 1:0 only: every other bit of the word - PME_Enable and the PM control/status
				 * byte - is carried back exactly as it was read. */
				const uint32_t wantPm = (pmcsr & 0xFFFFu) & ~kBmePmStateMask;
				if (dby_pcie_cfg_write(static_cast<int>(pmOff + kBmePmcsr), 2, wantPm) != 0) {
					row("[bme] pm set D0 failed: the store was refused");
				} else {
					uint32_t pmAfter = 0;
					IODelay(kBmeD0WaitUs);
					if (dby_pcie_cfg_read(static_cast<int>(pmOff + kBmePmcsr), 2, &pmAfter) != 0) {
						row("[bme] pm after unreadable, the store cannot be confirmed");
					} else {
						snprintf(bmeRow, sizeof bmeRow, "[bme] pm after=%04x state=%u",
						    pmAfter & 0xFFFFu, pmAfter & kBmePmStateMask);
						row(bmeRow);
						if ((pmAfter & kBmePmStateMask) != 0) row("[bme] pm set D0 failed");
					}
				}
			}
		}
	}

	/* Link Status, read only and through the same configuration window as everything above: the
	 * speed and width the link actually came up at, printed before the Command store. */
	uint32_t linkStatus = 0;
	if (dby_pcie_cfg_read(kBmeLinkStatus, 2, &linkStatus) != 0) {
		row("[bme] link status unreadable");
	} else {
		snprintf(bmeRow, sizeof bmeRow, "[bme] link status=%04x speed=%u width=%u",
		    linkStatus & 0xFFFFu, linkStatus & kBmeLinkSpeedMask,
		    (linkStatus >> kBmeLinkWidthShift) & kBmeLinkWidthMask);
		row(bmeRow);
	}

	if (bme) {
		row("[bme] already set");
		return;
	}
	/* Both enable bits, everything else in the low half as it was read. */
	const uint32_t want = ((cmd & 0xFFFFu) | kCfgCommandMemory | kCfgCommandBusMaster) & 0xFFFFu;
	if (dby_pcie_cfg_write(kCfgCommand, 2, want) != 0) {
		row("[bme] command write refused, nothing changed");
		return;
	}
	uint32_t after = 0;
	if (dby_pcie_cfg_read(kCfgCommand, 2, &after) != 0) {
		row("[bme] cmd after unreadable, the write cannot be confirmed");
		return;
	}
	snprintf(bmeRow, sizeof bmeRow, "[bme] cmd after=%04x mse=%u bme=%u", after & 0xFFFFu,
	    (after & kCfgCommandMemory) != 0 ? 1u : 0u, (after & kCfgCommandBusMaster) != 0 ? 1u : 0u);
	row(bmeRow);
	if ((after & kCfgCommandBusMaster) == 0) row("[bme] cmd set failed");
}

extern "C" int dby_pcie_arena(uint64_t *pa, void **va, uint32_t *bytes)
{
	if (!gDmaArena) return -1;
	if (pa) *pa = gDmaArenaPa;
	if (va) *va = gDmaArena->getBytesNoCopy();
	if (bytes) *bytes = gDmaArenaBytes;
	return 0;
}

extern "C" int dby_pcie_smmu(uint32_t *sid, unsigned *slot, unsigned *bank, uint32_t *s2cr)
{
	if (gSmmuSlot == 0xFFFFFFFFu) return -1;
	if (sid) *sid = kPcieSid;
	if (slot) *slot = gSmmuSlot;
	if (bank) *bank = gSmmuBank;
	if (s2cr) *s2cr = gSmmuS2cr;
	return 0;
}

extern "C" int dby_pcie_msi_target(uint32_t *lo, uint32_t *hi, uint32_t *data)
{
	if (!gDmaArena || !lo || !hi || !data) return -1;
	/* mapBytes 0: this boot offers the endpoint nothing through BHI, so the arena's tail is
	 * beyond everything the endpoint may reach and the scratch page passes the check. */
	if (!msiScratchPrepare(0)) return -1;
	if (imsiProgram(static_cast<uint32_t>(gMsiScratchPa)) != 0) return -1;
	gWifiStackArmed = true;
	*lo = static_cast<uint32_t>(gMsiScratchPa);
	*hi = 0;
	*data = kMsiScratchMagic & 0xFFFFu;
	return 0;
}

extern "C" void dby_pcie_msi_close(void)
{
	msiClose();
}

extern "C" int dby_pcie_fw_get(const char *name, const uint8_t **data, size_t *size)
{
	if (!name || !data || !size) return -1;
	/* ath11k passes "ath11k/QCA6390/hw2.0/<file>"; modem FAT stores all files flat under image/qca6390/. */
	const char *base = name;
	for (const char *p = name; *p; p++) {
		if (*p == '/' && p[1]) base = p + 1;
	}
	/* The module falls back to a locally administered address of its own when this one is absent. */
	if (!strcmp(base, "wlan_mac.bin")) return -1;
	const char *want = !strcmp(base, "amss.bin") ? "amss20.bin" : base;
	if (!gFwLock) gFwLock = IOLockAlloc();
	int rc;
	if (gFwLock) IOLockLock(gFwLock);
	rc = fwLoad(want, data, size);
	if (gFwLock) IOLockUnlock(gFwLock);
	return rc == 0 ? 0 : -1;
}

/* ---- AER: did the root complex itself refuse the endpoint's reads? --------------------------------
 *
 * Round 2026-12-07 (aer).  The hypothesis this census answers: with ATU inbound region 1 disabled,
 * the endpoint's fetch of the BHI image is refused by the root complex instead of reaching the SMMU.
 * That shape explains the two observations no translation-side theory did: the SMMU records no fault
 * (the request never arrives at it), and the failure is a ~716 ms stall that no address change fixes.
 * A completer that answers with UR or Completer Abort returns a completion - the endpoint does not
 * hang on the wire - so the endpoint retries and eventually gives up exactly like a timeout.
 *
 * Read-only, and the read-only part is load-bearing: every AER status register is W1C.  A dump that
 * wrote a 1 to clear after reading would destroy the only evidence this round exists to collect, so
 * nothing below stores to configuration space at all - every access is one cfgRead(), the same
 * four-byte-aligned load the rest of this file uses, and the nearest store to this block is 3 KiB
 * above it in dby_pcie_busmaster_fix(), which is not called from here.
 *
 * Extended capability walk (PCIe base spec, extended configuration space): the chain starts at 0x100,
 * each item is one 32-bit dword -
 *   bits [15:0]  PCI Express Extended Capability ID
 *   bits [19:16] Capability Version
 *   bits [31:20] Next Capability Offset (0 = end of chain)
 * so one read per step is enough and AER is ID 0x0001.  The walk keeps the two guards the legacy
 * walk above keeps, for the same reason (a garbage or looping chain must be a printed reading, not a
 * hang): a 32-entry bound, and a stop when the next offset is not a forward step or leaves the 4 KiB
 * configuration window - a chain that loops or points backwards is reported by where the walk ended,
 * which is why the step count is printed. */
constexpr uint32_t kExtCfgBase = 0x100;      /* extended configuration space begins here */
constexpr uint32_t kExtCapIdAer = 0x0001u;   /* PCI_EXT_CAP_ID_ERR: Advanced Error Reporting */
constexpr unsigned kExtCapWalkLimit = 32;    /* bounded: a cycle is a reading, not a hang */
constexpr uint32_t kExtCapNextShift = 20;    /* Next Capability Offset lives in bits [31:20] */
constexpr uint32_t kAerUeStatus = 0x04;      /* Uncorrectable Error Status   (W1C, never written) */
constexpr uint32_t kAerUeMask = 0x08;        /* Uncorrectable Error Mask */
constexpr uint32_t kAerUeSeverity = 0x0C;    /* Uncorrectable Error Severity */
constexpr uint32_t kAerCeStatus = 0x10;      /* Correctable Error Status     (W1C, never written) */

/* The Uncorrectable Error Status bits this round names, in PCIe's numbering: bit4 DLP, bit12
 * POISONED_TLP, bit13 FLOW_CONTROL_PROTOCOL, bit14 COMPLETION_TIMEOUT, bit15 COMPLETER_ABORT, bit16
 * ECRC, bit17 UNSUPPORTED_REQUEST, bit18 ACS_VIOLATION, and bit20, which this round's brief calls
 * UNSUP_REQ.  A refused read is bit15 or bit17 on a normal root complex; both are decoded, and bit20
 * is reported on a line of its own instead of being folded into either - see the note at its row. */
constexpr uint32_t kAerUeDlp = 1u << 4;
constexpr uint32_t kAerUePoison = 1u << 12;
constexpr uint32_t kAerUeFcp = 1u << 13;
constexpr uint32_t kAerUeCompTimeout = 1u << 14;
constexpr uint32_t kAerUeCompAbort = 1u << 15;
constexpr uint32_t kAerUeEcrc = 1u << 16;
constexpr uint32_t kAerUeUr = 1u << 17;
constexpr uint32_t kAerUeAcs = 1u << 18;
constexpr uint32_t kAerUeBit20 = 1u << 20;
constexpr uint32_t kAerUeNamed = kAerUeDlp | kAerUePoison | kAerUeFcp | kAerUeCompTimeout |
    kAerUeCompAbort | kAerUeEcrc | kAerUeUr | kAerUeAcs;

/* Correctable Error Status, same layout one register up: bit0 Receiver Error, bit6 Bad TLP, bit7 Bad
 * DLLP, bit12 Replay Timer Timeout.  A replay rollover here with no uncorrectable bit would mean the
 * link retried a read that the completer answered, which is the second shape of a refused read. */
constexpr uint32_t kAerCeRxErr = 1u << 0;
constexpr uint32_t kAerCeBadTlp = 1u << 6;
constexpr uint32_t kAerCeBadDllp = 1u << 7;
constexpr uint32_t kAerCeReplayTo = 1u << 12;
constexpr uint32_t kAerCeNamed = kAerCeRxErr | kAerCeBadTlp | kAerCeBadDllp | kAerCeReplayTo;

/* One pass over the extended capability chain; returns the AER capability's offset, or 0 when the
 * endpoint does not implement it.  *steps answers "how far did the walk get", which is what tells a
 * chain that ended from one that was truncated by the guard. */
static uint32_t aerCapFind(Window &w, unsigned *steps, uint32_t span = kConfWindowSpan)
{
	uint32_t off = kExtCfgBase;
	unsigned walked = 0;
	while (walked < kExtCapWalkLimit && off >= kExtCfgBase && off + 4u <= span && (off & 3u) == 0) {
		const uint32_t hdr = cfgRead(w, off);
		walked++;
		if ((hdr & 0xFFFFu) == kExtCapIdAer) {
			if (steps) *steps = walked;
			return off;
		}
		const uint32_t next = (hdr >> kExtCapNextShift) & 0xFFFu;
		/* 0 is the spec's end-of-chain marker; a value that is not a forward step (next <= current)
		 * or that leaves the 4 KiB window is not followed, because both are how a corrupt chain loops. */
		if (next == 0 || next <= off) break;
		off = next;
	}
	if (steps) *steps = walked;
	return 0;
}

/* ATU inbound region 1 as the boot loader left it - read, never written, by the same unrolled layout
 * dby_atu_inbound_check reads (kAtuInboundOffset + 1 * kAtuRegionStride, LIMIT with no upper word).
 * Printed with kprintf and not row(): the probe's page mirror is the 96-row census and this is a
 * duplicate of the "before" row that check already prints, so it must not consume a slot. */
static void aerAtuInbound1Row(void)
{
	Window atu = {};
	if (!mapWindow(atu, kAtuWindow, kAtuWindowSpan)) {
		kprintf("[atu] r1 not read (atu window did not map)\n");
		return;
	}
	const uint32_t base = kAtuInboundOffset + 1u * kAtuRegionStride;
	const uint32_t c2 = rd(atu.va, base + kAtuCtrl2);
	const uint32_t baseLo = rd(atu.va, base + kAtuLowerBase);
	const uint32_t baseHi = rd(atu.va, base + kAtuUpperBase);
	const uint32_t limit = rd(atu.va, base + kAtuLimit);
	const uint32_t tgtLo = rd(atu.va, base + kAtuLowerTarget);
	const uint32_t tgtHi = rd(atu.va, base + kAtuUpperTarget);
	unmapWindow(atu);
	char line[160];
	snprintf(line, sizeof(line), "[atu] r1 ctrl2=%08x base=%llx limit=%llx target=%llx", c2,
	    (static_cast<uint64_t>(baseHi) << 32) | baseLo, static_cast<uint64_t>(limit),
	    (static_cast<uint64_t>(tgtHi) << 32) | tgtLo);
	kprintf("%s\n", line);
}

/* The census itself.  tag names the moment - "baseline" before the endpoint is handed an image and
 * "after-bhi" once the handoff has failed - so two rows of the same boot compare without a reader
 * having to remember which print came first.  Every status word is read exactly once per call; no
 * status bit is cleared, masked, acknowledged or otherwise modified. */
static void rootAerDump(const char *tag)
{
	/* HarmonyOS DT bounds the PCIe0 dm_core aperture before ELBI. */
	constexpr uint32_t kRootConfigSpan = 0xf1d;
	constexpr uint32_t kRootErrorStatus = 0x30;
	constexpr uint32_t kRootErrorSource = 0x34;
	Window dbi = {};
	if (!mapWindow(dbi, kDbi, kDbiSpan)) {
		kprintf("[aer-root] %s DBI map failed\n", tag);
		return;
	}

	const uint32_t id = cfgRead(dbi, kDbiId);
	const uint32_t link = cfgRead(dbi, kDbiLinkStatus);
	const uint32_t cap = aerCapFind(dbi, nullptr, kRootConfigSpan);
	if (cap && cap + kRootErrorSource + 4u <= kRootConfigSpan) {
		const uint32_t ue = cfgRead(dbi, cap + kAerUeStatus);
		const uint32_t ce = cfgRead(dbi, cap + kAerCeStatus);
		const uint32_t status = cfgRead(dbi, cap + kRootErrorStatus);
		const uint32_t source = cfgRead(dbi, cap + kRootErrorSource);
		kprintf("[aer-root] %s id=%08x lnksta=%04x cap=%03x ue=%08x ce=%08x root=%08x source=%08x\n",
		    tag, id, link >> 16, cap, ue, ce, status, source);
	} else {
		kprintf("[aer-root] %s id=%08x lnksta=%04x AER unavailable cap=%03x\n",
		    tag, id, link >> 16, cap);
	}
	unmapWindow(dbi);
}

static void dumpBhiSmmu(const char *tag)
{
	Window smmu = {};
	if (!mapWindow(smmu, kAppsSmmu, kAppsSmmuSpan)) {
		kprintf("[bhi-smmu] %s map failed\n", tag);
		return;
	}
	const uint32_t id0 = rd(smmu.va, 0x20);
	const uint32_t id1 = rd(smmu.va, 0x24);
	const unsigned groups = id0 & 0xffu;
	const unsigned banks = id1 & 0xffu;
	const unsigned pages = 1u << (((id1 >> 28) & 7u) + 1u);
	const unsigned stride = (id1 & (1u << 31)) ? 0x10000u : 0x1000u;
	const uint32_t globalFsr = rd(smmu.va, 0x48);
	if (id0 != 0xffffffffu && id1 != 0xffffffffu && (id0 & (1u << 27)) && gSmmuSlot < groups) {
		const uint32_t smr = rd(smmu.va, 0x800u + 4u * gSmmuSlot);
		const uint32_t s2cr = rd(smmu.va, 0xc00u + 4u * gSmmuSlot);
		const unsigned bank = s2cr & 0xffu;
		const unsigned cb = (pages + bank) * stride;
		kprintf("[bhi-smmu] %s slot=%u smr=%08x s2cr=%08x gfsr=%08x\n",
		    tag, gSmmuSlot, smr, s2cr, globalFsr);
		if (smr == (0x80000000u | kPcieSid) && ((s2cr >> 16) & 3u) == 0 &&
		    bank < banks && cb + 0x70u <= kAppsSmmuSpan) {
			const uint32_t sctlr = rd(smmu.va, cb);
			const uint32_t cbar = rd(smmu.va, 0x1000u + 4u * bank);
			const uint32_t cba2r = rd(smmu.va, 0x1800u + 4u * bank);
			const uint32_t fsr = rd(smmu.va, cb + 0x58u);
			const uint64_t far = s1Rd64(smmu.va, cb + 0x60u);
			const uint32_t synr = rd(smmu.va, cb + 0x68u);
			kprintf("[bhi-smmu] %s bank=%u sctlr=%08x cbar=%08x cba2r=%08x fsr=%08x far=%llx synr=%08x\n",
			    tag, bank, sctlr, cbar, cba2r, fsr, static_cast<unsigned long long>(far), synr);
		}
	} else {
		kprintf("[bhi-smmu] %s slot unavailable id0=%08x id1=%08x gfsr=%08x\n",
		    tag, id0, id1, globalFsr);
	}
	unmapWindow(smmu);
}

void dby_pcie_aer_dump(const char *tag)
{
	dumpBhiSmmu(tag);
	rootAerDump(tag);
	if (!cfgWindowReady()) {
		kprintf("[aer] %s not read (config window did not map)\n", tag);
		aerAtuInbound1Row();
		return;
	}
	Window w = {gCfgMap, gCfgVa};
	unsigned steps = 0;
	const uint32_t cap = aerCapFind(w, &steps);
	if (!cap) {
		kprintf("[aer] %s ues=not read\n", tag);
		/* A chain that ended before the 32-entry bound is a normal "no AER here"; one that hit the
		 * bound or a backwards pointer is a chain this dump refused to follow, and the count says so. */
		kprintf("[aer] not found (walk steps=%u%s)\n", steps,
		    steps >= kExtCapWalkLimit ? ", bound hit" : "");
		aerAtuInbound1Row();
		return;
	}
	const uint32_t ues = cfgRead(w, cap + kAerUeStatus);
	const uint32_t uem = cfgRead(w, cap + kAerUeMask);
	const uint32_t uev = cfgRead(w, cap + kAerUeSeverity);
	const uint32_t ces = cfgRead(w, cap + kAerCeStatus);
	kprintf("[aer] %s ues=%08x\n", tag, ues);
	kprintf("[aer] found at=%03x\n", cap);
	kprintf("[aer] ues=%08x uem=%08x uev=%08x ces=%08x\n", ues, uem, uev, ces);
	kprintf("[aer] ue: ur=%u ca=%u ct=%u dlp=%u poison=%u others=%08x\n",
	    (ues & kAerUeUr) ? 1u : 0u, (ues & kAerUeCompAbort) ? 1u : 0u,
	    (ues & kAerUeCompTimeout) ? 1u : 0u, (ues & kAerUeDlp) ? 1u : 0u,
	    (ues & kAerUePoison) ? 1u : 0u, ues & ~kAerUeNamed);
	kprintf("[aer] ce: rx_err=%u bad_tlp=%u bad_dllp=%u replay_to=%u others=%08x\n",
	    (ces & kAerCeRxErr) ? 1u : 0u, (ces & kAerCeBadTlp) ? 1u : 0u,
	    (ces & kAerCeBadDllp) ? 1u : 0u, (ces & kAerCeReplayTo) ? 1u : 0u, ces & ~kAerCeNamed);
	/* The named fields are bits 4 and 12-18; everything else stays in "others" so nothing is hidden,
	 * and the bits this round would read wrongly get a row of their own only when they are set. */
	if (ues & kAerUeBit20)
		kprintf("[aer] ue bit20 set (brief: UNSUP_REQ; spec: MC blocked TLP)\n");
	if (ues & kAerUeFcp) kprintf("[aer] ue fcp=1 (flow control protocol)\n");
	if (ues & kAerUeEcrc) kprintf("[aer] ue ecrc=1\n");
	if (ues & kAerUeAcs) kprintf("[aer] ue acs=1\n");
	/* A status bit the mask already covers never reached the OS, so "ues=0 with a mask set" must not
	 * be read as "no error happened".  The overlap is printed beside the value for that reason. */
	if (ues & uem) kprintf("[aer] masked-off status=%08x\n", ues & uem);
	kprintf("[aer] written nothing (status registers are W1C; read only)\n");
	aerAtuInbound1Row();
}

/* The boot loader's own account of a failed handoff, called by package/DbyWifiStack.cpp once the
 * ath11k stack's start has failed.  With dby-wifi>=2 that stack owns BHI, so the ladder's M6c stands
 * down and pblLog() above never runs on this boot; this is the same census, asked for by the half
 * that saw the failure.  The registers are the working same-chip port's, read after its own failed
 * handoff: TCSR_PBL_LOGGING, PBL_WLAN_BOOT_CFG, PBL_BOOTSTRAP_STATUS, PCIE_BHI_ERRDBG2, and the log
 * buffer at kPblLogBase (T970WifiProbe.cpp:774-786).
 *
 * Read-only: the only store is the 0x310c window selector that every BAR0 access above 512 KiB needs
 * (regRd's documented protocol, the same window ath11k's own register access uses).  No device state
 * register is written, and nothing here can change the handoff, its timeout or its return code.
 *
 * The window is 0x1000 bytes from kPblLogBase.  The tree has a base and the working port's twenty-word
 * sample (kPblLogWords) but no device-declared log length: the vendor's own row takes that from
 * PCIE_BHI_ERRDBG's Start/Size, a format this tree does not decode.  0x1000 is therefore a chosen
 * small window, the first 32 words are printed and the rest only counted, so a console that is
 * already carrying the bootstrap's rows cannot be flooded by this dump. */
extern "C" void dby_pbl_dump(void)
{
	constexpr uint32_t kBytes = 0x1000;
	constexpr unsigned kWords = kBytes / 4;
	constexpr unsigned kPrintWords = 32;
	static uint32_t sram[kWords];

	/* Round 2026-12-07 (aer).  First row of this dump, before the SMMU scan: the scan is gated on
	 * kUseS1 && gS1Ready and prints nothing at all when the bank is missing, while this measurement
	 * has to exist on every boot whose handoff failed.  It is the same "after the failure, before
	 * nw_wifi_stop()" moment the CB_FSR read below uses, read-only like it. */
	dby_pcie_aer_dump("after-bhi");

	/* The stage-1 bank, read once more here because this dump runs after the handoff has failed and
	 * before nw_wifi_stop(): CB_FSR is sticky until a write acknowledges it, so a fault the endpoint's
	 * own read of the image caused is still in the bank.  0x400 (the AArch64 FORMAT bit) is what the
	 * same bank reads on a boot with no fault - m6qRow's s1fsr.  Read-only, not cleared, the rule m6n
	 * and m6q follow for every bank in this SMMU.  Bank address as in m6qRow: (pages + bank) * 4096,
	 * pages from IDR1, CB_FSR at 0x58. */
	if (kUseS1 && gS1Ready && gS1Bank != 0xFFFFFFFFu) {
		Window smmu = {};
		if (mapWindow(smmu, kAppsSmmu, kAppsSmmuSpan)) {
			const uint32_t idr1 = rd(smmu.va, 0x24);
			const uint32_t pages1 = 1u << (((idr1 >> 28) & 7u) + 1u);
			uint32_t fsr = 0xFFFFFFFFu;
			if (pages1 <= 128u) {
				const uint64_t cb1 = static_cast<uint64_t>(pages1 + gS1Bank) * 4096u;
				if (cb1 + 0x5Cu <= kAppsSmmuSpan) fsr = rd(smmu.va, static_cast<uint32_t>(cb1 + 0x58u));
			}
			/* Round TEST 2026-12-07 fsr-scan.  The handoff above failed with errcode=ef128100 and the
			 * stage-1 bank gained no new FSR bit, so the next question is whether ANY context bank in
			 * this SMMU recorded a translation fault.  Every CB_FSR is sampled and none is cleared -
			 * the read-only rule m6n and m6q follow for every bank.  Bank address as in m6qRow:
			 * (pages + bank) * stride, CB_FSR at 0x58; stride from IDR1 bit 31 as the stage-1
			 * geometry reads it.  0xFFFFFFFF is "not read", so a bank past the mapped window is
			 * skipped rather than folded into the nonzero tally.  Printed after the scan so the
			 * summary counts the whole sweep; at most 20 bank rows so a boot cannot be flooded. */
			{
				const uint32_t stride1 = (idr1 & (1u << 31)) ? 0x10000u : 0x1000u;
				const unsigned nbanks = idr1 & 0xFFu;
				static uint32_t bankFsr[128];
				unsigned nz = 0;
				for (unsigned b = 0; b < nbanks && b < 128u; b++) {
					bankFsr[b] = 0xFFFFFFFFu;
					const uint64_t cb = static_cast<uint64_t>(pages1 + b) * stride1;
					if (cb + 0x5Cu > kAppsSmmuSpan) continue;
					bankFsr[b] = rd(smmu.va, static_cast<uint32_t>(cb + 0x58u));
					if (bankFsr[b] != 0u) nz++;
				}
				kprintf("[fsr] scan banks=%u nonzero=%u\n", nbanks, nz);
				unsigned shown = 0;
				for (unsigned b = 0; b < nbanks && b < 128u; b++) {
					if (bankFsr[b] == 0u) continue;
					if (shown >= 20u) break;
					kprintf("[fsr] bank=%u fsr=%08x\n", b, bankFsr[b]);
					shown++;
				}
				if (nz == 0u) kprintf("[fsr] all zero (no DMA fault recorded anywhere)\n");
				/* sGFSR is 0x48 in the SMMU-500/v2 GR0 map this tree already relies on
				 * (A650_SMMU_GFSR 0x048 in A650GmuPower.h:96, sGFSYNR0/1/2 at 0x50/0x54/0x58,
				 * DbyGpuPowerProbe.cpp:1193-1195, NativeUfs.cpp:907).  0x00 is sCR0 - the row
				 * [s1] sec scr0 above reads it and calls it CLIENTPD - so it is not a fault
				 * register and is not stamped here as one.  The Non-secure GR0 bank is the next
				 * 4 KiB page (the CB array starts at pages * stride = 0x2000 here); the ns id0
				 * cross-check makes that assumption falsifiable instead of silent. */
				const uint32_t gfsr = rd(smmu.va, 0x48u);
				kprintf("[fsr] gfsr s=%08x ns=%08x\n", gfsr, rd(smmu.va, 0x1048u));
				kprintf("[fsr] gfsr synr0=%08x synr1=%08x synr2=%08x chk nsid0=%08x sid0=%08x\n",
				    rd(smmu.va, 0x50u), rd(smmu.va, 0x54u), rd(smmu.va, 0x58u), rd(smmu.va, 0x1020u),
				    rd(smmu.va, 0x20u));
				for (unsigned i = 0; i < 32u; i++)
					if (gfsr & (1u << i)) kprintf("[fsr] gfsr smr=%u\n", i);
			}
			unmapWindow(smmu);
			kprintf("[s1] fsr after bhi=%08x (baseline was 00000400)\n", fsr);
		} else {
			kprintf("[s1] fsr after bhi=not read (smmu window did not map)\n");
		}
	}

	void *va = nullptr;
	uint64_t len = 0;
	if (dby_pcie_bar_map(&va, &len) != 0 || !va) {
		kprintf("[pbl] bar0 window did not map, log not read\n");
		return;
	}
	volatile uint32_t *r = static_cast<volatile uint32_t *>(va);
	kprintf("[pbl] logging=%08x bootstrap=%08x\n",
	    regRd(r, kPblLogging), regRd(r, kPblBootstrapStatus));
	kprintf("[pbl] cfg=%08x dbg2=%08x base=%08x bytes=%u\n",
	    regRd(r, kPblWlanBootCfg), regRd(r, kPcieBhiErrDbg2), kPblLogBase, kBytes);
	for (unsigned i = 0; i < kWords; i++)
		sram[i] = regRd(r, kPblLogBase + 4u * i);
	for (unsigned i = 0; i < kPrintWords; i++)
		kprintf("[pbl] sram[%04x] = %08x\n", 4u * i, sram[i]);
	kprintf("[pbl] sram printed=%u of %u words, %u not printed (0x%x..0x%x)\n",
	    kPrintWords, kWords, kWords - kPrintWords, 4u * kPrintWords, kBytes - 1u);
	/* The log is text, so a printable run says more than another row of zeros: draw the first 32-byte
	 * block that is at least three quarters printable, 64 bytes a row for up to two rows. */
	const uint8_t *b = reinterpret_cast<const uint8_t *>(sram);
	unsigned at = 0;
	bool text = false;
	for (unsigned i = 0; i + 32 <= kBytes; i += 32) {
		unsigned printable = 0;
		for (unsigned k = 0; k < 32; k++) {
			const uint8_t c = b[i + k];
			if (c >= 0x20 && c < 0x80) printable++;
		}
		if (printable >= 24) {at = i; text = true; break;}
	}
	if (!text) {
		kprintf("[pbl] ascii none: no printable run in %u bytes\n", kBytes);
	} else {
		for (unsigned row = 0; row < 2 && at + 64u * (row + 1u) <= kBytes; row++) {
			char ascii[65];
			for (unsigned k = 0; k < 64; k++) {
				const uint8_t c = b[at + 64u * row + k];
				ascii[k] = (c >= 0x20 && c < 0x80) ? static_cast<char>(c) : '.';
			}
			ascii[64] = 0;
			kprintf("[pbl] ascii %04x %s\n", at + 64u * row, ascii);
		}
	}
}

// Called once by the same boot monitor that later invokes dby_pcie_probe.
// Only reserve memory here. Preparation and publication stay in stage5a.
extern "C" void dby_wifi_reserve_arena(void)
{
	uint32_t stage=0, wifi=0;
	if (gDone || gReservedArena ||
	    !PE_parse_boot_argn("dby-pcie", &stage, sizeof(stage)) || stage < 5 ||
	    !PE_parse_boot_argn("dby-wifi", &wifi, sizeof(wifi)) || wifi < 2) return;
	gReservedArena = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
		    (IOOptionBits)kIODirectionInOut | (IOOptionBits)kIOMemoryPhysicallyContiguous,
		    kDmaArenaBytes, 0xFFFFFFFFull);
	kprintf("[wifi reserve] early=%u bytes=%u\n", unsigned(gReservedArena != nullptr), kDmaArenaBytes);
}

extern "C" void dby_pcie_probe(void)
{
	uint32_t stage = 0;
	if (!PE_parse_boot_argn("dby-pcie", &stage, sizeof(stage)) || stage == 0) return;
	if (gDone) return;
	gDone = true;
	struct ReleaseUnusedReservation {
		~ReleaseUnusedReservation() {
			if (gReservedArena) {
				gReservedArena->release();
				gReservedArena = nullptr;
				kprintf("[wifi reserve] unused released\n");
			}
		}
	} releaseUnused;
	/* F2-b: two BHI owners must not run in one boot.  dby-wifi>=2 means the ath11k stack owns the
	 * handoff, so M6c stands down below; the exclusion is the kernel argument, not the call order. */
	uint32_t wifiStage = 0;
	const bool wifiOwns = PE_parse_boot_argn("dby-wifi", &wifiStage, sizeof(wifiStage)) && wifiStage >= 2;
	/* How many times this boot reaches the probe.  A stage-10 boot printed the whole ladder twice with
	 * two different arena addresses, so something calls in twice; a number in the row settles it instead
	 * of another guess. */
	static unsigned gRuns;
	{
		char run[120];
		snprintf(run, sizeof(run), "[dby-pcie] probe run #%u", gRuns + 1u);
		gRuns++;
		kprintf("%s\n", run);
	}

	native_dbypcie_stage = stage;
	native_dbypcie_rc = 0;
	/* The row mirror has to be pointed at its array before anything prints, and the power vote is the first
	 * thing that prints - it runs before any register work, which is the point of it. */
	gRow = &native_dbypcie_census[0][0];
	/* Power the subsystem before anything talks to it, which is what the mainline port does and what this
	 * probe has never done: its rails used to be voted inside the handoff, after WLAN_EN had been raised and
	 * the link trained.  A chip enabled without its rails can latch an internal state that a later vote does
	 * not undo, so the order matters more than the vote. */
	gPowerVoted = wifiPowerVote() == 0;
	/* A vote that did not happen must not pass silently: the boot goes on to raise WLAN_EN either way, and
	 * without this row that would look exactly like a successful vote at the handoff rows. */
	if (native_dbypcie_rc == 0 && !gPowerVoted) row("[dby-pcie] wifi power vote did not complete, chip enabled unpowered");


	/* ---- 1. always-on domains: GCC and the three TLMM tiles ------------------------------ */
	Window gcc = {};
	if (!mapWindow(gcc, kGcc, kGccSpan)) {
		native_dbypcie_rc = -1;
		row("[dby-pcie] gcc map failed");
		return;
	}
	char line[120];
	const uint32_t gdscr = rd(gcc.va, kGdscr);
	snprintf(line, sizeof(line), "[dby-pcie] gcc gdscr=%08x clkref=%08x refgen=%08x",
	    gdscr, rd(gcc.va, kClkref), rd(gcc.va, kRefgen));
	row(line);
	snprintf(line, sizeof(line), "[dby-pcie] halt %08x %08x %08x %08x %08x %08x",
	    rd(gcc.va, kHalts[0]), rd(gcc.va, kHalts[1]), rd(gcc.va, kHalts[2]),
	    rd(gcc.va, kHalts[3]), rd(gcc.va, kHalts[4]), rd(gcc.va, kHalts[5]));
	row(line);
	/* The rest of the surface M2 will write, so that stage can compare against a measured "before"
	 * from the same boot rather than against a guess.  Still reads only. */
	snprintf(line, sizeof(line), "[dby-pcie] gcc2 votes=%08x tbu=%08x phyaux=%08x ddrss=%08x",
	    rd(gcc.va, kVotes), rd(gcc.va, kTbu), rd(gcc.va, kPhyAux), rd(gcc.va, kDdrssSfTbu));
	row(line);
	snprintf(line, sizeof(line), "[dby-pcie] resets bcr=%08x phybcr=%08x phycom=%08x",
	    rd(gcc.va, kPcieBcr), rd(gcc.va, kPciePhyBcr), rd(gcc.va, kPciePhyComBcr));
	row(line);
	unmapWindow(gcc);

	Window tiles[3] = {};
	for (int t = 0; t < 3; t++) {
		if (!mapWindow(tiles[t], kTile[t], kTileSpan)) {
			/* Unmap what did map before returning: the sibling GPU probe had this exact defect
			 * (an unwind that only ran on the success path, recorded in the gpu area's findings). */
			for (int done = 0; done < t; done++) unmapWindow(tiles[done]);
			native_dbypcie_rc = -2;
			row("[dby-pcie] tlmm map failed");
			return;
		}
	}
	/* B4: the pins this bring-up drives, and the ones the same qup7/pci_e0 groups hold, read out of all
	 * three TLMM tiles in one place.  GPIO20 WLAN_EN and GPIO79 PERST# were the only two; GPIO21 BT_EN is
	 * the third pad the DT's pinctrl entry names in the same NORTH group (pinctrl-sm8250.c:1152, quoted at
	 * :777-784), and 16-19 walk DOWN from that group while 28-31 walk up from it.  For those eight the
	 * repository has no line of pinctrl-sm8250.c to cite, which is the whole reason all three tiles are
	 * read for every pin instead of the one tile :785 says NORTH holds: the tile that exists answers with
	 * the pad it holds and the tiles that do not answer 0x00000000 (the 2026-12-03 w0 boot's own pin rows
	 * read pin20/pin79 WEST 0x0 SOUTH 0x0 NORTH 0x1), so "which tile owns pin N" is a reading, not a claim
	 * this file makes up.  A real tile reads 1 or more at that pin's CFG; an absent one reads 0.
	 *
	 * Four rows of three pins, W/S/N CFG each, rather than eleven rows: eleven rows would cost 33 ms of the
	 * row pacing in the census and push the mirror's bound again.  CFG only (kPinCfg) - the pad's input
	 * level is not what this row is for, and the summary row below still carries pin20's and pin79's.
	 * Read-only. */
	constexpr int kPins[11] = {16, 17, 18, 19, 20, 21, 28, 29, 30, 31, 79};
	char pinRow[192];
	for (int index = 0; index < 11; index += 3) {
		const int last = (11 - index < 3) ? 11 : index + 3;
		int used = snprintf(pinRow, sizeof(pinRow), "[dby-pcie] pin w/s/n");
		for (int k = index; k < last; k++) {
			const int pin = kPins[k];
			used += snprintf(pinRow + used, sizeof(pinRow) - static_cast<size_t>(used),
			    " %d=%08x/%08x/%08x", pin,
			    rd(tiles[0].va, static_cast<uint32_t>(pin) * kPinStride + kPinCfg),
			    rd(tiles[1].va, static_cast<uint32_t>(pin) * kPinStride + kPinCfg),
			    rd(tiles[2].va, static_cast<uint32_t>(pin) * kPinStride + kPinCfg));
		}
		row(pinRow);
	}
	/* Source tile plus what the pad currently holds.  Before M3 the CFG is the reset default, so a
	 * mismatch against the DT's active programming here is expected and is not a fault; after M3 the
	 * same row is how a bad pad write is caught. */
	const uint32_t cfg20 = rd(tiles[kPinTile[0]].va, 20u * kPinStride + kPinCfg);
	const uint32_t cfg79 = rd(tiles[kPinTile[1]].va, 79u * kPinStride + kPinCfg);
	snprintf(line, sizeof(line), "[dby-pcie] tile wlan_en=%s(src) cfg=%08x perst=%s(src) cfg=%08x",
	    kTileName[kPinTile[0]], cfg20, kTileName[kPinTile[1]], cfg79);
	row(line);
	for (int t = 0; t < 3; t++) unmapWindow(tiles[t]);

	/* ---- 2. M2a: bring the block up from GCC alone (stage 2 and later) -------------------- */
	uint32_t poweredGdscr = gdscr;
	if (stage >= 2) {
		const int m2 = stage2a(&poweredGdscr);
		if (m2 < 0) {
			native_dbypcie_rc = -5;
			snprintf(line, sizeof(line), "[dby-pcie] stage=%u rc=%d", stage, (int)native_dbypcie_rc);
			row(line);
			return;
		}
		native_dbypcie_rc = m2;
	}

	/* ---- 3. M3: pads, PHY and LTSSM (stage 3 and later) ---------------------------------- */
	if (stage >= 3 && (poweredGdscr & kGdscPwrOn) == 0)
		row("[dby-pcie] m3 skipped, block gated (M2a did not power it)");
	if (stage >= 3 && (poweredGdscr & kGdscPwrOn) != 0) {
		uint32_t id = 0, dllla = 0, socHw = 0;
		const int m3 = stage3a(&id, &dllla, &socHw);
		if (m3 < 0) {
			native_dbypcie_rc = -6;
			snprintf(line, sizeof(line), "[dby-pcie] stage=%u rc=%d", stage, (int)native_dbypcie_rc);
			row(line);
			return;
		}
		native_dbypcie_rc = m3;
	}

	/* ---- 3b. M4: the outbound windows and the endpoint's identity (stage 4 and later) ----- */
	if (stage >= 4 && native_dbypcie_rc == 0) {
		uint32_t cfgId = 0, cfgClass = 0, socHw = 0;
		const int m4 = stage4a(&cfgId, &cfgClass, &socHw);
		native_dbypcie_rc = m4 < 0 ? -8 : m4;
	}

	/* ---- 3c. M5: the endpoint's SMMU stream and DMA arena (stage 5 and later) ------------- */
	if (stage >= 5 && native_dbypcie_rc != 0)
		row("[dby-pcie] m5 skipped, the translator stage did not succeed");
	/* Everything below needs the chain up to M5, and only that: M6a's MHI census, M7a's firmware
	 * listing, M7b's partition table and M6b's download are independent of each other, and a failure in
	 * one of them must not silently delete the rest - which is exactly what happened on hardware when
	 * M7a's rc=8 gated M6b out of the boot.  busOk is the one gate; each later stage records its own
	 * verdict and the worst one is what the final row reports. */
	const bool busOk = native_dbypcie_rc == 0;
	if (stage >= 5 && busOk) {
		uint32_t slot = 0, bank = 0, smr = 0, s2cr = 0, bytes = 0;
		uint64_t pa = 0;
		const int m5 = stage5a(&slot, &bank, &smr, &s2cr, &pa, &bytes);
		native_dbypcie_rc = m5 < 0 ? -9 : m5;
	}

	/* ---- 3c0a. [aer] the root complex's own error status, before it is handed any work ------------
	 * M4 put the config window in place and M5 (when it ran) built the passing stream, so the
	 * extended capability chain of the endpoint is readable here and the status registers still hold
	 * what the firmware and this probe left - which the round expects to be zero.  That zero is what
	 * makes the after-bhi row attributable: a bit raised later was raised by the handoff, not by the
	 * boot before it.  Read-only, and it writes nothing (the AER status registers are W1C). */
	if (stage >= 4 && native_dbypcie_rc == 0)
		dby_pcie_aer_dump("baseline");

	/* ---- 3c1. [aspm] the link's L1, off before anything offers the endpoint an image -----------
	 * M5 has just returned and M4's config window is up, so the endpoint's PCIe capability is
	 * readable and writable; the Wi-Fi stack's own thread does not exist yet (it starts at t>=29 s),
	 * which is what makes this the last dby-pcie-side moment before the owner of the handoff
	 * exists.  See aspmShutoff() above for why one row and at most one store, and why Device Control
	 * is only read.  Skipped when M5 failed: a translator that did not come up is a bigger problem
	 * than link power management and the row would be noise. */
	if (stage >= 5 && native_dbypcie_rc == 0)
		aspmShutoff();

	/* ---- 3c1a. [bme] the endpoint's Command register, before the handoff is owned ---------------
	 * Same moment and same gate as the ASPM row above, and for the same reason: M4's config window is
	 * up, M5 has returned, and the Wi-Fi stack's thread (the owner of the handoff) does not exist yet.
	 * One measurement, and at most one store - see dby_pcie_busmaster_fix() for why the store is only
	 * made when Command[2] reads back zero.  Skipped when M5 failed, exactly as the ASPM row is: a
	 * translator that did not come up is the bigger problem and this row would be noise. */
	if (stage >= 5 && native_dbypcie_rc == 0)
		dby_pcie_busmaster_fix();

	/* ---- 3c2. M6k: the inbound window, before the Wi-Fi stack owns the handoff -------------------
	 * Why here and not later: M5 has just built the S2 bypass stream and allocated the 32 MiB arena,
	 * which are the two pieces the window needs (a physical range to cover, and a translator state in
	 * which the endpoint's physical reads reach DRAM); M4 already put the outbound windows in place,
	 * and this file maps kAtuWindow/kDbi per call the same way m6j does, so nothing has to wait for a
	 * global BAR mapping.  Everything after this point that hands the endpoint an image runs from the
	 * ath11k stack's own thread, which starts at t>=29 s - after this probe returns (the ordering the
	 * msiClose comment records) - so this is the last dby-pcie-side point before that owner exists.
	 * m6c would have programmed the window, but dby-wifi>=2 skips m6c, and that skip is exactly the
	 * boot this row is for.  The check runs whether or not m6c will run: a later m6j then reprograms
	 * region 1 with its own image span and its "before" row shows the window already enabled, which is
	 * evidence rather than a change in behaviour. */
	if (stage >= 5 && native_dbypcie_rc == 0 && gDmaArenaPa && gDmaArenaBytes)
		dby_atu_inbound_check(gDmaArenaPa, static_cast<uint64_t>(gDmaArenaBytes));

	/* ---- 3c1b. M5c: the endpoint's real stage-1 window ------------------------------------------
	 * Built here for the reason the [iova] comment below gives: the handoff owner (the ath11k stack's
	 * thread) starts later, and nw_bhi_img_addr() runs under its pm_lock where mapping and allocation
	 * are not allowed.  The range is the whole arena, so the image the stack allocates inside it is
	 * covered whatever offset its first-fit allocator hands out.  kUseS1=false skips it entirely and
	 * the board reports the physical address again. */
	if (stage >= 5 && native_dbypcie_rc == 0 && gDmaArenaPa && gDmaArenaBytes) {
		/* Round 2026-12-07 (lowmap).  The second extent is the stack's low BHI buffer, and its
		 * physical address only exists once lowImgInit() has run - which used to happen in
		 * DbyWifiStack.cpp's boardInit(), 27 s after this probe returns.  So the allocation is
		 * pulled forward here, through that file's own nw_bhi_low_prepare(): one init, one
		 * buffer, and boardInit()'s later call finds it and returns.  Without that buffer (a
		 * build without the stack source, or a boot with dby-wifi<2) nothing is asked and the
		 * table keeps the single arena extent bit for bit. */
		uint64_t lowPa = 0, lowBytes = 0;
		if (wifiOwns && nw_bhi_low_prepare) {
			char lowRow[160];
			const int lowRc = nw_bhi_low_prepare();
			if (nw_bhi_low_pa) lowPa = nw_bhi_low_pa();
			if (nw_bhi_low_bytes) lowBytes = static_cast<uint64_t>(nw_bhi_low_bytes());
			snprintf(lowRow, sizeof(lowRow), "[s1] low buffer prepare rc=%d pa=%llx bytes=%llx", lowRc,
			    lowPa, lowBytes);
			row(lowRow);
		}
		if (lowPa && lowBytes)
			dby_smmu_s1_map(kS1Iova, gDmaArenaPa, static_cast<uint64_t>(gDmaArenaBytes), kLowIova,
			    lowPa, lowBytes);
		else
			dby_smmu_s1_map(kS1Iova, gDmaArenaPa, static_cast<uint64_t>(gDmaArenaBytes), 0, 0, 0);
	}

	/* ---- 3c2b. [iova] the two CSR windows the IOVA window is written through, mapped once -----
	 * nw_bhi_img_addr() runs inside the stack's read_lock_bh(pm_lock), where mapping is not allowed,
	 * so the windows are mapped here, on this thread, and kept for the boot the way the BAR0 window
	 * is.  Nothing is written to the translator here: the region is programmed at the doorbell's
	 * image address, by the half of the boot that owns the handoff (the stack). */
	if (stage >= 5 && native_dbypcie_rc == 0)
		dby_bhi_iova_prepare();

	/* ---- 3d. M6a: the MHI register block (stage 6 and later) ----------------------------- */
	if (stage >= 6 && busOk) {
		uint32_t reglen = 0, bhi = 0, bhie = 0, sts = 0;
		const int m6 = stage6a(&reglen, &bhi, &bhie, &sts);
		if (m6 != 0 && native_dbypcie_rc == 0) native_dbypcie_rc = m6 < 0 ? -10 : m6;
	}

	/* ---- 3e. M7a: what firmware the tablet ships (stage 7 and later) ---------------------- */
	if (stage >= 7 && busOk) {
		const int m7 = stage7a();
		if (m7 != 0 && native_dbypcie_rc == 0) native_dbypcie_rc = m7;
	}

	/* ---- 3e2. M7b: the partition table (stage 9 only) ------------------------------------ */
	/* The name listing is an inventory stage and it prints ten rows in one burst; at stage 10 the
	 * console has to carry the download rows instead, and a capture of exactly that boot showed the
	 * burst costing them - the same capture had a mangled command-line row (tail=o=2), which is the
	 * dropped-character signature.  So the inventory runs at stage 9 and the download boot skips it. */
	if (stage >= 9 && stage < 10) {
		const int m7b = stage7b();
		if (m7b != 0 && native_dbypcie_rc == 0) native_dbypcie_rc = m7b;
	}

	/* ---- 3d3. M6c: the shipped image into the arena and into BHI (stage 10 and later) ----- */
	{
		char gate[120];
		snprintf(gate, sizeof(gate), "[dby-pcie] gate stage=%u busOk=%u rc=%d hooks=%u", (unsigned)stage,
		    busOk ? 1u : 0u, (int)native_dbypcie_rc,
		    (native_ufs_part_read && native_ufs_part_find) ? 1u : 0u);
		row(gate);
	}
	if (wifiOwns) {
		row("[dby-pcie] m6c skipped, dby-wifi owns the handoff");
	} else if (stage >= 10 && busOk) {
		uint64_t pa = 0;
		uint32_t bytes = 0, ee = 0;
		const int m6c = stage6c(&pa, &bytes, &ee);
		if (m6c != 0 && native_dbypcie_rc == 0) native_dbypcie_rc = m6c;
	}

	/* ---- 3e3. M7d: the two FAT partitions' root directories (stage 9 and later) ----------- */
	if (stage >= 9) {
		const int m7d = stage7d();
		if (m7d != 0 && native_dbypcie_rc == 0) native_dbypcie_rc = m7d;
	}

	/* ---- 3d2. M6b: hand the endpoint its SBL (stage 8 and later) ------------------------- */
	/* M6b is the older path that looks for a volume named firmware/firmware_a/firmware_b/modem.  It
	 * must not run at all once M6c exists: at stage 10 it ran after M6c had already handed amss20.bin to
	 * BHI and its own failure verdict overwrote that success (stage=10 rc=9 after a handoff that
	 * worked), and had a volume ever mounted it would have rung the doorbell a second time on an
	 * endpoint that had left PBL.  Stage 10 means M6c. */
	if (stage >= 8 && stage < 10 && busOk) {
		uint64_t pa = 0;
		uint32_t bytes = 0, ee = 0;
		const int m6b = stage6b(&pa, &bytes, &ee);
		if (m6b != 0 && native_dbypcie_rc == 0) native_dbypcie_rc = m6b;
	}
	/* The experiment ends here: the last handoff has returned and nothing below touches the endpoint
	 * again.  Poll the scratch page one final time - the BHIe stage's window, when it ran - read the
	 * receiver's status beside it (the witness that replaces the page on a dby-msi-enable=3 boot, where
	 * a matching write is consumed at the receiver instead of landing), and clear both enables, so a
	 * vector this probe armed is not left armed into XNU.  All three calls are no-ops on a boot that
	 * armed nothing. */
	msiScratchPoll("post");
	imsiStatusPoll("post");
	msiClose();

	/* ---- 4. the controller itself, only when GCC says it is powered ---------------------- */
	if ((poweredGdscr & kGdscPwrOn) == 0) {
		if (stage < 2) native_dbypcie_rc = 1;   /* collapsed: nothing beyond this is safe to read */
		row("[dby-pcie] block gated, parf not read");
		snprintf(line, sizeof(line), "[dby-pcie] stage=%u rc=%d", stage, (int)native_dbypcie_rc);
		row(line);
		return;
	}

	Window parf = {}, dbi = {};
	if (!mapWindow(parf, kParf, kParfSpan)) {
		if (native_dbypcie_rc == 0) native_dbypcie_rc = -3;
		row("[dby-pcie] parf map failed");
		return;
	}
	if (!mapWindow(dbi, kDbi, kDbiSpan)) {
		unmapWindow(parf);
		if (native_dbypcie_rc == 0) native_dbypcie_rc = -4;
		row("[dby-pcie] dbi map failed");
		return;
	}
	const uint32_t sysCtrl = rd(parf.va, kParfSysCtrl);
	const uint32_t ltssm = rd(parf.va, kParfLtssm);
	snprintf(line, sizeof(line), "[dby-pcie] parf sys=%08x phy=%08x refclk=%08x dbi_base=%08x ltssm=%x",
	    sysCtrl, rd(parf.va, kParfPhyCtrl), rd(parf.va, kParfPhyRefclk),
	    rd(parf.va, kParfDbiBase), ltssm);
	row(line);
	unmapWindow(parf);

	/* The DBI identification read is the one that hung alioth with the pipe clock off, so it waits
	 * for the link: link-up means the endpoint is answering and the reference clock is running. */
	const uint32_t elbi = rd(dbi.va, kElbiStatus);
	const bool up = (elbi & kLinkUpBit) != 0;
	uint32_t id = 0;
	unsigned dllla = 0;
	if (up) {
		id = rd(dbi.va, kDbiId);
		dllla = (rd(dbi.va, kDbiLinkStatus) & kDlllaBit) ? 1u : 0u;
	}
	snprintf(line, sizeof(line), "[dby-pcie] link elbi=%08x up=%u dbi=%08x dllla=%u",
	    elbi, up ? 1u : 0u, id, dllla);
	row(line);
	unmapWindow(dbi);

	/* The verdict is read off the dbi= field, never encoded here: 17cb:1101 is QCA6390 and 17cb:1103 is
	 * QCA6490, both ath11k, and the pair decides which firmware set M6 asks for.  rc stays "this stage
	 * completed" so a non-zero rc always means the census stopped somewhere. */
	snprintf(line, sizeof(line), "[dby-pcie] stage=%u rc=%d", stage, (int)native_dbypcie_rc);
	row(line);
}

extern "C" int dby_preload_read_gpu_addon(const uint8_t **out_data, uint64_t *out_size)
{
	if (!out_data || !out_size || !native_ufs_part_find || !native_ufs_part_read) return -1;
	uint32_t lun = 0;
	uint64_t first = 0, blocks = 0;
	if (native_ufs_part_find("preload", &lun, &first, &blocks) != 1 || !blocks) return -2;
	PartitionReader part = {lun, first, blocks};
	FatVolume fat = {};
	if (fat_mount(&fat, blocks * 4096u, partitionRead, &part) != FatOk) return -3;
	FatFile file = {};
	if (fat_open(&fat, "EFI/UniXNU/Payloads/kernel.macho.gpuaddon", &file) != FatOk) return -4;
	if (file.size < 24u || file.size > 48u * 1024u * 1024u) return -5;
	uint8_t *buf = static_cast<uint8_t *>(IOMallocData(file.size));
	if (!buf) return -6;
	if (fat_read(&fat, &file, 0, buf, file.size) != FatOk || memcmp(buf, "NGPUADD2", 8) != 0) {
		IOFreeData(buf, file.size);
		return -7;
	}
	*out_data = buf;
	*out_size = file.size;
	return 0;
}

extern "C" void dby_preload_free_gpu_addon(const uint8_t *data, uint64_t size)
{
	if (data && size) IOFreeData(const_cast<uint8_t *>(data), static_cast<vm_size_t>(size));
}
