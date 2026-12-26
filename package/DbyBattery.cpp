// SPDX-License-Identifier: BSD-2-Clause-Patent
//
// DbyBattery.cpp — the battery iOS sees on DBY-W09 (SM8250 / kona), read off the PM8150B over SPMI.
//
// WHAT THIS FILE IS
//   An IOPMPowerSource whose values come from the PM8150B's gen4 fuel gauge and SMB5 charger. powerd
//   finds every IOPMPowerSource attached to the platform, reads CurrentCapacity/MaxCapacity,
//   IsCharging, ExternalConnected, Voltage, Amperage and BatteryInstalled out of the IORegistry and
//   listens for the message updateStatus() sends; the status bar, the lock-screen charging state and
//   Settings > Battery follow from that. IOPMPowerSource is already in this kernel — llvm-nm on
//   kernel.macho has __ZN15IOPMPowerSource13setPSPropertyEPK8OSSymbolP8OSObject as an external — so
//   this adds no IOKit object to the link.
//
//   The transport is the SPMI arbiter itself, not the audio DSP. The official SM8250 board this port
//   follows (upstream alioth) reads its battery in package/ShengBattery.cpp over PMIC GLINK on an ADSP
//   channel named "PMIC_RTR_ADSP_APPS". That path cannot exist on this tablet: this image has no ADSP
//   stack (AdspProbe, QcomGlink, QcomSmem, QcomSmp2p, QcomQmp and QcomRpmh are in no tree here), no
//   *.mbn ADSP firmware anywhere on the build machine or in the device's own images, and the board's
//   firmware never mentions a PMIC RTR — the stock DTBO for this unit has zero hits for `glink`, `rtr`
//   or `pmic_rr`. What that DTBO does carry, at b01.dts:574-620, is `qpnp,fg { compatible =
//   "qcom,fg-gen4"; }` with blocks at 0x4000/0x4100/0x4200/0x4300, and `qcom,qpnp-smb5` at
//   b01.dts:447-470: the gauge and the charger as plain SPMI peripherals of USID 2 (vendor
//   pm8150b.dtsi:11-13). So this file keeps the official class, the official stats ABI and the official
//   property set, and changes only the bus underneath them.
//
// READ-ONLY UNLESS A GATE SAYS OTHERWISE
//   With every gate absent, the only words this file writes to hardware are observer command words
//   carrying a READ opcode (kOpForms), no request channel is mapped, and the charger's enable bit is
//   read without ever being written. Two gates are the whole exception, each narrow and each listed at
//   the constants it uses: `dby-battery=2` writes the SMB5 input-current block, and `dby-pd=1` opens
//   the PD PHY, watches its receiver, and (owner authorisation 2026-11-30) sends one Get_Source_Cap so
//   this board's source has something to answer - the same control frame at most three times, message
//   ids 0, 1 and 2, each copy carrying the PHY's own retry-3 and after the third nothing more is sent
//   until the tail's own 8 s cadence asks again. That frame is a control message with no data objects
//   and, on its own, moves nothing. What can move the port contract is the answer to it: a
//   Source_Capabilities is now parsed on the spot and answered with one Request (fixed supply, one data
//   object) inside tSenderResponse, and the Accept/PS_RDY pair that follows is waited for and reported.
//   That is the sink side of the negotiation, and it is the whole of it - no Soft_Reset, no Hard_Reset,
//   no PR_Swap or DR_Swap is ever sent, and a Hard Reset received from the source is repaired, never
//   answered.
//
// THE CHARGER SIDE, WHICH IS THIS ROUND (owner authorisation 2026-12-01, AUTHORIZATION.md)
//   A contract that exists only on the wire does not let the tablet charge faster, and the owner
//   authorised exactly six SMB5 charger addresses so that it can: 0x1370 (ICL target), 0x1366 (ICL
//   options), 0x1342 (ICL override), 0x1344 (the byte whose 0x02 the same-model Linux port reads as
//   "9 V allowed"), 0x1643 (watchdog pet) and 0x1042 (charge enable - READ ONLY here, never written).
//   The four ICL addresses are written once per contract, in the authorisation's order, in the PS_RDY
//   branch of pdHandshake() and nowhere else: PS_RDY is the only frame that says the source adopted
//   this sink's Request. A step that fails ends the sequence and rolls it back, and a received Hard
//   Reset rolls the same sequence back, because a source that restarted the port is not one whose 9 V
//   permission should stay up. That is a change to the charging contract and it is deliberate, so the
//   sentence every earlier revision ended this block with is now false and this is where it says so:
//   this file CAN move the contract. What stays true is the scope - one contract per boot, entered
//   only after PS_RDY, re-entered only behind a fresh PS_RDY after a rollback, never above what the
//   source's own PDO offers, and rolled back on a reset.
//   0x1344 is 0x02 only for a contract at or above 8.5 V. A 5 V contract writes 0x00 to the same byte
//   instead of skipping it (r22): the byte can already hold 0x02 from an earlier contract, so "leave it
//   alone" would run a 5 V limit behind a 9 V permission.
//   The SMB5 watchdog is fed rather than merely left alone: one 0x1643 = 0x01 per report cycle, at least
//   kPetIntervalMs (30 s) apart, behind the health gate the record demands ("do not add a timer-only
//   PMIC write"). The pet is skipped when no report has ever completed its reads, the temperature byte
//   did not answer or reports too hot, no cable is in, the charge-enable byte is not one of the two
//   values the authorisation names, the write path is not this EE's, or 0x1344 is standing with no
//   contract behind it. The spacing has its own constant since r21: tying it to the 60 s report is what
//   let two skipped reports leave the watchdog unfed for 180 s against a ~128 s cutoff. The
//   meaning of 0x1344 = 0x02 and of 0x1643 = 0x01 comes from the same-model Linux port this area's
//   record already carries - not from a vendor driver in this tablet's tree, and not from a
//   measurement on this unit.
//
// NO NUMBER IS INVENTED
//   A field that did not answer is absent from the published dictionary and -1 in
//   native_battery_stats[], never 0. IOPMPowerSource::init() creates only the OSSymbols: the properties
//   dictionary starts empty and updateStatus() publishes exactly the keys that were set, so omitting a
//   setter is how "unknown" is said, and it is what makes this rule implementable. One key the official
//   driver sets is published as upstream's own unknown instead of dropped: TimeRemaining is set to
//   0xffff, exactly what ShengBattery.cpp:105-106 does when the gauge gave no minutes. The rest stay
//   out because reading them here would mean writing to the PMIC. Temperature, DesignCapacity and the
//   full/raw mAh pair all live in the gen4 gauge's interleaved SRAM behind fg_sram_read()
//   (qpnp-fg-gen4.c:874-878 and :913-917), and AdapterDetails because the charger facts readable
//   without a write are USBIN_PLUGIN, POWER_PATH_STATUS, USBIN_CMD_IL and the ICL status bytes - a
//   cable, whether it feeds the board, whether its input is suspended and how hard it may pull - but
//   not a family code, watts or current; an empty adapter dictionary is worse than none. The health
//   bits the status rule needs are plain registers and are read (smb5-reg.h:56/:57).
//
// WHAT DECIDES "CHARGING"
//   Not this file. It is the compiled branch of smblib_get_prop_batt_status() in this tablet's own
//   kernel - Huawei's, because arch/arm64/configs/merge_kona_defconfig:5912 sets
//   CONFIG_HUAWEI_POWER_EMBEDDED_ISOLATION=y - which reads usb_present, input_suspend, the charge-enable
//   votable and the battery health, and does not look at the SMB5 3-bit regulation stage at all
//   (drivers/power/supply/qcom/smb5-lib.c:2111-2162). ExternalConnected is that file's usb_online
//   (:3556-3560), FullyCharged its charge_done (:2549) gated on being plugged, with upstream's
//   ShengBattmgr.c:158 percent==100 term.
//
// BOOT ARGUMENT
//   `dby-battery=1` starts the service (package/BatteryProbe.cpp) read-only; `dby-battery=2` also
//   lets it write the USBIN input-current registers: it measures what the cable gives before it
//   arms anything, arms only a value from the vendor's own table, and puts HW_AUTO_MODE back if the
//   hardware says the source refused. Absent, or 0, that file returns
//   before mapping anything and the image behaves exactly like today's. The name is this board's dby-
//   convention (dby-bl, dby-pa) rather than the handover's `sheng-battery`, measured against the
//   1000-byte command-line cap in core/scripts/unixnu/payload.py:35 — see board.toml's comment on the
//   argument for the byte count.
//
//   `dby-pd=1` is a second gate, parsed separately and deliberately narrower than the tier above, and
//   it is the only thing in this file that writes the PD PHY (USID 2 peripheral 0x17, window 0x1700).
//   It opens the block in the vendor's own pd_phy_open() order - EN_CONTROL 0x46 cleared then set,
//   FRAME_FILTER 0x4C = 0x21, the receive buffer released with 0x4B = 0 - polls RX_ACKNOWLEDGE 0x4B for
//   a waiting token, and then sends a Get_Source_Cap (a control frame, no data objects) up to
//   kPdTxAttempts = 3 times, message id 0, 1 and 2, and takes whatever the source answers during an
//   eight-second tail in which the same control frame is re-sent once, at 4 s. A
//   Source_Capabilities received in that window is parsed and answered once with a Request - one data
//   object, the four bytes at 0x62..0x65, which are the only write this round adds - and the
//   Accept/PS_RDY pair that follows is followed to the end; a Reject or a Wait is recorded and the
//   source is left to send its capabilities again. Soft_Reset and Hard_Reset are never sent, and a Hard
//   Reset received from the source is repaired rather than answered. The block's interrupt pair
//   0x10/0x18 is read twice plus once per answered frame - before the open, when the tail closes, and
//   right after every Request that leaves - and never written, so the one history that predates this
//   boot - a latched edge, i.e. proof the PHY's front end was alive at some point - survives instead of
//   being cleared by it.
//   After that last copy it reads the Type-C port's own state once - VBUS, CC attach, the Rp the source
//   advertises, the attach state machine and the legacy-cable bits, every one of them a status byte that
//   driver tree only ever reads - because a port with no PD engine behind it and a PD source that will
//   not answer look identical from the PHY's side. Absent or 0, that window is not written at all and
//   the boot reads exactly like the 2026-11-30 probe.
//   The cost is not free and is not deferred: this file's two one-shots run synchronously inside
//   bsd_autoconf() (see pdphyGetSourceCap()'s doc comment), so a boot with this gate reaches userland
//   roughly 13 s later than one without it - 3.2 s of listening, up to 1.5 s of transmit attempts, and
//   the 8 s tail. That price is taken once per boot, and the window is sized for a cable that is
//   already attached when the boot starts.
//
// WHERE THE RESULT IS VISIBLE
//   native_battery_stats[16], the official ABI, is what powerd and the IORegistry consumers read.
//   The array does have the official printer in this image, and that was re-measured on 2026-11-14:
//   llvm-ar t on build/boot-progress/libBootProgress.a lists AdspFirmware.o, BootFaultProbe.o,
//   BootLog.o, BootProcessProbe.o, BootProgress.o, BootUiTraceProbe.o, BootWatchdogPolicy.o,
//   FatVolume.o and QcomMdt.o, and scripts/build-boot-progress.py:115 compiles BootLog.c into it, so
//   BootLog.c:1083 reads this array and renders the `[battery]` row. The 2026-11-06 reading (five
//   objects, no BootLog.o, and a script that never names BootLog.c) was taken against the working
//   branch this port grew up on, before feat(repo) eada6c5 carried that tree into the repository; it
//   is kept in the record as history, not as the shape of this image.
//   Two slots do not carry upstream's meaning and the row says so: [14] holds the stacked
//   shadow|range refusal counts and [15] holds noApid|noMap, both 16 bits per half (written where the
//   sample loop fills the array), where upstream's labels for those two slots are the dropped|ignored
//   pair and the send-refusal count this transport does not have. BootLog.c's row names them why/why2
//   for that reason. Everything else is upstream's index meaning (ShengBattery.cpp:34-37), re-pointed
//   at this transport and listed where it is written.
//   This file's own rows go out through kprintf as well. Why kprintf and not IOLog is a measurement,
//   not a preference: the 2026-11-06 USB capture carried 418 lines, every [touch] and [pa] kprintf row
//   in it, and not one IOLog-family row anywhere - this
//   board's COM4 mirrors kprintf only. Census and per-sample detail therefore goes to kprintf, on the
//   console this board has carried since the 2026-11-05 round (board.toml:221 `serial=3`; the host
//   reader must set DtrEnable/RtsEnable).
//
// UNVERIFIED — read this before believing any of the above
//   * No battery row has reached a console yet. The 2026-11-06 boot did carry `dby-battery=1` and
//     printed nothing battery-shaped, which the sink finding above explains - every line this file
//     wrote went to IOLog, and IOLog does not reach COM4 - so that boot answers nothing about the
//     PMIC in either direction. The neighbouring path has run: package/DbyTouch/DbyTouch.cpp
//     dbyPmicUp/dbyPmicRead drives this exact observer engine, on this exact tablet, from XNU, for the
//     PON and GPIO6 reads. What has never been read on this board is the arbiter's core/cnfg table
//     windows, or any channel of a fuel-gauge PPID.
//   * The APIDs are whatever firmware left in the map at hand-off, and `qcom,ee = <0>` (kona.dtsi:3492)
//     is the DT's claim about this EE, not a measurement. The ownership table is what makes a mismatch
//     visible, which is why census() reports it rather than trusting it.
//   * The command-word spelling is derived, not guessed — see kOpForms. Whether firmware leaves this
//     EE's observer channels usable at this boot stage is what the first boot answers; the ladder costs
//     at most three timeouts on one byte, ends that cycle, and is walked again by the next one.
//   * Every decode constant is quoted from the vendor driver for this PMIC and has not been compared
//     against Android's reading of the same registers on this unit. The range gates are the guard
//     against that being silently wrong.
//
// Sibling references, all in the same force-loaded archive: the volatile 32-bit MMIO read is
// package/CpuFreqProbe.cpp:53; the window mapping is CpuFreqProbe.cpp:78-84 (IODeviceMemory::withRange
// then map(kIOMapAnywhere | kIOMapInhibitCache), kept for the life of the boot); the entry point and
// the class-registration sequence are package/BatteryProbe.cpp, copied from upstream's
// package/BatteryProbe.cpp.

#include <IOKit/IOService.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/pwr_mgt/IOPM.h>
#include <IOKit/pwr_mgt/IOPMPowerSource.h>
#include <IOKit/pwr_mgt/IOPMPrivate.h>   // kIOPMSetValue (:156), kIOPMSetACAdaptorConnected (:160)
#include <IOKit/pwr_mgt/RootDomain.h>    // IOPMrootDomain::receivePowerNotification (:266)
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSSymbol.h>
#include <libkern/libkern.h>   // snprintf(): the report's stage row is formatted into a fixed buffer
#include <pexpert/pexpert.h>
#include <kern/clock.h>   // mach_absolute_time()/absolutetime_to_nanoseconds(): the report's clock

// The official ABI. Declared, not defined: package/BootProgressStubs.c:209 holds the one weak
// definition this tree gives every native_* stats array, package/BootLog.c:108 reads it as int32_t[16],
// and AppleARMBacklight.cpp:54 and upstream's ShengBattery.cpp:34 are extern-only for the same reason.
extern "C" {extern volatile int32_t native_battery_stats[16];}
// The panel's stage ring (declared in kern/boot_progress.h, defined at package/BootProgress.c:682).
// Declared by hand and weak for the two reasons package/BootLog.c:43 records: the header turns this call
// into an empty macro unless the tree defines XNU_BOOT_PROGRESS, so the far side of the boundary is
// spelled out here instead; and a boot whose BootProgress.c is not linked must lose the row, not the
// boot. extern "C" because the definition lives in a .c file - a mangled reference would resolve to
// nothing, and a null-address skip is the kind of failure that reads exactly like success.
extern "C" void boot_progress_stage(const char *text) __attribute__((weak_import));
// The board log's export channel, defined at package/BootLog.c:305 and called today only by the Metal
// plugin's pipeline-cache export (drivers/Adreno740/NativeAdrenoPublish.cpp:811). Declared by hand and
// weak for the same two reasons as the stage ring above: the definition lives in a .c file, so a
// mangled reference would resolve to nothing, and a boot that does not link BootLog.c must lose the
// row, not the boot. The signature is that caller's, copied verbatim: it is one half of an ABI whose
// other half is the blob layout the replay in BootLog.c reads back.
extern "C" int boot_log_export_put(uint32_t generation, uint32_t total, uint32_t offset,
                                   const void *data, uint32_t size) __attribute__((weak_import));
namespace {

// ---- the arbiter, from the vendor DT ---------------------------------------------------------------
//
// PM8150B (USID 2) is reachable only through the SPMI PMIC arbiter. The windows are verbatim from
// arch/arm64/boot/dts/vendor/qcom/kona.dtsi:3523-3529: "core" 0x0c440000 +0x1100,
// "chnls" 0x0c600000 +0x2000000, "obsrvr" 0x0e600000 +0x100000, "intr" 0x0e700000 +0xa0000,
// "cnfg" 0x0c40a000 +0x26000. `chnls`, the request-side engine, stays unmapped unless a write tier
// asks for it: with dby-battery=1 every word this file sends carries a read opcode. Under
// dby-battery=2 it maps the USBIN input block and the MISC block, the two peripherals the vendor's own
// input-current path writes; under dby-pd=1 it also maps the PD PHY block, because enabling that block
// is a write. Three windows at most, and each only after the ownership table says this EE holds that
// channel's write path.
constexpr uint64_t kCoreBase = 0x0C440000ull, kCoreSize = 0x1100ull;   // kona.dtsi:3484
constexpr uint64_t kCnfgBase = 0x0C40A000ull;
// The DT declares 0x26000 for cnfg (kona.dtsi:3488); the ownership table read here ends at
// 0x700 + 4*512 = 0xEFC, so one page is the whole requirement and mapping less than the DT declares is
// intentional.
constexpr uint64_t kCnfgSize = 0x1000ull;
constexpr uint64_t kObsBase = 0x0E600000ull, kObsSize = 0x100000ull;   // kona.dtsi:3527 "obsrvr"

// The request side, from the same node: "chnls" is kona.dtsi:3526 and spmi-pmic-arb.c binds it as
// wr_base (:1234-1236). A write is pmic_arb_write_cmd() (:391-446) and its order is not negotiable:
// the channel offset is 0x10000 * apid for PMIC_ARB_CHANNEL_RW (pmic_arb_offset_v5, :1013) after the
// write_ee check at :1007-1011 returns -EPERM for any other EE; the data byte goes to WDATA0 first,
// packed little-endian into a u32 by pmic_arb_write_data() (:232-239); only then the command word at
// +0x00; and the DONE poll runs on that same request channel (:243-275). CMD/STATUS/RDATA keep the
// offsets the observer side already uses (:26-32), WDATA0 is 0x10.
constexpr uint64_t kChnlsBase = 0x0C600000ull;
constexpr uint64_t kChnlsRegionSize = 0x2000000ull;   // the chnls window size the dts gives
constexpr uint32_t kChnlsSize = 0x100ull;      // one channel: CMD 0x00 through WDATA1 0x14
constexpr uint64_t kRwStride = 0x10000ull;     // 0x10000 * apid (spmi-pmic-arb.c:1013)
constexpr uint32_t kRegWdata0 = 0x10u;         // PMIC_ARB_WDATA0 (:29)

// The v5 APID -> PPID map and the per-APID write-EE table (all drivers/spmi/spmi-pmic-arb.c):
//   0x900 + 4*n  pmic_arb_apid_map_offset_v5, :1113-1116
//   0x700 + 4*n  SPMI_OWNERSHIP_TABLE_REG,    :50
constexpr uint32_t kApidMapBase = 0x900u, kOwnershipBase = 0x700u;
constexpr uint32_t kRegVersion = 0x0000u;          // PMIC_ARB_VERSION, :20
constexpr uint32_t kVersionV5Min = 0x50000000u;    // PMIC_ARB_VERSION_V5_MIN, :23
constexpr uint32_t kVersionMaxExclusive = 0x70000000u;
constexpr uint32_t kPpidMask = 0xFFFu;             // PMIC_ARB_PPID_MASK, :97
constexpr uint32_t kPpidShift = 8u;                // ppid = (regval >> 8) & PMIC_ARB_PPID_MASK, :917
constexpr uint32_t kApidIrqOwnerBit = 1u << 24;    // PMIC_ARB_CHAN_IS_IRQ_OWNER, :46 / :918
constexpr uint32_t kWriteEeMask = 0x7u;            // SPMI_OWNERSHIP_PERIPH2OWNER, :51
constexpr unsigned kMaxApids = 512u;               // PMIC_ARB_MAX_PERIPHS, :92

// Observer-channel geometry: 0x10000 * ee + 0x80 * apid (spmi-pmic-arb.c:1000-1004) with
// CMD/STATUS/RDATA0 at 0x00/0x08/0x18 (:27, :29, :32); STATUS DONE is bit 0 and
// FAILURE|DENIED|DROPPED are bits 1..3 (:55-58).
constexpr uint32_t kObsEeStride = 0x10000u, kObsApidStride = 0x80u;
constexpr uint32_t kRegCmd = 0x00u, kRegStatus = 0x08u, kRegRdata0 = 0x18u;
constexpr uint32_t kStatusDone = 1u << 0, kStatusErrorMask = 0xeu;
// The vendor's own wait is "u32 timeout = PMIC_ARB_TIMEOUT_US" (:93, which is 1000) decremented once
// per readl_relaxed(), with udelay(1) between the reads (:247-283): one millisecond of polling per
// transaction. The 200000 free-running reads this file used instead are not in that shape, and on a
// silent engine they held this service's timer thread - which is the default work loop, shared with
// every other driver - for hundreds of milliseconds per cycle.
constexpr unsigned kPolls = 1000u;

// The EE the DT says the AP is (kona.dtsi:3492 `qcom,ee = <0>`), used only to prefer this EE's own
// APID when a PPID is mapped more than once — pmic_arb_read_apid_map_v5's "First PPID mapping or one
// for this EE" (spmi-pmic-arb.c:930-932).
constexpr unsigned kOwnEe = 0u;

// ---- the peripherals this service reads ------------------------------------------------------------
//
// PPID = (USID << 8) | (peripheral address >> 8) — spmi-pmic-arb.c:977 (v2) and :996 (v5). USID 2 and
// the block addresses are vendor pm8150b.dtsi: :11-13 (`qcom,pm8150b@2`), :97-98 (charger 0x1000),
// :138 (0x1200), :157-158 (usb 0x1300), :310-312 (fg-batt-soc 0x4000), :336 (batt-info 0x4100).
constexpr uint32_t kPmicUsid = 2u;
constexpr uint32_t kPpidChgr = (kPmicUsid << 8) | 0x10u;      // 0x210 SMB5 charger
constexpr uint32_t kPpidPdet = (kPmicUsid << 8) | 0x12u;      // 0x212 monitor / presence block
constexpr uint32_t kPpidUsb = (kPmicUsid << 8) | 0x13u;       // 0x213 USBIN
constexpr uint32_t kPpidDcdc = (kPmicUsid << 8) | 0x11u;      // 0x211 DCDC (smb5-reg.h:12)
constexpr uint32_t kPpidFgSoc = (kPmicUsid << 8) | 0x40u;     // 0x240 fg-batt-soc
constexpr uint32_t kPpidFgInfo = (kPmicUsid << 8) | 0x41u;    // 0x241 fg-batt-info
// AICL_CMD_REG is MISC_BASE 0x1600 + 0x44 (smb5-reg.h:14 and :528), so the peripheral that carries
// it is USID 2's 0x16. It is the second of the three peripherals this file is allowed to write; the
// third is the PD PHY at 0x17, behind its own dby-pd gate and with a one-register write set.
constexpr uint32_t kPpidMisc = (kPmicUsid << 8) | 0x16u;      // 0x216 MISC (AICL_CMD_REG lives here)
// TYPEC_BASE is 0x1500 (smb5-reg.h:16), so the sink-status byte is USID 2's 0x15 + 0x06
// (TYPE_C_SNK_STATUS_REG, smb5-reg.h:352).  It is read, never written: the first thing
// smblib_set_icl_current() does is return without configuring a limit when that byte says a
// debug-accessory sink (smb5-lib.c:1498-1500), so no software ICL is legal until it is known.
constexpr uint32_t kPpidTypec = (kPmicUsid << 8) | 0x15u;     // 0x215 TYPEC (read only)
constexpr uint8_t kAdTypecSnkStatus = 0x06u;
constexpr uint8_t kSnkDamMask = 0x70u;  // SNK_DAM_MASK GENMASK(6,4), smb5-reg.h:354

// ---- the port's own state, read-only (the dby-pd=1 row) --------------------------------------------
//
// Why these bytes and no others. Two boots in a row stored three Get_Source_Cap frames and read back
// `ack=0x00 status=0x00`, and the one-shot 0x4A read on that path returned 0x00, which removed the last
// instrumented explanation of the silence. What no row carries is the PORT: a Type-C socket that
// presents +5 V and an Rp but has no PD policy engine behind it - a laptop's USB-C port, a 5 V-only
// adapter - is a legal BC1.2 source and never sends Source_Capabilities, and nothing read above can
// tell that apart from a PD source that is refusing to answer. These bytes are that question, and they
// are all status: smblib_dump_registers() prints 0x1506..0x151B as "TYPEC Status" and 0x1542..0x1572 as
// "TYPEC Config" (smb5-lib.c:3832-3836), and every write this driver makes in the block is on the
// Config half - TYPE_C_MODE_CFG_REG 0x44 (:6880, :9513-9529, :11307), TYPE_C_VCONN_CONTROL_REG 0x46
// (:2296-2314), CCOUT/SBU/CRUDE_SENSOR/DEBOUNCE/EXIT_STATE. Each read below is a plain smblib_read():
//   0x06 TYPE_C_SNK_STATUS_REG           smblib_get_prop_ufp_mode() smb5-lib.c:6011-6016
//   0x09 TYPE_C_STATE_MACHINE_STATUS_REG typec_attach_detach_irq_handler() :10032-10039
//   0x0B TYPE_C_MISC_STATUS_REG          smblib_get_prop_typec_mode() :6096-6102, the same handler
//                                        :10044-10049, and the orientation getter :5978-5986
//   0x0D LEGACY_CABLE_STATUS_REG         typec_src_insertion() :9461-9468 and, on every call,
//                                        smblib_get_charge_current() :7316-7321 (a power-supply getter)
// None of the four is read-clear on that evidence: the driver re-reads the attach and misc bytes on
// every attach event and the legacy byte on every property read, which is only sound for bytes a read
// leaves where they were. 0x08 TYPE_C_SRC_STATUS_REG is the DFP mirror of 0x06 and is not read - on a
// cable in this port the vendor only consults it to name what was plugged into a powered port.
//
// Bits, from smb5-reg.h in the lineage-20 revision of this driver (fetched 2026-12-01; the Huawei
// tree's copy carries the same macros at other lines):
//   0x06 DETECTED_SRC_TYPE_MASK GENMASK(6,0) :348. The decode is one-hot, the switch
//        smblib_get_prop_ufp_mode() runs (:6018-6033): SNK_RP_STD_BIT BIT(3) :353 = Rp default USB,
//        SNK_RP_1P5_BIT BIT(2) :354 = 1.5 A, SNK_RP_3P0_BIT BIT(1) :355 = 3 A, SNK_RP_SHORT_BIT BIT(0)
//        :356 = a non-compliant source, and SNK_DAM_500MA/1500MA/3000MA BIT(6..4) :350-352 = the
//        debug-accessory currents the same switch reports as "default".
//   0x09 TYPEC_ATTACH_DETACH_STATE_BIT BIT(5) :371, the state machine's own "attached" - the bit
//        typec_attach_detach_irq_handler() branches on. Bits 3:0 are its state number; the only value
//        this header names is TYPEC_ATTACHWAIT_SRC 0x05 :372, so they are printed, not decoded.
//   0x0B CC_ATTACHED_BIT BIT(0) :380, CC_ORIENTATION_BIT BIT(1) :379, SNK_SRC_MODE_BIT BIT(6) :376
//        (set = the port is a source/DFP, clear = a sink/UFP), TYPEC_VBUS_ERROR_STATUS_BIT BIT(4) :377.
//   0x0D TYPEC_LEGACY_CABLE_STATUS_BIT BIT(1) :383, TYPEC_NONCOMP_LEGACY_CABLE_STATUS_BIT BIT(0) :384.
//        This is the pair PD hangs on in the vendor's own path: typec_src_insertion() sets
//        chg->ok_to_pd = false for a legacy cable (:9468-9473) and the PD policy engine is gated on
//        ok_to_pd (:6357), so a legacy cable cannot reach a PD contract at all.
//
// Three things are deliberately NOT read here. 0x48/0x4A/0x4B and the FIFO belong to the PD PHY window
// above; its stage B/C poll owns them, and 0x4B in particular is not touched because whether reading it
// consumes a token is still unmeasured - a read here would race the poll that follows. The TYPEC block's
// own interrupt bytes (0x1510 INT_RT_STS, 0x1512 INT_SET, 0x1513 INT_CLEAR) are not read: the driver
// consumes them only as edge-triggered interrupts (qpnp-smb5.c:4607-4633 names all eight), their level
// semantics for "VBUS present" are documented nowhere in this tree, and VBUS presence has a byte that
// IS documented - USBIN_PLUGIN_RT_STS_BIT, which this file already reads every cycle. 0x44 TYPE_C_MODE_CFG
// is a command register (the role switch) and is out of bounds twice over.
constexpr uint8_t kAdTypecStateMachine = 0x09u;   // TYPE_C_STATE_MACHINE_STATUS_REG
constexpr uint8_t kAdTypecMiscStatus = 0x0Bu;     // TYPE_C_MISC_STATUS_REG
constexpr uint8_t kAdTypecLegacyCable = 0x0Du;    // LEGACY_CABLE_STATUS_REG
constexpr unsigned kTypecAttachDetachBit = 5u, kTypecSnkSrcModeBit = 6u;
constexpr unsigned kTypecCcOrientationBit = 1u, kTypecCcAttachedBit = 0u;
constexpr unsigned kTypecLegacyCableBit = 1u, kTypecNonCompliantCableBit = 0u;
constexpr uint8_t kTypecDetectedSrcMask = 0x7Fu;
constexpr uint8_t kTypecRpStd = 0x08u, kTypecRp1p5 = 0x04u, kTypecRp3p0 = 0x02u, kTypecRpShort = 0x01u;
constexpr uint8_t kTypecDam500 = 0x40u, kTypecDam1500 = 0x20u, kTypecDam3000 = 0x10u;
// The PD PHY. This unit's vendor DTBO carries it as its own node rather than as the second reg of
// typec@1500: `qcom,usb-pdphy@1700 { compatible = "qcom,qpnp-pdphy"; reg = <0x1700 0x100>; }` with
// its eight interrupts on peripheral 0x17 offsets 0x00..0x07, and the census below shows that
// peripheral mapped and owned by this EE. The downstream driver (drivers/usb/pd/qpnp-pdphy.c) and
// the upstream one (qcom_pmic_typec_pdphy.c) use the same offsets from that base, so the numbers
// are not a guess; what is still unproven is that this unit's firmware drove the block at all.
//
// Only three bytes are read by the census probe, and the choice is deliberate. 0x40 MSG_CONFIG is the
// byte the upstream driver reads and rewrites (spec revision in bits 1:0, power role bit 2, data role
// bit 3), so a read is known harmless. 0x44 TX_CONTROL is read back by the upstream driver as a delay.
// 0x46 EN_CONTROL tells whether anything enabled the block. 0x48/0x4A only mean something inside the
// message interrupts, and 0x60/0x62/0x80 are the FIFO window whose reads can move a pointer. None of
// those are touched by the probe.
//
// `dby-pd=1` (owner authorisation 2026-11-30) widens that list in two stages - the vendor open
// sequence, then the frame - and the list below is the complete set of bytes this file may ever touch
// in this window:
//   read  0x10 INT_RT_STS        dby-pd=1 only: at the very start of pdphyListen(), again when its
//   read  0x18 INT_LATCHED_STS   tail closes, and a third time right after a Request leaves (see
//                               pdTxLatchRow()). Nothing in this file writes either byte, and the
//                               block's INT_SET_TYPE (0x11), INT_LATCHED_CLR (0x14) and the two
//                               configuration bytes beside them (0x15/0x16) are outside the span below
//                               entirely - a clear would destroy the one piece of history that outlives
//                               this boot's own listening. spmi-pmic-arb.c:655-664 is the offset table
//                               that names all four; see their constants for the read.
//   read  0x40 MSG_CONFIG       by the census, and again before the transmit stage rewrites it.
//   write 0x40 MSG_CONFIG       dby-pd=1 only, one value and only when bits 3:0 are not already
//                               0b0001: the byte with bits 3:0 replaced by 0b0001 (spec revision 1 =
//                               PD 2.0 in bits 1:0, power-role bit 2 and data-role bit 3 clear = sink).
//                               Written as a read-modify-write so bits 7:4 keep the firmware's values.
//                               The owner authorised this write explicitly on 2026-12-02, which
//                               withdraws the review's S4 ("0x40 is outside the write set"); the shape
//                               the authorisation requires is the shape this line already has, and it
//                               is worth stating because it is the whole difference between an allowed
//                               revision fix and a rewrite of somebody else's role bits: read the byte,
//                               replace bits 3:0, keep bits 7:4 exactly as read, and do not store at
//                               all when those four bits already hold 0b0001 (pdShape() below).
//   read  0x44 TX_CONTROL       by the census only; the transmit stage writes it without reading it
//                               back, because the vendor driver uses a read there as a delay rather
//                               than as a value and the store's verdict is the arbiter's DONE.
//   write 0x44 TX_CONTROL       dby-pd=1 only, two values: 0 (quiesce the transmitter) and the one
//                               frame control this file ever asks for.
//   read  0x46 EN_CONTROL       before the enable, and after each of the two stores.
//   write 0x46 EN_CONTROL       dby-pd=1 only, two store values and no others: the byte with
//                               CONTROL_ENABLE cleared (the driver's `0x46 = 0` step, kept as a
//                               read-modify-write because the other seven bits are not ours to name),
//                               then the same byte with bit 0 set (CONTROL_ENABLE).
//   write 0x42 TX_SIZE          dby-pd=1 only, two values: 0x01 = header (2 bytes) + data objects (0)
//                               - 1, the size of every control message this file sends, and 0x05 =
//                               header (2) + one data object (4) - 1, the size of the one Request. The
//                               ADDRESS is unchanged - 0x42 was written before this round and is still
//                               the only size register - and the two values are the two frame classes:
//                               a control frame and a frame with exactly one data object. The second
//                               value therefore needed a second call site; it did not need a new
//                               address.
//   write 0x60/0x61 TX_HEADER   dby-pd=1 only, the two header bytes of the frame.
//   write 0x62..0x65 TX_DATA    dby-pd=1 only, the four bytes of the one data object this file ever
//                               sends: the Request's RDO, little endian, low byte first. These four
//                               addresses are the only write this round adds and they exist for exactly
//                               one message type; 0x66 and above stay out, because no frame here carries
//                               a second data object.
//   read  0x48 RX_SIZE          only after 0x4B says a frame is latched, and only to learn how many
//   read  0x4A RX_STATUS        FIFO bytes to take and what the block thought of the frame. 0x4A is
//                               also read exactly once more, after every poll has finished, on the one
//                               path where the frame was stored but no token ever appeared: there it
//                               distinguishes "the block did latch something and reading 0x4B cleared
//                               it" from "nothing arrived". Outside those two uses they mean nothing,
//                               which is why the census never reads them.
//   read  0x4B RX_ACKNOWLEDGE   bit 0 = RX_BUFFER_TOKEN, "a message is waiting". The driver CONSUMES
//                               the token by writing 0 after it has taken the message.
//   write 0x4B RX_ACKNOWLEDGE   0x00 only, and only after the frame (or a stale one) has been taken.
//   read  0x4C FRAME_FILTER     before the write, so the original receiver policy is on the row.
//   write 0x4C FRAME_FILTER     dby-pd=1 only, one value: 0x21 = EN_SOP | EN_HARD_RESET, the vendor
//                               sink open's own filter. The bits are enables, so a clear one DROPS that
//                               frame type - and every Source_Capabilities a sink is sent is SOP.
//   read  0x80..0x9d RX_BUFFER  the FIFO body, at most 30 bytes, and only for a frame whose token was
//                               taken above. Reading it moves the read pointer, so it is read once per
//                               token, never by the census, and never from a larger size than 30.
// Everything else is out of bounds by construction. 0x62..0x65 is the one data object of the one
// Request and is written only on that path; 0x66 and above stay out because no frame here has a second
// object. 0x4E BIST stays untouched, and no register outside the
// 0x40..0x9d span above is read or written by any gate. None of the ten transmit bytes is read back
// after its store: the vendor driver's send path only writes them, a read of the FIFO header has no
// documented effect, the store's own verdict is the arbiter's DONE status (which writeByte returns),
// and the frame's verdict is the answer row. A silent answer has three histories and the row now names
// the one it can: the frame never left, the source did not understand it, or the poll's own read of
// 0x4B consumed the token it was waiting for - which is why that path reads 0x4A once, after polling
// has stopped, and prints it beside the last 0x4B value.
constexpr uint32_t kPpidPdphy = (kPmicUsid << 8) | 0x17u;    // 0x217 PD PHY
constexpr uint8_t kAdPdMsgConfig = 0x40u, kAdPdTxSize = 0x42u;
constexpr uint8_t kAdPdTxControl = 0x44u, kAdPdEnControl = 0x46u;
constexpr uint8_t kAdPdRxSize = 0x48u, kAdPdRxStatus = 0x4Au;
constexpr uint8_t kAdPdRxAcknowledge = 0x4Bu, kAdPdFrameFilter = 0x4Cu;
constexpr uint8_t kAdPdTxBufferHdr = 0x60u, kAdPdTxBufferHdrHi = 0x61u;
// 0x62..0x65: the four bytes of the ONE data object this file ever sends - the Request's RDO, little
// endian, low byte first. 0x62 is also the third header byte: the block's transmit FIFO is
// header-then-object with no padding, which is what makes TX_SIZE 5 = (2 + 4) - 1 for that frame.
constexpr uint8_t kAdPdTxBufferData = 0x62u;
constexpr uint8_t kAdPdRxBuffer = 0x80u;
// The block's interrupt page, at the four offsets every QPNP sub-block lays its interrupts out at,
// quoted from the arbiter's own decoder (spmi-pmic-arb.c:655-664):
//   0x10 INT_RT_STS       real-time level: what is pending NOW.
//   0x11 INT_SET_TYPE     the edge/level CONFIGURATION of each bit. Not a status byte, and the one this
//                         file used to read here. A bit set in it says how that interrupt is armed, not
//                         that it ever fired, which is why the row carried no diagnostic value.
//   0x14 INT_LATCHED_CLR  write-1-to-clear. NEVER written by any gate: one store there erases exactly
//                         the history the other two reads exist to recover.
//   0x18 INT_LATCHED_STS  the latched status - the byte this row was always meant to read.
// The pair this file reads is therefore 0x10 and 0x18. 0x11, 0x14, 0x15 and 0x16 are configuration or
// clear registers and are written by nothing here, at any gate.
//
// What they buy is the one fact no other row can produce. 0x18 is a LATCH: a bit set there says the
// PHY heard that event at some point since the last clear, which is a statement about the analog front
// end having been powered and working, independent of when this file happens to be listening. So
//   lat != 0                      -> the PHY has heard something; the "vdd-pdphy was never up"
//                                    explanation for a silent frame is excluded, and the silence is
//                                    either a source that does not speak PD or a dead transmitter.
//   lat == 0 && rt == 0 && still no frame after a hot-plug -> the PHY most likely had no power or no
//                                    receiver at all, and the frame rows describe a block that could
//                                    not have answered anything.
//   rt  != 0                      -> an event is pending right now, i.e. something just happened.
// The bit-to-name mapping below comes from the DT node's IRQ order (eight interrupts on <0x2 0x17 n>)
// and is inferred, not measured one name at a time.
constexpr uint8_t kAdPdIntRtSts = 0x10u, kAdPdIntLatchedSts = 0x18u;
constexpr unsigned kPdIntBits = 8u;
constexpr uint8_t kPdEnControlEnableBit = 0u, kPdRxBufferTokenBit = 0u;
// FRAME_FILTER bit0 EN_SOP, bit5 EN_HARD_RESET (usbpd.h:52-55, the same two bits in the downstream and
// the upstream driver): set means "receive this frame type", clear means "filter it out". 0x21 is what
// the vendor sink open writes (policy_engine.c:2617-2618, qcom_pmic_typec_pdphy.c:453-476).
constexpr uint8_t kPdFrameFilterSopBit = 0u, kPdFrameFilterHardResetBit = 5u;
constexpr uint8_t kPdFrameFilterSinkValue =
    static_cast<uint8_t>((1u << kPdFrameFilterSopBit) | (1u << kPdFrameFilterHardResetBit));
// MSG_CONFIG bits 3:0 as the transmit stage requires them, quoted from the same field the census note
// names: revision 1 (PD 2.0) in bits 1:0, power-role bit 2 clear (sink), data-role bit 3 clear (UFP).
constexpr uint8_t kPdMsgConfigSinkValue = 0x01u;
// The bits that field occupies (3:0) - the same mask pdShape() is called with at :2517, named here
// because r34 stores to 0x40 from the RUNTIME path as well (pdRuntimeOpen) and a second literal 0x0f
// inside a read-modify-write is one place for the two to drift apart.
constexpr uint8_t kPdMsgCfgFieldMask = 0x0fu;
// The one frame this file sends, spelled from the same field names the header comment of the stage
// uses: Get_Source_Cap is message type 7, the frame is SOP with frame type 0, and the header's low byte
// is the type in bits 4:0 with the revision in bits 7:6 (0x47). TX_SIZE for header(2) + data(0) is 1-1
// = 0, plus the "minus one" encoding = 1. TX_CONTROL is frame type 0 in bits 3:2, SEND_MSG in bit 0 and
// retry 3 in bits 7:5 = 0x61. The message id is the attempt number in header bits 11:9, i.e. bits 3:1
// of the second header byte.
constexpr uint8_t kPdMsgTypeGetSourceCap = 7u, kPdSpecRev2 = 0x01u;
constexpr uint8_t kPdTxSizeHeaderOnly = 0x01u;
constexpr uint8_t kPdTxControlSend = static_cast<uint8_t>((3u << 5) | 0x01u);

// ---- the sink side of the negotiation -----------------------------------------------------------
//
// What this file is on the dby-pd=1 path, now: a PD 2.0 sink that answers Source_Capabilities. The
// message table, the header fields and the two object formats below are pd.h's (the same numbers the
// downstream policy_engine.c and the upstream tcpm use), and every constant is one field of one of
// those four structures rather than a number this file made up.
//
// Message types in play: control GoodCRC 1, Accept 3, Reject 4, PS_RDY 6, Get_Source_Cap 7, Wait 12,
// Soft_Reset 13, Not_Supported 16; data Source_Capabilities 1, Request 2, Vendor_Defined 15.
constexpr uint8_t kPdMsgTypeSourceCap = 1u, kPdMsgTypeRequest = 2u;
constexpr uint8_t kPdMsgTypeGoodCrc = 1u;
constexpr uint8_t kPdMsgTypeAccept = 3u, kPdMsgTypeReject = 4u, kPdMsgTypePsRdy = 6u;
constexpr uint8_t kPdMsgTypeWait = 12u, kPdMsgTypeNotSupported = 16u;
constexpr uint8_t kPdMsgTypeVendorDef = 15u;
// Structured VDM, every bit quoted from pd_vdo.h rather than assumed:
//   VDO(vid, type, ver, custom) = (vid << 16) | (type << 15) | (ver << 13) | (custom & 0x7fff)
//   VDO_SVDM_TYPE = BIT(15)              structured/unstructured
//   VDO_SVDM_VERS(x) = x << 13           2-bit version, 0 for USB PD 2.0
//   VDO_OPOS(x) = x << 8                 object position, bits 10:8
//   VDO_CMDT(x) = x << 6                 command type, bits 7:6
//   CMDT_INIT 0, CMDT_RSP_ACK 1, CMDT_RSP_NAK 2, CMDT_RSP_BUSY 3
//   CMD_DISCOVER_IDENT = 1, USB_SID_PD = 0xff00
// The parenthetical command byte for unstructured VDM lives at bit 5 (VDO_SRC_INITIATOR/RESPONDER);
// a structured VDM never sets it, and this file only ever answers structured ones.
constexpr unsigned kPdSvidUsbPd = 0xff00u;              // USB_SID_PD
constexpr unsigned kPdCmdDiscoverIdent = 1u;            // CMD_DISCOVER_IDENT
constexpr unsigned kPdCmdtInit = 0u, kPdCmdtRspNak = 2u;
constexpr unsigned kPdVdoStructuredBit = 15u;
constexpr unsigned kPdVdoOposShift = 8u, kPdVdoCmdtShift = 6u, kPdVdoCmdMask = 0x1fu;
// The header's own field positions (pd.h's PD_HEADER_*): object count in bits 14:12, message id in
// 11:9, power role in 8, revision in 7:6, data role in 5, type in 4:0.
constexpr unsigned kPdHdrCntShift = 12u, kPdHdrIdShift = 9u, kPdHdrTypeMask = 0x1fu;
constexpr unsigned kPdHdrCntMask = 0x07u, kPdHdrIdMask = 0x07u;
// A Fixed Supply PDO, source side (pd.h's struct pd_fixed_supply_pdo): the type sits in bits 31:30
// with 0 = Fixed, the voltage in 19:10 in 50 mV units, and the maximum current in 9:0 in 10 mA units.
// The peak-current field is bits 21:20 of the same word - NOT 29:28, which are dual-role-power and
// suspend; decoding those as current is how a source that offers one supply reads as one that offers
// none, and it is the mistake this comment exists to keep out.
constexpr uint32_t kPdPdoTypeFixed = 0u;
constexpr unsigned kPdPdoTypeShift = 30u, kPdPdoTypeMask = 0x03u;
constexpr unsigned kPdPdoVShift = 10u, kPdPdoVMask = 0x3ffu, kPdPdoIMask = 0x3ffu;
constexpr unsigned kPdPdoVPerLsb = 50u, kPdPdoIPerLsb = 10u;
// A Request RDO, fixed-supply flavour (pd.h's struct pd_rdo): the object position is 1-BASED in bits
// 31:28 (PDO #1 is 1, not 0), and the two flags a sink sets for a fixed contract are USB
// Communications Capable (bit 25) and No USB Suspend (bit 24). The operating current is bits 19:10 and
// the maximum current bits 9:0, both in 10 mA units.
constexpr unsigned kPdRdoObjPosShift = 28u, kPdRdoOpShift = 10u, kPdRdoMaxMask = 0x3ffu;
constexpr uint32_t kPdRdoUsbComm = 1u << 25, kPdRdoNoSuspend = 1u << 24;
constexpr unsigned kPdRdoIPerLsb = 10u;
// The Request's header: one data object (cnt = 1 in bits 14:12), the message id in bits 11:9, power
// role 0 (sink) in bit 8, REVISION 1 (PD 2.0) in bits 7:6 - 0x1042's low byte is 0x42 = 0100 0010, so
// bits 7:6 are 0b01 and bits 4:0 are the type - data role 0 (UFP) in bit 5 and type 2 in bits 4:0. With
// id 0 that is 0x1042, i.e. the two bytes 0x42 0x10 on the wire.
constexpr uint32_t kPdRequestHeader = 0x1042u;
static_assert(((kPdRequestHeader >> 6) & 0x03u) == 1u,
              "the Request header must carry PD revision 2.0 (bits 7:6 = 0b01), as 0x1042 does");
// The two fields that header is not free to change, checked rather than restated: a Request carries
// exactly one data object, and its type is 2. An edit that touched either would build a frame the
// source is entitled to drop, and it would do it silently.
static_assert((kPdRequestHeader >> kPdHdrCntShift & kPdHdrCntMask) == 1u,
              "a Request carries exactly one data object");
static_assert((kPdRequestHeader & kPdHdrTypeMask) == kPdMsgTypeRequest,
              "the Request header must name control message type 2");
constexpr uint8_t kPdTxSizeHeaderOneObj = 0x05u;   // header (2 bytes) + one data object (4), minus one
// The sink's own voltage windows. The DT caps this port at 9 V; these two pairs only decide whether a
// Source_Capabilities object is a 9 V one, a 5 V one, or neither.
//
// There is deliberately NO RDO current constant any more. r19 carried kPdSinkOp9vMa = 1500 and
// kPdSinkOp5vMa = 2000 here and the Request asked for them whatever the source offered, while the
// charger side programmed 0x1370 from the PDO's own current - two numbers for "what this sink may
// draw", which drifted 47 % apart on the desk's own source. pdChooseCaps() now takes the current from
// chgIclFor(), the same call 0x1370 is programmed from, so a second constant could only reintroduce
// the drift the change removes.
constexpr unsigned kPdSinkCap9vMv = 9000u, kPdSinkCap9vTopMv = 9500u;
constexpr unsigned kPdSinkCap5vMv = 5000u, kPdSinkCap5vTopMv = 5200u;
// The control-message state machine's two deadlines, each 50 polls of 10 ms = 500 ms: one for the
// Accept that answers the Request and one for the PS_RDY that makes the contract.
constexpr unsigned kPdHandshakePolls = 50u, kPdHandshakeMs = 10u;
// A hard reset clears the frame filter in the vendor's handler and takes VBUS away for 650 ms.
// The recovery therefore does NOT sleep through the source's own recovery: a vendor source
// re-announces its capabilities 600-1000 ms after the reset and then waits tSenderResponse (24-30 ms)
// for the Request, so a blind 1700 ms sleep would land exactly past that announcement - the caps would
// already be latched and unanswered, the source would reset again, and the recovery would be a loop.
// Instead the stores are followed by kPdHardResetGuardMs of settling and a return, so the tail's polls
// are listening when the announcement arrives; kPdQuietAskMs is how long the tail waits for it before
// asking once itself.
constexpr unsigned kPdHardResetGuardMs = 50u;
constexpr unsigned kPdQuietAskMs = 2000u;
// The take-failure ladder, in polls of the tail's 10 ms: after the n-th consecutive failed take the
// tail stands down for kPdTakeBackoff[n-1], and after kPdTakeStrikes failures it stops taking for the
// rest of the window. The window is 800 polls long and the console ring holds 32 blocks, so a stuck
// receiver must not be able to fill it: three failure rows and one "rx stuck" row is the ceiling.
constexpr unsigned kPdTakeStrikes = 3u;
constexpr unsigned kPdTakeBackoff[2] = {50u, 200u};
// The write-off itself is bounded: after this many polls the tail forces one more take. A retry that
// succeeds clears the ladder, one that fails buys another window of silence - so a receiver that
// breaks once cannot deafen the probe for the rest of the boot.
constexpr unsigned kPdTakeStuckPolls = 200u;
// How many rows the receive ladder may print in a boot, ALL KINDS TOGETHER: take failed, rx stuck, rx
// recovered and duplicate. The stand-down bounds one episode; this bounds the whole 8 s window, and it
// has to cover the recovery rows too - "fail, recover, fail, recover" would otherwise be two rows per
// cycle, which is exactly the flooding it exists to prevent. Six budgeted rows
// plus one "capped" notice is the ceiling.
constexpr unsigned kPdTakeRows = 6u;
// RX_STATUS bits 2:0 carry the received frame's TYPE (qcom_pmic_typec_pdphy.c:30,
// `#define RX_FRAME_TYPE (BIT(0) | BIT(1) | BIT(2))`): 0 is SOP, i.e. an ordinary PD message with a
// header to parse, and anything else is a Hard Reset or a cable reset, which has no such header.
constexpr unsigned kPdRxFrameTypeMask = 0x07u;
// A Source_Capabilities carries at most seven data objects - the header's count field is three bits,
// so its largest value is 7 - and the parser's stack arrays are that wide, which makes the count field
// unable to outrun them.
constexpr unsigned kPdMaxSourcePdOs = 7u;
static_assert(kPdMaxSourcePdOs >= kPdHdrCntMask,
              "the PDO parse arrays must cover every value the count field can hold");
// The polls. pdphyListen() watches for 32 * 100 ms = 3.2 s; the frame is attempted three times with 50
// token polls of 10 ms and 20 ms of space between attempts, and the tail then listens for 800 * 10 ms
// = 8 s. Every poll is one read of 0x4B, so a silent source costs reads, not transactions elsewhere.
//
// THE TAIL IS 8 s, and two measurements took it there from 60 s. The first: the 60 s window was sized
// for a charger attached by hand AFTER the boot had stopped moving, but on this board the cable is in at
// boot and the answer arrives inside the first second - the extra 45 s only gave the pcie probe's
// ~400-row burst room to push the PD rows out of the ring. 15 s was the first correction. The second:
// the console ring holds only about 18 s of output (msg_bytes 0x20000, and a capture whose newest line
// was at 42.78 s carried `pd probe end` three times from EARLIER boots while the run's own
// `pd probe begin` had already been evicted). A window that ends inside that budget is worth more than
// a longer one whose rows are gone before they are read, and the repeating verdict row below covers the
// rest. If a future experiment really needs the hot-plug case, this is the number to raise.
//
// THE TAIL'S INTERVAL IS 10 ms, NOT 100 ms, and that is a protocol requirement rather than tuning. A
// sink has to answer a Source_Capabilities inside tSenderResponse (24-30 ms), and a charger attached by
// hand after the boot has stopped moving announces itself with nothing but that frame: this file could
// not have asked for it, and the source waits 24-30 ms for a Request and then gives up (or resets the
// port). At a 100 ms interval the answer was therefore structurally impossible for exactly the scenario
// the window exists for - the frame would be taken up to 100 ms after the source started its timer.
// The cost of the finer cadence is reads, not time: 800 reads of one byte at a nominal 200 us each is
// about 0.16 s of bus spread over 8 s, and the window still lasts 8 s because each iteration sleeps a
// tenth as long as the old one. (Two smaller consequences, both harmless: the loop counter is 800 so
// the `at=` columns are still whole seconds, and IOSleep()'s own granularity can stretch the 8 s by a
// second or so in the worst case.)
//
// The tail was 10 s (kPdLatePolls/kPdLateMs; the same two constants, renamed), then 60 s, then 15 s, and
// is now 8 s. It is a boot cost and not a per-sample cost - pdphyGetSourceCap()'s doc comment carries
// the arithmetic - which is why the number is spent here, once per boot, on the dby-pd=1 path only.
//
// 0x4A is deliberately NOT read by the tail's POLL. Its read may have side effects this file has
// never measured, and an 800-iteration loop would turn one unmeasured observation into 800 of them;
// the loop therefore polls exactly one byte, 0x4B. 0x4A is read once per TOKEN, inside the take that
// the token pays for (pdTakeFrameFast()), where it is the only way to know whether the frame is an SOP
// message or a reset signalling - and the one free 0x4A read on the silent-transmit path stays where
// it was, after every window has closed.
constexpr unsigned kPdWatchPolls = 32u, kPdWatchMs = 100u;
constexpr unsigned kPdTxAttempts = 3u, kPdTxPolls = 50u, kPdTxPollMs = 10u;
constexpr unsigned kPdTxSettleMs = 3u, kPdTxGapMs = 20u;
constexpr unsigned kPdTailPolls = 800u, kPdTailMs = 10u;
// One compact verdict row every 100 polls = 1 s: the ring only keeps ~18 s, so a row printed once at the
// end of stage B is gone by the time anyone reads the log. Repeating it costs 8 lines and makes the
// last second of the ring self-sufficient.
constexpr unsigned kPdTailStatusPolls = 100u;
// The tail re-sends Get_Source_Cap once, at 400 polls = 4 s: in an 8 s window that is the middle, and
// it is the one deliberate elicitation this probe has (the source will not volunteer capabilities that
// it thinks the sink already has). The cadence used to be 8 s; with an 8 s window an 800-poll trigger
// would sit exactly ON the last poll and never fire, which is why the number moved with the window
// rather than staying put. The sender is the same pdSendFrame() stage B uses, so the write set does not
// grow by a byte - 0x60/0x61/0x42/0x44 are all already on the list above. The message id is NOT a
// counter this loop owns any more: pdNextMsgId() owns it (see there), because the Request this file
// sends in answer to a Source_Capabilities must carry the id AFTER the Get_Source_Cap that asked for it,
// and a second counter would sooner or later repeat one - which a source drops as a retransmission.
constexpr unsigned kPdTailPokePolls = 400u;
// The FIFO read bound. 30 bytes is 0x80 + 29 = 0x9d, the last address this file may read in the
// window, and also the longest hex string a 64-byte stack buffer can carry (60 characters + NUL).
constexpr unsigned kPdMaxRxBytes = 30u;
// The two halves of that sentence are one constraint, so it is checked rather than restated: the
// buffers pdBytesToHex() fills are char[64] (the frame row's hex), and this makes the "30 bytes fit"
// claim a compile-time fact instead of a comment a later edit can outgrow.
static_assert(kPdMaxRxBytes * 2u + 1u <= 64u, "the rx hex buffer must hold every byte plus its NUL");
// How many of the bytes that did arrive a short or failed take prints (pdTakeDetailRow). Eight is one
// whole header plus one data object: enough to tell a frame that stopped after its header from a FIFO
// whose first read never answered, and short enough that the row stays one console line on a ring the
// frame rows already crowd. It is a display bound only - the take itself still reads what RX_SIZE asks
// for, up to kPdMaxRxBytes.
constexpr unsigned kPdDetailBytes = 8u;

// ---- the runtime tier's own bounds, and why each number is what it is ----------------------------
//
// The tier exists because every piece of receive logic in this file lived in pdphyListen() and
// pdphyGetSourceCap(), which run ONCE, synchronously, from startService(). After they return nothing
// consumed a frame: a PS_RDY that arrived later was never seen, chgReqValid was never released, a Hard
// Reset was never repaired, and a cable pulled out and pushed back in produced no negotiation at all.
// The tier below is that receive path moved onto the sample timer, so these numbers are a TIMER budget
// and not a boot cost - a different constraint from the one the 8 s tail was sized against.
//
// ONE TICK, ONE THING. A tick either consumes exactly one latched frame OR advances the state machine
// by one step OR does neither, and never loops. Two ticks can carry a frame, and each of those is
// bounded by construction. The numbers below are COUNTED FROM THE CODE, call site by call site - not
// estimated, and not inherited - and the static_asserts under them pin what a later edit would
// otherwise widen in silence:
//
//   the caps tick - a Source_Capabilities was latched
//     0x4b token poll                                              1 read
//     pdTakeFrameFast(): 0x42 clear, 0x48, 0x4a, one read per
//                        byte of 0x80.., then the 0x4b release    32 reads,  2 writes
//     pdSendRequest() for the answer                              9 writes
//     = 33 reads, 11 writes
//
//   the PS-RDY tick - a PS_RDY was latched while a rollback was pending, so the same tick also
//   carries the teardown and the arm
//     0x4b token poll                                              1 read
//     pdTakeFrameFast()                                            32 reads,  2 writes
//     pdChargerRollback(): 0x1344, 0x1342, 0x1366 (masked)          1 read,   3 writes
//     pdChargerArm():      0x1370, 0x1366, 0x1342, 0x1344           2 reads,   4 writes
//     = 36 reads, 9 writes
//
// so the widest tick is 36 reads (a PS-RDY) and 11 writes (a caps). Nothing here loops over frames: a
// source that streams them cannot make one tick longer than any other, because the next frame waits
// for the next tick and the block's own receive buffer is the queue.
//
// WHY ELEVEN WRITES AND NOT EIGHT, because the note this replaces said eight and was wrong twice
// over. pdSendRequest() makes NINE stores, not six: header low, header high, one byte per object word
// - four of them, in a loop over the RDO, which is the one place a call site multiplies - then TX_SIZE
// and the 0-then-send pair on 0x44. The take adds its own two: 0x42 = 0 before the reads, and the
// 0x4b release after them. 9 + 2 = 11.
//
// AND WHY A WRITE IS NOT ONE BUS TRANSACTION. writeByte() carries a spelling ladder: when the form it
// last used answers with an error bit it re-runs the store under each of kWriteFormCount spellings, so
// ONE logical write costs up to 1 + kWriteFormCount = 4 arbiter transactions - the remembered form
// first, then all three in kWriteForms - and kWriteFormCount = 3 once the remembered form is already
// known bad (wForm == -2 after a ladder that failed outright). That is why the budget is stated in
// both units: the "does not hold the work loop" argument is about TRANSACTIONS, and the widest tick's
// 11 writes are at most 44 of them, each one command word plus a STATUS poll with no sleep anywhere
// (kPolls bounds the poll, and pdSettle() is skipped outright while pdInTimer stands).
constexpr unsigned kPdRtTakeReads = 2u + kPdMaxRxBytes;   // 0x48, 0x4a, one per FIFO byte: 32
constexpr unsigned kPdRtReadMax = kPdRtTakeReads + 1u;    // 33 with the tier's token poll
constexpr unsigned kPdRtTakeWrites = 2u;                  // 0x42 = 0, then the 0x4b release
constexpr unsigned kPdRtReqWrites = 2u + 4u + 3u;      // header x2, RDO x4, size/0/send
constexpr unsigned kPdRtWriteMax = kPdRtTakeWrites + kPdRtReqWrites;                      // 11
constexpr unsigned kPdRtPsRdyReadMax = kPdRtReadMax + 3u;  // + 0x1366, then 0x1366 and 0x1342 masked
constexpr unsigned kPdRtPsRdyWriteMax = kPdRtTakeWrites + 3u + 4u;                        // 9
//   the open tick - an insert edge reached kPdRtOpen, so pdRuntimeOpen() runs (r34)
//     0x4c, 0x46 and 0x40 as READ first, together: the record 3 reads
//     pdShape(0x40) only when its low nibble disagrees        +1 read,  +1 write,  +1 read-back
//     pdRearmReceiver() on a fresh edge: 0x46 = 0, read back,
//                                        0x46 = 1, read back  +2 reads, +2 writes
//     0x4c store only when the filter disagrees                        +1 write
//     0x4b read, then the release when a token is still latched +1 read, +1 write
//     = 8 reads, 5 writes at the very worst; the boot's own first open (no edge, every byte already
//     shaped) is the three reads this path has always made, and a healthy replug is 6 reads and the
//     two stores of the restart. The restart is also the only place in the tier that stores a byte
//     it then reads back twice, which is why this bound is stated rather than inherited.
constexpr unsigned kPdRtOpenReadMax = 8u;
constexpr unsigned kPdRtOpenWriteMax = 5u;
// The arithmetic above is a claim about code that lives further down this file, so it is checked here
// as well as stated. If a later edit widens the take, the Request, the teardown or the arm without
// revisiting the note above, this is what fails first.
static_assert(kPdRtReadMax == 33u, "the caps tick's read bound is the take plus one token poll");
static_assert(kPdRtReqWrites == 9u,
              "pdSendRequest() stores nine bytes: two header, four RDO, size, 0 and send");
static_assert(kPdRtWriteMax == 11u, "the caps tick's write bound is the take plus the Request");
static_assert(kPdRtPsRdyReadMax == 36u, "the PS-RDY tick adds one masked read to the take");
static_assert(kPdRtPsRdyWriteMax == 9u, "the PS-RDY tick is the take, the rollback and the arm");
static_assert(kPdRtWriteMax >= kPdRtPsRdyWriteMax, "the caps tick is the wider write tick");
// r34's restart must not be the reason the tier holds the work loop longer than the caps tick does.
static_assert(kPdRtOpenReadMax <= kPdRtReadMax, "the open tick must stay inside the widest read tick");
static_assert(kPdRtOpenWriteMax <= kPdRtWriteMax, "the open tick must stay inside the widest write tick");
// The ladder half of the note above - 3 spellings, 4 transactions per logical write, 44 for the
// widest tick - is pinned next to kWriteFormCount itself, because that constant is declared below
// this point in the file.
// The frame is taken and its answer staged in ONE tick because the alternative is impossible rather
// than merely slower: a Source_Capabilities has to be answered inside tSenderResponse (24-30 ms, the
// window pdSendRequest()'s note spells), and the 2 s tick is only the backstop - the 5 ms window
// (kPdRtFastMs) is what meets the deadline, and it spends the vendor's 3 ms transmit settle as one tick
// interval instead of a sleep (pdStageSend(), pdSettle()). The budget above is what makes it safe: the
// take plus the staged Request is ~40 SPMI transactions in one tick.
//
// The elicitation cadence. A source does not volunteer its capabilities twice, so a sink that missed
// the announcement has to ask; and a far end that is not a PD source at all must not be asked forever.
// Both are answered by COUNTING ASKS, and by spacing them on the boot's own clock instead of on a tick
// counter. A "tick" here is one sample() call, and sample() has two tiers - the 2 s status timer and
// the 60 s report timer, which drives this tier too - so a window counted in ticks is a window whose
// unit is 2 s OR 60 s depending on which timer happened to fire. "Three ticks" would have meant 6 s on
// one and 3 minutes on the other; that is the defect this constant replaces. pdUpSec() is already read
// on every tick, so the spacing costs one subtraction and says what it means.
// What the pair buys: at most kPdRtAskMax asks per plug episode, never closer together than
// kPdRtAskSec, so a 5 V-only adapter is asked five times and then only listened to - 25 stores and no
// more. The real spacing is max(kPdRtAskSec, the tick interval it was handed): 0, 6, 12, 18, 24 s on
// the 2 s tier, which is five asks inside 30 s - the claim the tick-counting version only made in the
// comment - and one ask per sample when the 60 s report timer is the only thing firing.
constexpr unsigned kPdRtAskSec = 6u, kPdRtAskMax = 5u;
// How long a Request may stand unanswered before the tier gives up on it. Six seconds is two orders of
// magnitude past the source's own tSenderResponse (24-30 ms) and still short enough that a contract
// which will never form does not hold the state for a minute. Giving up releases chgReqValid and goes
// back to waiting for caps, so the source's next announcement starts a clean round. The deadline is
// TESTED on a tick rather than measured by one: it fires on the first tick at or after kPdRtReqSec,
// i.e. after 6-8 s on the 2 s tier and after up to 66 s when the 60 s report timer is the only
// sampler. Later than the number says, never earlier, which is the safe direction for a deadline.
constexpr unsigned kPdRtReqSec = 6u;
// How many structured VDMs this tier answers per plug episode. pdAnswerVdm() prints four rows for one
// VDM, which is a budget the boot window has and a 2 s timer does not: a source that streams ten of
// them would bury a ring that holds ~18 s. So the tier answers the same frame with the same NAK and
// prints ONE row, and stops after this many. The count is about the console, not correctness: a NAK
// that never arrives only makes the source repeat itself.
constexpr unsigned kPdRtNakMax = 6u;
// The open the insert edge owes. One attempt is a read of 0x4c and 0x46 plus at most one store for
// each - four SPMI operations - and a receiver that cannot be opened is retried on the following ticks
// only this many times before the tier turns itself off: a register that refuses every write must not
// cost a row every 2 s for the rest of the boot.
constexpr unsigned kPdRtOpenTries = 3u;
// How many times ONE PLUG EPISODE may have its port repaired by the Hard Reset branch of the runtime
// tier. That repair is expensive on purpose - it flips 0x46 off and back on, rewrites 0x4c, tears the
// charger side down and prints five or six rows - and it was written for the case it was measured on:
// a source that reset the port once and re-announced its capabilities 600-1000 ms later.
//
// WHY AN UNBOUNDED REPAIR IS A DEFECT, and why it only became reachable when this tier started calling
// it. pdHardResetRecover() is reached by ANY frame whose RX_STATUS bits 2:0 are not zero, and those bits
// report SOP', SOP'' and the cable-reset signalling as well as SOP. A cable with an e-marker sends SOP'
// Discover Identity at attach, so a block that reports SOP' in that field turns one attach into a
// repair - and the repair puts the tier back into Caps with its ask window open, which is the frame
// after which the source resets again. The boot path never showed this because pdphyListen() and
// pdphyGetSourceCap() exist for 8 s and return; the runtime tier is there for the rest of the boot, so
// the same input is an unbounded loop of port restarts, and every restart breaks the contract the
// charger was armed for.
//
// WHY TWO. The first repair is the case the branch exists for. The second is still a reset this sink
// should answer: a source that had not finished its own first negotiation and restarts once is in the
// measured rows. A THIRD repair inside one attach is no longer "a reset happened" - the tier has
// restarted the port twice already and the frame came back - so from there the frame is treated as
// something this tier may not repair. Reset on the ATTACH, like kPdRtOpenTries, because a new cable is
// a new episode and nothing else about this state survives one.
//
// WHAT THE CAP COSTS, stated rather than discovered. A REAL Hard Reset past the cap goes unrepaired, so
// a block that really did drop its SOP filter stays deaf for the rest of that plug episode and only the
// next attach recovers it. That is the price of not being able to tell the two inputs apart: bits 2:0
// are the PHY's frame TYPE, this file has no measured value that separates "hard reset" from "an SOP'
// message the block reported here", and a rule that repaired every value would be the unbounded loop
// again. If a later capture names the SOP' code, the honest refinement is to repair only the reset code
// and drop the others by value - not to raise this number.
constexpr unsigned kPdRtHresetMax = 2u;
// ── WHAT THE LAST OPEN HAD TO RE-ARM (r34) ──────────────────────────────────────────────────────────
// One bit per action pdRuntimeOpen() took, so the PDR1 blob can say which half of the boot's open
// sequence the runtime path actually ran. It is APPENDED to the blob (rf=) and NOT folded into wr=,
// because wr= is a field r33's blobs already carry: "one position read under two meanings" is the
// defect the blob's ordering note exists to prevent, and the r34 question is answered by the pair -
// wr=0 with rf bit1 set means the block was still enabled after the replug and this file forced the
// 0 -> 1 edge itself.
constexpr unsigned kPdRwFresh = 1u << 0;    // this open followed a plug edge: the force path ran
constexpr unsigned kPdRwWasOn = 1u << 1;    // 0x46 bit0 was already set, so a clear came first
constexpr unsigned kPdRwCleared = 1u << 2;  // the 0x46 clear store landed
constexpr unsigned kPdRwSet = 1u << 3;      // the 0x46 set store landed
constexpr unsigned kPdRwTokRel = 1u << 4;   // a latched token was released through 0x4b
constexpr unsigned kPdRwCfgWr = 1u << 5;    // 0x40 did not hold the sink value and was shaped
// ── THE FRAME-HISTORY RING (r32) ────────────────────────────────────────────────────────────────────
// WHY IT EXISTS. pdRtFrames counts TOKENS: a token that was taken and thrown away costs the same as one
// that became a Request, so a report can say "two arrived" and nothing about what they were. The r31
// export proved the price of that - PDR1 t=91 ctr=0 req=1 ib=-1205 chg=01 cl=2c al=00 cs=03 vb=3776
// ev=13 rt=3 rx=2 pl=7 - two tokens taken after a replug, not one of them a caps frame, and no way to
// tell which of the three readings it was: a GoodCRC pair whose Source_Capabilities never latched, a
// caps frame this file took and dropped, or a receiver signalling a reset in place of a frame. Each has
// a different repair, so every token the runtime tier takes now leaves its header here.
//
// WHAT IS STORED is the header UNDECODED (cnt 14:12, id 11:9, type 4:0), so a reader is not bound to
// this file's field positions, plus two sentinels no header can collide with: kPdRtFhNone, 0x0000,
// which is reserved - the shortest message on this wire (GoodCRC) is 0x0001 - and kPdRtFhNoHdr, 0xffff,
// whose type 0x1f is reserved as well.
//
// WHEN IT IS EMPTY. pdRtFhClear() runs at the end of a successful pdRuntimeOpen(), which is this tier's
// own definition of a plug episode (attach -> Open -> open). Every entry therefore describes the cable
// that is in the port now, and an episode cannot inherit the previous one's frames. An unplugged port
// keeps its entries until the next open, which is what makes a report after an unplug still readable.
constexpr unsigned kPdRtFhMax = 8u;          // ring depth; a power of two, so the index is a mask
constexpr unsigned kPdRtFhExport = 4u;       // how many of them the PDR1 blob carries
constexpr unsigned kPdRtFhNone = 0x0000u;    // a slot this episode never reached - not a header
constexpr unsigned kPdRtFhNoHdr = 0xffffu;   // a token that carried no header (pdRtFhOf())
// The live row's budget for one plug episode. Six is not a timing figure - the row is printed by the
// SLOW tick and never while an answer is staged (pdRtFhRow()), so it cannot spend tSenderResponse - it
// is the console ring's budget, the same one the pd rt ask / ps-rdy / reject rows compete for.
constexpr unsigned kPdRtFhRows = 6u;
// ── THE FAST NEGOTIATION WINDOW (r28) ──────────────────────────────────────────────────────────────
// WHY THE 2 s TIER CANNOT NEGOTIATE. A sink must answer a Source_Capabilities inside tSenderResponse,
// 24-30 ms (pd.h:666 relaxes it to 60 ms and says so; the vendor policy engine uses 26 ms), and the
// tier's clock is a 2 s timer. A source that enforces the deadline answers a late Request with a Hard
// Reset, pdRuntimeFrame()'s reset branch re-opens the port and re-asks, and the next answer is late
// again: that loop is not a tuning problem, it is the timer's unit. The window below polls 0x4B every
// kPdRtFastMs while pdRtState is Open, Caps or Req, and not at all in any other state.
//
// WHY 5 ms. A frame can be latched at any point inside a tick, so the wait before it is seen is at
// most one period; the take is microseconds of SPMI; and the send byte is written on the NEXT tick by
// design, because that interval IS the vendor's 3 ms transmit settle (pdStageSend()'s note). Latch to
// send is therefore at most two periods plus one take, 10-15 ms, inside 24 ms - and the console rows
// that used to sit inside that budget are gone (pdStageSend(), pdSendStaged()): one row costs several
// milliseconds at this console's rate and would have spent a fifth of the deadline. A shorter period
// would buy nothing - the margin is already an order of magnitude - while every millisecond of it
// costs a thread_call wakeup and one pass through the loop's gate: this is a 200 Hz software poll.
//
// THE LOOP IS THIS DRIVER'S OWN, not IOKit's shared default. IOWorkLoop::workLoop() is a FACTORY that
// allocates a private loop per call (IOWorkLoop.cpp:190-211), and startService()'s four event sources
// are the only ones on it. timerEventSource()'s default options make the timer PASSIVE, so
// runEventSources() skips it (IOWorkLoop.cpp:397-398) and the action runs on a thread_call thread
// that holds wl->closeGate() for the whole action (IOTimerEventSource.cpp:141-161). The 200 Hz cost is
// therefore CPU and gate time on this loop and not a hold on another driver's loop - but it is still
// paid 200 times a second, which is why the window is bounded at both ends below.
constexpr unsigned kPdRtFastMs = 5u;
// THE WINDOW'S TWO FUSES, in parallel because a tick is not a unit of time. Either one closes the
// window, and both are counted from the window's first arm (pdRtFastAtSec, pdRtFastTicks):
//
//   kPdRtFastMaxSec  is the wall clock: ten uptime seconds read from pdUpSec(), i.e. the first tick
//                    at or after that whole second (9-10 s after the arm), longer than any negotiation
//                    this file has measured (the boot window's own tail is 8 s).
//   kPdRtFastMaxTicks is the WORK bound: one tick is one token poll or one take, and the tick that
//                    carries a frame and its staged answer was counted at 32-33 reads plus 11 writes,
//                    which measured 12-14 ms on this board (the note above kPdRtTakeReads). 800 of
//                    those is the same ten seconds; on an idle tick of 5 ms it is 4 s, still two
//                    orders of magnitude more than a negotiation needs. The old single number here
//                    was 2000 ticks and its comment called it ten seconds: that is true only for an
//                    empty tick, and a window that was busy on every tick would have run 25-40 s of
//                    200 Hz polling. The wall clock is what bounds that case, and the tick count is
//                    kept because it bounds the number of poll ladders even if the two disagree.
//
// THE FUSE IS PER PLUG EPISODE, NOT PER WINDOW. pdRtFastCapped is cleared only when the tier leaves
// the three negotiation states - to Idle on a detach, to On after a PS_RDY, to Off after the open
// budget - so a window that spent its fuse hands the REST of that episode to the 2 s tier, and only a
// new episode (a new cable, or a state machine that comes back out of On) gets a whole one. That is
// deliberate: a source which latched a token and then stopped talking must not be able to put the
// machine back on a 200 Hz poll a few seconds later.
constexpr unsigned kPdRtFastMaxTicks = 800u;
constexpr unsigned kPdRtFastMaxSec = 10u;
// How many consecutive fast ticks may find the arbiter silent before the window closes (step 0 of
// pdRuntimeFastStep()). Three ticks is 10-15 ms at the nominal 5 ms period, i.e. inside one
// tSenderResponse: if the bus cannot answer inside that, the frame it holds cannot be answered
// either, and the 2 s tier is the honest clock for the rest of the episode. The flag behind it is a
// per-sample() verdict, so a single silent cycle already walks into this on the fastest path.
constexpr unsigned kPdRtFastSilentMax = 3u;
// Which frame a staged send belongs to, for the stage=b row a FAILED send byte prints. The send byte
// is a separate tick, so the one row that reports it has to say what it was finishing.
constexpr unsigned kPdTxKindAsk = 1u, kPdTxKindRequest = 2u, kPdTxKindVdm = 3u;
// pdSendRequest()/pdSendVdm()/pdSendFrame() answer a failed store with 20 + writeByte()'s rc, and
// writeByte() only returns 1..5. This value therefore cannot come from the bus: it means a staged
// frame is still waiting for its send byte, i.e. a second frame was about to overwrite the payload of
// one already committed to the block. Only reachable on the 2 s tier inside the ~5 ms gap between
// pdStageSend() and pdSendStaged(); the caller aborts the second frame and the first one still goes
// out, which is the safe direction.
constexpr int kPdTxBusy = 9;

// Register addresses inside those blocks, each the vendor macro with its block base folded in.
// MSOC and its copy: fg-util.c:859-910, where the vendor refuses a disagreeing pair. VBAT and VBAT_CP:
// fg-reg.h:241-242 and :254-255, converted at fg-util.c:1015-1054. IBAT and IBAT_CP: fg-reg.h:244-246
// and :256-258, converted at fg-util.c:960-1013. BATTERY_CHARGER_STATUS_1 bits 2:0: smb5-reg.h:30-41.
// CHARGING_ENABLE_CMD bit 0, read only: smb5-reg.h:66. INT_RT_STS is 0x10 inside every block
// (fg-reg.h:183-188 names the same offset for the gauge); USBIN_PLUGIN_RT_STS_BIT is BIT(4)
// (smb5-reg.h:240) and the 0x1200 block's bits 5:4 are BAT_TERMINAL_MISSING and
// BAT_THERM_OR_ID_MISSING, the two bits pm8150b.dtsi:151 names and fg-util.c checks before trusting a
// gauge at all.
constexpr uint8_t kAdSoc = 0x09u, kAdSocCp = 0x0Au;
constexpr uint8_t kAdVbatt0 = 0xA0u, kAdVbatt1 = 0xA1u;
constexpr uint8_t kAdVbattCp0 = 0xA6u, kAdVbattCp1 = 0xA7u;
constexpr uint8_t kAdIbat0 = 0xA2u, kAdIbat1 = 0xA3u;
constexpr uint8_t kAdIbatCp0 = 0xA8u, kAdIbatCp1 = 0xA9u;
constexpr uint8_t kAdChgSts1 = 0x06u, kAdChgEn = 0x42u, kAdIntRtSts = 0x10u;
constexpr unsigned kUsbinPlugBit = 4u, kBatMissingShift = 4u;

// The registers the vendor's own charge decision is read from.
//   POWER_PATH_STATUS = DCDC_BASE + 0x0b (smb5-reg.h:141): USE_USBIN bit 4 and
//   VALID_INPUT_POWER_SOURCE_STS bit 0 together are smblib_get_prop_usb_online()'s answer
//   (smb5-lib.c:3556-3560). USE_USBIN bit 4 is an enable mirror the host writes through the
//   usbin_path_enable votable, so on a board where no host driver ever writes it that bit cannot be
//   the term that says a cable has left; USBIN_PLUGIN_RT_STS bit 4 is the vendor's real-time answer.
//   USBIN_CMD_IL = USBIN_BASE + 0x40 (smb5-reg.h:244) bit 0 is USBIN_SUSPEND_BIT (:245), the only bit
//   the vendor touches there: smblib_get_usb_suspend() reads it (smb5-lib.c:418-431) and
//   smblib_set_usb_suspend() is its only writer (:770-790), which also votes icl_irq_disable while
//   suspended. The status rule at :2137 subtracts chg->input_suspend, the driver's cache of exactly
//   that bit; with no charger driver in this boot the register is the only surviving copy of whoever
//   voted last. POWER_PATH_STATUS bit 6 is the echo of the vote and stays in the row as sus=.
//   BATTERY_CHARGER_STATUS_7 = CHGR_BASE + 0x0d (smb5-reg.h:51): TOO_COLD bit 2 and TOO_HOT bit 3
//   (:56/:57) are the two health states smblib_get_prop_batt_health() reports without needing anything
//   but the byte, and smblib_get_prop_batt_status() turns either of them into NOT_CHARGING
//   (smb5-lib.c:2155-2161).
constexpr uint8_t kAdPowerPath = 0x0Bu, kAdChgSts7 = 0x0Du;
constexpr unsigned kUsbinSuspendStsBit = 6u, kUseUsbinBit = 4u, kValidInputStsBit = 0u;
constexpr unsigned kTempTooColdBit = 2u, kTempTooHotBit = 3u;

// The five bytes that between them name every official reason a cell would not take current. Each
// offset is a vendor macro with its block base folded in: USBIN_CMD_IL_REG smb5-reg.h:244,
// USBIN_CURRENT_LIMIT_CFG_REG :317, ICL_MAX_STATUS_REG :133, AICL_ICL_STATUS_REG :135,
// CHGR_FLOAT_VOLTAGE_CFG_REG :89. Only bit 0 of the first is interpreted (USBIN_SUSPEND_BIT :245)
// because nothing in this kernel's driver tree decodes its other seven bits; it prints as the byte.
// The three numbers use smblib_get_charge_param()'s own arithmetic, raw * step_u + min_u
// (smb5-lib.c:396-416), against the table this board is bound to: smb5_pm8150b_params
// (qpnp-smb5.c:128-165), selected by PMIC subtype at :349-356 - fv min 3600000 step 10000 uA,
// usb_icl and both icl statuses min 0 step 50000 uA. That table, not the PMI632 one at :45, is the
// one this tablet's driver would have used, which is why the applied limit reads 0x08 rather than
// the ICL_STATUS_REG 0x07 the other variant names.
constexpr uint8_t kAdUsbinCmdIl = 0x40u, kAdUsbinIclCfg = 0x70u;
constexpr uint8_t kAdIclMax = 0x06u, kAdIclStatus = 0x08u, kAdFloatVolt = 0x70u;
constexpr unsigned kInputSuspendBit = 0u, kIclStepMa = 50u;
constexpr unsigned kFloatBaseMv = 3600u, kFloatStepMv = 10u;

// The registers the input-current path writes, each a vendor macro with its block base folded in
// (smb5-reg.h:11-17 names USBIN_BASE 0x1300 and MISC_BASE 0x1600):
//   APSD_STATUS_REG :207, APSD_RESULT_STATUS_REG :217, USBIN_CMD_IL_REG :244, CMD_APSD_REG :247,
//   CMD_ICL_OVERRIDE_REG :250, USBIN_LOAD_CFG_REG :310, USBIN_ICL_OPTIONS_REG :312,
//   USBIN_CURRENT_LIMIT_CFG_REG :317, AICL_CMD_REG :528.
// Their bits: APSD_DTC_STATUS_DONE_BIT :214, QC_CHARGER_BIT :213, APSD_RESULT_STATUS_MASK
// GENMASK(6,0) :219, the seven result bits :220-226, USBIN_SUSPEND_BIT :245, ICL_OVERRIDE_BIT
// :251, ICL_OVERRIDE_AFTER_APSD_BIT :311, CFG_USB3P0_SEL/USB51_MODE/USBIN_MODE_CHG :313-315,
// RERUN_AICL_BIT :530 and the eight USBIN INT_RT_STS bits :235-242 (ICL_CHANGE 7,
// SOURCE_CHANGE 6, REVI 5, PLUGIN 4, OV 3, UV 2, VASHDN 1, COLLAPSE 0).
constexpr uint8_t kAdApsdStatus = 0x07u, kAdApsdResult = 0x08u;
// CMD_APSD_REG (USBIN_BASE + 0x41, APSD_RERUN_BIT smb5-reg.h:247-248) is deliberately absent
// from this table: kona/DBY/common/huawei_charger.dtsi:147 sets usb-thd-bc-12, so
// smblib_apsd_enable() clears BC1P2_SRC_DETECT_BIT on purpose (smb5-lib.c:1005-1010) and the
// adapter type arrives from the FSA9685 instead (qpnp-smb5.c:3390-3414).  Re-running PMIC
// APS-D would race that.  The only override register we touch is CMD_ICL_OVERRIDE_REG.
constexpr uint8_t kAdCmdIclOverride = 0x42u;
constexpr uint8_t kAdUsbinLoadCfg = 0x65u, kAdUsbinIclOptions = 0x66u;
constexpr uint8_t kAdAiclCmd = 0x44u;
constexpr unsigned kApsdDoneBit = 0u, kQcChargerBit = 1u;
constexpr uint8_t kApsdResultMask = 0x7Fu;
constexpr uint8_t kSdpResultBit = 0x01u, kOcpResultBit = 0x02u, kCdpResultBit = 0x04u,
                kDcpResultBit = 0x08u, kFloatResultBit = 0x10u, kQc2ResultBit = 0x20u,
                kQc3ResultBit = 0x40u;
constexpr unsigned kUsbinSuspendSetBit = 0u, kCmdIclOverrideBit = 0u,
                   kLoadCfgOverrideAfterApsdBit = 4u, kAiclRerunBit = 0u;
constexpr unsigned kIclOptionsUsb3p0Bit = 2u, kIclOptionsUsb51Bit = 1u,
                   kIclOptionsModeChgBit = 0u;
// Only two of the eight USBIN INT_RT_STS bits are used as a verdict: COLLAPSE, whose hardware
// response the driver itself arms (SUSPEND_ON_COLLAPSE_USBIN_BIT, qpnp-smb5.c:3165/:3168), and
// UV, the VBUS sag that an over-draw produces.  OV, VASHDN, PLUGIN, REVI, SOURCE_CHANGE and
// ICL_CHANGE (smb5-reg.h:235-242) are not criteria for stepping the limit, so they are not
// given names here.
constexpr unsigned kUsbinCollapseBit = 0u, kUsbinUvBit = 2u;

// ---- the six SMB5 addresses the 2026-12-01 authorisation names, and only them ----------------------
//
// AUTHORIZATION.md (owner answered 授权 on 2026-12-01) lists six charger-block addresses and closes the
// set: 0x1370 USBIN_CURRENT_LIMIT_CFG (ICL target, one byte, 50 mA/step, 0x0A..0x3C), 0x1366
// USBIN_ICL_OPTIONS (bit0 = USBIN_MODE_CHG; written bit0-only - see applyHwAuto()), 0x1342
// CMD_ICL_OVERRIDE (0x00/0x01), 0x1344
// (0x00 default / 0x02 allow 9 V / 0x08 transition), 0x1643 watchdog pet (0x01) and 0x1042
// CHARGING_ENABLE_CMD (0x00/0x01 - READ ONLY in this round, which is why no constant below names a
// write to it). The first three are the registers applySdpArm()/applyHcArm() already write and keep
// their existing names; the two that are new get names of their own, and this is the comment that has
// to explain why a wrong-looking reuse would be invisible.
//
// WHY 0x1344 DOES NOT REUSE kAdAiclCmd. Both are offset 0x44, which is the whole trap: kAdAiclCmd is
// offset 0x44 of the MISC block (0x1644, RERUN_AICL_BIT), while this one is offset 0x44 of the USBIN
// block (0x1344). rwWindow() answers a USBIN PPID and an UNKNOWN PPID with the USBIN window, so a
// register written through the MISC constant would land on 0x1644 through the MISC window - correct
// address, wrong meaning, and re-running AICL under a freshly entered contract is exactly the kind of
// side effect no read-back can reveal. Two names are the only thing that keeps the two apart.
//
// WHY 0x1643 DOES NOT REUSE kAdAiclCmd EITHER. Same block, adjacent offset (0x43 vs 0x44): a pet that
// landed one byte high would re-run AICL every report, i.e. re-measure the cable a minute apart under a
// contract this file just entered. kAdWdPet is therefore a name of its own even though the PPID is
// kPpidMisc, the same one kAdAiclCmd uses.
//
// SEMANTICS ARE BORROWED, NOT MEASURED. That 0x1344 = 0x02 means "allow 9 V" and that 0x1643 = 0x01
// pets the watchdog comes from the same-model Linux port recorded in porting.toml (a watchdog cutoff
// near 128 s, a >=30 s 0x1643 = 0x01 pet behind health, input and temperature gates). Neither address
// is named by any vendor driver in this tablet's own kernel tree, and neither has been written on this
// unit before this round, so a read-back that echoes what was written is evidence that the STORE
// landed and not that the function fired.
constexpr uint8_t kAdUsbinAllow9v = 0x44u;   // USBIN_BASE + 0x44 = 0x1344
constexpr uint8_t kAdWdPet = 0x43u;          // MISC_BASE + 0x43 = 0x1643
// The ICL values this round may arm, in the register's own units (one byte, 50 mA/step). 0x32 and 0x3C
// are legal only at or above 8.5 V, which is why chgIclFor() takes the contract's voltage as an
// argument rather than a constant. 0x28 is the authorisation's 5 V ceiling and 0x0A its 5 V floor; the
// register's own legal span is 0x0A..0x3C, so every value between those two ends is one the
// authorisation names. 0x1E is the authorisation's own recovery value and is written only after the
// cable is known to be out.
constexpr uint8_t kIcl5v2a = 0x28u;          // 2000 mA, the 5 V ceiling
constexpr uint8_t kIcl5vMin = 0x0Au;         // 500 mA, the 5 V floor (and kIclLadder[0]'s own vote)
constexpr uint8_t kIcl9v25a = 0x32u;         // 2500 mA
constexpr uint8_t kIcl9v30a = 0x3Cu;         // 3000 mA, only for a source that offers 3 A at 9 V
constexpr uint8_t kIclRestore = 0x1Eu;       // 1500 mA
constexpr unsigned kChgEnterMv = 8500u;      // the authorisation's 8.5 V boundary
constexpr unsigned kChgPdo3aMa = 3000u;      // a PDO has to promise 3 A before the 3 A rung is used
// How many times the 2 s tier may re-run an incomplete rollback before it stops trying. A rollback
// that fails leaves the 9 V permission standing with no contract behind it, so it has to be retried -
// but a register that refuses every store must not turn the 2 s tier into a write loop for the rest of
// the boot. Three retries cover six seconds; after that the 2 s tier stops, and three slower paths keep
// trying: the unplug edge, the Hard Reset, and pdReport()'s one attempt per report (r22 - before it the
// only ways out of a failed teardown were a cable move or a reboot). The event table carries what
// happened. See pdChargerRollback() and chgRollGiveUp.
constexpr unsigned kChgRollRetryMax = 3u;

// The four input limits this board's own build asks a USB source for, and the only four this
// service is allowed to arm: the vote is picked out of this table by the measured ceiling, so
// an arm above what the source was measured giving is not reachable from any code path. They are the values
// update_sw_icl_max() votes per type (smb5-lib.c:6243-6275) out of the table merge_kona_defconfig:5912
// compiles - CONFIG_HUAWEI_POWER_EMBEDDED_ISOLATION=y picks the Huawei branch of smb5-lib.h:104-119,
// where SDP is 500000, FLOAT 1200000, CDP 1500000 and DCP 2300000 uA.
//
// Two numbers are deliberately absent. 900 mA is not one of them because the only way the vendor
// reaches it is Type-C Rp medium/high or a SuperSpeed enumeration (smb5-lib.c:6224-6233 and
// :6246-6248's own comment), this board's DWC3 is pinned DWC3_DCFG_HIGHSPEED
// (package/QcomXnuUsbDebug/usb/Dwc3.c:533-534, validated at :415-419) and the DT sets neither Rp
// path - so on this tablet's USB-2 host port 500 mA is the vendor's ceiling and asking above it is
// over-draw, not a fix. HVDCP's 3000000 is absent from THIS table because it is only legal after
// reglit has asked the adapter for 9 V or 12 V, and this input-current controller never negotiates;
// writing 60 into 0x1370 from here would ask a 5 V source for 3 A. The PD path is the one place that
// negotiates now, and it does not vote out of this table: it arms its own rung from the contract's
// voltage (kIcl9v25a/kIcl9v30a above) and only after a PS_RDY. The two share 0x1370, so exactly one of
// them may own it at a time - see the lock pdChargerArm() takes in runIcl()'s state, which is why this
// controller is bounded by the measured ceiling and that one by the source's PDO.
struct IclStep { const char *name; int ua; };
constexpr IclStep kIclLadder[] = {
    { "sdp",   500000 },   // SDP_CURRENT_UA, smb5-lib.h:106
    { "float", 1200000 },  // FLOAT_CURRENT_UA, :110
    { "cdp",   1500000 },  // CDP_CURRENT_UA, :107
    { "dcp",   2300000 },  // DCP_CURRENT_UA, :109 (the Huawei-isolation value)
};
constexpr unsigned kIclStepCount = sizeof kIclLadder / sizeof kIclLadder[0];   // 4 steps
// How many sample tiers to leave between the arm and the verdict.  The vendor's own window is
// ICL_CHANGE_DELAY_MS = 1000 ms (smb5-lib.c:5678, used by icl_change_irq_handler at :5682-5723 to
// re-schedule icl_change_work after an ICL change).  One tier is 2 s, so a single tick already
// exceeds it; anything more would just be slower to report.
constexpr unsigned kIclSettleTicks = 1u;
// The second verdict, and the reason it exists (2026-11-25, measured on this unit): the PMIC's own
// collapse/UV bits do NOT fire when an armed limit starves the cell - the input simply sags into the
// charger's voltage-controlled loop and the cell feeds the system. The [charger] rows from that boot
// read port=sdp, ceiling=1500 (the echo of our own override), want=1500 and then ma=-575 on the boot
// transient and ma=+29 in steady state: 29 mA into a 7150 mAh cell is ten days to full, i.e. no
// charging, with no refusal bit to show for it. So the fuel gauge is the verdict instead, over a
// WINDOW rather than one sample, because the transient is negative and the steady state is slightly
// positive. kIclStarveMa is the vendor's own "is it charging" floor rounded up from a measurable
// number: below 100 mA this path is not charging a 7150 mAh cell in any useful sense.
constexpr int kIclStarveMa = 100;
constexpr unsigned kIclStarveTicks = 15u;   // 15 status cycles = 30 s of IBAT below the floor

// apsdName() below answers the same question that smblib_get_apsd_result() does
// (smb5-lib.c:594-608): the masked result byte is compared against `.bit` exactly, OCP is its
// own type, and QC_CHARGER_BIT in APSD_STATUS forces an HVDCP name unless the byte already
// says HVDCP3.  No table is needed for that, only the bit constants above.

// The vendor's own conversions: 122070 uV per LSB and 488281 uA per LSB (fg-reg.h:110/:113, applied at
// fg-util.c:1015-1054 and :960-1013). The products do not fit 32 bits — 65535 * 122070 is 8.0e9 — so
// they are computed at 64. MSOC is not linear: 255 is full, 0 is empty, and 1..254 map onto 1..99 as
// DIV_ROUND_CLOSEST((raw-1)*(100-2), 253)+1 (fg-util.c:859-910).
constexpr uint64_t kVoltNum = 122070ull, kVoltDen = 1000000ull;
constexpr int64_t kCurrNum = 488281, kCurrDen = 1000000;
constexpr uint32_t kMsocSlope = 98u, kMsocSpan = 253u;
// The physically impossible is how a wrong decode announces itself.
constexpr int kVoltMinMv = 2500, kVoltMaxMv = 5000, kCurrMaxMa = 20000;

// The SMB5 charge stage, BATTERY_CHARGER_STATUS_1 bits 2:0 (smb5-reg.h:30-41).
enum Stage : int { kStageInhibit = 0, kStageTrickle = 1, kStagePre = 2, kStageFullOn = 3,
                   kStageTaper = 4, kStageTerminate = 5, kStagePause = 6 };

// Three spellings of the command word, all READ opcodes, in the order the evidence puts them.
//
// 1 first, and it is not a guess but what this board's own drivers send. The gauge and the charger are
//   regmap clients with 2-byte register addresses (regmap-spmi.c:118 BUG_ON(reg_size != 2)) and every
//   address in this read set is above 0xFF, so regmap_spmi_read() splits them onto
//   spmi_ext_register_readl() (:133/:145); spmi.c:189 turns that into SPMI_CMD_EXT_READL = 0x38 and the
//   arbiter maps 0x38..0x3F onto PMIC_ARB_OP_EXT_READL = 1 (spmi-pmic-arb.c:67, :361-363).
//   DbyTouch.cpp issues exactly opcode 1 on exactly this tablet (kPmicOpRead = 1 at :4640, used at
//   :4740-4741) — the only hardware answer any SPMI command on this board has.
// 15 second: PMIC_ARB_OP_READ, the direct read the same switch reaches at opc 0x60..0x7F, for the case
//   where a v5 arbiter takes the SID from the APID map and the channel already *is* the peripheral.
// 13 with the SID at bits 23:20 last, and knowingly *not* what this driver tree does on v5:
//   pmic_arb_fmt_cmd_v2 (spmi-pmic-arb.c:1025) drops the SID and only fmt_cmd_v1 (:1020) writes it. It
//   stays because this board has already shown source and hardware disagreeing about a layout — the v7
//   assumption that answered rc=2 "spmi:layout" on 2026-11-01 — and it is third so that the insurance
//   costs a timeout only once both source-derived spellings have failed.
struct OpForm { uint32_t opcode; bool withSid; };
constexpr OpForm kOpForms[] = { {1, false}, {15, false}, {13, true} };
constexpr unsigned kOpFormCount = 3u;
// The same three shapes on the write side, with the opcodes the same file's write switch produces:
// spmi_ext_register_writel() sends SPMI_CMD_EXT_WRITEL + 0 = 0x30 (spmi.c:267, include/linux/spmi.h:35)
// for any register above 0xFF because regmap-spmi.c:159-178 splits those onto the long form, and
// pmic_arb_write_cmd() maps 0x30..0x37 onto PMIC_ARB_OP_EXT_WRITEL = 0 (:415-417, :65-70). 0x40..0x5F
// would be PMIC_ARB_OP_WRITE = 14 and 0x00..0x0F PMIC_ARB_OP_EXT_WRITE = 2, so those are the second
// and third spellings; the SID rule is the read ladder's rule (fmt_cmd_v2 drops it, fmt_cmd_v1 keeps
// it - :1020-1028).
constexpr OpForm kWriteForms[] = { {0, false}, {14, false}, {2, true} };
constexpr unsigned kWriteFormCount = 3u;
// What the ladder can cost, and the number the runtime tier's budget note argues against: a store
// whose remembered form answers with an error bit is retried under every spelling, so ONE logical
// write is at most 1 + kWriteFormCount = 4 arbiter transactions, and the tier's widest tick
// (kPdRtWriteMax = 11 writes) is 44 of them. Pinned here rather than beside that note because this
// is where the count is declared.
static_assert(kWriteFormCount == 3u, "one logical write is at most 1 + kWriteFormCount transactions");
static_assert(kPdRtWriteMax * (1u + kWriteFormCount) == 44u,
              "the runtime tier's widest tick is 44 bus transactions");
// Every register the write path addresses must sit inside the one 256-byte channel that was
// mapped for it.  This is the check that would have failed the 2026-11-06 data abort at
// compile time instead of on the tablet.
static_assert(kRegWdata0 + 4u <= kChnlsSize, "write register outside the mapped channel");
constexpr uint32_t kCmdOpShift = 27u, kCmdAddrShift = 4u, kCmdSidShift = 20u;

constexpr unsigned kApidTable = 0x60u;   // the USID-2 peripheral ids in use run 0x10..0x41

// Two timers, which is upstream's own shape: ShengBattery.cpp keeps a 60 s refresh timer for the whole
// cycle and a 2 s kRequestMs beside it (ShengBattery.cpp:47 kRequestMs = 2000, kRefreshMs = 60000). The
// fast tier here re-reads only the fields the charge rule consumes and publishes them; the 60 s tier
// keeps the full official cycle. With one 60 s timer a plug or an unplug waited up to a whole cycle to
// reach powerd, which is the measured 「反应很迟钝，得等好一会才正确反馈」. The vendor never waits that
// long because its driver reacts on the usbin_change_pend interrupt; this service has no PMIC interrupt
// path at all (native_battery_stats[9] is 0 and bit 4 of [5] says notifications are not enabled), so the
// 2 s tier is the substitute until an interrupt is wired.
constexpr uint32_t kFirstMs = 250, kRefreshMs = 60000, kStatusMs = 2000;
// The report's own cadence. 60 s since r12, and the number follows the stage ring rather than the
// console. r11b's run showed every timestamped line stopping near uptime 42 s while the panel kept
// redrawing once a second, which leaves the stage row pdReport() writes as the only record of the late
// boot - and that ring keeps BP_HISTORY = 6 entries (package/BootProgressCore.h:7). Six intervals are
// the coverage, so 60 s covers the last six minutes where 30 s covered three.
//
// THE PET NO LONGER SHARES THIS NUMBER, and r20 is the round that says why it must not: the pet rides
// on the report, so a report that is skipped - one read failed - leaves the watchdog unfed for two
// whole periods, 120 s against the cutoff porting.toml records near 128 s, and the run that skipped
// twice went 180 s. Splitting the two numbers is what makes one skipped report harmless: the report
// keeps 60 s for the stage ring's sake, and the pet's own gate opens at half of it.
constexpr unsigned kReportMs = 60000u;
// The minimum spacing between two pets, and the authorisation's own floor (at least 30 s apart). Half
// the report period on purpose: it is the threshold the gate compares the elapsed time against when a
// report does run, so one missed report can no longer push the gap past the firmware watchdog's ~128 s
// - the worst case becomes 120 s of wall time instead of 180 s.
constexpr unsigned kPetIntervalMs = 30000u;

// ---- one refresh cycle ---------------------------------------------------------------
//
// The shape is upstream's (package/ShengBattmgr.c): a cycle walks a field table, reads each field once,
// treats a field that does not answer as INVALID FOR THIS CYCLE and reads it again in the next one, and
// the snapshot reaches powerd only at the end of a whole cycle (ShengBattery.cpp:150,
// `if (result == BmCycleDone) publish()`). Nothing in that design can freeze a value in place; the
// closest upstream comes to giving up is sheng_battmgr_timeout(), which clears the bit of the one field
// it was holding and moves the cursor on (ShengBattmgr.c:99-106).
//
// A field is -1 unless the bytes answered, agreed with their shadow copy and decoded inside the
// physically possible range. `why` is one byte per field, in the table order below, so a field that is
// absent always has a non-zero reason beside it and an absent measurement never looks like a zero.
enum Why : uint32_t {
    kWhyOk = 0,        // the field holds a reading
    kWhyNoApid = 1,    // the APID map has no channel for that peripheral
    kWhyTimeout = 2,   // the transaction never signalled DONE
    kWhyShadow = 3,    // the register and its copy disagree; the vendor refuses these too
    kWhyRange = 4,     // the bytes decoded to a physically impossible number
    kWhyError = 5,     // DONE with FAILURE|DENIED|DROPPED set
    kWhyNoMap = 6,     // the observer window did not map, so no transaction can be issued at all
    kWhySlowOnly = 7,  // the field belongs to the 60 s tier; the 2 s tier left it alone this cycle
};

// In the order the vendor's status rule consumes them: the gauge numbers, then the presence and
// power-path bits that say a cable is feeding the board, then the charger's own enable, health and
// termination state, then the battery terminal and thermistor.
enum Field : unsigned { kFieldSoc = 0, kFieldV, kFieldI, kFieldPlug, kFieldOnline, kFieldSuspend,
                        kFieldInputCfg, kFieldIclCfg, kFieldIclMax, kFieldIclNow, kFieldFloatVolt,
                        kFieldEnable, kFieldHealth, kFieldStage, kFieldTerminal, kFieldTherm,
                        kFieldCount = 16u };

struct Sample {
    int soc, mv, ma, plug, online, suspend, il, iclc, iclm, icl, flt, enable, stage, cold, hot,
        terminalMissing, thermMissing, rtRaw;
    uint8_t why[kFieldCount];
    // The engine signalled neither DONE nor an error bit for any candidate spelling of one field. That
    // ends this cycle; it does not end the battery.
    bool engineSilent;
    unsigned txns, clean, timeouts, errors;
    // What the input current controller saw and asked, and what its own transactions cost. The RW
    // channel is a different channel from the observer one, so a request that does not answer is
    // counted here and never joins the read totals - a dead write path must not be allowed to make a
    // healthy read cycle look deaf, or the other way round.
    int apsd, apsr, want;
    unsigned wOps, wOk, wTimeouts, wErrors, wDenied;
};

inline void noteWhy(Sample &s, unsigned field, uint32_t reason) {
    s.why[field] = static_cast<uint8_t>(reason);
}

inline bool has(const Sample &s, unsigned field) {
    return s.why[field] == kWhyOk;
}

inline uint32_t rd32(uintptr_t base, uint32_t reg) {
    return *reinterpret_cast<volatile uint32_t *>(base + reg);
}

// Map one physical window uncached. The idiom and the lifetime policy are CpuFreqProbe.cpp:78-84: the
// IODeviceMemory is dropped as soon as the map exists and the map lives for the rest of the boot,
// because this service is never torn down — the platform's attachment keeps it, and the timer it owns
// has no other way to reach the arbiter.
volatile uint32_t *mapWindow(uint64_t base, uint64_t size, IOMemoryMap **keep) {
    IODeviceMemory *memory = IODeviceMemory::withRange(base, size);
    if (!memory) return nullptr;
    *keep = memory->map(kIOMapAnywhere | kIOMapInhibitCache);
    memory->release();
    if (!*keep) return nullptr;
    return reinterpret_cast<volatile uint32_t *>(static_cast<uintptr_t>((*keep)->getVirtualAddress()));
}

// ---- the PD event table ---------------------------------------------------------------------------
//
// Why it exists. The console ring on this board holds roughly eighteen seconds of output, and the rows
// that mattered on the 2026-12-01 capture were written at 22-31 s of uptime and were gone by the time
// the log was read: that run's `pd vdm svid=` rows survived four times while its `pd exit=14` rows
// survived twice. A line printed once is therefore not a record. This is what replaces it - a fixed
// table of the events a reader needs, replayed by a report that runs long after the ring has discarded
// the original rows.
//
// The table is APPEND-ONLY. An event that does not fit is counted and dropped; it is never written over
// an older one, because the oldest entries are the ones that explain why the contract did or did not
// form. The report prints the entries and the drop count, so a full table says so in the one place a
// reader looks.
//
// Codes are compact because each one becomes one row when replayed; a and b carry the numbers that row
// would have printed, and each code names the function that records it:
enum PdEv : unsigned {
    kPdEvVdmRx = 1,      // pdAnswerVdm(): a vendor-defined data frame arrived.  a = SVID, b = command
    kPdEvNak = 2,        // pdAnswerVdm(): this sink's one VDM reply was stored. a = msgid, b = rc
    kPdEvCapsRx = 3,     // pdAnswerCaps(): a Source_Capabilities arrived.      a = header, b = objects
    kPdEvPdoChosen = 4,  // pdAnswerCaps(): the offer this sink picked.        a = mV, b = mA asked
    kPdEvReqTx = 5,      // pdAnswerCaps(): the Request was stored.            a = msgid, b = RDO
    kPdEvReqFail = 6,    // pdAnswerCaps(): the Request was refused.           a = rc, b = failing store
    kPdEvPsRdy = 7,      // pdHandshake(): the source confirmed the contract.  a = mV, b = mA
    kPdEvHardReset = 8,  // pdHardResetRecover(): a reset frame arrived.       a = RX frame type, b = 0
    kPdEvDupDrop = 9,    // pdDuplicateRx(): a repeat was dropped.             a = id, b = type
    kPdEvOther = 10,     // pdHandleFrame(): any other control/data frame.     a = type, b = header
    kPdEvChgStep = 11,   // pdChargerArm(): one ordered charger write landed.  a = step, b = rc
    kPdEvChgAbort = 12,  // pdChargerArm(): the sequence stopped here.         a = step, b = rc
                         //   the same code is used by the 2 s tier's rollback retry, whose own step
                         //   numbers are outside the arm's 1..4: a = 9 is a retry that failed again
                         //   (b = which retry), a = 10 is "0x1344 read 0x02 with no contract armed",
                         //   a = 11 is the 2 s tier giving up on this episode (b = the budget spent),
                         //   a = 12 is a PS_RDY whose contract was NOT claimed, because the charger
                         //   could not be armed for it (b = 0).
    kPdEvChgRoll = 13,   // pdChargerRollback(): one rollback write landed.    a = step, b = rc
    kPdEvPetSkip = 14,   // pdReport(): the watchdog was NOT fed.              a = reason, b = rc
    kPdEvHresetCap = 15, // pdRuntimeFrame(): a reset frame was NOT repaired.  a = RX frame type,
                         //   b = repairs this plug episode had already spent (kPdRtHresetMax)
    kPdEvRtFastCap = 16, // pdRtFastFuse(): the fast window spent a fuse. a = ticks, b = pdRtState
                         //   it was in when the fuse fired. a == kPdRtFastMaxTicks is the tick gate;
                         //   an a below it is the wall clock or the silent-arbiter fuse (step 0 of
                         //   pdRuntimeFastStep()), and that small a is what tells them apart
};
enum { kPdEvMax = 40 };
struct PdEvent { unsigned at; unsigned code; unsigned a; unsigned b; unsigned n; };

// ---- the runtime tier's states, and the one number its report row prints --------------------------
//
// Numbered rather than spelled out in the row because the row is a panel line that is already ~85
// characters long and "rt=" is one digit, so the mapping lives here rather than in a reader's head:
//   0 off   - dby-pd=0, or the receiver never opened: the tier does nothing at all, not even a read
//   1 idle  - no cable. The plug bit is the only thing that can leave this state
//   2 open  - the insert edge: re-shape 0x4c/0x46 once, and start listening on the next tick
//   3 caps  - listening, and asking on the bounded cadence above until a caps arrives
//   4 req   - a Request is on the wire; waiting for Accept, PS_RDY or one of the three refusals
//   5 on    - PS_RDY claimed and the charger armed for it: the contract is live
enum PdRt : unsigned {
    kPdRtOff = 0, kPdRtIdle = 1, kPdRtOpen = 2, kPdRtCaps = 3, kPdRtReq = 4, kPdRtOn = 5,
};

}  // namespace

// Two IOTimerEventSources on the service's own work loop - upstream's 60 s refresh and 2 s kRequestMs
// pair, split by the field set they read rather than by a request queue. There is still no inbox:
// nothing here is asynchronous, a transaction answers inside the poll in readByte() or it is dead.
class DbyBattery : public IOPMPowerSource {
    OSDeclareDefaultStructors(DbyBattery)

    IOWorkLoop *loop = nullptr;
    IOTimerEventSource *timer = nullptr, *statusTimer = nullptr, *reportTimer = nullptr;
    IOMemoryMap *coreMap = nullptr, *cnfgMap = nullptr, *obsMap = nullptr;
    volatile uint32_t *obs = nullptr;
    // USID-2 peripheral id -> APID, filled by census(). -1 means firmware left no channel for that
    // block in this view, which is a per-field reason rather than a failure of the whole sample.
    int apid[kApidTable];
    // The command-word spelling: -2 until the first transaction has tried the ladder, then the index
    // that answered, or -1 once every candidate has failed. Zero-initialising this to a real index
    // would silently skip the ladder on the first read, so the -2 is load-bearing.
    int form = -2;
    bool published = false;
    unsigned samples = 0;
    // What the root domain was last told about AC: -1 has never been told. Its own field boots true
    // (IOPMrootDomain.cpp:1667) and receivePowerNotification() is the only writer (:8459-8461), so a
    // board that never calls it reports AC attached for the whole boot no matter what the registers say.
    int acTold = -1;

    // The controller's own state, which has to survive across cycles because a limit is measured in
    // one cycle, armed in the next and judged in the one after that.
    //   phase 0 idle, 1 measure, 2 read-ceiling, 3 apply, 4 settle, 5 verify, 6 hold
    //   step is the index into kIclLadder being armed, good the index last armed without a refusal,
    //   ceiling/aicl0 are the two measurements in mA, snk is TYPE_C_SNK_STATUS raw (-1 unread, never
    //   0), reran says the AICL re-run was actually issued, and locked latches the controller off for
    //   the rest of the boot.  ibPos/ibNeg count the sign of IBAT across the cycles, which is what
    //   turns 电充不进去 into two numbers instead of an interpretation.
    bool iclWrite = false;
    unsigned iclPhase = 0, iclStep = 0, iclGood = 0, iclTicks = 0;
    bool iclLocked = false, iclReran = false;
    int iclCeiling = -1, iclAicl0 = -1, iclSnk = -1;
    unsigned ibPos = 0, ibNeg = 0;
    // Consecutive cycles whose measured IBAT stayed under kIclStarveMa while an override was armed.
    // Reset by any sample that clears the floor, so a load transient cannot accumulate into a verdict.
    unsigned iclStarveTicks = 0;
    // How many times the window closed on a starved cell and the ladder stepped down or gave up, so a
    // reader can tell "never starved" from "starved and recovered".
    unsigned iclStarveEvents = 0;
    // The command-word spelling for writes, on the same -2 rule the read ladder uses: -2 means the
    // ladder has not run, -1 means every spelling failed. Zero-initialising it would skip the ladder.
    int wForm = -2;
    bool rwTried = false;
    IOMemoryMap *rwMapUsb = nullptr, *rwMapMisc = nullptr, *rwMapPdphy = nullptr;
    volatile uint32_t *rwUsb = nullptr, *rwMisc = nullptr, *rwPdphy = nullptr;
    // dby-pd: parsed in startService(), consumed by pdphyListen() and then pdphyGetSourceCap(), each
    // exactly once and never again. Three flags rather than one because "the gate is open", "the open
    // has already run" and "the one frame has already been sent" are different facts to a reader, and
    // the last two keep a retried startService() from toggling 0x46 twice or sending a second frame.
    bool pdListen = false, pdWatched = false, pdTxRan = false;
    // The message id the NEXT frame out of 0x60 carries, and the only piece of transmit state that
    // outlives one call. The spec requires every frame's id to differ from the previous frame's (a
    // receiver drops the repeat as a retransmission), so pdNextMsgId() is the single SOURCE of ids:
    // Get_Source_Cap, the tail's repeats and the Request all take theirs from it in order, and
    // pdSendFrame()/pdSendRequest() record the id the block actually took (a store that fails half way
    // leaves the counter where it was, so it can never hand out an id twice).
    unsigned pdLastMsgId = 0;
    // True once a PS_RDY has answered this sink's Request. It stops the tail's Get_Source_Cap repeats
    // - a contract that exists does not need its capabilities asked for again - while every frame the
    // source sends later is still taken, because the tail keeps listening either way.
    bool pdContract = false;
    // WHICH REQUEST IS OUTSTANDING, LATCHED WHEN IT LEAVES rather than read off the newest caps. r20
    // armed the charger side from pdHandshake()'s cur* locals, and those follow every Source_Capabilities
    // that arrives - so a handshake window in which a re-announcement produces a second Request could
    // arm the 9 V row off the second one while the PS_RDY that actually arrived answered the first. The
    // triple is written once per Request that was really stored (pdAnswerCaps() -> pdLockRequest()) and
    // consumed once, by the PS_RDY branch, so what 0x1370/0x1344 get is what the source agreed to.
    bool chgReqValid = false;
    unsigned chgReqMv = 0, chgReqOp = 0, chgReqPdo = 0;
    // The event table from the block above the class, and the two counts that make its limits visible.
    // pdEvDropped is non-zero only once the table filled; nothing is ever written over an older entry.
    PdEvent pdEv[kPdEvMax];
    unsigned pdEvCount = 0;
    unsigned pdEvDropped = 0;
    // How many Requests this sink stored, which is the report's pdreq= term: it separates "a contract
    // exists" from "a contract was negotiated and then thrown away".
    unsigned pdReqCount = 0;
    // Counts that make the judgement survive the ring. pdReqCount answers "was a Request stored";
    // these three answer the question above it - did a Source_Capabilities ever ENTER the caps
    // branch, did a VDM ever enter pdAnswerVdm(), and was a NAK ever stored. Each is incremented once
    // at the exact point that decides it (never per poll) and printed on the repeating `pd s` row,
    // which is the one row the console ring is guaranteed to still hold when the log is read: a
    // counter that stays 0 while the probe clearly ran is the measurement, not the absence of one.
    unsigned pdCapsSeen = 0, pdVdmSeen = 0, pdNakSeen = 0;
    // The charger side. chgArmed is true from the moment the ordered sequence in pdChargerArm()
    // completed to the moment something rolls it back (a failed step, or a Hard Reset received);
    // chgRestoreIcl remembers that 0x1370 still has to go back to kIclRestore, which the authorisation
    // allows only once the cable is known to be out - i.e. in pdReport(), the only code here that reads
    // INT_RT_STS long after the boot.
    bool chgArmed = false, chgRestoreIcl = false;
    // AN INCOMPLETE ROLLBACK IS A STATE, NOT AN EVENT. r20 cleared chgArmed before the three rollback
    // stores, so a store that never landed (0x1344 stays 0x02) was left with chgArmed false - the
    // permission standing and nothing in the file that would ever take it down again, because every
    // rollback path is gated on the flag that had just been cleared. chgRollbackPending is what keeps
    // that state visible: it is set by a rollback whose writes did not all land, it is retried by the
    // 2 s tier up to kChgRollRetryMax times, and it is cleared only by a rollback that succeeded.
    bool chgRollbackPending = false;
    unsigned chgRollbackTries = 0;
    // AN EPISODE IS ONE ATTEMPT TO GET THE CHARGER SIDE BACK TO THE FIRMWARE'S OWN STATE, and these
    // two belong to one episode rather than to the boot. An episode BEGINS at any of: the 2 s tier's
    // plug edge in either direction (a different cable is a different source), a Hard Reset received
    // (the negotiation it belonged to is over), the first failure of a rollback that had been landing
    // (pdChargerRollback() sets chgRollbackPending), a completed arm (the contract is the episode's
    // successful end), and a completed rollback. It ENDS at the last two, or when the budget below is
    // spent.
    //
    // r21 kept chgRollbackTries for the whole boot, which made the budget a boot budget: the first
    // give-up spent it, and from then on the 2 s tier hit "tries >= kChgRollRetryMax" on its first
    // pass of every later episode and retried ZERO times. chgRollGiveUp is the give-up itself, kept
    // apart from the flag above because they answer different questions: chgRollbackPending is "a
    // teardown owed", chgRollGiveUp is "the 2 s tier is done asking". It is what releases reason 8 in
    // pdReport() (a refusal that can no longer buy anything) and what the unplug edge, the plug edge,
    // the Hard Reset and pdReport()'s slow retry all key off to start asking again.
    bool chgRollGiveUp = false;
    // WHICH CONTRACT THE ARM WAS FOR. The gate at the top of pdChargerArm() reads these, so "already
    // armed" means "armed for this contract" and not "some contract, some time ago": mv decides 0x1344
    // and the PDO's own current decides the 0x1370 rung, so that pair is the register-relevant
    // identity of a contract.
    unsigned chgArmMv = 0, chgArmPdo = 0;
    // Whether this file has ever completed an arm in this boot. Every rollback path - the retry above,
    // the 0x1344 watch in sample(), the read gate in pdReport() - is meaningless before the first arm
    // and dangerous after it: 0x1344 may legitimately read 0x02 because the FIRMWARE put it there, and
    // clearing a permission this file never asked for, then writing 0x1370 = 0x1E on the unplug, would
    // be this driver rewriting a policy it never negotiated. One flag, checked everywhere.
    bool chgEverArmed = false;
    // The port's presence bit as the LAST 2 s sample read it, which is what lets that sample see the
    // 1 -> 0 edge that means the cable left. That edge is the one moment pdChargerRollback() must run
    // outside a Hard Reset: r19 only rolled back on a reset, so an unplug left the 9 V permission and
    // the override standing with no contract behind them. False before the first successful read is
    // the honest value - an edge from "not read yet" to "in" is not an unplug, and a first read of
    // "out" is not one either.
    bool plugLast = false;
    // ── THE RUNTIME TIER'S STATE ────────────────────────────────────────────────────────────────────
    // Every fact that makes the receive path work AFTER startService() returned lives here. Two of
    // them are the reason the tier can exist at all: pdRtState, because a state machine that is not
    // written down is a set of booleans whose combinations nobody enumerated; and pdPhyOk, because
    // touching 0x4b/0x48/0x4a is only legal for a receiver this file actually opened.
    unsigned pdRtState = 0;         // PdRt, 0 = off; the enum is above the class
    bool pdPhyOk = false;           // pdphyListen() reached its listen loop: 0x46 bit0 and 0x4c are ours
    // TRUE INSIDE THE TIMER CALLBACKS, and false everywhere else. It exists for one call - pdSettle() -
    // and it is the mechanism behind "no IOSleep on a timer": the two settles the boot path spends (the
    // 3 ms transmit settle and the 50 ms post-reset guard) are skipped, not shortened, while it stands.
    bool pdInTimer = false;
    // THE TWO DEADLINES, ON THE BOOT'S CLOCK. Both were tick counters until the tick's unit was
    // questioned: a tick is one sample() call, whose length is 2 s or 60 s depending on which timer
    // drove it (kPdRtAskSec's note carries the arithmetic). pdRtReqAt is the second the outstanding
    // Request was stored on - the Accept branch moves it, which is exactly what "restart the
    // deadline" means - and pdRtAskAt the second of the last Get_Source_Cap this tier sent. Both are
    // read as `at - field >= kPdRt...Sec`: unsigned, so correct across one wrap of the uptime
    // counter. "Due on this tick" is the same subtraction read backwards, `field = at - k...Sec`, at
    // the three places that want an immediate ask (a new episode's open, a repaired reset).
    unsigned pdRtReqAt = 0;
    unsigned pdRtAskAt = 0;
    unsigned pdRtAsk = 0;           // Get_Source_Cap asks spent in this plug episode
    unsigned pdRtNak = 0;           // VDMs answered with a NAK in this plug episode
    unsigned pdRtOpenTries = 0;     // open attempts spent in this plug episode
    // THE HARD RESET REPAIR'S OWN BUDGET, per plug episode - see kPdRtHresetMax. pdRtHreset counts
    // the repairs this episode has spent; pdRtHresetCapped is the cap's single row and event, so a
    // source that keeps signalling a reset cannot turn the repair into the console's only writer.
    unsigned pdRtHreset = 0;        // Hard Reset repairs spent in this plug episode
    bool pdRtHresetCapped = false;  // the cap's row and event have been written
    // The two counters the report prints, and both are PER REPORT rather than per boot: the question
    // they answer is "is the tier moving NOW", and a boot-long total looks identical on a healthy board
    // and on one whose receiver died at 20 s. pdRtFrames counts every token the tier consumed (a failed
    // take included - the token was there either way), pdRtPlugs every plug edge it was handed.
    unsigned pdRtFrames = 0, pdRtPlugs = 0;
    // ── THE FRAME-HISTORY RING (r32) ──────────────────────────────────────────────────────────────
    // Storage only. pdRtFhNote() writes these and cannot fail, and nothing in the ring reads a register,
    // stores one, or prints: it is the one thing this file records at a point where a response deadline
    // may be running, so it costs a take a few stores and nothing else. pdRtFhNext is the write index,
    // pdRtFhUsed how many slots this episode has filled (saturating, so "older than the ring" and "never
    // written" stay distinct), pdRtFhSeq the uncapped token count the live row numbers itself with.
    uint16_t pdRtFh[kPdRtFhMax] = {};
    unsigned pdRtFhNext = 0, pdRtFhUsed = 0, pdRtFhSeq = 0;
    // The deferred live row. The newest header waits here for the next SLOW tick because the tick that
    // took it may be one kPdRtFastMs away from the store that answers it (pdRtFhRow()).
    bool pdRtFhPend = false;
    unsigned pdRtFhPendHdr = 0, pdRtFhPendSeq = 0, pdRtFhRowed = 0;
    // ── WHAT THE LAST INSERT-EDGE OPEN SAW (r33) ──────────────────────────────────────────────────
    // pdRuntimeOpen() reads three bytes FIRST and stores nothing before them; whether the receiver is
    // still shaped after a replug is the question the replug defect turns on, and the row that prints
    // those three values goes through kprintf, which stops about 42 s into a boot. A cable moved at
    // minute three is exactly the case this whole tier exists for, so the three ride in the PDR1 blob
    // instead: msgcfg is 0x40 as read (0xff = no answer), en is 0x46's byte BEFORE any store, and
    // wrote says whether the open FOUND a byte that disagreed - 0 means filter and enable already
    // agreed, i.e. the block still looked open. Before r34 that also meant "the receiver was never
    // restarted", because the open stored nothing else; since r34 the restart is unconditional on a
    // fresh edge, so that second reading moved to rf= (below) and wrote kept this one.
    unsigned pdRtMsgCfg = 0xffu, pdRtOpenEn = 0xffu, pdRtOpenWrote = 0xffu;
    // ── WHAT THE OPEN HAD TO RE-ARM (r34) ─────────────────────────────────────────────────────────
    // The r33 three say what the open FOUND; these two say what it then DID, because after r34 a
    // replug that finds everything shaped still stores the restart, and wrote= has to keep meaning
    // what r33's blobs already carry it to mean. pdRtOpenRearm is the kPdRw* bitmask below and it
    // rides in the blob as rf= (appended after wr=, so no existing field moves).
    unsigned pdRtOpenRearm = 0;
    // TRUE FOR THE ONE TICK THAT FOLLOWS A PLUG EDGE, consumed by pdRuntimeOpen(): it is what makes
    // the forced restart happen once per episode rather than on the boot's own first open and rather
    // than once per kPdRtOpenTries retry inside the same episode.
    bool pdRtOpenFresh = false;
    // THE PLUG EDGE, as sample()'s one edge test decided it. Set there and consumed here, inside the
    // same sample() call, so two independent edge detectors can never disagree about which tick a
    // cable moved. The tier acts on the flag and clears it in the same breath.
    bool pdRtEdgeUp = false, pdRtEdgeDown = false;
    // ── THE FAST NEGOTIATION WINDOW (r28) ────────────────────────────────────────────────────────
    // pdRtFastTimer polls 0x4B every kPdRtFastMs while pdRtState is Open, Caps or Req, and is
    // cancelled in every other state. pdRtFastSync() is the ONE place that arms or cancels it: the
    // callback does not re-arm itself any more (fastTickAction()), it hands the fired deadline back
    // to the sync, so "the tier left the negotiation" cannot be spelled differently in two branches
    // and a deadline exists exactly while pdRtFastArmed is true.
    IOTimerEventSource *pdRtFastTimer = nullptr;
    bool pdRtFastArmed = false;
    // The window's age, in the two units of the two parallel fuses (kPdRtFastMaxTicks's note): the
    // tick count, one per fast tick whatever that tick then does, and the uptime second the window
    // was FIRST armed in. Both are zeroed only when the tier leaves the three states, so a new plug
    // episode gets a whole fuse rather than the remainder of the previous one.
    unsigned pdRtFastTicks = 0;
    unsigned pdRtFastAtSec = 0;
    // Consecutive fast ticks skipped because the arbiter is silent - see pdRtEngineSilent.
    unsigned pdRtFastSilentTicks = 0;
    // True once a fuse has fired for THIS PLUG EPISODE, and cleared only when the tier leaves the
    // three negotiation states (kPdRtFastMaxTicks's note says why an episode and not a window).
    // Without it the very next tick would re-arm the timer and the fuse would bound nothing.
    bool pdRtFastCapped = false;
    // The arbiter's verdict, copied out of sample()'s Sample: engineSilent means the first
    // transaction of that cycle never signalled DONE, and live() ends the cycle on it. The fast step
    // reads this at the top of every tick and, while it stands, touches no register at all - one
    // kPolls ladder per tick against a bus that is not answering is exactly the cost this window
    // must not add to a broken arbiter. It is a per-cycle fact: only sample() clears it, and a fast
    // tick whose own poll finds silence sets it (pdRuntimeFastStep()).
    bool pdRtEngineSilent = false;
    // THE TRANSMIT THAT SPANS TWO TICKS. The payload (0x60/0x61, 0x62..0x65, 0x42) and 0x44 = 0 are
    // written in tick N; 0x44 = kPdTxControlSend is written in tick N+1, so the vendor's 3 ms settle
    // is one kPdRtFastMs interval and no IOSleep. While pdRtTxPending stands no other frame may be
    // staged, and it clears in exactly four places: the send byte landing (pdSendStaged()), the
    // send byte failing (same call), pdRtFastSync() cancelling a window whose state left the
    // negotiation (a detach, a reset, a contract that ended), and the fuse (pdRtFastFuse()).
    bool pdRtTxPending = false;
    unsigned pdRtTxMsgId = 0;       // the id the staged frame will carry
    unsigned pdRtTxKind = 0;        // kPdTxKind*, for the stage=b row a failed send byte prints
    // The watchdog tally the report prints: pets actually sent, cycles skipped, and the reason of the
    // last skip (0 = the last cycle was not skipped). A skip enters the event table only when its
    // REASON changes: a board with no cable would otherwise fill all 40 entries with the same row in
    // twelve minutes and push out the PD events the table exists for.
    unsigned wdPets = 0, wdSkips = 0, wdSkipWhy = 0;
    int wdLastRc = 0;
    // r21, and the two facts the pet's health gate now needs. wdReadsOkSeen is sticky: the gate asks
    // "did a report's reads answer at least once", not "did THIS cycle's reads all answer", because a
    // cycle that failed one unrelated read used to stop the pet for a whole period and two of those
    // went past the watchdog's cutoff (see kPetIntervalMs). wdReadFails counts the cycles whose reads
    // did not all answer, so relaxing the gate did not relax the accounting: a gauge that stops
    // answering is still visible on the wd row and still walks the reason codes.
    bool wdReadsOkSeen = false;
    unsigned wdReadFails = 0;
    uint64_t wdLastPetAt = 0;   // mach_absolute_time of the last pet, 0 = never
    // The window's own switch: true from the token that announces a frame until the Request answering
    // it has been stored, during which writeByte()/readByte() print nothing at all. Their two
    // diagnostics ("opcode N answered_addr") fire when the spelling ladder changes, which is rare but
    // not impossible inside a boot - and one of them landing between the token and 0x44 = 0x61 would
    // spend tSenderResponse on the console. This makes "no logging inside the window" a mechanism
    // rather than a convention: see pdAnswerFrame() and pdHandleFrame().
    bool pdQuiet = false;
    // Milliseconds since the last frame this probe took. The tail loop keeps it, and
    // pdHardResetRecover() resets it: the recovery runs three calls deep and has to restart the clock
    // the loop owns, because it is exactly that clock the post-reset wait is measured on.
    unsigned pdQuietMs = 0;
    // True from a hard reset until the source's own Source_Capabilities has been taken (or the tail
    // stops waiting and asks once). A vendor source re-announces itself 600-1000 ms after a hard
    // reset and waits tSenderResponse for the Request; asking first, or sleeping through that
    // announcement, is how a recovery turns one reset into a loop.
    bool pdAwaitCaps = false;
    // The take-failure ladder, counted in POLLS and not in token events. pdTakeBackoff is how many
    // 10 ms polls the tail stands down for; the loop itself decrements it on every poll, so a counter
    // can never sit frozen waiting for a token that has already been released. A stand-down is armed
    // ONLY when the failed take could not release the buffer (PdFrame::rel != 0): while that token is
    // still set no new frame can be latched anyway, and when the release did land the very next frame
    // has to be taken on the next poll - it may be the only Source_Capabilities the boot ever gets.
    unsigned pdTakeBackoff = 0;
    unsigned pdTakeStrikes = 0;
    // The receiver is written off only until the stand-down expires. A write-off that never ended
    // would make one broken take deafen the probe for the rest of the boot - including the hard-reset
    // recovery, which can only be reached through a take.
    bool pdTakeStuck = false;
    // A forced retry after a write-off does not print its own failure: the episode already has its
    // rows, and the whole point of the ladder is that a broken receiver cannot fill the ring.
    bool pdRetrySilent = false;
    // ONE budget for every row the receive ladder can print - "take failed", "rx stuck", "rx
    // recovered", "duplicate" - so a receiver that flaps cannot spend the ring on two kinds of row
    // instead of one. kPdTakeRows rows plus the one "capped" notice is the whole of it: seven lines,
    // whatever the window length and whatever the failure pattern.
    unsigned pdTakeRows = 0;
    bool pdTakeRowsCapped = false;
    // The MessageID of the last message received on SOP, -1 before the first one. PD numbers each
    // port's OWN transmissions and increments only after a send succeeds, so a repeat of the last id
    // received is a retransmission the spec says to discard. This is the ONLY id rule that governs a
    // frame we RECEIVE: a response carries the SOURCE's next id, never the id of the Request it
    // answers, and checking equality against our Request was the defect this field replaces. GoodCRC is
    // exempt: its id is the id of OUR frame that it acknowledges, not the source's own counter.
    int pdRxLastId = -1;
    // The TYPE of that same frame, and it takes part in the comparison. The duplicate rule keys on the
    // PAIR: a source numbers its own transmissions and wraps at 7, so a message that interleaves with
    // another reuses an id for a DIFFERENT message as soon as the counter comes round again. Measured
    // on the Apple 20 W source: a structured VDM with id 2 arrives, then Source_Capabilities whose
    // header 0x2561 also carries id 2 - and an id-only rule silently dropped the capabilities, which
    // is the one frame this sink cannot do without. Updated in the same place as pdRxLastId, never
    // separately, so the pair always describes one frame.
    int pdRxLastType = -1;
    // Per-APID write owner, from the ownership table census() already reads: 0xff when the table did
    // not answer. spmi-pmic-arb.c will not issue a write on a channel this EE does not own (:1007-
    // 1011) and neither will this file.
    unsigned char writeEe[kApidTable];

    // ---- the bus -------------------------------------------------------------------------------

    // True only when the arbiter said DONE with no FAILURE/DENIED/DROPPED bit, which is the branch
    // structure of pmic_arb_wait_for_done() (spmi-pmic-arb.c:243-275): DONE with an error bit is a
    // failed transaction and a timeout is not a result either.
    // 1 = DONE with no error bit and data taken, 0 = never signalled DONE, -1 = DONE with an error bit.
    // The three cases are not one failure: spmi-pmic-arb.c treats them apart, and so must the caller.
    int spmiAttempt(unsigned channel, const OpForm &f, uint8_t address, uint8_t *out, Sample &s) {
        volatile uint32_t *ch = reinterpret_cast<volatile uint32_t *>(
            reinterpret_cast<uintptr_t>(obs) + kObsEeStride * kOwnEe + kObsApidStride * channel);
        uint32_t cmd = (f.opcode << kCmdOpShift) | (static_cast<uint32_t>(address) << kCmdAddrShift);
        if (f.withSid) cmd |= kPmicUsid << kCmdSidShift;
        ch[kRegCmd / 4] = cmd;                       // pmic_arb_read_cmd(), under its own spinlock
        uint32_t status = 0;
        for (unsigned poll = 0; poll < kPolls; ++poll) {
            status = ch[kRegStatus / 4];
            if (status & kStatusDone) break;
        }
        if (!(status & kStatusDone)) { ++s.timeouts; return 0; }
        if (status & kStatusErrorMask) { ++s.errors; return -1; }
        *out = static_cast<uint8_t>(ch[kRegRdata0 / 4] & 0xffu);
        return 1;
    }

    // One SPMI write, in the vendor's own order: the byte into WDATA0, then the command word, then
    // DONE on the same request channel. Only the two peripherals the input-current path touches can
    // ever reach here, and only through a channel the ownership table gave to this EE.
    // 1 = DONE clean, 0 = never signalled DONE, -1 = DONE with an error bit.
    //
    // `ch` is the channel itself.  openWriteChannels() already folded 0x10000 * apid into the
    // address it mapped, so the stride must not be applied a second time here: doing that put the
    // first WDATA0 write 0x10000 * apid past the end of a 256-byte mapping and took a kernel data
    // abort on 2026-11-06 before a single row printed.  Nothing may be addressed outside the mapped
    // size, which the static_assert by kWriteFormCount pins so this cannot come back.
    int spmiWriteAttempt(volatile uint32_t *ch, const OpForm &f,
                         uint8_t address, uint8_t value, Sample &s) {
        // bc is bits 2:0 of the command word and is len-1; one byte is therefore 0 and needs no term
        // (pmic_arb_fmt_cmd_v2, spmi-pmic-arb.c:1025).
        uint32_t cmd = (f.opcode << kCmdOpShift) | (static_cast<uint32_t>(address) << kCmdAddrShift);
        if (f.withSid) cmd |= kPmicUsid << kCmdSidShift;
        ++s.wOps;
        ch[kRegWdata0 / 4] = value;
        ch[kRegCmd / 4] = cmd;
        uint32_t status = 0;
        for (unsigned poll = 0; poll < kPolls; ++poll) {
            status = ch[kRegStatus / 4];
            if (status & kStatusDone) break;
        }
        if (!(status & kStatusDone)) { ++s.wTimeouts; return 0; }
        if (status & kStatusErrorMask) { ++s.wErrors; return -1; }
        ++s.wOk;
        return 1;
    }

    // The write-side twin of readByte(), including its ladder. Returns 0 when the byte landed; the
    // non-zero reasons are named in the row rather than smoothed over.
    int writeByte(uint32_t ppid, uint8_t address, uint8_t value, Sample &s) {
        const unsigned periph = ppid & 0xffu;
        if (!rwTried) openWriteChannels(s);
        if (periph >= kApidTable || apid[periph] < 0) { ++s.wDenied; return 1; }
        if (writeEe[periph] != kOwnEe) { ++s.wDenied; return 2; }
        volatile uint32_t *win = rwWindow(ppid);
        if (!win) { ++s.wDenied; return 3; }
        if (wForm >= 0) {
            const int r = spmiWriteAttempt(win, kWriteForms[static_cast<unsigned>(wForm)],
                                           address, value, s);
            if (r == 1) return 0;
            if (r == 0) return 4;
            wForm = -2;
        }
        for (unsigned i = 0; i < kWriteFormCount; ++i) {
            const int r = spmiWriteAttempt(win, kWriteForms[i], address, value, s);
            if (r == 1) {
                const bool changed = wForm != static_cast<int>(i);
                wForm = static_cast<int>(i);
                if (changed && !pdQuiet)
                    kprintf("DbyBattery: write opcode=%u sid=%u answered addr=0x%x\n",
                          kWriteForms[i].opcode, static_cast<unsigned>(kWriteForms[i].withSid),
                          static_cast<unsigned>(address));
                return 0;
            }
            if (r == 0) return 4;
        }
        return 5;
    }

    // regmap_update_bits() semantics, which is all smblib_masked_write() is (smb5-lib.c:86-89): read
    // the byte, keep every bit the mask does not name, write the whole byte back. A register this
    // file cannot read is a register it will not write blind.
    int maskedWrite(uint32_t ppid, uint8_t address, uint8_t mask, uint8_t value, Sample &s) {
        uint8_t cur = 0;
        const Why w = readByte(ppid, address, &cur, s);
        if (w != kWhyOk) return 100 + static_cast<int>(w);
        const uint8_t next = static_cast<uint8_t>((cur & ~mask) | (value & mask));
        return writeByte(ppid, address, next, s);
    }

    // The three windows, mapped once, here, and only under a write gate: dby-battery=2 for the two
    // input-current blocks, dby-pd=1 for the PD PHY. The offset arithmetic is the vendor's
    // (0x10000 * apid, spmi-pmic-arb.c:1013) and the ownership test is the -EPERM at :1007-1011 moved
    // in front of the map: a channel another EE owns is not even asked for. The third pass costs one
    // mapping and one row; it writes nothing itself, so it cannot enable anything on its own.
    void openWriteChannels(Sample &s) {
        rwTried = true;
        for (unsigned pass = 0; pass < 3; ++pass) {
            const uint32_t ppid = pass == 0 ? kPpidUsb : (pass == 1 ? kPpidMisc : kPpidPdphy);
            const unsigned periph = ppid & 0xffu;
            if (periph >= kApidTable || apid[periph] < 0) continue;
            // 512 channels of 0x10000 are exactly the chnls window the dts describes
            // (kona.dtsi:3523-3529), so an apid at or past the end names an address no mapping can
            // cover.  The value is read out of the arbiter, so it is range-checked, not trusted.
            if (static_cast<uint64_t>(static_cast<int>(apid[periph])) >= (kChnlsRegionSize / kRwStride)) {
                kprintf("DbyBattery: ppid=0x%x apid=%d is outside the chnls region: no channel "
                      "mapped\n", ppid, apid[periph]);
                continue;
            }
            if (writeEe[periph] != kOwnEe) {
                kprintf("DbyBattery: ppid=0x%x write ee=%u is not this EE's %u: no channel mapped\n",
                      ppid, static_cast<unsigned>(writeEe[periph]), kOwnEe);
                continue;
            }
            IOMemoryMap **keep = pass == 0 ? &rwMapUsb : (pass == 1 ? &rwMapMisc : &rwMapPdphy);
            volatile uint32_t *w = mapWindow(kChnlsBase + kRwStride *
                                                    static_cast<uint64_t>(apid[periph]),
                                             kChnlsSize, keep);
            if (pass == 0) rwUsb = w; else if (pass == 1) rwMisc = w; else rwPdphy = w;
            kprintf("DbyBattery: rw channel ppid=0x%x apid=%d at 0x%x %s\n", ppid, apid[periph],
                  static_cast<unsigned>(kChnlsBase + kRwStride * static_cast<uint64_t>(apid[periph])),
                  w ? "mapped" : "did not map");
        }
    }

    // ---- the vendor's two input-current arms, transcribed ---------------------------------------
    //
    // smblib_set_icl_current() (smb5-lib.c:1487-1564) splits by the source type. The SDP arm
    // (:1500-1519) forces the request to SDP_CURRENT_UA under Huawei isolation and calls
    // set_sdp_current() (:1427-1481), which writes USBIN_ICL_OPTIONS' two speed bits and then
    // smblib_icl_override(SW_OVERRIDE_USB51_MODE); the tail at :1541-1559 then unsuspends the input
    // and re-runs AICL. The high-current arm writes the usb_icl charge parameter - one full byte,
    // (ua - min)/step with min 0 and step 50000 (smblib_set_charge_param :730-764, table
    // qpnp-smb5.c:143-149) - and takes SW_OVERRIDE_HC_MODE, for which the source explicitly skips the
    // AICL rerun (:1557-1559).
    //
    // Both override shapes come from smblib_icl_override() (:175-222) with this board's
    // chg->usb_third_bc_12 = true, which kona/DBY/common/huawei_charger.dtsi:147 gives by setting
    // `usb-thd-bc-12` on &pm8150b_charger and qpnp-smb5.c:472 reads. That is why SW_OVERRIDE_HC_MODE
    // here sets CMD_ICL_OVERRIDE bit 0 and clears ICL_OVERRIDE_AFTER_APSD (:189-196) instead of the
    // other way round, and why smblib_apsd_enable()'s BC1P2_SRC_DETECT_BIT is never touched: under
    // the same flag that helper forces detection OFF (smb5-lib.c:1005-1010), because this tablet asks
    // an FSA9685 rather than the PMIC what is plugged in.
    //
    // set_sdp_current()'s FORCE_FLOAT_SDP write (:1460-1473) is not reproduced: it fires only when
    // chg->real_charger_type says USB while the APS-D result says FLOAT, and real_charger_type is a
    // driver variable that the FSA9685 path fills (qpnp-smb5.c:1249). No register holds it, so an
    // offline service cannot know it and will not pretend to.
    // Each arm answers with the number of writes that did not land. It is the arm's own verdict, not
    // the sample's aggregate tally: a sequence where one of the five or six writes failed leaves a
    // register state that no table describes, and reading ok>0 as "applied" would print that state
    // as an applied override.
    unsigned applySdpArm(Sample &s) {
        unsigned failed = 0;
        failed += maskedWrite(kPpidUsb, kAdUsbinIclOptions,
                        static_cast<uint8_t>((1u << kIclOptionsUsb3p0Bit) |
                                             (1u << kIclOptionsUsb51Bit)),
                        static_cast<uint8_t>(1u << kIclOptionsUsb51Bit), s) != 0;   // :1475-1477
        failed += maskedWrite(kPpidUsb, kAdUsbinIclOptions, 1u << kIclOptionsModeChgBit, 0, s) != 0;   // :208-212
        failed += maskedWrite(kPpidUsb, kAdCmdIclOverride, 1u << kCmdIclOverrideBit,
                    1u << kCmdIclOverrideBit, s) != 0;                                       // :214-218
        failed += maskedWrite(kPpidUsb, kAdUsbinLoadCfg, 1u << kLoadCfgOverrideAfterApsdBit, 0, s) != 0;  // :220-222
        failed += maskedWrite(kPpidUsb, kAdUsbinCmdIl, 1u << kUsbinSuspendSetBit, 0, s) != 0;           // :775-777
        // smblib_run_aicl() :2683-2705: no rerun while the input is still suspended, otherwise one
        // bit in MISC 0x1644. The vendor's own tail call at :1543 repeats the three override writes
        // with the same values; one pass reaches the same register state, so the second is not sent.
        uint8_t path = 0;
        if (readByte(kPpidDcdc, kAdPowerPath, &path, s) == kWhyOk &&
            ((path >> kUsbinSuspendStsBit) & 0x01u) == 0)
            failed += maskedWrite(kPpidMisc, kAdAiclCmd, 1u << kAiclRerunBit, 1u << kAiclRerunBit, s) != 0;
        return failed;
    }

    unsigned applyHcArm(int ua, Sample &s) {
        unsigned failed = 0;
        failed += writeByte(kPpidUsb, kAdUsbinIclCfg, static_cast<uint8_t>(ua / 50000), s) != 0;  // :754, full byte
        failed += maskedWrite(kPpidUsb, kAdUsbinIclOptions, 1u << kIclOptionsModeChgBit,
                    1u << kIclOptionsModeChgBit, s) != 0;                               // :208-212
        failed += maskedWrite(kPpidUsb, kAdCmdIclOverride, 1u << kCmdIclOverrideBit,
                    1u << kCmdIclOverrideBit, s) != 0;                                   // :191-196
        failed += maskedWrite(kPpidUsb, kAdUsbinLoadCfg, 1u << kLoadCfgOverrideAfterApsdBit, 0, s) != 0;
        failed += maskedWrite(kPpidUsb, kAdUsbinCmdIl, 1u << kUsbinSuspendSetBit, 0, s) != 0;
        return failed;
    }

    // HW_AUTO_MODE, the state the vendor is in when it is not overriding anything (smb5-lib.c:196-201,
    // the arm that leaves icl_override and apsd_override at 0). This is the ladder's rollback, and it is
    // the vendor's own spelling rather than an invented "off". It answers the same way, so a rollback
    // that did not land is reported rather than assumed.
    //
    // 0x1366 IS A BIT FIELD, AND ONLY BIT 0 IS EVER WRITTEN. r21's F5 made this function write the whole
    // byte 0x02, on the strength of the record's mapping (porting.toml:901: "0x1366 (0x01 override /
    // 0x02 automatic)"). That mapping is REVERSED against the vendor source this file is transcribed
    // from, and r22 puts the byte back to what the vendor writes:
    //
    //   smb5-reg.h:301-304   USBIN_ICL_OPTIONS_REG = USBIN_BASE + 0x66
    //                        CFG_USB3P0_SEL_BIT = BIT(2), USB51_MODE_BIT = BIT(1),
    //                        USBIN_MODE_CHG_BIT = BIT(0)
    //   smb5-lib.c:196-205   HW_AUTO_MODE: usb51_mode = USBIN_MODE_CHG_BIT; and then
    //                        smblib_masked_write(chg, USBIN_ICL_OPTIONS_REG, USBIN_MODE_CHG_BIT,
    //                                            usb51_mode)
    //                        i.e. bit0 = 1, with a mask of BIT(0) and nothing else.
    //
    // So 0x01 is not "override" and 0x02 is not "automatic": bit0 = 1 IS the HW_AUTO spelling, and 0x02
    // sets bit1 = USB51_MODE, the 5 V/1 A mode select, which has nothing to do with HW_AUTO. Three
    // consequences, and they are why this is a maskedWrite of one bit rather than a byte:
    //   - the mask keeps bits 7:1, which are the firmware's (CFG_USB3P0_SEL among them) - a byte store
    //     rewrites bits this file never negotiated;
    //   - the whole-byte 0x02 r21 wrote into the rollback SELECTED USB51 rather than releasing anything,
    //     and combined with the arm's bit0 it could leave 0x03 = bit0|bit1, a mode no register table
    //     describes and no path in this file ever took back down;
    //   - the arm's own store has always been bit0 = 1, and the 2026-12-01 r19 run on this unit measured
    //     what follows it: icl_cfg = 0x2c (2200 mA, the override in force), a 9 V contract formed, and
    //     the cell charged at -3.05 A. That measurement outranks a record entry that has since been
    //     shown to be reversed, so the arm keeps its store and the other two join it.
    //
    // The two stores below keep maskedWrite for the same reason: their masks are single bits whose
    // neighbours belong to the firmware - which is exactly what a read-modify-write is for.
    unsigned applyHwAuto(Sample &s) {
        unsigned failed = 0;
        failed += maskedWrite(kPpidUsb, kAdUsbinIclOptions, 1u << kIclOptionsModeChgBit,
                              1u << kIclOptionsModeChgBit, s) != 0;
        failed += maskedWrite(kPpidUsb, kAdCmdIclOverride, 1u << kCmdIclOverrideBit, 0, s) != 0;
        failed += maskedWrite(kPpidUsb, kAdUsbinLoadCfg, 1u << kLoadCfgOverrideAfterApsdBit, 0, s) != 0;
        return failed;
    }

    const char *apsdName(uint8_t stat, uint8_t res) {
        if (!(stat & (1u << kApsdDoneBit))) return "not-done";
        if (res == kDcpResultBit && (stat & (1u << kQcChargerBit))) return "hvdcp2";
        if (res == (kDcpResultBit | kQc3ResultBit)) return "hvdcp3";
        if (res == (kDcpResultBit | kQc2ResultBit)) return "hvdcp2";
        switch (res) {
            case kSdpResultBit: return "sdp";
            case kOcpResultBit: return "ocp";
            case kCdpResultBit: return "cdp";
            case kDcpResultBit: return "dcp";
            case kFloatResultBit: return "float";
            default: break;
        }
        if ((stat & (1u << kQcChargerBit)) != 0) return "hvdcp2";
        return res == 0 ? "none" : "unknown";
    }

    // ---- the input-current controller ----------------------------------------------------------
    //
    // It runs on the 2 s tier because that is this tablet's own tempo for the same question:
    // bc12_change_work() retries the detection every 500 ms (qpnp-smb5.c:3390-3414) and the vendor
    // would react to the usb_plugin/apsd-done interrupts in milliseconds.
    //
    // What it does is the vendor's sequence for a plugged source, transcribed into the one state a
    // host can reach without the charger driver: check that a software limit is legal at all
    // (smb5-lib.c:1498-1500), ask the hardware what the cable gives (smblib_run_aicl(), :2683-2705),
    // read the answer back out of the two status bytes (AICL_ICL_STATUS_REG :135 and
    // ICL_MAX_STATUS_REG :133, which is what smblib_get_icl_current() reports at :1570-1580), arm
    // the largest value in this board's own table that the answer allows, and believe the
    // real-time status when it says the source refused.
    //
    // It does not climb.  The 2026-11-06 rows are why: with a free ladder the arm ended at DCP's
    // 2300 mA while the PMIC's status bytes said 500, and IBAT went from +548 mA at want=1200 to
    // -861 mA at want=2300.  An arm above what a source can give does not buy current; the input
    // sags, the charger's own voltage-controlled loop throttles to nothing, and the cell pays for
    // the system load.  The ceiling therefore picks the value and the table bounds the ceiling.
    //
    // Phases:
    //   0 idle     - no cable, or the write tier is off.  Nothing is touched.
    //   1 measure  - the DAM guard, then smblib_run_aicl(RERUN_AICL) so the status bytes are a fresh
    //                measurement of the cable that is in the port now and not Android's last latch.
    //                The input-current registers are still untouched at this point.
    //   2 ceiling  - read both status bytes; the larger is the ceiling, because a limit that some
    //                Android voter had already pulled down is not evidence that the cable cannot give
    //                more.  Neither answering is answered with SDP_CURRENT_UA, the value
    //                update_sw_icl_max() votes for an ordinary USB host port (smb5-lib.c:1516 and
    //                :6243-6248, smb5-lib.h:106).  Never 0, never "unknown".
    //   3 apply    - one arm of smblib_set_icl_current() for the voted value: the SDP/USB51 arm at
    //                500, the high-current arm above it, exactly as :1487-1564 splits them.
    //   4 settle   - kIclSettleTicks ticks without writing, so the judgement reads a settled input.
    //   5 verify   - USBIN INT_RT_STS: COLLAPSE (bit 0, whose hardware response the driver arms
    //                itself at qpnp-smb5.c:3165/:3168) or UV (bit 2) means the source refused what
    //                was just asked for, so the vote drops one table step.  A refusal at 500 - the
    //                value this board votes for a host port - ends it: HW_AUTO_MODE goes back and
    //                the controller stops for the boot, because the PMIC's own automatic limit is
    //                then the only answer left that is not mine.
    //   6 hold     - the voted value stays.  Each 60 s tier re-reads the ceiling, so a different
    //                cable re-arms; while an override is armed the status bytes echo that override,
    //                which makes the re-read stable rather than a second ladder.
    //
    // The IBAT sign tally is the outcome measure: it is the one number in this row that is not
    // produced by anything this controller wrote.
    //
    // One guard runs before any of it.  smblib_set_icl_current() refuses to configure a limit from
    // software for a debug-accessory sink (smb5-lib.c:1498-1500), and the byte that answers that
    // question is TYPE_C_SNK_STATUS_REG.  -1 means the byte never answered, which is not the same
    // statement as a DAM being present and is printed as such.
    int damSnk(Sample &s) {
        uint8_t a = 0;
        if (readByte(kPpidTypec, kAdTypecSnkStatus, &a, s) != kWhyOk) return -1;
        return static_cast<int>(a & kSnkDamMask);
    }

    // One charge-parameter status byte, decoded the way smblib_get_charge_param() decodes it:
    // raw * step_u + min_u with usb_icl min 0 step 50000 uA (smb5-lib.c:396-416 against
    // smb_pm8150b_params, qpnp-smb5.c:143-149).
    int statusMa(uint32_t ppid, uint8_t addr, Sample &s) {
        uint8_t a = 0;
        if (readByte(ppid, addr, &a, s) != kWhyOk) return -1;
        return static_cast<int>(a) * static_cast<int>(kIclStepMa);
    }

    // The last table entry at or below the ceiling.  The table is ascending, so the final match
    // wins; a ceiling under 500 answers 0 because 500 mA is what this board votes for a USB host
    // port and its table holds nothing smaller.
    unsigned voteForCeiling(int ceilingMa) {
        unsigned best = 0;
        for (unsigned i = 0; i < kIclStepCount; ++i) {
            if (kIclLadder[i].ua / 1000 <= ceilingMa) best = i;
        }
        return best;
    }

    void runIcl(Sample &s, bool full) {
        if (!iclWrite) return;
        if (s.plug < 0 || s.rtRaw < 0) return;
        if (s.plug == 0) {
            if (iclPhase != 0) {
                iclPhase = 0;
                iclReran = false;
                kprintf("DbyBattery: icl idle: input left USBIN_RT_STS at step=%u want=%d\n",
                      iclStep, kIclLadder[iclStep].ua / 1000);
            }
            // A new cable deserves a fresh verdict: the window, the ceiling and a previous lock all
            // belong to the source that just left. Without this the old cable's samples decide the
            // new cable's first hold cycle, and a lock from a starved SDP port would survive a replug
            // for the rest of the boot.
            iclStarveTicks = 0;
            iclCeiling = -1;
            iclStep = 0;
            iclGood = 0;
            // THE CONTRACT'S REGISTERS GO BACK BEFORE THIS LOCK IS CLEARED. Unlocking alone - what r19
            // did here - handed 0x1370 back to the ladder while chgArmed was still true and 0x1344
            // still said 9 V is allowed, i.e. two controllers owning one input limit, with the
            // contract's permission standing behind a contract that no longer exists. Roll back first,
            // then unlock: pdChargerRollback() takes 0x1344 and 0x1342 down in the authorisation's own
            // order, chgArmed becomes false, and only then does the ladder own 0x1370 again. When a
            // rollback already happened at the plug edge in sample(), chgArmed is false here and this
            // is a no-op - the reason it is NOT called unconditionally.
            if (chgArmed || chgRollbackPending) pdChargerRollback(s);
            iclLocked = false;
            return;
        }
        if (iclLocked) return;
        // Counted rather than sampled once: one IBAT reading is a moment inside a load transient,
        // the pair of counts over a boot is the answer to whether the armed limit charges the cell.
        if (s.ma > 0) ++ibPos;
        else if (s.ma < 0) ++ibNeg;
        // The starve window: consecutive plugged cycles in which the cell is genuinely not taking
        // current. Two conditions keep it honest, both from review:
        //   - a cycle whose IBAT read failed is NOT evidence. s.ma keeps the -1 sentinel when the gauge
        //     pair does not answer, and -1 is below the floor, so without this test a broken gauge
        //     walks the ladder to the bottom and locks the override for the boot;
        //   - a cycle in which the charger is not trying to charge is NOT evidence either: taper runs
        //     through the floor by design, terminate sits at ~0, and charge-disabled, suspended input,
        //     too-cold and too-hot all mean the same thing. Without this, a near-full boot reports
        //     "an SDP port cannot feed this board" while the cell is charging correctly.
        const bool ibatKnown = has(s, kFieldI);
        const bool trying = has(s, kFieldStage) && has(s, kFieldEnable) && s.enable != 0 &&
                            s.suspend == 0 && s.cold == 0 && s.hot == 0 &&
                            s.stage != kStageTaper && s.stage != kStageTerminate;
        if (ibatKnown && trying && s.ma < kIclStarveMa) ++iclStarveTicks;
        else iclStarveTicks = 0;

        uint8_t stat = 0, res = 0;
        Why w = readByte(kPpidUsb, kAdApsdStatus, &stat, s);
        if (w == kWhyOk) w = readByte(kPpidUsb, kAdApsdResult, &res, s);
        s.apsd = w == kWhyOk ? static_cast<int>(stat) : -1;
        s.apsr = w == kWhyOk ? static_cast<int>(res & kApsdResultMask) : -1;
        s.want = kIclLadder[iclStep].ua / 1000;
        const bool refused = ((s.rtRaw >> kUsbinCollapseBit) & 0x01u) != 0 ||
                             ((s.rtRaw >> kUsbinUvBit) & 0x01u) != 0;

        if (iclPhase == 0) {
            iclPhase = 1;
            iclTicks = 0;
        }
        if (iclPhase == 1) {
            iclSnk = damSnk(s);
            if (iclSnk > 0) {
                iclLocked = true;
                kprintf("DbyBattery: icl stopped: TYPE_C_SNK_STATUS says a debug-accessory sink "
                      "(SNK_DAM=0x%02x), so smblib_set_icl_current() would configure nothing; "
                      "registers left as they were found\n", static_cast<unsigned>(iclSnk));
                return;
            }
            // smblib_run_aicl() reads POWER_PATH_STATUS and skips the command while the input is
            // suspended (:2691-2700); the same condition is honoured here, so a suspended input is
            // not quietly measured as if it were live.
            if (s.suspend == 0) {
                maskedWrite(kPpidMisc, kAdAiclCmd, 1u << kAiclRerunBit, 1u << kAiclRerunBit, s);
                iclReran = true;
            }
            iclAicl0 = statusMa(kPpidDcdc, kAdIclStatus, s);
            iclCeiling = iclAicl0;
            iclTicks = 0;
            iclPhase = 2;
            kprintf("DbyBattery: icl measure: aicl=%d reran=%d snk=%d apsd=%s plug=%d on=%d "
                  "sus=%d writes=%u ok=%u deny=%u\n", iclAicl0, iclReran ? 1 : 0, iclSnk,
                  apsdName(stat, res & kApsdResultMask), s.plug, s.online, s.suspend,
                  s.wOps, s.wOk, s.wDenied);
            return;
        }
        if (iclPhase == 2) {
            if (++iclTicks < kIclSettleTicks) return;
            const int aicl = statusMa(kPpidDcdc, kAdIclStatus, s);
            const int iclmax = statusMa(kPpidDcdc, kAdIclMax, s);
            int ceiling = aicl > iclmax ? aicl : iclmax;
            if (ceiling < 0) ceiling = kIclLadder[0].ua / 1000;
            iclCeiling = ceiling;
            iclStep = voteForCeiling(iclCeiling);
            iclPhase = 3;
            kprintf("DbyBattery: icl ceiling: aicl=%d iclmax=%d -> %d mA, vote=%s\n", aicl, iclmax,
                  iclCeiling, kIclLadder[iclStep].name);
            return;
        }
        if (iclPhase == 3) {
            // The verdict is the arm's own count of writes that did not land. `ok > 0` is not one: an
            // arm that took one register out of six leaves a controller in a state no register table
            // describes, and advancing to settle would print it as an applied override.
            const unsigned failed = iclStep == 0 ? applySdpArm(s) : applyHcArm(kIclLadder[iclStep].ua, s);
            kprintf("DbyBattery: icl apply step=%u name=%s want=%d ceiling=%d apsd=%s "
                  "writes=%u ok=%u deny=%u failed=%u\n", iclStep, kIclLadder[iclStep].name,
                  kIclLadder[iclStep].ua / 1000, iclCeiling,
                  apsdName(stat, res & kApsdResultMask), s.wOps, s.wOk, s.wDenied, failed);
            if (s.wOps == 0 || (s.wOk == 0 && s.wDenied > 0)) {
                // No channel, or the arbiter's ownership rule refused it, or the window never mapped.
                // Saying so once and stopping is the honest answer; a controller that only counts
                // denials every two seconds is noise.
                iclLocked = true;
                kprintf("DbyBattery: icl stopped: the write path is unavailable (ops=%u denied=%u "
                      "wform=%d)\n", s.wOps, s.wDenied, wForm);
            } else if (s.wOk == 0) {
                iclLocked = true;
                kprintf("DbyBattery: icl stopped: no write answered (ops=%u to=%u er=%u wform=%d); "
                      "registers left as they were found\n", s.wOps, s.wTimeouts, s.wErrors, wForm);
            } else if (failed) {
                // A partial arm is not an arm. Put the controller back in the vendor's idle spelling
                // (HW_AUTO_MODE), say how much of the rollback also failed, and stop voting: the next
                // rung would be applied on top of a state this file cannot name.
                const unsigned rolled = applyHwAuto(s);
                iclLocked = true;
                kprintf("DbyBattery: icl partial apply step=%u name=%s failed=%u write(s) did not "
                      "land; rollback hw_auto failed=%u, ladder stopped (writes=%u ok=%u)\n", iclStep,
                      kIclLadder[iclStep].name, failed, rolled, s.wOps, s.wOk);
            } else {
                iclGood = iclStep;
                iclTicks = 0;
                iclPhase = 4;
                // The window measures THIS arm, so it starts here and not at the plug: the cycles
                // spent measuring the ceiling belong to the previous state.
                iclStarveTicks = 0;
            }
            return;
        }
        if (iclPhase == 4) {
            if (++iclTicks < kIclSettleTicks) return;
            iclPhase = 5;
        }
        if (iclPhase == 5) {
            const int armed = kIclLadder[iclStep].ua / 1000;
            if (!refused) {
                iclPhase = 6;
                kprintf("DbyBattery: icl holding want=%d (rt=0x%02x) ceiling=%d ma=%d\n", armed,
                      s.rtRaw, iclCeiling, s.ma);
                return;
            }
            if (iclStep == 0) {
                const unsigned rolled = applyHwAuto(s);
                iclLocked = true;
                kprintf("DbyBattery: icl rollback: even %d mA collapsed the input (rt=0x%02x); "
                      "HW_AUTO_MODE restored (failed=%u), controller off for this boot\n", armed,
                      s.rtRaw, rolled);
                return;
            }
            // One table step down.  The measurement said this cable could give more and the
            // hardware just said it did not, so the value below it in the same table is the one the
            // refusal actually supports.
            --iclStep;
            iclCeiling = kIclLadder[iclStep].ua / 1000;
            iclPhase = 3;
            kprintf("DbyBattery: icl refused want=%d (rt=0x%02x), re-voting %d\n", armed, s.rtRaw,
                  kIclLadder[iclStep].ua / 1000);
            return;
        }
        // hold: on the slow tier only.  Re-read the ceiling so a different cable is re-voted, and
        // step back on a refusal; an echo of the override is not a new ceiling and changes nothing.
        if (iclPhase == 6 && full) {
            const int armed = kIclLadder[iclStep].ua / 1000;
            if (refused) {
                if (iclStep == 0) {
                    const unsigned rolled = applyHwAuto(s);
                    iclLocked = true;
                    kprintf("DbyBattery: icl late rollback: %d mA collapsed the input (rt=0x%02x); "
                          "HW_AUTO_MODE restored (failed=%u)\n", armed, s.rtRaw, rolled);
                    return;
                }
                --iclStep;
                iclPhase = 3;
                kprintf("DbyBattery: icl late refusal want=%d (rt=0x%02x), re-voting %d\n", armed,
                      s.rtRaw, kIclLadder[iclStep].ua / 1000);
                return;
            }
            const int aicl = statusMa(kPpidDcdc, kAdIclStatus, s);
            const int iclmax = statusMa(kPpidDcdc, kAdIclMax, s);
            const int ceiling = aicl > iclmax ? aicl : iclmax;
            // Only a ceiling BELOW the armed value is a new fact. Once the override is written the
            // status bytes echo it (2026-11-25: armed 1500 on an SDP port, aicl0 came back 1500), so
            // equal-or-higher is this file's own writing and must not be re-voted upward from - that
            // is how a 500 mA port ended up armed at 1500 with the cell at +29 mA.
            if (ceiling >= 0 && ceiling < iclCeiling) {
                const unsigned vote = voteForCeiling(ceiling);
                kprintf("DbyBattery: icl ceiling fell %d -> %d (iclmax=%d aicl=%d)\n", iclCeiling,
                      ceiling, iclmax, aicl);
                iclCeiling = ceiling;
                if (vote != iclStep) {
                    iclStep = vote;
                    iclPhase = 3;
                }
                // Return either way: a ceiling that fell without changing the vote was still acted
                // on, and falling through would hand this cycle to the starve verdict and discard
                // the measurement that was just taken.
                return;
            }
        }
        // The starve verdict. It is checked from the hold phase and after the refusal branch, so a
        // window that closes on a port the hardware never complained about still ends the override.
        // Only ICL is written and only the gauge is read, which is the write set this work is bound to.
        if (iclPhase == 6 && !refused && iclStarveTicks >= kIclStarveTicks) {
            const int armed = kIclLadder[iclStep].ua / 1000;
            const unsigned starvedFor = iclStarveTicks;
            ++iclStarveEvents;
            iclStarveTicks = 0;
            if (iclStep == 0) {
                const unsigned rolled = applyHwAuto(s);
                iclLocked = true;
                kprintf("DbyBattery: icl starved at %d mA for %u cycles (ma=%d); an SDP port cannot "
                      "feed this board, HW_AUTO_MODE restored (failed=%u), controller off (events=%u)\n",
                      armed, starvedFor, s.ma, rolled, iclStarveEvents);
                return;
            }
            --iclStep;
            iclCeiling = kIclLadder[iclStep].ua / 1000;
            iclPhase = 3;
            kprintf("DbyBattery: icl starved at %d mA (ma=%d) for %u cycles, re-voting %d (events=%u)\n",
                  armed, s.ma, starvedFor, kIclLadder[iclStep].ua / 1000, iclStarveEvents);
            return;
        }
    }

    // Which request channel this peripheral's writes go through: USBIN, MISC and the PD PHY are the
    // only three this file ever names, and each has its own window because each has its own APID.
    // Everything that is neither of the last two still lands in the USBIN window on purpose: that is
    // the arm rwWindow() was written for, so the ICL path keeps the exact channel it had before, and a
    // PPID that is not MISC cannot be re-pointed at the PD PHY by accident.
    volatile uint32_t *rwWindow(uint32_t ppid) const {
        if (ppid == kPpidMisc) return rwMisc;
        if (ppid == kPpidPdphy) return rwPdphy;
        return rwUsb;
    }

    // ---- dby-pd=1, stage one: open the PD PHY and watch it, without sending a frame ----------------
    //
    // Why this cannot change the charging contract, which is the first question the write deserves.
    // Enabling the sink PHY only lets the block RECEIVE. In USB-PD the source states its capabilities
    // in Source_Capabilities and the port contract becomes the requested PDO only when the sink answers
    // with a Request, which the source confirms with Accept and then PS_RDY. THIS function writes no
    // transmit register at all (TX_SIZE 0x42, TX_CONTROL 0x44, TX_BUFFER_HDR 0x60/0x61, TX_DATA
    // 0x62..0x65): its only stores are the open sequence and one 0x4B = 0, which hands back a buffer
    // nothing has claimed, so no contract can move because of anything in here. The frames come later
    // and from pdphyGetSourceCap() - one Get_Source_Cap, and the Request that answers what the source
    // replies to it.
    //
    // The open sequence is now the vendor's own, in its order (qpnp-pdphy.c:391-406): 0x46 cleared,
    // 0x46 CONTROL_ENABLE set, 0x4C = 0x21, 0x4B = 0. The two 0x46 stores are the enable. 0x4C
    // FRAME_FILTER is not optional, and leaving it out was this round's defect: its bit0 is EN_SOP and
    // its bit5 is EN_HARD_RESET (usbpd.h:52-55), and each bit ENABLES a frame type, so a clear bit
    // FILTERS that type out. Every frame a sink is ever sent - Source_Capabilities above all - is an
    // SOP frame, so a block whose filter is clear receives nothing however well its enable reads back.
    // That makes "enctl=0x01, token=0 for 3.2 s" consistent with a receiver that was never allowed to
    // accept a frame, which is the hypothesis this write tests. The original filter value is read
    // first and printed, so the row can tell the two histories apart: filter=0x00 means the filter was
    // closed and this write is the fix; filter=0x21 means it was already open and the silence belongs
    // to the source or to the CC path instead. 0x40 MSG_CONFIG is not rewritten by this function (it
    // already holds this unit's PD 2.0 sink role), and 0x4E BIST, 0x48 RX_SIZE, 0x4A RX_STATUS and
    // 0x80 RX_BUFFER stay untouched here; the transmit stage below is the only thing that reads those
    // three, and only after 0x4B says a frame is latched.
    //
    // 0x4B = 0 is the only acknowledge this file writes, and it writes only 0. The byte says who owns
    // the receive buffer: 0 hands it back to the hardware, so the next frame can be latched, while a
    // non-zero value marks it as software-owned and the vendor path then answers -EBUSY until it is
    // cleared. Writing 0 is safe here and only here, because nothing has been taken: there is no
    // message to release, and the file is not claiming to hold one it never read. The token poll still
    // runs afterwards, so a frame that arrives from now on has somewhere to land.
    //
    // The enable is NOT restored to 0 at the end, and that is a decision rather than an omission. A
    // boot with this gate off still leaves enctl=0x00 (measured 2026-11-30), so a boot with it on has to
    // differ; restoring it would toggle the block 0 -> 1 -> 0 every boot, which is the re-arm churn the
    // watch exists to avoid and would also drop a receiver that a later round may want to keep. The
    // block is left enabled so that the next thing to look at it sees the same receiver this poll saw.
    //
    // Every failure answers with a number instead of returning quietly: writeByte()'s 0..5 are its own
    // ladder's verdicts (1 no APID, 2 not this EE's channel, 3 no window, 4 never DONE, 5 every spelling
    // refused) and readByte()'s are the Why enum. A byte that did not answer makes token -1 rather than
    // 0, because "no message arrived" and "the token could not be read" are different facts.
    void pdphyListen(Sample &s) {
        if (pdWatched) return;
        pdWatched = true;
        const unsigned periph = kPpidPdphy & 0xffu;
        if (periph >= kApidTable || apid[periph] < 0) {
            kprintf("DbyBattery: pdphy enable refused: apid=-1 (peripheral 0x%02x unmapped)\n", periph);
            return;
        }
        if (writeEe[periph] != kOwnEe) {
            kprintf("DbyBattery: pdphy enable refused: write ee=%u is not this EE's %u\n",
                  static_cast<unsigned>(writeEe[periph]), kOwnEe);
            return;
        }
        // First the history, then the changes: this read pair is the only row in the file that says
        // what the block heard BEFORE this boot touched it, and every store below would blur that
        // answer. It is two reads and no store, so it costs the window nothing.
        pdIntRow("pre", s);
        uint8_t cur = 0;
        Why w = readByte(kPpidPdphy, kAdPdEnControl, &cur, s);
        if (w != kWhyOk) {
            kprintf("DbyBattery: pdphy enable stopped: read enctl why=%d\n", static_cast<int>(w));
            return;
        }
        const uint8_t off = static_cast<uint8_t>(cur & ~(1u << kPdEnControlEnableBit));
        int rc = writeByte(kPpidPdphy, kAdPdEnControl, off, s);
        if (rc != 0) {
            kprintf("DbyBattery: pdphy enable stopped: write enctl=0x%02x rc=%d\n",
                  static_cast<unsigned>(off), rc);
            return;
        }
        uint8_t cleared = 0;
        w = readByte(kPpidPdphy, kAdPdEnControl, &cleared, s);
        if (w != kWhyOk) {
            kprintf("DbyBattery: pdphy enable stopped: read-back of enctl=0x%02x why=%d\n",
                  static_cast<unsigned>(off), static_cast<int>(w));
            return;
        }
        if (cleared & (1u << kPdEnControlEnableBit)) {
            kprintf("DbyBattery: pdphy enable stopped: enctl kept 0x%02x, CONTROL_ENABLE would not clear\n",
                  static_cast<unsigned>(cleared));
            return;
        }
        const uint8_t on = static_cast<uint8_t>(cleared | (1u << kPdEnControlEnableBit));
        rc = writeByte(kPpidPdphy, kAdPdEnControl, on, s);
        if (rc != 0) {
            kprintf("DbyBattery: pdphy enable stopped: write enctl=0x%02x rc=%d\n",
                  static_cast<unsigned>(on), rc);
            return;
        }
        uint8_t now = 0;
        w = readByte(kPpidPdphy, kAdPdEnControl, &now, s);
        if (w != kWhyOk) {
            kprintf("DbyBattery: pdphy enable stopped: read-back of enctl=0x%02x, enable write why=%d\n",
                  static_cast<unsigned>(on), static_cast<int>(w));
            return;
        }
        if (!(now & (1u << kPdEnControlEnableBit))) {
            kprintf("DbyBattery: pdphy enable stopped: enctl=0x%02x, CONTROL_ENABLE did not stick\n",
                  static_cast<unsigned>(now));
            return;
        }
        // The vendor open's remaining two steps, preceded by the read that gives them a meaning.
        // The filter is read BEFORE it is written because its original value is the one fact that
        // separates "the source never sent anything" from "this block dropped everything it was sent",
        // and the summary row carries it either way. No write follows a failed read: the point of the
        // row is the state this boot found, not the state this file would like.
        uint8_t filter = 0;
        w = readByte(kPpidPdphy, kAdPdFrameFilter, &filter, s);
        if (w != kWhyOk) {
            kprintf("DbyBattery: pdphy filter: read 0x4c why=%d\n", static_cast<int>(w));
            return;
        }
        rc = writeByte(kPpidPdphy, kAdPdFrameFilter, kPdFrameFilterSinkValue, s);
        if (rc != 0) {
            kprintf("DbyBattery: pdphy filter stopped: write 0x4c=0x21 rc=%d\n", rc);
            return;
        }
        uint8_t fset = 0;
        w = readByte(kPpidPdphy, kAdPdFrameFilter, &fset, s);
        if (w != kWhyOk) {
            kprintf("DbyBattery: pdphy filter stopped: read-back of 0x4c why=%d\n",
                  static_cast<int>(w));
            return;
        }
        if (fset != kPdFrameFilterSinkValue) {
            kprintf("DbyBattery: pdphy filter stopped: 0x4c=0x%02x, expected 0x21\n",
                  static_cast<unsigned>(fset));
            return;
        }
        // Only 0, and only because nothing has been taken: 0 hands the receive buffer back to the
        // hardware so the next frame is latched. A non-zero value would claim software ownership of a
        // message this file never read, and the vendor path answers -EBUSY while that claim stands.
        rc = writeByte(kPpidPdphy, kAdPdRxAcknowledge, 0x00u, s);
        if (rc != 0) {
            kprintf("DbyBattery: pdphy ack stopped: write 0x4b=0 rc=%d\n", rc);
            return;
        }
        // THE RECEIVER IS OPEN, and this is the only place that fact is recorded. It is set HERE - after
        // every store above has landed and been read back, before the watch loop - because the runtime
        // tier's licence to touch 0x4b/0x48/0x4a/0x80 is exactly "0x46 bit0 is set and 0x4c is 0x21", and
        // a boot whose open failed half way must not have a timer start asking a block that is not
        // listening. Nothing clears it: the stores are deliberately not undone at the end of this
        // function (see the note below), and a Hard Reset is repaired by pdHardResetRecover(), which
        // restores the same two bytes.
        pdPhyOk = true;
        // Listening, and nothing else. The only byte read in this loop is 0x4B, whose RX_BUFFER_TOKEN
        // bit is set by the block when a message has been received; the vendor driver clears it by
        // writing 0 after take_msg(), so a read leaves the message where it is. 0x48 RX_SIZE, 0x4A
        // RX_STATUS and the FIFO body at 0x80 are not read: the first two are only meaningful inside
        // the message interrupts this service does not own, and a FIFO read moves the read pointer.
        int token = 0;
        unsigned polls = 0;
        while (polls < kPdWatchPolls) {
            uint8_t ack = 0;
            const Why aw = readByte(kPpidPdphy, kAdPdRxAcknowledge, &ack, s);
            ++polls;
            if (aw != kWhyOk) {
                token = -1;    // unknown, not "no message": the reason is on the next row
                kprintf("DbyBattery: pdphy watch: read 0x4b why=%d at poll %u\n",
                      static_cast<int>(aw), polls);
                break;
            }
            if (ack & (1u << kPdRxBufferTokenBit)) { token = 1; break; }
            if (polls < kPdWatchPolls) IOSleep(kPdWatchMs);
        }
        kprintf("DbyBattery: pdphy enable cur=0x%02x now=0x%02x filter=0x%02x fset=0x%02x token=%d polls=%u\n",
              static_cast<unsigned>(cur), static_cast<unsigned>(now), static_cast<unsigned>(filter),
              static_cast<unsigned>(fset), token, polls);
    }

    // ---- dby-pd=1, second stage: one Get_Source_Cap, and the answer ----------------------------------
    //
    // What this sends, and why it cannot move the contract. Get_Source_Cap is a control message of the
    // sink's policy engine: it asks the source to repeat the Source_Capabilities it already sent when
    // the port attached. It carries no data object, and on its own it moves nothing: the source answers
    // one GoodCRC and one Source_Capabilities and its port stays on the contract it already had. What
    // DOES move the contract is the answer this file now gives to that Source_Capabilities, the
    // Request - and it is built only there, only once per message, with the RDO the negotiation section
    // below spells. The Get_Source_Cap that this stage sends is unchanged and still moves nothing;
    // Soft_Reset and Hard_Reset are never sent in any direction, and a Hard Reset received is repaired
    // rather than answered.
    //
    // Stage A is the block's own preconditions, each read first and read back after the store:
    //   0x40 MSG_CONFIG     bits 3:0 = 0b0001: revision 1 (PD 2.0) in bits 1:0, power-role bit 2 and
    //                       data-role bit 3 clear. Written only when the byte disagrees, and only in
    //                       those four bits.
    //   0x46 EN_CONTROL     bit 0 CONTROL_ENABLE. pdphyListen() has already put it up; this checks it
    //                       rather than assuming, because a disabled block cannot answer.
    //   0x4C FRAME_FILTER   0x21 = EN_SOP | EN_HARD_RESET, again pdphyListen()'s write, verified here
    //                       because a closed SOP filter makes the poll below meaningless.
    //   0x4B RX_ACKNOWLEDGE a token still set here is a frame latched before this stage's own. It is
    //                       taken through the same take-and-answer path every other frame uses
    //                       (pdAnswerFrame()): the source's capabilities may already be in it, and in
    //                       that case a hex dump would leave the source waiting for a Request. It is
    //                       then released with 0, so the poll below cannot mistake it for an answer to a
    //                       frame this stage did not send.
    //
    // Stage B is the frame, at most kPdTxAttempts times:
    //   header 0x60 = 0x47 = type 7 in bits 4:0 | revision 0b01 in bits 7:6
    //   header 0x61 = (msgid << 1) & 0x0e, the message id in header bits 11:9
    //   TX_SIZE 0x42 = 0x01 = header (2 bytes) + data objects (0) - 1
    //   TX_CONTROL 0x44 = 0, a settle, then SOP/SEND_MSG/retry-3 (frame type 0 in bits 3:2, SEND_MSG
    //   bit 0, retry 3 in bits 7:5). The 0-then-send pair and the delay between them are the vendor
    //   driver's own shape around that register; the 3 ms is its settle and nothing here measures it.
    // The message id comes from pdNextMsgId(), the same single counter every other frame uses. An
    // attempt number spelled here instead would make pdLastMsgId go backwards the first time this loop
    // runs, and "the next frame's id differs from the last one's" is the one guarantee a source relies
    // on when it decides a frame is a retransmission. Each attempt still costs one id, which is why the
    // three of them are 1, 2, 3 rather than 0, 1, 2.
    //
    // A token is the answer: RX_SIZE 0x48, RX_STATUS 0x4A, at most kPdMaxRxBytes of RX_BUFFER 0x80,
    // then 0x4B = 0 to hand the buffer back. The FIFO bound is a constant, so a size byte that
    // disagrees with the block's state cannot walk the read past 0x9d. Every take prints both the size
    // byte and the number of bytes it actually read, because a FIFO read that stops answering yields
    // fewer bytes than the size byte promised and the difference is the only evidence of that.
    //
    // A token that never appears is the case the row has to make interpretable, and one assumption is
    // open: reading 0x4B may consume the token the poll is waiting for, which would produce a silent
    // result from an answered frame. The loop is therefore left as it was - one read of 0x4B per poll,
    // no second byte - and after the last poll, only on the rc == 0 && sent == 0 path, one single read
    // of RX_STATUS 0x4A is printed beside the last 0x4B value. A non-zero status there says the block
    // did latch something and the 0x4B read took it; two zeroes say nothing arrived. That read is an
    // observation, not a poll: it runs once, after every window has closed, so it cannot alter a window.
    //
    // Stage C is eight seconds of listening after the frame, whatever stage B said, and it is the
    // stage this file's question now hangs on. The window was 60 s while it was sized for a charger
    // attached by hand AFTER the boot; the 2026-12-01 runs settled that - the cable is in at boot, the
    // answer arrives inside the first second, and the ring only holds ~18 s, so a long window whose rows
    // are evicted before they are read is worth less than a short one whose rows survive. 8 s keeps an
    // order of magnitude of headroom over the frames and ends the probe inside the ring's budget.
    // Three things happen in it.
    //   - Every poll reads 0x4B and nothing else (see the constant note for why 0x4A is excluded).
    //     A token sets: the frame is handed to pdAnswerFrame() at once, which takes it, prints its rows
    //     with its sequence number and the seconds since the window opened, answers a
    //     Source_Capabilities with one Request, and follows that Request to Accept/PS_RDY. The LOOP
    //     CONTINUES - a source that keeps talking produces several frames, and breaking on the first
    //     would throw away the rest.
    //   - Every second a compact verdict row repeats the stage-B result and the running frame count, so
    //     the last second of the ring always contains the judgement (see kPdTailStatusPolls).
    //   - At 4 s the same Get_Source_Cap is sent again with the next message id, because an idle
    //     source whose caps this sink missed will not volunteer them and a live transmitter is the only
    //     thing that can ask. In an 8 s window that is the single repeat, and it is deliberately placed
    //     mid-window rather than at the end. These sends use the stage-B sender
    //     and add no register: the write set is
    //     still 0x60/0x61/0x42/0x44. They stop as soon as PS_RDY has made a contract - there is then
    //     nothing left to ask - while the window keeps listening.
    //     Each ask still opens a 500 ms tight window (kPdHandshakePolls reads of 0x4B at kPdHandshakeMs,
    //     no sleep at all after a token). It is no longer needed for the 24 ms budget - the window
    //     itself now polls at that interval - but it is kept, because it is the one place that reads
    //     0x4B again with ZERO delay after taking a frame, and the GoodCRC a source sends before its
    //     Source_Capabilities shares the single receive buffer with it. Ten milliseconds is inside the
    //     budget but it is also ten milliseconds of a 24 ms one; nothing buys them back more cheaply.
    //   - The window closes with one summary row: how many frames were taken, how many polls ran, and
    //     the last 0x4B byte. A failed last read prints 0xff plus its Why on that same row, so "the
    //     window ended closed" and "the window could not be read" never look alike.
    // The interrupt pair is read once more as the window closes (pdIntRow("post")), and the two rows
    // together say whether anything reached the block's front end while the 8 s were running.
    //
    // Failure is a row, not a guess. 1..4 name the four stage-A bytes, 5..7 the three stores of the
    // frame, 8 the answer poll and 9 the take; rc is 10+Why for a read, 20+writeByte()'s rc for a store,
    // and 30 for a read-back that disagreed with what was just written. The three stage-A bytes are read
    // back and their values are on the row; the ten transmit bytes are not, for the reason the constant
    // list gives. No frame is sent after a failed stage-A byte, and no stage is retried on its own.
    //
    // The stage-B summary rows are printed the moment the three attempts end, BEFORE the tail starts,
    // and that is a 2026-12-01 lesson rather than tidiness: the first real run's console was cut short
    // and the two rows that say what the block actually received were lost with it. `pd tail done` still
    // closes the window at the end, because it describes the window.
    //
    // Cost, and it is a boot cost rather than a first-sample cost. 3.2 s in pdphyListen(), then up to
    // 1.5 s of three 500 ms attempts, then the 8 s tail - about 13 s, all of it on the caller's thread,
    // and the caller is not a timer: sheng_battery_probe() (package/BatteryProbe.cpp:40) is called
    // synchronously by native_legacy_display_late_probe() (package/LegacyDisplayProbe.cpp:940), which
    // bsd_init.c:1314-1315 calls inside bsd_autoconf(). So this cost is spent before the kernel finishes
    // configuring itself: a boot with dby-pd=1 and dby-battery=2 - the two the shipped argument line
    // passes - reaches launchd, and therefore the first published sample, roughly 13 s later than one
    // without the gate. A source that does answer adds at most a second of Accept/PS_RDY per
    // Source_Capabilities on top of that, and a hard reset adds only kPdHardResetGuardMs (50 ms): the
    // recovery deliberately does NOT sleep through the source's own re-announcement, which is what an
    // earlier 1700 ms sleep did - it settled past the caps the source had just sent, so the source
    // reset again and the recovery manufactured resets. What it costs instead is wall time inside the
    // tail, and the tail's polls never stand still for it. That is the price of the evidence, paid once
    // per boot, and it is not visible anywhere as a timeout or an error. The last 0x4B byte read, the
    // last two interrupt bytes and, on the silent path, one reading of 0x4A are carried out so the rows
    // can be interpreted (see stage B below and pdIntRow()).
    void pdphyGetSourceCap(Sample &s) {
        if (pdTxRan) return;
        pdTxRan = true;
        // The probe's opening marker, and the reason it exists: on the 2026-12-01 capture the console
        // ring still held rows from the previous boot, and the two runs' tail pokes landed at
        // indistinguishable timestamps (8/16/.../56 s from their own start). Every row between this line
        // and the `pd probe end` at the bottom belongs to ONE boot. Nothing else is claimed by it - it is
        // a delimiter, not a measurement.
        kprintf("DbyBattery: pd probe begin\n");
        // 0xff is "this row never got that byte", which is not a register value. resid is how many
        // stale FIFO bytes stage A took and sent is 1 when stage B's poll saw a latched frame; the two
        // sizes are how many FIFO bytes each take actually read, which can be fewer than the size byte
        // promised when a read stops answering. The tail's own frames are not carried in these locals:
        // each one prints where it is taken, so the slot that used to hold "the" late frame is gone.
        uint8_t cfg = 0xffu, en = 0xffu, filter = 0xffu;
        int resid = 0, sent = 0, rxSize = -1;
        unsigned rxStatus = 0xffu, rxBytes = 0;
        int stage = 1, rc = 0;
        char hex[64] = "--";

        // ---- stage A: the four bytes that have to agree before a frame may be sent -----------------
        rc = pdShape(kAdPdMsgConfig, 0x0fu, kPdMsgConfigSinkValue, &cfg, s);
        if (rc == 0) {
            stage = 2;
            rc = pdShape(kAdPdEnControl, static_cast<uint8_t>(1u << kPdEnControlEnableBit),
                         static_cast<uint8_t>(1u << kPdEnControlEnableBit), &en, s);
        }
        if (rc == 0) {
            stage = 3;
            rc = pdShape(kAdPdFrameFilter, 0xffu, kPdFrameFilterSinkValue, &filter, s);
        }
        bool opened = rc == 0;
        if (opened) {
            stage = 4;
            uint8_t ack = 0;
            const Why aw = readByte(kPpidPdphy, kAdPdRxAcknowledge, &ack, s);
            if (aw != kWhyOk) {
                rc = 10 + static_cast<int>(aw);
                opened = false;
            } else if ((ack & (1u << kPdRxBufferTokenBit)) != 0) {
                // A token already set before this stage's own frame is one the block latched on its
                // own - and it can be the Source_Capabilities this probe exists for. It goes through
                // the same take-and-answer path stage C uses, not through a raw hex dump: dumping it
                // would leave the source waiting out tSenderResponse for a Request that never comes,
                // and that is a hard reset the probe itself provoked.
                PdFrame f;
                if (pdAnswerFrame(0, 0, &f, s) == 0) {
                    rc = f.rc;
                    opened = false;
                }
                resid = static_cast<int>(f.bytes);
            }
        }
        if (!opened) {
            kprintf("DbyBattery: pdphy tx src-cap cfg=0x%02x en=0x%02x filter=0x%02x resid=%d sent=0\n",
                  cfg, en, filter, resid);
            kprintf("DbyBattery: pdphy tx abort stage=%d rc=%d\n", stage, rc);
            return;
        }

        // ---- stage B: the frame, at most kPdTxAttempts times ---------------------------------------
        // txAck is the last byte actually read out of 0x4B by the last attempt's poll: 0 means the
        // window really was closed, 0xff means the poll never got a byte through at all (which the
        // rc != 0 path below reports instead, so the two cannot be confused on the row).
        int why = 0;
        unsigned txAck = 0xffu;
        for (unsigned attempt = 0; attempt < kPdTxAttempts && !sent; ++attempt) {
            rc = pdSendFrame(pdNextMsgId(), &stage, s);
            if (rc != 0) break;
            stage = 8;
            const int token = pdWaitToken(kPdTxPolls, kPdTxPollMs, &why, &txAck, s);
            if (token < 0) { rc = 10 + why; break; }
            if (token == 0) {
                if (attempt + 1u < kPdTxAttempts) IOSleep(kPdTxGapMs);
                continue;
            }
            sent = 1;                    // a frame was latched: that is the answer, taken or not
            stage = 9;
            // The answer to our own Get_Source_Cap is the most likely frame in the whole boot to BE the
            // Source_Capabilities, so it is answered here rather than dumped: pdAnswerFrame() takes it,
            // parses it in memory and, when it is a caps, puts the Request on the wire. `rxSize` is the
            // byte that framed it (-1 when RX_SIZE did not answer) and `hex` feeds the summary row.
            PdFrame f;
            if (pdAnswerFrame(0, 0, &f, s) == 0) rc = f.rc;
            // The one row that decides the question this probe could not answer: did whatever stage B
            // took ever reach pdHandleFrame()'s caps branch? It prints UNCONDITIONALLY - rc == 0 or
            // not - because ruling out silence is the point. A failed take shows its rc; a successful
            // one shows the header the frame actually carried plus the type and object count derived
            // from it, so "a caps frame exists but was never parsed" and "no caps frame exists at
            // all" can no longer look the same on paper. Built from `f` alone: no register is
            // touched, so the row cannot move the Request, and it sits before the two verdict rows
            // below so it survives the same truncation they were moved up to survive.
            unsigned hdrLocal = 0, typeLocal = 0, cntLocal = 0;
            if (f.bytes >= 2u) {
                hdrLocal = static_cast<unsigned>(f.raw[0]) | (static_cast<unsigned>(f.raw[1]) << 8);
                typeLocal = hdrLocal & 0x1fu;
                cntLocal = (hdrLocal >> 12) & 7u;
            }
            kprintf("DbyBattery: pd stageb rc=%d bytes=%u hdr=0x%04x type=%u n=%u\n", f.rc, f.bytes,
                  hdrLocal, typeLocal, cntLocal);
            rxSize = f.size == 0xffu ? -1 : static_cast<int>(f.size);
            rxStatus = f.status;
            rxBytes = f.bytes;
            pdBytesToHex(f.raw, f.bytes, hex);
            break;
        }

        // ---- stage B's verdict, printed HERE and not at the end of the function ---------------------
        // These two rows are the ones that say what the block actually received and whether it stored
        // anything, and on the 2026-12-01 run the console was cut short before the function returned -
        // both were lost with it while the far less informative tail rows survived. They are printed
        // the moment the three attempts end, before a single tail poll runs, so a truncated capture
        // still carries them. `pd tail done` stays at the end, because it describes the window.
        kprintf("DbyBattery: pdphy tx src-cap cfg=0x%02x en=0x%02x filter=0x%02x resid=%d sent=%d\n",
              cfg, en, filter, resid, sent);
        kprintf("DbyBattery: pdphy rx size=%d status=0x%02x bytes=%u data=%s\n", rxSize, rxStatus,
              rxBytes, hex);
        if (rc != 0) kprintf("DbyBattery: pdphy tx abort stage=%d rc=%d\n", stage, rc);

        // ---- stage C: the eight-second window, whether or not stage B got an answer -------------------
        // One read of 0x4B per poll and nothing else. A token is taken at once and handed to
        // pdAnswerFrame(), which prints the frame's rows, answers a Source_Capabilities with one
        // Request and follows that to Accept/PS_RDY; the loop then goes on, because a source that keeps
        // talking produces several frames and every one of them is evidence, so breaking on the
        // first would throw the experiment away. A read that stops answering ends the window instead of
        // spending 8 s on a block that cannot be read, and the summary row below then prints 0xff plus
        // that Why rather than a value.
        unsigned tailAck = 0xffu, tailFrames = 0, tailPolls = 0, tailPokes = 0;
        int tailWhy = static_cast<int>(kWhyOk);
        for (unsigned poll = 0; poll < kPdTailPolls; ++poll) {
            const unsigned at = (poll * kPdTailMs) / 1000u;   // whole seconds since the window opened
            // ---- the repeating verdict row -----------------------------------------------------------
            // Once per kPdTailStatusPolls polls (one second), a single compact line carrying the stage-B
            // verdict and the running frame count. It exists because the console ring only holds about
            // 18 s of output on this board: a row printed once, at 24 s, is gone by the time the log is
            // read (the 2026-12-01 capture kept `pd probe end` x3 from earlier boots and lost the one
            // `pd probe begin` of the run that mattered). Repeating it every second means the LAST
            // second of the ring always contains a complete judgement, whatever else has flooded in.
            // Printed here, in the poll gap, never between a token and the frame that answers it.
            if (poll % kPdTailStatusPolls == 0) {
                // The charger-side verdict, read HERE and only here: once a second, in the poll gap. al
                // is 0x1344 as pdReport() reads it - gated on the same "something was written" pair of
                // flags, so it stays 0xff until the arm has run - and ib is that report's ibat.
                uint8_t alByte = 0xffu;
                // chgRollGiveUp belongs in the gate for the same reason the other two do: the byte is
                // this file's to report exactly while it may own it, and a teardown it gave up on is
                // the case where the column matters most (see chgRollGiveUp).
                if (chgArmed || chgRestoreIcl || chgRollbackPending || chgRollGiveUp)
                    (void)readByte(kPpidUsb, kAdUsbinAllow9v, &alByte, s);
                int ibMa = -1;
                uint32_t ibRaw = 0;
                if (readPair16(kPpidFgInfo, kAdIbat0, kAdIbat1, kAdIbatCp0, kAdIbatCp1, &ibRaw, s) ==
                    kWhyOk) {
                    int32_t ibSigned = static_cast<int32_t>(ibRaw);
                    if (ibSigned & 0x8000) ibSigned -= 0x10000;              // sign_extend32(raw, 15)
                    const int ma =
                        static_cast<int>(static_cast<int64_t>(ibSigned) * kCurrNum / kCurrDen);
                    if (ma >= -kCurrMaxMa && ma <= kCurrMaxMa) ibMa = ma;
                }
                // ---- the charger bytes that decide WHY a contract made the cell worse ---------------
                // r14 measured the failure this row exists for: a 9 V/2.22 A Apple contract forms,
                // 0x1344 reads back 0x02, and the cell discharges at about -3.4 A - four times the
                // -770 mA of a round with no contract - while improving by only ~59 mA a second. A
                // contract that exists is therefore not the same thing as a contract the charger is
                // obeying, and the four bytes below are the ones that tell the two apart. All four are
                // READS, once per second, in this poll gap and never in the 10 ms loop: the interval is
                // the row's own, because the row is the only thing that carries them.
                //   ui  USBIN INT_RT_STS (kPpidUsb + 0x10 = 0x1310), the same byte the report reads as
                //       usbin_int. Bit 3 is USBIN_OV_RT_STS_BIT (the vendor's smb5-reg.h macro name for
                //       USBIN over-voltage), and an over-voltage status with a live contract is the
                //       hardware's own statement that the path is being pulled past what it can take.
                //       Full byte, not the bit: the other bits of this byte are the path's own state
                //       (plugin at bit 4, source UV, AICL done) and a reader needs them to decode it.
                //   ce  CHARGING_ENABLE_CMD (kPpidChgr + 0x42 = 0x1042). READ ONLY - this file never
                //       writes 0x210 at all, which is why the read carries no gate and no "was it ours
                //       yet" flag: this column is whatever the charger was last TOLD, by this file or by
                //       the firmware, and that is the question. A contract that forms while ce stays
                //       0x00 is a charger that something other than this round disabled.
                //   ic  USBIN_CURRENT_LIMIT_CFG (kPpidUsb + 0x70 = 0x1370) read back: what the limit
                //       register actually holds, not what chgIclFor() asked for. The two disagreeing is
                //       itself the finding - AICL, the arbiter or the firmware may have moved it.
                //   ai  ICL_MAX_STATUS (kPpidDcdc + 0x06 = 0x1106), the input current the path is
                //       ACTUALLY limiting to, 50 mA per step, and the same byte the input-current
                //       controller judges. 0 in this column next to a large ib is "the limit is not
                //       being applied at all", which no other row on this page can say.
                // A read that fails leaves its 0xff and prints NOTHING extra: this row repeats every
                // second into a ring that holds ~18 s, so a diagnostic line per failure would push the
                // row itself out - the exact eviction the repeating row was built to survive. 0xff is
                // not a register value, so the failure is visible as 0xff and costs no line.
                uint8_t uiByte = 0xffu, ceByte = 0xffu, icByte = 0xffu, aiByte = 0xffu;
                (void)readByte(kPpidUsb, kAdIntRtSts, &uiByte, s);      // 0x1310 USBIN INT_RT_STS
                (void)readByte(kPpidChgr, kAdChgEn, &ceByte, s);        // 0x1042, read only
                (void)readByte(kPpidUsb, kAdUsbinIclCfg, &icByte, s);   // 0x1370 read-back
                (void)readByte(kPpidDcdc, kAdIclMax, &aiByte, s);       // 0x1106 ICL_MAX_STATUS
                // ---- the two readings that settle what the sign of ib means -------------------------
                // ib is the only column on this row still drawn two ways: the kIclStarveMa rule above
                // treats positive as charging (:818-827), while this round's balance argument says the
                // measured -3.2 A under a 9 V contract can only be a cell being charged. A comment
                // cannot decide that, so the row carries the hardware's own statement instead:
                //   cs  BATTERY_CHARGER_STATUS_1, kPpidChgr + 0x06 = 0x1006, bits 2:0 = the charge stage
                //       (enum Stage at :846, smb5-reg.h:30-41). Same byte and same mask pdReport()
                //       prints; trickle/pre/full-on/taper say the cell is taking current, inhibit/
                //       terminate/pause say it is not, independently of any sign convention.
                //   vb  VBAT, through readPair16 against VBAT_CP exactly as pdReport() reads it, converted
                //       with kVoltNum/kVoltDen. Together with ib it is the power the cell is taking.
                // Both are READS, once per second, in this poll gap; a failed read leaves cs=0xff and
                // vb=0 and costs no line, for the same ring-budget reason the four bytes above give.
                uint8_t csByte = 0xffu;
                (void)readByte(kPpidChgr, kAdChgSts1, &csByte, s);      // 0x1006, read only
                unsigned vbMv = 0;
                uint32_t vbRaw = 0;
                if (readPair16(kPpidFgInfo, kAdVbatt0, kAdVbatt1, kAdVbattCp0, kAdVbattCp1, &vbRaw, s) ==
                    kWhyOk) {
                    const int mv = static_cast<int>(static_cast<uint64_t>(vbRaw) * kVoltNum / kVoltDen);
                    if (mv >= kVoltMinMv && mv <= kVoltMaxMv) vbMv = static_cast<unsigned>(mv);
                }
                kprintf(
                    "DbyBattery: pd s sent=%d size=%d bytes=%u data=%s frames=%u ctr=%u req=%u caps=%u "
                    "vdm=%u nak=%u al=%02x ib=%d ui=%02x ce=%02x ic=%02x ai=%02x cs=%02x vb=%u\n",
                    sent, rxSize, rxBytes, hex, tailFrames, pdContract ? 1u : 0u, pdReqCount,
                    pdCapsSeen, pdVdmSeen, pdNakSeen, static_cast<unsigned>(alByte), ibMa,
                    static_cast<unsigned>(uiByte), static_cast<unsigned>(ceByte),
                    static_cast<unsigned>(icByte), static_cast<unsigned>(aiByte),
                    static_cast<unsigned>(csByte), vbMv);
            }
            // The stand-down is counted HERE, once per 10 ms poll, and nowhere else. Counting it per
            // token instead would leave it frozen the moment a failed take released the token, and the
            // next frame - possibly the only Source_Capabilities in the boot - would wait out 0.5-2 s
            // before anyone read it, which is far past tSenderResponse.
            if (pdTakeBackoff > 0u) --pdTakeBackoff;
            // Every kPdTailPokePolls polls the same control frame goes out again with the next message
            // id. Nothing new is written: pdSendFrame() is stage B's sender, byte for byte. Once a
            // contract is up the repeats stop - there is nothing left to ask a source whose capabilities
            // this sink is already running on - while the window keeps listening either way.
            //
            // `resetAsk` is the one exception to the cadence, and it exists because of the hard reset: a
            // source re-announces its capabilities ~600-1000 ms after one, so the probe must listen first
            // and ask second. If kPdQuietAskMs passes with no frame of any kind, one ask goes out and the
            // ordinary cadence takes over again. It is gated on pdAwaitCaps, so a window that has never
            // seen a reset keeps exactly the shape it had.
            const bool resetAsk = pdAwaitCaps && pdQuietMs >= kPdQuietAskMs;
            if (!pdContract && poll != 0 && (poll % kPdTailPokePolls == 0 || resetAsk)) {
                int pokeStage = 5;
                const int prc = pdSendFrame(pdNextMsgId(), &pokeStage, s);
                pdAwaitCaps = false;   // one ask; either the caps comes back or the 8 s cadence resumes
                pdQuietMs = 0u;
                if (prc == 0) {
                    kprintf("DbyBattery: pd tail poke#%u at=%us\n", tailPokes, at);
                    // The tight window this ask opens. The tail's own interval is now 10 ms, so this
                    // loop is no longer what makes tSenderResponse reachable - it is what makes the
                    // SECOND frame cheap. A source answers with a GoodCRC and then its
                    // Source_Capabilities within microseconds, and both share one receive buffer, so
                    // the re-read after a token is deliberately not delayed at all: the caps behind the
                    // GoodCRC is taken with the buffer still hot and pdAnswerFrame() then runs the whole
                    // Request/Accept/PS_RDY exchange from it.
                    for (unsigned ask = 0; ask < kPdHandshakePolls && !pdContract; ++ask) {
                        // NO stand-down decrement here. These iterations are not 10 ms apart: after a
                        // token there is no sleep at all, so fifty fast 0x4B reads would eat a 0.5 s
                        // stand-down in microseconds and break "the back-off is measured in 10 ms
                        // polls". Only the outer loop decrements it, and it is bounded either way:
                        // while `rel != 0` the buffer is software-owned and no new frame can be
                        // latched, so a stand-down that runs a little long costs no frame.
                        uint8_t askAck = 0;
                        const Why aw2 = readByte(kPpidPdphy, kAdPdRxAcknowledge, &askAck, s);
                        ++tailPolls;
                        if (aw2 != kWhyOk) {
                            tailAck = 0xffu;
                            tailWhy = static_cast<int>(aw2);
                            break;
                        }
                        tailAck = static_cast<unsigned>(askAck);
                        if ((askAck & (1u << kPdRxBufferTokenBit)) != 0) {
                            pdTailToken(at, &tailFrames, s);
                            continue;   // no sleep: the answer to the GoodCRC may be right behind it
                        }
                        IOSleep(kPdHandshakeMs);
                    }
                } else {
                    kprintf("DbyBattery: pd tail poke#%u at=%us rc=%d stage=%d\n", tailPokes, at, prc,
                          pokeStage);
                }
                ++tailPokes;
                if (tailWhy != static_cast<int>(kWhyOk)) break;
            }
            uint8_t ack = 0;
            const Why aw = readByte(kPpidPdphy, kAdPdRxAcknowledge, &ack, s);
            ++tailPolls;
            if (aw != kWhyOk) {
                tailAck = 0xffu;
                tailWhy = static_cast<int>(aw);
                break;
            }
            tailAck = static_cast<unsigned>(ack);
            if ((ack & (1u << kPdRxBufferTokenBit)) != 0) pdTailToken(at, &tailFrames, s);
            pdQuietMs += kPdTailMs;
            if (poll + 1u < kPdTailPolls) IOSleep(kPdTailMs);
        }
        // The second interrupt row closes the window: the pair of them is what says whether the block's
        // front end heard anything during these 8 s, which the frame rows alone cannot say.
        pdIntRow("post", s);
        if (tailWhy != static_cast<int>(kWhyOk)) {
            kprintf("DbyBattery: pd tail done frames=%u polls=%u late-ack=0xff why=%d\n", tailFrames,
                  tailPolls, tailWhy);
        } else {
            kprintf("DbyBattery: pd tail done frames=%u polls=%u late-ack=0x%02x\n", tailFrames,
                  tailPolls, tailAck);
        }

        // ---- the silent-transmit observation --------------------------------------------------------
        // Only on the one path where every frame was stored and no token ever appeared (rc == 0 &&
        // sent == 0) and only after every poll has stopped, one read of RX_STATUS 0x4A. It exists to
        // tell two histories apart that the 0x4B poll cannot: if the block had latched the answer but
        // reading 0x4B clears the token, this byte is non-zero and ack is 0; if the source never
        // answered, both are 0. It is deliberately NOT another poll - reading 0x4A inside the loop
        // would be a new transaction per poll with side effects of its own that nothing here measured.
        // 0xff means that single read failed, and the why is on its own row right after, so 0xff is
        // never read as a register value. It runs after stage C, so when the tail did take frames this
        // row describes stage B only - the tail's own frame rows are the ones that decide there.
        if (rc == 0 && sent == 0) {
            unsigned status = 0xffu;
            uint8_t st = 0;
            const Why sw = readByte(kPpidPdphy, kAdPdRxStatus, &st, s);
            if (sw == kWhyOk) status = static_cast<unsigned>(st);
            else kprintf("DbyBattery: pdphy tx no-answer: read 0x4a why=%d\n", static_cast<int>(sw));
            kprintf("DbyBattery: pdphy tx no-answer attempts=%u ack=0x%02x status=0x%02x\n",
                  kPdTxAttempts, txAck, status);
        }

        // The probe's own closing marker. `pd probe begin` is printed at the top of this function, so
        // every PD row of one boot sits between the two: on a ring that still holds rows from an
        // earlier boot (the 2026-12-01 capture mixed two runs whose poke timestamps overlapped exactly),
        // the pair is what tells a reader where this run starts and ends.
        kprintf("DbyBattery: pd probe end\n");
    }

    // ---- dby-pd=1, third row: what the port itself says --------------------------------------------
    //
    // The two stages above describe this file's PD attempt; they cannot say whether the far end was a PD
    // source at all. That is the ambiguity the 2026-11-30/12-01 rows left: three stored frames, no token,
    // `ack=0x00 status=0x00`, and one read of 0x4A after the polls that was also 0x00. A Type-C socket
    // that presents +5 V and an Rp with no policy engine behind it - a laptop's USB-C port, a 5 V-only
    // adapter - is a legal BC1.2 source and never sends Source_Capabilities, so it and a silent PD source
    // produce exactly the same PHY rows. The port's own bytes separate them, and this is the only place
    // they are read: once, after the frame stages, on the dby-pd path. Nothing is written here, nothing
    // is polled, and no byte read here is in the TYPEC block's command half (see the constants note).
    //
    // The fields, and what an answer of -1 means:
    //   vbus   USBIN INT_RT_STS bit 4 = USBIN_PLUGIN_RT_STS_BIT, the vendor's usb_present
    //          (smblib_get_prop_usb_present(), smb5-lib.c:5479-5493). vbus=1 with cc=0 is the
    //          legacy-cable shape; vbus=0 with cc=1 is a port whose Rp arrived but whose VBUS did not.
    //   cc     TYPE_C_MISC_STATUS CC_ATTACHED_BIT (:380). 0 means the Type-C block saw no attach on
    //          either CC pin, so there is no cooperation channel for a PD source to talk over.
    //   att    the attach-detach state machine's own bit (:371), which is what the vendor's attach
    //          handler branches on (:10039). It and cc are two views of one event, so a row where they
    //          disagree is itself the finding.
    //   rp     the Rp threshold measured on the sink side, decoded the way :6018-6033 decodes it: the
    //          current the far end advertises before any PD negotiation - default USB, 1.5 A, 3 A, or a
    //          non-compliant short. This is the field that says "a normal host port" without a PD frame.
    //   ori    CC orientation, 1 or 2 while attached, 0 when not.
    //   dfp    1 when the port is in source mode (:376), in which case this device is not a PD sink at
    //          all and a Get_Source_Cap had nowhere to land.
    //   legacy 1 when either legacy-cable bit is up (:383-384). The vendor's own typec_src_insertion()
    //          clears ok_to_pd on that bit (:9468-9473) and the PD engine is gated on ok_to_pd (:6357),
    //          so legacy=1 says no PD contract is possible on this cable whatever the far end can do.
    //   type   the BC1.2 answer from APS-D in apsdName()'s vocabulary, the name the [charger] row uses,
    //          so the two rows can be read side by side; "not-done" is the vendor's own pre-detection
    //          state and "?" is a byte that did not answer.
    // Every byte starts at 0xff, which is not a register value: it means this probe never got that byte,
    // so an answered zero and an unanswered read never print the same token.
    void pdPortStatus(Sample &s) {
        uint8_t rt = 0xffu, snk = 0xffu, sm = 0xffu, misc = 0xffu, leg = 0xffu;
        uint8_t apsd = 0xffu, res = 0xffu;
        const unsigned before = s.txns;
        const Why wRt = readByte(kPpidUsb, kAdIntRtSts, &rt, s);
        const Why wSnk = readByte(kPpidTypec, kAdTypecSnkStatus, &snk, s);
        const Why wSm = readByte(kPpidTypec, kAdTypecStateMachine, &sm, s);
        const Why wMisc = readByte(kPpidTypec, kAdTypecMiscStatus, &misc, s);
        const Why wLeg = readByte(kPpidTypec, kAdTypecLegacyCable, &leg, s);
        const Why wApsd = readByte(kPpidUsb, kAdApsdStatus, &apsd, s);
        // One transaction rather than two when the status byte did not answer: the result byte means
        // nothing before APS-D says it is done (:564-567), and its Why would be the status byte's anyway.
        const Why wRes = wApsd == kWhyOk ? readByte(kPpidUsb, kAdApsdResult, &res, s) : wApsd;

        const int vbus = wRt == kWhyOk ? static_cast<int>((rt >> kUsbinPlugBit) & 0x01u) : -1;
        const int cc = wMisc == kWhyOk ? static_cast<int>((misc >> kTypecCcAttachedBit) & 0x01u) : -1;
        const int att = wSm == kWhyOk ? static_cast<int>((sm >> kTypecAttachDetachBit) & 0x01u) : -1;
        const int dfp = wMisc == kWhyOk ? static_cast<int>((misc >> kTypecSnkSrcModeBit) & 0x01u) : -1;
        const int ori = (wMisc == kWhyOk && cc == 1)
            ? static_cast<int>(((misc >> kTypecCcOrientationBit) & 0x01u) + 1u) : 0;
        const int legacy = wLeg == kWhyOk
            ? static_cast<int>(((leg >> kTypecLegacyCableBit) & 0x01u) |
                               ((leg >> kTypecNonCompliantCableBit) & 0x01u)) : -1;
        const bool apsdKnown = wApsd == kWhyOk && wRes == kWhyOk;
        const char *type = apsdKnown ? apsdName(apsd, static_cast<uint8_t>(res & kApsdResultMask)) : "?";
        const char *rp = wSnk == kWhyOk ? typecRpName(snk) : "?";

        kprintf("DbyBattery: pd typec vbus=%d cc=%d att=%d rp=%s ori=%d dfp=%d legacy=%d type=%s\n",
              vbus, cc, att, rp, ori, dfp, legacy, type);
        kprintf("DbyBattery: pd typec raw");
        printRegByte(" rt", rt, wRt);
        printRegByte(" snk", snk, wSnk);
        printRegByte(" sm", sm, wSm);
        printRegByte(" misc", misc, wMisc);
        printRegByte(" leg", leg, wLeg);
        printRegByte(" apsd", apsd, wApsd);
        printRegByte(" res", res, wRes);
        kprintf(" reads=%u\n", s.txns - before);
    }

    // One byte on the raw row: 0xNN when the transaction answered, -1(why=N) when it did not. The two
    // are different facts and the row must not let them share a token: 0 is a real register value here
    // (CC_ATTACHED clear, an Rp of none), while the Why names which failure it was instead - 1 no APID,
    // 2 no DONE, 5 the arbiter's error bit, 6 no observer window at all.
    void printRegByte(const char *name, uint8_t value, Why w) {
        if (w == kWhyOk) kprintf("%s=0x%02x", name, static_cast<unsigned>(value));
        else kprintf("%s=-1(why=%d)", name, static_cast<int>(w));
    }

    // The detected-source decode smblib_get_prop_ufp_mode() performs (smb5-lib.c:6018-6033): the masked
    // byte is compared against one bit at a time, because the block reports the Rp threshold one-hot.
    // "none" is a zero mask - the byte answered and the port measured no source - and "other" is a value
    // none of the seven vendor names takes, which is a decode this file will not invent a meaning for.
    const char *typecRpName(uint8_t snk) {
        switch (snk & kTypecDetectedSrcMask) {
            case kTypecRpStd: return "default";     // SNK_RP_STD_BIT :353, Rp default USB (500/900 mA)
            case kTypecRp1p5: return "1p5a";        // SNK_RP_1P5_BIT :354
            case kTypecRp3p0: return "3a";          // SNK_RP_3P0_BIT :355
            case kTypecRpShort: return "short";     // SNK_RP_SHORT_BIT :356, non-compliant source
            case kTypecDam500: return "dam500";     // SNK_DAM_500MA_BIT :350, debug accessory
            case kTypecDam1500: return "dam1500";   // SNK_DAM_1500MA_BIT :351
            case kTypecDam3000: return "dam3000";   // SNK_DAM_3000MA_BIT :352
            default: break;
        }
        return (snk & kTypecDetectedSrcMask) == 0u ? "none" : "other";
    }

    // ---- dby-pd=1: the interrupt pair, the block's own history --------------------------------------
    //
    // 0x10 INT_RT_STS is what is pending now; 0x18 INT_LATCHED_STS is what was pending at some point
    // since the last clear, and it is the reason this row exists. The PHY's silence has two candidate
    // explanations that no frame row can separate - the far end does not speak PD, or this block's
    // analog front end was never powered (the vendor pd_phy_open()'s first step enables `vdd-pdphy`,
    // which this file has never done). A non-zero latched byte rules the second one out without needing
    // a single correct frame: the PHY cannot latch an edge it never received, so a bit set there says
    // it was powered and listening at that moment. The pair is read at the opposite ends of the long
    // window and once more right after a Request (pdTxLatchRow()), so a difference between the rows is
    // an event this boot actually lived through.
    //
    // Nothing is ever written here. The latched byte is left exactly as the hardware set it: the
    // block's INT_LATCHED_CLR (0x14, and 0x15/0x16 beside it) is not on this file's write list and must
    // not be added, because clearing it would erase the only record that predates this boot. 0x11
    // INT_SET_TYPE is not read either: it is the edge/level configuration, not a status.
    //
    // `at` is the caller's label ("pre" before pdphyListen()'s first store, "post" once the tail has
    // closed, "after-request" from the transmit path). A byte that did not answer prints -1 with its
    // Why instead of a value, because 0x00 is both a real answer and here the most interesting one; the
    // two must never look alike.
    void pdIntRow(const char *at, Sample &s) {
        uint8_t rt = 0, lat = 0;
        const Why wRt = readByte(kPpidPdphy, kAdPdIntRtSts, &rt, s);
        const Why wLat = readByte(kPpidPdphy, kAdPdIntLatchedSts, &lat, s);
        kprintf("DbyBattery: pdphyrq at=%s rt=", at);
        if (wRt == kWhyOk) kprintf("0x%02x", static_cast<unsigned>(rt));
        else kprintf("-1(why=%d)", static_cast<int>(wRt));
        kprintf(" lat=");
        if (wLat == kWhyOk) kprintf("0x%02x", static_cast<unsigned>(lat));
        else kprintf("-1(why=%d)", static_cast<int>(wLat));
        kprintf("\n");
        if (wLat != kWhyOk || lat == 0) return;
        pdLatchNames(at, lat);
    }

    // The bit decode the interrupt rows share: one line naming every set bit and, from the DT node's
    // IRQ order, the event it stands for. The DT declares eight interrupts on <0x2 0x17 n>, so the
    // block has eight bits and these names are in the order the node lists them. That order is
    // inferred from the DT and not measured one name at a time: a set bit is a fact, the name beside
    // it is the best available reading.
    void pdLatchNames(const char *at, uint8_t lat) {
        static const char *const kIrqNames[kPdIntBits] = {
            "sig-tx", "sig-rx", "msg-tx", "msg-rx",
            "msg-tx-failed", "msg-tx-discarded", "msg-rx-discarded", "fr-swap"};
        unsigned set = 0;
        for (unsigned i = 0; i < kPdIntBits; ++i) if (((lat >> i) & 1u) != 0) ++set;
        kprintf("DbyBattery: pdphyrq latched at=%s set=%u", at, set);
        for (unsigned i = 0; i < kPdIntBits; ++i)
            if (((lat >> i) & 1u) != 0) kprintf(" b%u=%s", i, kIrqNames[i]);
        kprintf("\n");
    }

    // One byte of the PD PHY's preconditions: read it, and when the masked bits are not already the
    // wanted ones, store the whole byte (the bits outside `mask` stay as the block left them) and read
    // it back. 0 = the byte agrees, 10+Why = a read did not answer, 20+writeByte()'s rc = the store did
    // not land, 30 = the read-back disagreed with what was just written.
    int pdShape(uint8_t address, uint8_t mask, uint8_t value, uint8_t *seen, Sample &s) {
        uint8_t cur = 0;
        Why w = readByte(kPpidPdphy, address, &cur, s);
        if (w != kWhyOk) return 10 + static_cast<int>(w);
        *seen = cur;
        const uint8_t want =
            static_cast<uint8_t>((cur & static_cast<uint8_t>(~mask)) | (value & mask));
        if (want == cur) return 0;
        const int rc = writeByte(kPpidPdphy, address, want, s);
        if (rc != 0) return 20 + rc;
        uint8_t back = 0;
        w = readByte(kPpidPdphy, address, &back, s);
        if (w != kWhyOk) return 10 + static_cast<int>(w);
        *seen = back;
        return back == want ? 0 : 30;
    }

    // ── the one place a wait may become a sleep, and the flag that stops it ──────────────────────────
    // The boot tier runs on the caller's thread, inside bsd_autoconf() (see startService()), and there
    // a sleep is the honest way to spend time: pdphyListen() spends 3.2 s of them. The runtime tier runs
    // inside an IOTimerEventSource callback, which executes on a thread_call thread with its work loop's
    // gate held for the whole action (IOTimerEventSource.cpp:141-161), and this file has already been
    // fixed once for holding that gate (see kPolls). The loop is this driver's own - IOWorkLoop::workLoop()
    // is a factory that allocates one per call (IOWorkLoop.cpp:190-211) - but the gate is still a real
    // mutex over every event source on it, and a timer callback is not a place to sleep.
    //
    // So the two settles below are SKIPPED while pdInTimer stands, rather than shortened:
    //   - the 3 ms transmit settle is the vendor's own shape around 0x44 and it is the one timing in
    //     this file that was never measured (pdSendFrame()'s note says so). Skipping it costs a Request
    //     that may not go out at all - visible as a PS_RDY that never arrives, with the tier's rt=/rx=
    //     columns and the "pd rt req" row saying exactly where it stopped - while keeping it costs a
    //     3 ms sleep in a timer callback per re-negotiation. The 0-then-send pair still goes out in order,
    //     and each store has already been acknowledged by the arbiter before the next one starts.
    //   - the 50 ms post-reset guard is meaningless at this cadence rather than merely expensive: the
    //     next look at the receiver is a 2 s tick away, so sleeping 50 ms cannot change what that tick
    //     sees. The guard exists to stop a *poll loop* from spending the announcement, and the runtime
    //     tier has no poll loop to protect.
    //
    // r28 REMOVED THE FIRST SKIP FROM THE RUNTIME PATH, and this is the mechanism: while the fast
    // window is armed, pdSendFrame()/pdSendRequest()/pdSendVdm() STAGE the frame - payload and
    // 0x44 = 0 in one tick - and pdSendStaged() writes 0x44 = kPdTxControlSend on the NEXT tick, so
    // the settle is one kPdRtFastMs interval instead of an IOSleep. pdSettle() is therefore reached
    // only by the boot path and by a runtime send that had no window to stage into, and the skip
    // above stays exactly as it was for both.
    void pdSettle(unsigned ms) { if (!pdInTimer) IOSleep(ms); }

    // ── the transmit that spans two ticks ───────────────────────────────────────────────────────────
    // Tick N writes the payload and 0x44 = 0; tick N+1 writes the byte the vendor's 3 ms settle exists
    // to separate from it. That gap is kPdRtFastMs, so the settle is spent by the timer instead of by
    // IOSleep, and the runtime path no longer has to skip it (pdSettle()'s note).
    //
    // THE INVARIANT: at most one frame is staged. The first call wins and a second is refused with
    // kPdTxBusy rather than writing over the payload of a frame already committed to go out. In
    // practice that can only happen if the 2 s tier reaches a send path inside the ~5 ms between the
    // two ticks, which is why the refusal is a rc and not a print.
    int pdStageSend(unsigned msgid, unsigned kind) {
        if (pdRtTxPending) return 20 + kPdTxBusy;
        pdRtTxPending = true;
        pdRtTxMsgId = msgid & kPdHdrIdMask;
        pdRtTxKind = kind;
        // NO ROW ON THE SUCCESS PATH, and no flag-guarded row either: this function is only reached
        // with `defer` set, every caller passes pdRtFastArmed, so it runs only while the 5 ms window
        // owns the transmit path. A console line here lands between the token and the answer that
        // closes tSenderResponse - the row that used to be here did, and it also sat INSIDE the
        // pdQuiet bracket (pdAnswerCaps() sets it), which is the bracket that exists to stop exactly
        // that write. The evidence is not lost: every staged frame is already in the event table
        // (kPdEvReqTx for a Request, kPdEvNak for a NAK), and an ask has its own row from the 2 s
        // tier.
        //
        // THE SETTLE. The send byte is written by the NEXT tick, so that tick must be at least
        // kPdTxSettleMs after this line - and this line can be reached at any point inside the
        // current 5 ms period, leaving as little as zero of it. The deadline is therefore restarted
        // from NOW through pdRtFastSync(), the file's only arming point, instead of being left to
        // whatever remainder of the period happened to be there.
        if (pdRtFastArmed) pdRtFastSync(true);
        return 0;
    }

    // Tick N+1's first act. Answers writeByte()'s verdict; the id becomes pdLastMsgId only when the
    // store lands, so an abandoned frame leaves the counter where pdNextMsgId() already put it (ids
    // may skip, they may not repeat).
    int pdSendStaged(Sample &s) {
        const unsigned kind = pdRtTxKind, msgid = pdRtTxMsgId;
        pdRtTxPending = false;
        const int rc = writeByte(kPpidPdphy, kAdPdTxControl, kPdTxControlSend, s);
        if (rc == 0) pdLastMsgId = msgid & kPdHdrIdMask;
        // The SUCCESS path is silent: this store IS the answer a frame has been waiting on since the
        // previous tick, and a console line here is one more delay inside tSenderResponse (kprintf
        // takes the console lock with interrupts off). The failure keeps its row: a send byte that
        // did not land is the one fact the state machine cannot recover on its own - the Request
        // expires, and this line says why.
        else kprintf("DbyBattery: pd rt tx stage=b kind=%u msgid=%u rc=%d at=%us\n",
                     kind, msgid, rc, pdUpSec());
        return rc;
    }

    // The three stores and the two-delay shape that put one Get_Source_Cap on the wire. `stage` is
    // advanced to the caller's numbering of the store being attempted (5 header, 6 size, 7 control), so
    // an abort names the register rather than the function. Answers 0 or 20+writeByte()'s rc, and
    // records the id the block actually took, so pdNextMsgId() can hand the next frame the one after it.
    // `defer` is the fast window's: stop after 0x44 = 0 and let pdSendStaged() write the send byte on
    // the next tick, which spends the 3 ms settle as one kPdRtFastMs interval (pdStageSend()).
    int pdSendFrame(unsigned msgid, int *stage, Sample &s, bool defer = false) {
        // A staged frame owns the block's transmit path until its send byte lands; writing this
        // payload over it would mutate a frame already committed to go out.
        if (defer && pdRtTxPending) return 20 + kPdTxBusy;
        const uint8_t hdrLo = static_cast<uint8_t>(kPdMsgTypeGetSourceCap | (kPdSpecRev2 << 6));
        const uint8_t hdrHi = static_cast<uint8_t>((msgid << 1) & 0x0eu);
        *stage = 5;
        int rc = writeByte(kPpidPdphy, kAdPdTxBufferHdr, hdrLo, s);
        if (rc != 0) return 20 + rc;
        rc = writeByte(kPpidPdphy, kAdPdTxBufferHdrHi, hdrHi, s);
        if (rc != 0) return 20 + rc;
        *stage = 6;
        rc = writeByte(kPpidPdphy, kAdPdTxSize, kPdTxSizeHeaderOnly, s);
        if (rc != 0) return 20 + rc;
        *stage = 7;
        rc = writeByte(kPpidPdphy, kAdPdTxControl, 0x00u, s);
        if (rc != 0) return 20 + rc;
        if (defer) return pdStageSend(msgid, kPdTxKindAsk);
        pdSettle(kPdTxSettleMs);
        rc = writeByte(kPpidPdphy, kAdPdTxControl, kPdTxControlSend, s);
        if (rc != 0) return 20 + rc;
        pdLastMsgId = msgid & kPdHdrIdMask;
        return 0;
    }

    // 1 = a frame is latched, 0 = the window closed with no frame, -1 = the token byte stopped
    // answering (its Why lands in *why, so the row says a read failed instead of guessing "nothing").
    // *lastAck is how the caller can tell a closed window from a poll that never read a byte: it keeps
    // the last value 0x4B actually returned, and stays 0xff when no read succeeded, which is not a
    // register value. Nothing else is read here - the loop is one byte, so a silent window costs reads
    // of 0x4B and no transaction anywhere else. In particular 0x4A is not touched: whether reading
    // 0x4B consumes the token is unmeasured, and adding a second byte per poll would have added an
    // unmeasured side effect to every poll instead of one observation after the last one.
    int pdWaitToken(unsigned polls, unsigned ms, int *why, unsigned *lastAck, Sample &s) {
        *lastAck = 0xffu;
        for (unsigned poll = 0; poll < polls; ++poll) {
            uint8_t ack = 0;
            const Why w = readByte(kPpidPdphy, kAdPdRxAcknowledge, &ack, s);
            if (w != kWhyOk) { *why = static_cast<int>(w); return -1; }
            *lastAck = static_cast<unsigned>(ack);
            if ((ack & (1u << kPdRxBufferTokenBit)) != 0) return 1;
            if (poll + 1u < polls) IOSleep(ms);
        }
        return 0;
    }

    // ---- dby-pd=1, the sink side: Source_Capabilities -> Request -> Accept -> PS_RDY --------------
    //
    // THE WINDOW. A sink has to answer a Source_Capabilities inside tSenderResponse, which the spec
    // puts at 24-30 ms (pd.h:666 spells 60 ms and says in the same comment that the value is relaxed;
    // the vendor policy engine uses 26 ms). Everything between the token appearing in 0x4B and the
    // store that hands the Request to the block therefore happens in ONE pass, with no logging in it
    // and no register read twice:
    //
    //   1  0x44 = 0          quiesce the transmitter FIRST, so the block's own settle overlaps the FIFO
    //                        reads instead of following them
    //   1  0x48 RX_SIZE      the frame's length (count-1, the "+1" upstream's driver applies)
    //   1  0x4A RX_STATUS    the frame type in bits 2:0; anything but SOP is a reset, not a message
    //   N  0x80..0x80+N-1    the frame itself, at most 30 bytes, one transaction per byte
    //   1  0x4B = 0          hand the receive buffer back BEFORE the Request: the vendor and the kernel
    //                        both refuse a transmit while this byte is non-zero, and until it is zero
    //                        a token still claims the buffer for software
    //   2  0x60/0x61         the Request's header
    //   4  0x62..0x65        its one data object, the RDO, little endian
    //   1  0x42 = 5          header (2 bytes) + one object (4), minus one
    //   1  0x44 = 0          the vendor's own pre-send quiesce
    //   1  0x44 = 0x61       SOP, retry 3, SEND_MSG
    //
    // That is 13 + N transactions: 27 for a three-PDO answer, at most 43 at the 30-byte ceiling. One
    // SPMI transaction is a command word plus a bounded DONE poll with no sleep in it (spmiAttempt(),
    // kPolls), so the window is microseconds of bus plus the 3 ms settle - inside 24 ms unless a
    // transaction ever waits out its whole DONE poll, which would be a dead arbiter rather than a
    // slow one. The frame is parsed out of the stack copy pdTakeFrameFast() made; nothing re-reads the
    // FIFO, and every kprintf for this frame happens after the Request has been handed to the block.
    //
    // THE CHOICE, deliberately the simplest rule that lands on this port's own caps:
    //   1. walk every object, keep the Fixed ones (type 0); a non-Fixed object is printed and skipped
    //   2. prefer the HIGHEST voltage in 9.0-9.5 V (the DT caps this port at 9 V, the band absorbs a
    //      source that rounds), and fall back to the 5 V supply - the highest-current one of those
    //   3. op = min(that PDO's maximum current, this sink's ceiling for the tier: 1.5 A at 9 V, 2 A at
    //      5 V); max = op, because a sink that asks for exactly what it will draw never over-commits
    //   4. RDO = (position)<<28 | USB_COMM | NO_SUSPEND | (op/10)<<10 | (max/10)
    // The position is the object's place in the message, 1-BASED, and it is what the RDO must carry;
    // an off-by-one here asks for a supply the source does not have and earns a Reject.
    //
    // WHAT IS NOT DONE. A rejected Request is never retried with another PDO: the spec's answer to a
    // Reject is to wait for new capabilities, and a sink that walks its own list is arguing with the
    // source. No Request is sent twice - the block's retry-3 is the only retransmission. Soft_Reset,
    // Hard_Reset, PR_Swap and DR_Swap are never sent, and a Hard Reset RECEIVED is repaired by
    // pdHardResetRecover() rather than answered.

    // The message id the next frame that leaves has to carry, and the only writer of pdLastMsgId. The
    // spec requires an id different from the previous frame's (a receiver drops the repeat as a
    // retransmission), and the field is three bits wide, so it wraps 0..7.
    // ---- the event table's clock and its one writer ---------------------------------------------------
    //
    // One clock for the table and the report: whole seconds of uptime, from the mach_absolute_time()
    // idiom every probe in this archive uses (package/AudioProbe.cpp:131). The PD rows print seconds
    // since their own window opened, which is the right unit inside one probe and useless across one;
    // the table is read AFTER the ring has discarded those rows, so it carries the boot's own clock and
    // can be matched against a capture's own [time] column directly.
    unsigned pdUpSec() {
        uint64_t ns = 0;
        absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
        return static_cast<unsigned>(ns / 1000000000ull);
    }

    // Append one event. No kprintf and no register access here: this runs inside the PD window, where a
    // single console line between the token and the Request that answers it can spend tSenderResponse
    // (that is what pdQuiet is for). The report is the only reader.
    //
    // A repeat of a code that just went in is folded into that row instead of taking a slot of its own,
    // and the row's n counts the repeats. Only kPdEvVdmRx and kPdEvNak fold: an Apple 20 W source sends
    // ten structured VDMs and this sink answers each with a NAK, and twenty rows for that one exchange
    // used to crowd out the caps / Request / PS_RDY rows the table exists for. No other code folds - a
    // charger write, a rollback or a handshake stage is one ordered step whose a/b is the evidence, so
    // folding two of them together would delete the row it was recorded for.
    static bool pdEventRepeats(unsigned code) { return code == kPdEvVdmRx || code == kPdEvNak; }

    void pdEvent(unsigned code, unsigned a, unsigned b) {
        if (pdEvCount >= kPdEvMax) { ++pdEvDropped; return; }
        if (pdEventRepeats(code) && pdEvCount != 0u && pdEv[pdEvCount - 1u].code == code) {
            PdEvent &last = pdEv[pdEvCount - 1u];
            ++last.n;
            last.at = pdUpSec();
            last.a = a;
            last.b = b;
            return;
        }
        PdEvent &e = pdEv[pdEvCount++];
        e.at = pdUpSec();
        e.code = code;
        e.a = a;
        e.b = b;
        e.n = 1;
    }

    unsigned pdNextMsgId() {
        pdLastMsgId = (pdLastMsgId + 1u) & kPdHdrIdMask;
        return pdLastMsgId;
    }

    // One received frame, straight out of the FIFO. `raw` is the whole message including its header,
    // so the parser never touches a register; `size` and `status` keep 0xff when their read failed,
    // which is not a register value, and `bytes` is how many FIFO bytes actually answered. `rel` is the
    // verdict of the best-effort 0x4B release this take attempts after a failure: 0 when it landed (or
    // when it was the take's own final store), 1..5 when writeByte() refused even that.
    struct PdFrame {
        unsigned size;
        unsigned status;
        unsigned bytes;
        uint8_t raw[kPdMaxRxBytes];
        int rc;
        int rel;
    };

    // Hand the receive buffer back, and answer writeByte()'s verdict instead of swallowing it. Only
    // ever 0x00: until this store the token is software-owned, and a take that ends without it leaves
    // the SAME token set for the next poll. At 10 ms and 800 polls that is not one stuck frame, it is
    // hundreds of identical rows in a console ring that holds a few hundred - which would push the
    // rows that actually matter out of the record.
    int pdReleaseRx(Sample &s) {
        return writeByte(kPpidPdphy, kAdPdRxAcknowledge, 0x00u, s);
    }

    // The receive half, in the order the window above names. Answers 0, 10+Why or 20+writeByte()'s rc,
    // and always fills `f`, so a failed take can still print what it did get. EVERY failure path
    // releases the buffer before returning: see pdReleaseRx() for why that is not optional.
    int pdTakeFrameFast(PdFrame *f, Sample &s) {
        f->size = 0xffu;
        f->status = 0xffu;
        f->bytes = 0;
        f->rc = 0;
        f->rel = 0;
        int rc = writeByte(kPpidPdphy, kAdPdTxControl, 0x00u, s);
        if (rc != 0) { f->rc = 20 + rc; f->rel = pdReleaseRx(s); return f->rc; }
        uint8_t sz = 0, st = 0;
        Why w = readByte(kPpidPdphy, kAdPdRxSize, &sz, s);
        if (w != kWhyOk) {
            f->rc = 10 + static_cast<int>(w);
            f->rel = pdReleaseRx(s);
            return f->rc;
        }
        w = readByte(kPpidPdphy, kAdPdRxStatus, &st, s);
        if (w != kWhyOk) {
            f->rc = 10 + static_cast<int>(w);
            f->rel = pdReleaseRx(s);
            return f->rc;
        }
        f->size = static_cast<unsigned>(sz);
        f->status = static_cast<unsigned>(st);
        unsigned n = static_cast<unsigned>(sz) + 1u;
        if (n > kPdMaxRxBytes) n = kPdMaxRxBytes;
        for (unsigned i = 0; i < n; ++i) {
            uint8_t v = 0;
            if (readByte(kPpidPdphy, static_cast<uint8_t>(kAdPdRxBuffer + i), &v, s) != kWhyOk) break;
            f->raw[f->bytes++] = v;
        }
        // The release is neither optional nor deferrable: while 0x4B is non-zero the token still claims
        // the buffer, nothing new can be latched into it, and the transmit path is refused. The store's
        // verdict is the last thing this take can fail on, and it fails BEFORE a Request is built.
        rc = pdReleaseRx(s);
        f->rel = rc;
        if (rc != 0) { f->rc = 20 + rc; return f->rc; }
        return 0;
    }

    // The Request, in the window's order. `wr` is the writeByte() verdict of the store that failed (0
    // when the frame went out), which is what the caller's row prints. Answers 0 or 20+writeByte()'s rc.
    // `defer` is the fast window's: stop after 0x44 = 0 and let pdSendStaged() write the send byte on
    // the next tick, which spends the 3 ms settle as one kPdRtFastMs interval (pdStageSend()).
    int pdSendRequest(unsigned msgid, uint32_t rdo, int *wr, Sample &s, bool defer = false) {
        // A staged frame owns the block's transmit path until its send byte lands; writing this
        // payload over it would mutate a frame already committed to go out.
        if (defer && pdRtTxPending) { *wr = kPdTxBusy; return 20 + kPdTxBusy; }
        const uint8_t hdrLo = static_cast<uint8_t>(kPdRequestHeader & 0xffu);
        const uint8_t hdrHi = static_cast<uint8_t>(((kPdRequestHeader >> 8) & 0xf0u) |
                                                   ((msgid << 1) & 0x0eu));
        int rc = writeByte(kPpidPdphy, kAdPdTxBufferHdr, hdrLo, s);
        if (rc != 0) { *wr = rc; return 20 + rc; }
        rc = writeByte(kPpidPdphy, kAdPdTxBufferHdrHi, hdrHi, s);
        if (rc != 0) { *wr = rc; return 20 + rc; }
        for (unsigned i = 0; i < 4u; ++i) {
            rc = writeByte(kPpidPdphy, static_cast<uint8_t>(kAdPdTxBufferData + i),
                           static_cast<uint8_t>((rdo >> (8u * i)) & 0xffu), s);
            if (rc != 0) { *wr = rc; return 20 + rc; }
        }
        rc = writeByte(kPpidPdphy, kAdPdTxSize, kPdTxSizeHeaderOneObj, s);
        if (rc != 0) { *wr = rc; return 20 + rc; }
        rc = writeByte(kPpidPdphy, kAdPdTxControl, 0x00u, s);
        if (rc != 0) { *wr = rc; return 20 + rc; }
        if (defer) {
            const int staged = pdStageSend(msgid, kPdTxKindRequest);
            *wr = staged == 0 ? 0 : kPdTxBusy;
            return staged;
        }
        pdSettle(kPdTxSettleMs);
        rc = writeByte(kPpidPdphy, kAdPdTxControl, kPdTxControlSend, s);
        *wr = rc;
        if (rc != 0) return 20 + rc;
        pdLastMsgId = msgid & kPdHdrIdMask;
        return 0;
    }

    // ---- structured VDM: the one request this file answers ------------------------------------------
    //
    // MEASURED 2026-12-01 12:0x, Apple 20 W charger on this port: after our Get_Source_Cap it sent TEN
    // data frames of type 15 (PD_DATA_VENDOR_DEF), one every ~56 ms, message ids 5,6,7,0,1,2,3,4,5,6,
    // and never a Source_Capabilities. The object decoded as 0xff008001, which is exactly
    // VDO(USB_SID_PD, 1, 0, CMD_DISCOVER_IDENT) - a standard structured VDM Discover Identity from the
    // USB-IF SID 0xff00, not a vendor-private request. Nothing in this file answered it, so the charger
    // tried ten times and gave up.
    //
    // The answer implemented here is the standard "I do not support that": a NAK echoing the request's
    // SVID, structured bit, version, object position and command, with the command type set to
    // CMDT_RSP_NAK. It claims nothing about this port (no identity payload is invented), it tells the
    // source the request arrived and was refused, and it is the smallest frame that turns "silent port"
    // into "port that speaks SVDM". A NAK needs no object position of its own - OPOS is only meaningful
    // for enter/exit mode - so it is carried through unchanged (0 in every request seen so far).

    // One VDM on the wire. Header: cnt = 1, message id in bits 11:9, power role 0 (sink), revision 1
    // (PD 2.0), data role 0 (UFP), type 15 - 0x104f with id 0, i.e. the bytes 0x4f 0x10. One data
    // object at 0x62..0x65, little endian; TX_SIZE 5 = (2 + 4) - 1; then the vendor's 0x44 = 0 /
    // settle / 0x44 = 0x61 shape. Answers 0 or 20+writeByte()'s rc, `wr` being the store that failed.
    // `defer` is the fast window's: stop after 0x44 = 0 and let pdSendStaged() write the send byte on
    // the next tick, which spends the 3 ms settle as one kPdRtFastMs interval (pdStageSend()).
    int pdSendVdm(unsigned msgid, uint32_t vdo, int *wr, Sample &s, bool defer = false) {
        // A staged frame owns the block's transmit path until its send byte lands; writing this
        // payload over it would mutate a frame already committed to go out.
        if (defer && pdRtTxPending) { *wr = kPdTxBusy; return 20 + kPdTxBusy; }
        const uint32_t hdr = (1u << kPdHdrCntShift) |
                             ((static_cast<uint32_t>(msgid) & kPdHdrIdMask) << kPdHdrIdShift) |
                             (static_cast<uint32_t>(kPdSpecRev2) << 6) | kPdMsgTypeVendorDef;
        int rc = writeByte(kPpidPdphy, kAdPdTxBufferHdr, static_cast<uint8_t>(hdr & 0xffu), s);
        if (rc != 0) { *wr = rc; return 20 + rc; }
        rc = writeByte(kPpidPdphy, kAdPdTxBufferHdrHi, static_cast<uint8_t>((hdr >> 8) & 0xffu), s);
        if (rc != 0) { *wr = rc; return 20 + rc; }
        for (unsigned i = 0; i < 4u; ++i) {
            rc = writeByte(kPpidPdphy, static_cast<uint8_t>(kAdPdTxBufferData + i),
                           static_cast<uint8_t>((vdo >> (8u * i)) & 0xffu), s);
            if (rc != 0) { *wr = rc; return 20 + rc; }
        }
        rc = writeByte(kPpidPdphy, kAdPdTxSize, kPdTxSizeHeaderOneObj, s);
        if (rc != 0) { *wr = rc; return 20 + rc; }
        rc = writeByte(kPpidPdphy, kAdPdTxControl, 0x00u, s);
        if (rc != 0) { *wr = rc; return 20 + rc; }
        if (defer) {
            const int staged = pdStageSend(msgid, kPdTxKindVdm);
            *wr = staged == 0 ? 0 : kPdTxBusy;
            return staged;
        }
        pdSettle(kPdTxSettleMs);
        rc = writeByte(kPpidPdphy, kAdPdTxControl, kPdTxControlSend, s);
        *wr = rc;
        if (rc != 0) return 20 + rc;
        pdLastMsgId = msgid & kPdHdrIdMask;
        return 0;
    }

    // Decode one data frame of type 15 and, when it is a structured Discover Identity from USB-IF's
    // SID, answer it with a NAK. The decode and the store run silent (pdQuiet is still set by the
    // caller); the two rows print afterwards, which is the same discipline the Request path follows.
    void pdAnswerVdm(unsigned frameNo, unsigned at, const PdFrame &f, unsigned hdr, Sample &s) {
        ++pdVdmSeen;    // a type-15 data frame reached this path, answerable or not
        uint32_t vdo = 0;
        if (f.bytes >= 6u)
            vdo = static_cast<uint32_t>(f.raw[2]) | (static_cast<uint32_t>(f.raw[3]) << 8) |
                  (static_cast<uint32_t>(f.raw[4]) << 16) | (static_cast<uint32_t>(f.raw[5]) << 24);
        const unsigned svid = static_cast<unsigned>((vdo >> 16) & 0xffffu);
        const unsigned structured = (vdo >> kPdVdoStructuredBit) & 1u;
        const unsigned opos = (vdo >> kPdVdoOposShift) & 0x7u;
        const unsigned cmdt = (vdo >> kPdVdoCmdtShift) & 0x3u;
        const unsigned cmd = vdo & kPdVdoCmdMask;
        // The structured version (bits 14:13) is not decoded separately: the reply is the request with
        // only its command type rewritten, so whatever version the requester used is echoed back
        // unchanged, which is what a NAK is supposed to do.
        // The reply is the request with its command type rewritten: same SVID, structured bit, version,
        // object position and command. Everything else in the object is the requester's and is echoed.
        const uint32_t nak = (vdo & ~(0x3u << kPdVdoCmdtShift)) | (kPdCmdtRspNak << kPdVdoCmdtShift);
        // A request we answer: structured, from USB_SID_PD, an initiator (CMDT_INIT), Discover Identity,
        // and NOT an extended message (header bit 14, which PD 2.0 leaves 0 anyway).
        const bool answer = f.bytes >= 6u && structured == 1u && svid == kPdSvidUsbPd &&
                            cmdt == kPdCmdtInit && cmd == kPdCmdDiscoverIdent &&
                            ((hdr >> 14) & 1u) == 0u;
        // Both events go in before any row prints, and neither touches a register. The VDM is entered
        // even when this sink has no answer for it, because "the source asked and was not answered" is
        // the fact the table exists to keep; the reply is entered with b = 0 only when it was stored.
        pdEvent(kPdEvVdmRx, svid, cmd);
        unsigned msgid = 0;
        int wr = 0, rc = 0;
        if (answer) {
            msgid = pdNextMsgId();
            rc = pdSendVdm(msgid, nak, &wr, s);
            if (rc == 0) ++pdNakSeen;    // the reply was stored; b = rc below says so either way
            pdEvent(kPdEvNak, msgid, rc == 0 ? 0u : static_cast<unsigned>(rc));
        }
        pdQuiet = false;
        pdFrameRow(frameNo, at, f);
        kprintf("DbyBattery: pd vdm svid=0x%04x cmd=%u cmdt=%u op=%u at=%us\n", svid, cmd, cmdt, opos,
              at);
        if (!answer) return;
        if (rc == 0) kprintf("DbyBattery: pd vdm nak sent cmd=%u msgid=%u wr=%d\n", cmd, msgid, wr);
        else kprintf("DbyBattery: pd vdm nak failed cmd=%u rc=%d wr=%d\n", cmd, rc, wr);
    }

    // The hex string the rows print, for a frame that is already on the stack: two characters per byte,
    // the same form the old FIFO read produced, "--" for no bytes, so a row looks the same whichever
    // path took the frame. `hex` is 64 bytes because the FIFO bound is kPdMaxRxBytes = 30
    // (static_assert above).
    void pdBytesToHex(const uint8_t *raw, unsigned count, char *hex) {
        static const char kDigits[] = "0123456789abcdef";
        unsigned at = 0;
        for (unsigned i = 0; i < count; ++i) {
            hex[at++] = kDigits[raw[i] >> 4];
            hex[at++] = kDigits[raw[i] & 0x0fu];
        }
        if (count == 0u) { hex[0] = '-'; hex[1] = '-'; at = 2; }
        hex[at] = 0;
    }

    // The interrupt pair immediately after a frame leaves, and the row that separates "the source never
    // heard us" from "the block never sent us": msg-tx (bit 2) set means the frame went out, msg-tx-
    // failed (bit 4) or msg-tx-discarded (bit 5) means it did not, and msg-rx (bit 3) set means an
    // answer was already latched by the time this row was read. A byte that did not answer prints
    // -1(why=N) instead of a value, the same rule every other row here follows.
    void pdTxLatchRow(Sample &s) {
        uint8_t rt = 0, lat = 0;
        const Why wRt = readByte(kPpidPdphy, kAdPdIntRtSts, &rt, s);
        const Why wLat = readByte(kPpidPdphy, kAdPdIntLatchedSts, &lat, s);
        if (wRt == kWhyOk && wLat == kWhyOk) {
            kprintf("DbyBattery: pd tx-latch at=after-request rt=0x%02x lat=0x%02x\n",
                  static_cast<unsigned>(rt), static_cast<unsigned>(lat));
        } else {
            kprintf("DbyBattery: pd tx-latch at=after-request rt=");
            if (wRt == kWhyOk) kprintf("0x%02x", static_cast<unsigned>(rt));
            else kprintf("-1(why=%d)", static_cast<int>(wRt));
            kprintf(" lat=");
            if (wLat == kWhyOk) kprintf("0x%02x", static_cast<unsigned>(lat));
            else kprintf("-1(why=%d)", static_cast<int>(wLat));
            kprintf("\n");
        }
        if (wLat == kWhyOk && lat != 0) pdLatchNames("after-request", lat);
    }

    // A Hard Reset - and why this function has to exist at all. It is not a PD message: it is a
    // signalling level on the CC lines, reported as a non-SOP frame type in RX_STATUS rather than as a
    // header, and the vendor's handler answers it by clearing FRAME_FILTER 0x4C to 0 and letting
    // pd_phy_open() put it back. This probe never runs the open flow, so after a hard reset the SOP
    // filter would stay closed and every later frame would be dropped in silence - exactly the failure
    // the 0x4C = 0x21 write was added to fix.
    //
    // The stores are the vendor open's own, and 0x46 is written as the vendor writes it: CONTROL_ENABLE
    // is CLEARED and then SET, not merely OR-ed. The block wants the 0 -> 1 edge (the vendor's open is
    // exactly that pair, qpnp-pdphy.c:391-406), so an OR would leave a disabled block looking enabled
    // in the readback while its state machine never restarted.
    //
    // What it deliberately does NOT do is sleep through the source's recovery. A vendor source
    // re-announces its capabilities 600-1000 ms after the reset and then waits tSenderResponse for the
    // Request; a blind 1700 ms sleep, which this function used to do, wakes up after that announcement
    // has been latched and ignored, so the source resets again and the recovery becomes a loop that
    // manufactures resets. Instead the function settles for kPdHardResetGuardMs and returns, leaving the
    // waiting to the tail's polls; the tail asks once itself only if kPdQuietAskMs passes with no frame
    // at all (pdAwaitCaps). pdLastMsgId is stepped so the Request that answers the re-announced
    // capabilities still carries an id no earlier frame used.
    void pdHardResetRecover(unsigned frameType, Sample &s) {
        pdEvent(kPdEvHardReset, frameType, 0u);
        uint8_t en = 0;
        const Why w = readByte(kPpidPdphy, kAdPdEnControl, &en, s);
        int rc = 0;
        if (w != kWhyOk) rc = 10 + static_cast<int>(w);
        else {
            // The edge the block wants: clear bit 0, then set it. The other seven bits are the
            // firmware's and are carried through both stores unchanged.
            const uint8_t off = static_cast<uint8_t>(en & ~(1u << kPdEnControlEnableBit));
            const uint8_t on = static_cast<uint8_t>(off | (1u << kPdEnControlEnableBit));
            rc = writeByte(kPpidPdphy, kAdPdEnControl, off, s);
            if (rc == 0) rc = writeByte(kPpidPdphy, kAdPdEnControl, on, s);
            if (rc == 0) rc = writeByte(kPpidPdphy, kAdPdFrameFilter, kPdFrameFilterSinkValue, s);
            if (rc == 0) rc = writeByte(kPpidPdphy, kAdPdRxAcknowledge, 0x00u, s);
        }
        kprintf("DbyBattery: pd hreset recovered\n");
        if (rc != 0) kprintf("DbyBattery: pd hreset recover rc=%d\n", rc);
        // The charger side goes back before the port is trusted again. The authorisation's own order
        // (0x1344, then 0x1342, then 0x1366, and 0x1370 only once the cable is out) is in
        // pdChargerRollback(); it runs here because a source that reset the port is exactly the case in
        // which the 9 V permission must not stay standing behind a contract that no longer exists.
        // A reset starts a new charger-side episode as much as it restarts the negotiation: the retry
        // budget comes back with it, so a teardown that had given up is attempted again here instead of
        // waiting for a cable to leave. See chgRollGiveUp.
        if (chgArmed || chgRollbackPending || chgRollGiveUp) {
            chgRollbackTries = 0;
            chgRollGiveUp = false;
            pdChargerRollback(s);
        }
        pdContract = false;
        // A reset ends the negotiation, so a Request locked before it is not something a later PS_RDY
        // can still be answering - the source restarts its own state machine at the frame that made it
        // reset. Letting the lock stand would arm the next PS_RDY off numbers from the old contract.
        chgReqValid = false;
        // A transmit staged for the negotiation the reset just ended must not follow the source's
        // restart: the send byte belongs to the old exchange, and pdStageSend()'s invariant is one
        // frame, not one frame across a reset. pdRtFastSync() cannot see this one - the fast window
        // stays open, because the tier is still in Caps - so the reset is the second place that has
        // to drop a pending frame while the window lives.
        pdRtTxPending = false;
        pdAwaitCaps = true;
        pdQuietMs = 0u;
        pdLastMsgId = (pdLastMsgId + 1u) & kPdHdrIdMask;
        // A hard reset restarts the source's own MessageID counter, so the id of the first frame after
        // it can legitimately repeat the last one this sink saw before it. Forgetting the history here
        // is what keeps the duplicate rule from eating that first Source_Capabilities. Both halves of
        // the pair are forgotten together - a stale type with a fresh id would mis-pair the next frame.
        pdRxLastId = -1;
        pdRxLastType = -1;
        pdSettle(kPdHardResetGuardMs);
    }

    // ── the one receive path ────────────────────────────────────────────────────────────────────────
    // Every place that can be handed a frame - the stale token stage A finds before its own ask,
    // stage B's own answer, the tail's polls, and a frame that arrives while the handshake is waiting -
    // goes through pdAnswerFrame(): the hardware take (pdTakeFrameFast, silent), then pdHandleFrame
    // (memory, then a Request, then the rows). The old shape, where stage A and stage B only dumped the
    // frame's hex and left the answer to the tail, was a defect and not a simplification: the one path
    // GUARANTEED to carry Source_Capabilities is stage B's own answer to Get_Source_Cap, and a hex dump
    // there leaves a healthy source waiting out tSenderResponse and then resetting the port, on every
    // boot, forever. A frame is answered wherever it is found, or it is not answered at all.

    // One Source_Capabilities, decoded, plus the Request that answers it. Stack only, and filled without
    // a single kprintf: everything the rows need survives in here, which is what lets the rows be printed
    // after the frame has left instead of inside the window.
    struct PdCaps {
        unsigned n;        // objects the header claims
        unsigned id;       // the source's message id for this caps frame
        unsigned objs;     // objects actually decoded (a short read ends the walk)
        unsigned raw[kPdMaxSourcePdOs];
        unsigned type[kPdMaxSourcePdOs];
        unsigned mv[kPdMaxSourcePdOs];
        unsigned ma[kPdMaxSourcePdOs];
        unsigned idx;      // 1-based position of the chosen object, 0 = nothing usable
        unsigned v;        // the chosen voltage, mV
        unsigned pdoMa;    // that object's own maximum current, mA
        unsigned op;       // what the RDO asks for, mA
        unsigned max;      // the RDO's maximum, mA (== op)
        unsigned msgid;    // the id the Request carries
        uint32_t rdo;
        int src;           // pdSendRequest()'s verdict: 0 = the frame went out
        int wr;            // the store that failed, 0 = all of them landed
    };

    // Decode the objects and choose a supply. Pure: no register access, no printing. A Fixed PDO whose
    // voltage or current decodes to zero is not an offer and is skipped - an RDO built on one would ask
    // for a supply the source does not have, which is a Reject at best and a reset at worst.
    void pdChooseCaps(const PdFrame &f, unsigned hdr, PdCaps *c) {
        c->n = (hdr >> kPdHdrCntShift) & kPdHdrCntMask;
        c->id = (hdr >> kPdHdrIdShift) & kPdHdrIdMask;
        unsigned bestIdx = 0, bestMv = 0, bestMa = 0;
        unsigned fiveIdx = 0, fiveMv = 0, fiveMa = 0;
        for (unsigned i = 0; i < c->n && i < kPdMaxSourcePdOs; ++i) {
            const unsigned off = 2u + 4u * i;
            if (off + 4u > f.bytes) break;
            const uint32_t pdo = static_cast<uint32_t>(f.raw[off]) |
                                 (static_cast<uint32_t>(f.raw[off + 1u]) << 8) |
                                 (static_cast<uint32_t>(f.raw[off + 2u]) << 16) |
                                 (static_cast<uint32_t>(f.raw[off + 3u]) << 24);
            const unsigned pt = static_cast<unsigned>((pdo >> kPdPdoTypeShift) & kPdPdoTypeMask);
            const unsigned v = pt == kPdPdoTypeFixed
                ? ((pdo >> kPdPdoVShift) & kPdPdoVMask) * kPdPdoVPerLsb : 0u;
            const unsigned a = pt == kPdPdoTypeFixed
                ? (pdo & kPdPdoIMask) * kPdPdoIPerLsb : 0u;
            c->raw[c->objs] = pdo;
            c->type[c->objs] = pt;
            c->mv[c->objs] = v;
            c->ma[c->objs] = a;
            ++c->objs;
            if (pt != kPdPdoTypeFixed) continue;
            if (v == 0u || a == 0u) continue;
            if (v >= kPdSinkCap9vMv && v <= kPdSinkCap9vTopMv) {
                if (v > bestMv || (v == bestMv && a > bestMa)) {
                    bestIdx = i + 1u; bestMv = v; bestMa = a;
                }
            } else if (v >= kPdSinkCap5vMv && v <= kPdSinkCap5vTopMv) {
                if (fiveIdx == 0u || a > fiveMa) { fiveIdx = i + 1u; fiveMv = v; fiveMa = a; }
            }
        }
        unsigned idx = 0, v = 0, ma = 0;
        if (bestIdx != 0u) { idx = bestIdx; v = bestMv; ma = bestMa; }
        else if (fiveIdx != 0u) { idx = fiveIdx; v = fiveMv; ma = fiveMa; }
        c->idx = idx;
        c->v = v;
        c->pdoMa = ma;
        if (idx == 0u) return;
        // THE REQUEST ASKS FOR EXACTLY WHAT THE CHARGER IS THEN ALLOWED TO DRAW.
        //
        // r19 asked for a FIXED 1500 mA at 9 V (kPdSinkOp9vMa) and the charger side then wrote an ICL
        // of 2200 mA: pdChargerArm() -> chgIclFor() takes the source's own 9 V PDO of 2220 mA as the
        // ceiling. The Request promised the source 1.5 A while the input limit authorised 2.2 A, so
        // this sink was entitled to pull 47 % more than the contract a PS_RDY had just made. The
        // operating current of an RDO is a promise about what the sink will draw, and the limit this
        // file then writes is how it keeps that promise: two numbers cannot describe one promise, so
        // the limit now follows the Request rather than the other way round.
        //
        // One decision instead: the current is chgIclFor()'s answer for the chosen voltage and this
        // object's own maximum - the same function, the same arguments and the same 50 mA register
        // unit that program 0x1370 - clamped to the PDO's offer, because an RDO that asks for more
        // than the object promises is a Reject and a wasted contract. On the desk's Apple 20 W
        // source (9 V / 2.22 A) both numbers become 2200 mA; a 9 V / 3 A object makes both 3000 mA.
        // It also keeps a weak object faithful: a 9 V / 0.5 A PDO asks for 500 mA and not for the old
        // fixed 1500, because nothing here may ask above the offer.
        //
        // The two numbers are now equal on BOTH tiers, which is the r26 correction: chgIclFor() floors
        // at kIcl5vMin (0x0A) rather than at 0x28, so a 9 V offer below 2 A follows its own current
        // exactly as a 5 V offer does - a 9 V / 1.5 A PDO asks for 1500 mA and is then limited to
        // 1500 mA. The only case where the two can still differ is pdoMa == 0, and it cannot reach this
        // line: an object whose current decodes to zero is skipped above, so chgIclFor() is never called
        // with it from here. The remaining way in is the boot PS_RDY fallback that arms without a lock,
        // and there chgIclFor() answers its own safe default while the Request that went out carries
        // whatever op it carried - a mismatch that only a malformed object can produce.
        const unsigned iclMa = static_cast<unsigned>(chgIclFor(v, ma)) * kIclStepMa;
        c->op = ma < iclMa ? ma : iclMa;
        c->max = c->op;
        c->rdo = (static_cast<uint32_t>(idx) << kPdRdoObjPosShift) | kPdRdoUsbComm |
                 kPdRdoNoSuspend |
                 (((c->op / kPdRdoIPerLsb) & kPdRdoMaxMask) << kPdRdoOpShift) |
                 ((c->max / kPdRdoIPerLsb) & kPdRdoMaxMask);
    }

    // The answer itself: choose, then put the Request on the wire. No kprintf - the rows are the caller's
    // and they run after this returns, which is what keeps the window to register traffic.
    void pdAnswerCaps(const PdFrame &f, unsigned hdr, PdCaps *c, Sample &s,
                      bool deferTx = false) {
        pdChooseCaps(f, hdr, c);
        pdEvent(kPdEvCapsRx, hdr, c->n);
        if (c->idx == 0u) return;
        pdEvent(kPdEvPdoChosen, c->v, c->op);
        c->msgid = pdNextMsgId();
        // A NEW NEGOTIATION WINDOW STARTS HERE, so the previous window's lock is void before the
        // Request that will replace it goes out (see pdLockRequest()). If the send fails there is no
        // Request for a PS_RDY to answer, and an empty lock is then the truthful state: the PS_RDY
        // branch falls back to cur*, which describes the caps THIS window actually saw.
        chgReqValid = false;
        // `deferTx` is the fast window's: the Request is staged on this tick and its send byte goes
        // out on the next one (pdStageSend()/pdSendStaged()). It stays a SUCCESS here - the payload is
        // committed and the caller treats the Request as in flight - and a send byte that fails a tick
        // later is what the stage=b row and the Req state's own deadline report.
        c->src = pdSendRequest(c->msgid, c->rdo, &c->wr, s, deferTx);
        if (c->src == 0) {
            ++pdReqCount;
            pdEvent(kPdEvReqTx, c->msgid, c->rdo);
            // THE REQUEST THAT IS NOW OUTSTANDING, latched at the one moment the protocol gives it a
            // paper trail: the frame was stored. A caps answer whose store failed changes nothing -
            // there is no Request for a PS_RDY to answer - so the previous triple is left alone rather
            // than replaced with numbers the source never received.
            pdLockRequest(*c);
        } else {
            pdEvent(kPdEvReqFail, static_cast<unsigned>(c->src), static_cast<unsigned>(c->wr));
        }
    }

    // Records the one Request a later PS_RDY may answer. Called only from pdAnswerCaps() on a stored
    // frame, which is the only place a Request exists; pdChargerArm() therefore cannot be entered with
    // numbers that were never put on the wire.
    //
    // THE LOCK'S SCOPE IS ONE Request/PS_RDY ROUND TRIP, NOT ONE BOOT. r21 treated "still standing" as
    // something to protect and returned early, so the FIRST triple a window produced won every later
    // overwrite. That read well and was wrong twice over:
    //   - the protocol keeps one outstanding Request per sink at a time, and this file sends a second
    //     one when the source re-announces. The source's own state machine holds the LATEST, so the
    //     PS_RDY that follows answers the latest; keeping the first means arming off a Request the
    //     source has already replaced.
    //   - worse, the early return let the lock SURVIVE THE CABLE. A Request that went out and was never
    //     answered kept its mV/mA/PDO across an unplug, and the first Request of the next window could
    //     not replace it - PS_RDY then armed from the old contract (9 V/3 A against a 5 V/0.5 A source
    //     is 4-6x the contract) with every store landing successfully, so nothing in the log looked
    //     wrong. That is r21's F6 and it is why the lock is now cleared at the window boundaries as
    //     well: the falling plug edge in the 2 s tier, a new Source_Capabilities in pdAnswerCaps(), and
    //     a Hard Reset in pdHardResetRecover().
    // The newest Request therefore wins here, and the two consumers that end a Request - a PS_RDY and a
    // Reject/Wait/Not_Supported - still release the lock exactly as r21 named.
    void pdLockRequest(const PdCaps &c) {
        chgReqMv = c.v;
        chgReqOp = c.op;
        chgReqPdo = c.pdoMa;
        chgReqValid = true;
    }

    // The one row every taken frame gets, whatever it turns out to be. `ft` is the RX_STATUS frame
    // type, bits 2:0 of the same byte the row already prints as `status` (qcom_pmic_typec_pdphy.c:30
    // names it RX_FRAME_TYPE = BIT(0)|BIT(1)|BIT(2)), so `status=0x00 ft=0` is an ordinary SOP message
    // and anything else is a reset or a different SOP' - spelled out because the byte alone does not
    // make that obvious.
    void pdFrameRow(unsigned frameNo, unsigned at, const PdFrame &f) {
        char hex[64] = "--";
        pdBytesToHex(f.raw, f.bytes, hex);
        kprintf("DbyBattery: pd tail frame#%u at=%us size=%u status=0x%02x ft=%u bytes=%u data=%s\n",
              frameNo, at, f.size, f.status, f.status & kPdRxFrameTypeMask, f.bytes, hex);
    }

    // The one row a take that came up short prints, on either tier, and the reason it has more fields
    // than the row it extends.
    //
    // `bytes` alone cannot say what went wrong, and this file was already read wrong once on exactly
    // that: bytes=1 is "RX_SIZE read 0, so the take asked for its legal minimum of one byte and got it"
    // and it is also "RX_SIZE promised ten and the FIFO stopped answering at its second read" - two
    // different faults with different fixes. So the row carries the four facts that separate them:
    //
    //   size   the RX_SIZE byte itself. 0xff means that read failed (pdTakeFrameFast sets it), which is
    //          not a register value, so 0xff is never mistaken for a size.
    //   status the RX_STATUS byte, 0xff for the same reason. Non-zero here with bytes<2 separates "a
    //          reset or SOP' frame, wrongly taken for a message" from "a message that arrived short".
    //   want   how many bytes RX_SIZE asked for, re-derived with the take's own sum so the row and
    //          pdTakeFrameFast() cannot drift - and 0 when RX_SIZE itself never answered.
    //   stop   the FIFO index whose read failed, or -1 when every byte `want` claimed did come back.
    //          This is the field that turns "bytes=1" into "the second FIFO read failed".
    //   data   what did come back, first kPdDetailBytes of it. The tie breaker on the runtime tier: a
    //          plausible header low byte (0x61/0x41/0x4f) says the first byte came out of a real frame,
    //          while 0x00/0xff says the FIFO was empty or the bus was not answering.
    //
    // Only ever called from a path that has already decided to print, so it does not take a row of its
    // own from pdTakeRowAllowed(): a receiver that fails on every frame stays inside that budget, and
    // what it costs is a second line for the failure that was allowed.
    void pdTakeDetailRow(const char *tag, unsigned at, const PdFrame &f) {
        char hex[2u * kPdDetailBytes + 1u] = "--";
        pdBytesToHex(f.raw, f.bytes < kPdDetailBytes ? f.bytes : kPdDetailBytes, hex);
        unsigned want = 0u;
        if (f.size != 0xffu) {
            want = f.size + 1u;
            if (want > kPdMaxRxBytes) want = kPdMaxRxBytes;
        }
        const int stop = (want != 0u && f.bytes < want) ? static_cast<int>(f.bytes) : -1;
        kprintf("DbyBattery: %s size=%u status=0x%02x bytes=%u want=%u stop=%d data=%s at=%us\n", tag,
              f.size, f.status, f.bytes, want, stop, hex, at);
    }

    // Every row of one caps answer, in the order this file has always printed them. Only ever called
    // after pdAnswerCaps(), i.e. after the Request has been stored or refused - and `sent` is printed
    // only when it really was sent, so a failed store never appears as a sent frame.
    //
    // The "pd src-cap" row is NOT here any more: each caller prints it immediately before pdAnswerCaps(),
    // so it survives a truncated dump that the rows below it do not survive. Everything else is
    // unchanged, and every caps frame still produces exactly one such row.
    void pdCapsRows(unsigned frameNo, unsigned at, const PdFrame &f, unsigned hdr, const PdCaps &c,
                    Sample &s) {
        pdFrameRow(frameNo, at, f);
        for (unsigned i = 0; i < c.objs; ++i)
            kprintf("DbyBattery: pd pdo#%u type=%u v=%umV i=%umA raw=0x%08x\n", i + 1u, c.type[i],
                  c.mv[i], c.ma[i], c.raw[i]);
        if (c.idx == 0u) {
            kprintf("DbyBattery: pd no-pdo n=%u objs=%u\n", c.n, c.objs);
            return;
        }
        kprintf("DbyBattery: pd chose idx=%u v=%umV op=%umA max=%umA rdo=0x%08x\n", c.idx, c.v, c.op,
              c.max, c.rdo);
        if (c.src != 0) {
            kprintf("DbyBattery: pd request abort rc=%d wr=%d\n", c.src, c.wr);
            return;
        }
        kprintf("DbyBattery: pd request sent msgid=%u wr=%d\n", c.msgid, c.wr);
        pdTxLatchRow(s);
    }

    // True while the ladder's shared row budget has room. When it does not, the first refused row
    // prints the one "capped" notice and every later one is silent - silence only, never a slower
    // take, because the budget exists to protect the ring and not to change the timing.
    bool pdTakeRowAllowed() {
        if (pdTakeRows < kPdTakeRows) { ++pdTakeRows; return true; }
        if (!pdTakeRowsCapped) {
            pdTakeRowsCapped = true;
            kprintf("DbyBattery: pd take rows capped; later ones are silent\n");
        }
        return false;
    }

    // Applies the only MessageID rule that governs a frame we RECEIVE: a frame that repeats the last
    // message received on SOP is a retransmission, and the spec says to discard it. Returns true when
    // the caller must drop the frame; otherwise records what this frame was.
    //
    // The rule keys on the (id, type) PAIR, not on the id alone. "Same id means retransmission" is
    // wrong on this wire: each port numbers its own transmissions and wraps at 7, so once a source
    // interleaves two message types the same id legitimately names two different messages within a
    // few milliseconds. Measured on the Apple 20 W source, twice: a structured VDM carrying id 2 is
    // followed by the Source_Capabilities whose header 0x2561 also carries id 2 (the VDM headers run
    // 0x1b6f/0x1d6f/0x1f6f/0x116f/0x136f/0x156f/0x176f/0x196f, ids 5,6,7,0,1,2,3,4 - id 2 among them).
    // An id-only rule read that as a retransmission and dropped the frame, so the boot never saw a
    // capability table, never chose a PDO, never sent a Request, and never built a contract.
    //
    // Source_Capabilities is exempt outright, whatever its id. A duplicated caps frame is harmless:
    // the answer is a Request and a second Request only restarts the Accept clock. Dropping one costs
    // the whole boot, because it carries the source's ability table, is re-announced only after a
    // reset, and is therefore the single frame whose loss cannot be recovered from. Its id and type
    // are still recorded, so the next frame is compared against this one like any other.
    //
    // There is deliberately NO comparison against the id of this sink's Request. Each port numbers its
    // OWN transmissions (tcpm: port->message_id, incremented only after a send completes; ChromiumEC:
    // pd[port].msg_id, inc_id() on transmit success), so a source's Accept or PS_RDY carries the next
    // number of the SOURCE's counter, never the id of the Request that prompted it. The only place an id
    // is echoed and checked is GoodCRC, which answers one of OUR frames with that frame's id - and
    // GoodCRC is exempt at the call sites, because its id belongs to our counter and its type number
    // (1) is shared with Source_Capabilities, so exempting "type 1" here would exempt every caps frame.
    bool pdDuplicateRx(unsigned id, unsigned type, unsigned at, Sample &s) {
        if (type == kPdMsgTypeSourceCap) {
            pdRxLastId = static_cast<int>(id);
            pdRxLastType = static_cast<int>(type);
            return false;
        }
        if (pdRxLastId >= 0 && pdRxLastType >= 0 && id == static_cast<unsigned>(pdRxLastId) &&
            type == static_cast<unsigned>(pdRxLastType)) {
            pdEvent(kPdEvDupDrop, id, type);
            if (pdTakeRowAllowed())
                kprintf("DbyBattery: pd duplicate id=%u type=%u at=%us\n", id, type, at);
            return true;
        }
        pdRxLastId = static_cast<int>(id);
        pdRxLastType = static_cast<int>(type);
        return false;
    }

    // The frame, once it is on the stack. `frameNo` is the tail's counter (0 for a frame taken before the
    // window opened) and `at` is the whole seconds since the window opened; both only reach rows that
    // print after the Request. pdQuiet is set by the caller and is cleared here the moment the window is
    // over - at the first row, or before the first early return, whichever comes first.
    void pdHandleFrame(unsigned frameNo, unsigned at, const PdFrame &f, Sample &s) {
        if (f.rc != 0) {
            pdQuiet = false;
            // `rel` is the best-effort 0x4B release the failed take attempted (pdTakeFrameFast), so a
            // row that says "the take failed" also says whether the buffer went back. A forced retry
            // after a write-off stays silent (pdRetrySilent), and the shared budget keeps a receiver
            // that fails on every frame from writing one row per frame.
            if (!pdRetrySilent && pdTakeRowAllowed()) {
                kprintf("DbyBattery: pd tail take failed at=%us rc=%d rel=%d\n", at, f.rc, f.rel);
                // The boot-side twin of the runtime tier's "pd rt take detail", and the row the
                // 2026-12-01/02 captures were missing: a failed take printed its rc but never how much
                // of the frame had already come out of the FIFO, which is what says whether the block
                // heard the source at all. Same budget slot as the row above.
                pdTakeDetailRow("pd tail take detail", at, f);
            }
            // Exit code 10: the hardware take failed. Printed outside the row budget on purpose - the
            // code is the one thing every path through this function can be relied on to leave behind,
            // and a code that can itself be suppressed proves nothing.
            kprintf("DbyBattery: pd exit=%d at=%us\n", 10, at);
            return;
        }
        pdQuietMs = 0u;    // any frame, of any kind, restarts the post-reset wait
        if ((f.status & kPdRxFrameTypeMask) != 0u) {
            // Not SOP, so not a message with a header: a Hard Reset (or a cable reset) was signalled.
            // Checked FIRST - a hard reset carries no header at all, so the frame can be shorter than two
            // bytes, and a byte pattern that happens to parse as a caps header must never be answered
            // with a Request.
            pdQuiet = false;
            pdFrameRow(frameNo, at, f);
            kprintf("DbyBattery: pd reset frame-type=%u at=%us\n", f.status & kPdRxFrameTypeMask, at);
            pdHardResetRecover(f.status & kPdRxFrameTypeMask, s);
            kprintf("DbyBattery: pd exit=%d at=%us\n", 11, at);    // 11: a reset frame, not a message
            return;
        }
        if (f.bytes < 2u) {
            pdQuiet = false;
            kprintf("DbyBattery: pd short frame at=%us bytes=%u\n", at, f.bytes);
            // The other half of that missing evidence: a frame too short to hold a header is the same
            // event on both tiers, and this branch used to print the count and nothing else. Gated by
            // the shared budget - unlike the runtime tier's own short row, this one has no rarity
            // argument behind it, and a reset storm can produce one per poll.
            if (pdTakeRowAllowed()) pdTakeDetailRow("pd short detail", at, f);
            kprintf("DbyBattery: pd exit=%d at=%us\n", 12, at);    // 12: shorter than a header
            return;
        }
        const unsigned hdr =
            static_cast<unsigned>(f.raw[0]) | (static_cast<unsigned>(f.raw[1]) << 8);
        const unsigned n = (hdr >> kPdHdrCntShift) & kPdHdrCntMask;
        const unsigned type = hdr & kPdHdrTypeMask;
        // The id rule, before anything acts on the frame. GoodCRC is exempt - see pdDuplicateRx() - and
        // it is identified by BOTH fields: control messages have no data objects, and GoodCRC shares its
        // type number (1) with Source_Capabilities, so "type 1" alone would exempt every caps frame from
        // the duplicate rule. A duplicate is dropped before the state machine sees it, so a
        // retransmitted caps cannot start a second negotiation and a retransmitted control cannot move
        // the handshake.
        const bool goodCrc = n == 0u && type == kPdMsgTypeGoodCrc;
        if (!goodCrc && pdDuplicateRx((hdr >> kPdHdrIdShift) & kPdHdrIdMask, type, at, s)) {
            pdQuiet = false;
            kprintf("DbyBattery: pd exit=%d at=%us\n", 13, at);    // 13: duplicate (id, type) dropped
            return;
        }
        // A data frame of type 15 is a VDM: it has its own path, because it is the one thing a real
        // source has asked this port for. See pdAnswerVdm() for the measurement and the reply.
        if (n != 0u && type == kPdMsgTypeVendorDef) {
            pdAnswerVdm(frameNo, at, f, hdr, s);
            // 14: a VDM went down its own path. Printed at the call site rather than inside
            // pdAnswerVdm(), whose own early return covers the VDMs this sink does not answer - neither
            // outcome may become a hole in the trace.
            kprintf("DbyBattery: pd exit=%d at=%us\n", 14, at);
            return;
        }
        if (n == 0u || type != kPdMsgTypeSourceCap) {
            // Everything else. For a control message the type is the control type and the row below is
            // exact; for a DATA message it is the data type and the "control" label is inaccurate -
            // kept as-is on purpose, because changing a row's shape mid-investigation costs the next
            // capture its continuity. (The one data type this file answers, Vendor_Defined 15, no
            // longer reaches here - it goes to pdAnswerVdm() above.)
            pdQuiet = false;
            // GoodCRC is deliberately not an event: it is the block acknowledging one of this sink's own
            // frames, it is the most frequent message on the wire, and it is not one of the events this
            // table records - a dozen of them would spend half the table on a fact the Request rows
            // already carry, and the table exists to outlive those rows.
            if (!goodCrc) pdEvent(kPdEvOther, type, hdr);
            pdFrameRow(frameNo, at, f);
            kprintf("DbyBattery: pd control type=%u hdr=0x%04x at=%us\n", type, hdr, at);
            kprintf("DbyBattery: pd exit=%d at=%us\n", 15, at);    // 15: any other control/data frame
            return;
        }
        // The window: decode, choose, send. The one row that prints before the Request leaves is the
        // src-cap row below, and it is deliberately first: it is the only evidence that this branch was
        // ever entered when the dump is truncated, the ring is full, or the boot stops inside the
        // negotiation. It is built from the header alone - no register is touched, so it cannot move the
        // Request - and it is the same three fields pdCapsRows() used to print, in the same order.
        PdCaps c = {};
        ++pdCapsSeen;    // the caps branch was entered; the `pd s` row reports it later
        kprintf("DbyBattery: pd src-cap n=%u hdr=0x%04x id=%u\n", (hdr >> kPdHdrCntShift) & kPdHdrCntMask,
              hdr, (hdr >> kPdHdrIdShift) & kPdHdrIdMask);
        pdAnswerCaps(f, hdr, &c, s);
        pdQuiet = false;
        pdCapsRows(frameNo, at, f, hdr, c, s);
        if (c.idx == 0u) {
            kprintf("DbyBattery: pd exit=%d at=%us\n", 16, at);    // 16: caps, but no usable PDO
            return;
        }
        if (c.src != 0) {
            kprintf("DbyBattery: pd exit=%d at=%us\n", 17, at);    // 17: caps, but the Request failed
            return;
        }
        kprintf("DbyBattery: pd exit=%d at=%us\n", 18, at);        // 18: caps, Request sent
        pdHandshake(at, c.msgid, c.v, c.op, c.pdoMa, s);
    }

    // Accept first, PS_RDY second, each with its own 500 ms; a Reject, Wait or Not_Supported ends this
    // attempt and sends nothing, because the answer to a refused Request is to wait for the source's next
    // capabilities. The handshake is NOT a privileged state: a Source_Capabilities that arrives while the
    // wait is running goes through pdAnswerCaps() exactly like every other frame, and a Request that goes
    // out from it restarts the Accept clock - that is what "the same path" means here.
    //
    // `reqId` is bookkeeping only. Responses are NOT validated against it: PD numbers each port's own
    // transmissions, so a source's Accept or PS_RDY carries the next number of the SOURCE's counter and
    // has nothing to do with the id of the Request it answers (see pdDuplicateRx()). The only id rule
    // applied to what arrives is the duplicate-frame one, and it is applied to every frame above.
    void pdHandshake(unsigned at, unsigned reqId, unsigned mv, unsigned op, unsigned pdoMa, Sample &s) {
        // curId is the id of the Request now outstanding, kept so a re-negotiation inside this loop can
        // be reported and so the accounting is visible in the rows; it never gates anything. curPdo is
        // the chosen PDO's own maximum, carried because the charger-side arm (pdChargerArm()) picks its
        // 9 V rung from what the source promised rather than from what this sink asked for.
        unsigned curId = reqId, curMv = mv, curOp = op, curPdo = pdoMa;
        unsigned stage = 1, waited = 0, elapsedMs = 0, total = 0;
        const unsigned totalCap = 4u * kPdHandshakePolls;   // ~2 s, so no frame stream can hold us
        while (waited < kPdHandshakePolls && total < totalCap) {
            ++total;
            uint8_t a = 0;
            const Why w = readByte(kPpidPdphy, kAdPdRxAcknowledge, &a, s);
            if (w != kWhyOk) {
                kprintf("DbyBattery: pd handshake read 0x4b why=%d stage=%u\n", static_cast<int>(w),
                      stage);
                return;
            }
            const unsigned sec = at + elapsedMs / 1000u;
            if ((a & (1u << kPdRxBufferTokenBit)) != 0) {
                PdFrame g;
                pdQuiet = true;
                pdTakeFrameFast(&g, s);
                if (g.rc != 0) {
                    pdQuiet = false;
                    kprintf("DbyBattery: pd handshake take rc=%d rel=%d stage=%u\n", g.rc, g.rel, stage);
                    return;
                }
                if ((g.status & kPdRxFrameTypeMask) != 0u) {
                    pdQuiet = false;
                    pdFrameRow(0, sec, g);
                    kprintf("DbyBattery: pd reset frame-type=%u at=%us stage=%u\n",
                          g.status & kPdRxFrameTypeMask, sec, stage);
                    pdHardResetRecover(g.status & kPdRxFrameTypeMask, s);
                    return;
                }
                if (g.bytes < 2u) {
                    pdQuiet = false;
                    kprintf("DbyBattery: pd short frame at=%us bytes=%u\n", sec, g.bytes);
                    ++waited;
                    elapsedMs += kPdHandshakeMs;
                    continue;
                }
                const unsigned ghdr =
                    static_cast<unsigned>(g.raw[0]) | (static_cast<unsigned>(g.raw[1]) << 8);
                const unsigned gtype = ghdr & kPdHdrTypeMask;
                const unsigned gcnt = (ghdr >> kPdHdrCntShift) & kPdHdrCntMask;
                const unsigned gid = (ghdr >> kPdHdrIdShift) & kPdHdrIdMask;
                // The same id rule the tail applies, and the only one: a repeat of the last id received
                // on SOP is a retransmission. GoodCRC is exempt and is identified by both fields (a
                // control message carries no data objects; type 1 is GoodCRC as a control and
                // Source_Capabilities as data). It gates nothing else - see pdDuplicateRx() for why an
                // id is not, and must not be, compared with the id of this sink's Request.
                const bool gGoodCrc = gcnt == 0u && gtype == kPdMsgTypeGoodCrc;
                if (!gGoodCrc && pdDuplicateRx(gid, gtype, sec, s)) {
                    pdQuiet = false;
                    ++waited;
                    elapsedMs += kPdHandshakeMs;
                    continue;
                }
                if (gcnt != 0u) {
                    if (gtype != kPdMsgTypeSourceCap) {
                        // A data message this sink has no business answering: only Source_Capabilities
                        // may reach the negotiation, exactly as in pdHandleFrame(). Building an RDO out
                        // of any other object would ask for a supply that is not on the table, which is
                        // a Reject at best and a hard reset at worst - from inside the handshake that is
                        // already trying to finish a contract.
                        pdQuiet = false;
                        pdFrameRow(0, sec, g);
                        kprintf("DbyBattery: pd data type=%u at=%us stage=%u ignored\n", gtype, sec,
                              stage);
                        ++waited;
                        elapsedMs += kPdHandshakeMs;
                        continue;
                    }
                    // A Source_Capabilities while the wait is running - a re-negotiation, or the answer
                    // to an earlier ask. Same path as any other caps: decode, choose, send, report. A
                    // Request that goes out restarts the Accept clock; one that does not costs a poll.
                    PdCaps c = {};
                    // Same row, same place as the tail's caps branch: before the answer, so a
                    // re-negotiation is provable even when nothing after it prints.
                    kprintf("DbyBattery: pd src-cap n=%u hdr=0x%04x id=%u\n",
                          (ghdr >> kPdHdrCntShift) & kPdHdrCntMask, ghdr,
                          (ghdr >> kPdHdrIdShift) & kPdHdrIdMask);
                    pdAnswerCaps(g, ghdr, &c, s);
                    pdQuiet = false;
                    pdCapsRows(0, sec, g, ghdr, c, s);
                    if (c.idx != 0u && c.src == 0) {
                        stage = 1;
                        waited = 0;
                        // Accounting only: the row says which Request the Accept clock was restarted
                        // for and which one it replaced. Nothing downstream compares this id with
                        // anything the source sends.
                        kprintf("DbyBattery: pd re-request at=%us id=%u was=%u\n", sec, c.msgid, curId);
                        curId = c.msgid;
                        curMv = c.v;
                        curOp = c.op;
                        curPdo = c.pdoMa;
                    } else {
                        ++waited;
                        elapsedMs += kPdHandshakeMs;
                    }
                    continue;
                }
                pdQuiet = false;
                if (gtype == kPdMsgTypeAccept) {
                    kprintf("DbyBattery: pd accept at=%us\n", sec);
                    stage = 2;
                    waited = 0;
                    continue;
                }
                if (gtype == kPdMsgTypePsRdy) {
                    // WHICH REQUEST THIS PS_RDY ANSWERS IS DECIDED HERE, not by cur*. cur* follows the
                    // newest Source_Capabilities this window has seen, and a re-announcement that put a
                    // second Request on the wire would leave it describing a voltage the source has not
                    // accepted yet - r20 could arm a 9 V row off the second caps while the PS_RDY that
                    // arrived confirmed the first. The locked triple is what that Request carried; the
                    // fallback covers only the one path where no Request was ever stored (a PS_RDY sent
                    // unprompted), and then cur* is the best evidence there is.
                    const unsigned armedMv = chgReqValid ? chgReqMv : curMv;
                    const unsigned armedOp = chgReqValid ? chgReqOp : curOp;
                    const unsigned armedPdo = chgReqValid ? chgReqPdo : curPdo;
                    chgReqValid = false;      // one PS_RDY consumes the lock; a second one has no Request
                    kprintf("DbyBattery: pd ps-rdy at=%us contract=%umV/%umA\n", sec, armedMv, armedOp);
                    pdAwaitCaps = false;
                    pdEvent(kPdEvPsRdy, armedMv, armedOp);
                    // The ONE place the charger side is entered, and the reason it is here rather than
                    // at the Request: a PS_RDY is the only frame in the protocol that says the source
                    // has adopted the Request, so before it the sink has a proposal and not a contract.
                    //
                    // A CONTRACT IS CLAIMED ONLY WHEN THE CHARGER IS ARMED FOR IT. "pdContract is true
                    // and the charger is not armed behind it" is the one state this file may not hold:
                    // the source has raised VBUS to the negotiated voltage while 0x1344 may be 0x00 and
                    // 0x1370 may still carry the rung of a contract that ended. r21 reached it - a
                    // rollback that failed at step 2 left chgArmed set, pdChargerArm() answered that
                    // flag with no store at all, and pdContract had already been set above the call.
                    // Two halves, both answered here:
                    //   A  a rollback that is still pending is RETRIED before anything is claimed.
                    //      Arming on top of a half-torn-down charger is how two contracts come to be
                    //      described by one set of registers, and the retry is the only place that
                    //      still has the evidence (chgRollbackPending) and the moment to act on it.
                    //   B  if it does not land, or the sequence that follows aborts, THIS contract is
                    //      given up: pdContract stays false, nothing is claimed, and the teardown the
                    //      file could not finish stays owned by the 2 s tier and by the unplug gate.
                    // A is taken first because a retry that succeeds is a clean arm; B is the terminal
                    // answer when it does not, and between them the invariant holds unconditionally.
                    bool armed = true;
                    if (chgRollbackPending) {
                        armed = pdChargerRollback(s);
                        if (!armed)
                            kprintf("DbyBattery: pd ps-rdy: rollback still incomplete, "
                                    "contract not claimed\n");
                    }
                    if (armed) armed = pdChargerArm(armedMv, armedOp, armedPdo, s);
                    pdContract = armed;
                    if (!armed) {
                        kprintf("DbyBattery: pd contract given up mv=%u op=%umA\n", armedMv, armedOp);
                        // a = 12: the contract was refused, b = 0. The row exists so a contract the
                        // source believes in and this file does not is visible in the report rather
                        // than inferred from a missing "chg armed".
                        pdEvent(kPdEvChgAbort, 12u, 0u);
                    }
                    return;
                }
                if (gtype == kPdMsgTypeReject || gtype == kPdMsgTypeWait ||
                    gtype == kPdMsgTypeNotSupported) {
                    kprintf("DbyBattery: pd reject type=%u at=%us\n", gtype, sec);
                    // The Request this lock describes was refused, so no PS_RDY will ever answer it.
                    // Releasing it here is what keeps the next PS_RDY (which belongs to a later
                    // Request) from arming the charger off a contract the source already said no to.
                    chgReqValid = false;
                    return;
                }
                kprintf("DbyBattery: pd control type=%u at=%us stage=%u\n", gtype, sec, stage);
                ++waited;
                elapsedMs += kPdHandshakeMs;
                continue;
            }
            ++waited;
            elapsedMs += kPdHandshakeMs;
            if (waited < kPdHandshakePolls) IOSleep(kPdHandshakeMs);
        }
        kprintf("DbyBattery: pd handshake timeout stage=%u\n", stage);
    }

    // ---- the charger side, entered once the contract exists -------------------------------------------
    //
    // Owner authorisation 2026-12-01 (AUTHORIZATION.md): six SMB5 addresses, one mandatory order, and an
    // abort-and-roll-back rule. pdChargerArm() is the only place that order is carried out and it is
    // reached from exactly one place in the file - the PS_RDY branch of pdHandshake() - because PS_RDY
    // is the only frame that says the source adopted this sink's Request.
    //
    // The order is not cosmetic. 0x1344 is the permission the charger acts on, so raising it before the
    // current limit has been set and the override selected lets the source pull against whatever limit
    // was last in force; the failure the authorisation records for that order is a USBIN over-voltage
    // with the cell discharging at -1.09 A. So:
    //   1  0x1370 = the rung this contract is allowed (one full byte, 50 mA/step)
    //   2  0x1366 bit0 = 1   - select the software limit
    //   3  0x1342 bit0 = 1   - and say that it applies
    //   4  0x1344 = 0x02     - only now allow 9 V, and only for a contract at or above 8.5 V
    // A step that fails ends the sequence: the remaining steps are NOT attempted, because a half-written
    // sequence leaves a charger in a state no register table describes. Each step's verdict is printed
    // and appended to the event table, so a report raised long after the console ring discarded these
    // rows can still say what happened here.
    //
    // STEP 4 IS FOR 9 V CONTRACTS ONLY, which is the r21 correction to r20's unconditional write. 0x1344
    // = 0x02 is the permission that lets the charger pull VBUS up to 9 V; a 5 V contract has no business
    // holding it, and r20 raised it for every contract - so a source that offered only 5 V rows was left
    // with a boost path open while 0x1370 carried the 5 V tier's limit. That is the review's F2, and it
    // is the same shape of defect as the 9 V over-current below: two registers describing one contract
    // and disagreeing about it. A contract under kChgEnterMv therefore runs steps 1..3 and stops - those
    // three ARE the whole authorisation for 5 V - and step 4 still leaves a row in the event table with
    // b = 0, so "not applicable to this contract" is recorded rather than left as a hole. Nothing has to
    // be undone on the way out: 0x1344 held 0x00 before this function was ever entered, and 0x00 is the
    // first write pdChargerRollback() makes.
    bool pdChargerArm(unsigned mv, unsigned opMa, unsigned pdoMa, Sample &s) {
        // WHAT THIS ANSWERS: true when the ordered sequence for THIS contract completed, i.e. when the
        // charger may be called armed for the contract the caller is about to claim. The caller is the
        // PS_RDY branch, and it now takes pdContract from this verdict instead of setting the flag
        // before calling in - so "a contract exists but no arm was ever attempted" is not reachable.
        //
        // THE GATE IS "ARMED FOR THIS CONTRACT", NOT "A CHARGER IS ARMED". r21 returned here whenever
        // chgArmed was set, and chgArmed can outlive the contract that set it: a rollback that fails at
        // step 2 or 3 leaves it set (correctly - the permission may still be standing), and the next
        // PS_RDY was then answered with no store at all, silently. Two contracts disagreed in the
        // registers and the event table had no row for it. So the early answer now needs all four of:
        // still armed, nothing pending that could have half-torn it down, and the SAME contract (the
        // voltage decides 0x1344, the PDO's own current decides the 0x1370 rung, so the pair is what
        // "same contract" means for the two registers this file owns). A re-negotiated contract falls
        // through and the sequence runs again over the top, which is what makes 0x1370 belong to the
        // contract rather than to the first one of the boot.
        if (chgArmed && !chgRollbackPending && mv == chgArmMv && pdoMa == chgArmPdo) return true;
        const uint8_t icl = chgIclFor(mv, pdoMa);
        unsigned step = 1;
        int rc = writeByte(kPpidUsb, kAdUsbinIclCfg, icl, s);   // one full byte: applyHcArm()'s spelling
        kprintf("DbyBattery: chg arm step=%u reg=0x1370 val=0x%02x rc=%d\n", step,
                static_cast<unsigned>(icl), rc);
        pdEvent(kPdEvChgStep, step, rc == 0 ? 0u : static_cast<unsigned>(rc));
        if (rc == 0) {
            step = 2;
            // BIT0 AND BIT1, NOT BIT0 ALONE. applySdpArm() writes BIT1 (USB51 mode) for an SDP, and
            // this file never cleared it afterwards, so a boot that met an SDP before the PD source left
            // BIT1 standing; a BIT0-only mask then produced 0x03 and the PD contract ran in a mode neither
            // the authorisation nor smb5-lib.c names. Both PD exits now name both bits, so the PD path has
            // exactly one spelling: 0x01 = USBIN_MODE_CHG, HW_AUTO. The double mask also makes the arm
            // independent of whatever the SDP tier left behind, which is the only reason this is a mask
            // rather than the whole byte.
            rc = maskedWrite(kPpidUsb, kAdUsbinIclOptions,
                             (1u << kIclOptionsModeChgBit) | (1u << kIclOptionsUsb51Bit),
                             1u << kIclOptionsModeChgBit, s);
            kprintf("DbyBattery: chg arm step=%u reg=0x1366 mode=0x01 rc=%d\n", step, rc);
            pdEvent(kPdEvChgStep, step, rc == 0 ? 0u : static_cast<unsigned>(rc));
        }
        if (rc == 0) {
            step = 3;
            rc = maskedWrite(kPpidUsb, kAdCmdIclOverride, 1u << kCmdIclOverrideBit,
                             1u << kCmdIclOverrideBit, s);
            kprintf("DbyBattery: chg arm step=%u reg=0x1342 bit0=1 rc=%d\n", step, rc);
            pdEvent(kPdEvChgStep, step, rc == 0 ? 0u : static_cast<unsigned>(rc));
        }
        if (rc == 0) {
            step = 4;
            // writeByte rather than maskedWrite, for the reason pdChargerRollback() gives in full: the
            // authorisation names the whole byte (0x02 allow / 0x00 default), so the read a maskedWrite
            // performs cannot change what is written - it can only make the store not happen when the
            // read fails, which would leave a 9 V ICL armed with the permission missing.
            // BOTH TIERS WRITE THE BYTE SINCE r22. r21 skipped the 5 V tier, on the argument that
            // 0x1344 "held 0x00 before this function was ever entered". That is true for the first
            // contract of a boot and false for every later one: the gate above lets a second contract
            // run the sequence over a charger that is still armed, and 0x1344 can hold 0x02 from the
            // contract before it. A 5 V contract then runs behind the 9 V permission - the r20 F2 state
            // r21 set out to prevent, reached from the other side. 0x00 is one of the three values the
            // authorisation names for this byte, so each contract now writes the permission it is owed
            // instead of inheriting one.
            const uint8_t allow = mv >= kChgEnterMv ? 0x02u : 0x00u;
            rc = writeByte(kPpidUsb, kAdUsbinAllow9v, allow, s);
            kprintf("DbyBattery: chg arm step=%u reg=0x1344 val=0x%02x rc=%d\n", step,
                    static_cast<unsigned>(allow), rc);
            pdEvent(kPdEvChgStep, step, rc == 0 ? 0u : static_cast<unsigned>(rc));
        }
        if (rc != 0) {
            pdEvent(kPdEvChgAbort, step, static_cast<unsigned>(rc));
            kprintf("DbyBattery: pd chg abort step=%d rc=%d\n", static_cast<int>(step), rc);
            pdChargerRollback(s);
            return false;
        }
        chgArmed = true;
        chgEverArmed = true;
        // What "armed" is armed FOR. Read only by the gate at the top of this function.
        chgArmMv = mv;
        chgArmPdo = pdoMa;
        // An arm that completed ends the episode: whatever budget a failed teardown of the previous
        // contract had spent is not this contract's to inherit. See chgRollGiveUp.
        chgRollGiveUp = false;
        // An arm that completed is itself the answer a pending rollback was waiting for: the sequence
        // just rewrote all four bytes in the authorisation's order, so there is nothing left to retry
        // and no stale permission to take down.
        chgRollbackPending = false;
        chgRollbackTries = 0;
        // A new contract supersedes a pending restore: this arm has just written 0x1370 itself, so the
        // deferred 0x1E of an earlier rollback must not land on top of it on the next report.
        chgRestoreIcl = false;
        // One owner for 0x1370 from here on. The input-current controller of the dby-battery=2 tier
        // writes the same register on its own ladder and would rewrite this rung at its next re-vote
        // (the starve verdict steps the limit down after 30 s of low IBAT). Two controllers must not
        // own one limit: the contract decided it, so the ladder stops - and says so rather than going
        // quiet. This is the file's existing "off for the rest of the boot" state, not a new mechanism.
        if (iclWrite && !iclLocked) {
            iclLocked = true;
            kprintf("DbyBattery: icl stopped: the pd contract owns the input limit now "
                    "(step=%u want=%dmA)\n", iclStep, kIclLadder[iclStep].ua / 1000);
        }
        kprintf("DbyBattery: chg armed icl=0x%02x mv=%u op=%umA pdo=%umA\n",
                static_cast<unsigned>(icl), mv, opMa, pdoMa);
        return true;
    }

    // Which rung a contract gets, and there is ONE rule for both tiers since r26 - the PDO's own
    // current, truncated DOWN to the register's 50 mA step, clamped into the span the authorisation
    // permits at that voltage. The voltage decides the span and nothing else:
    //   - 5 V (< kChgEnterMv): [kIcl5vMin, kIcl5v2a] = [0x0A, 0x28] = 500..2000 mA.
    //   - 9 V (>= kChgEnterMv): [kIcl5vMin, kIcl9v30a] = [0x0A, 0x3C] = 500..3000 mA, with the tier
    //     rule below that a rung above 2500 mA needs the PDO to promise 3 A.
    //   - either tier: pdoMa == 0 means no current could be derived at all (a malformed object, or the
    //     fallback where no Request was ever stored) and each tier returns its own safe default -
    //     kIcl5v2a for both, which is the 5 V ceiling this file already trusts and deliberately BELOW
    //     the 9 V tier, so an unknown offer is never over-driven.
    //
    // WHY ONE RULE. An input current limit is a promise about what this sink will pull, so it may never
    // exceed what the source said it can supply - at ANY voltage. This file has now been corrected
    // twice in the same direction, and the two halves are worth keeping side by side because each one
    // looked reasonable where it was written:
    //   - r21 (5 V, review F1): every 5 V contract returned kIcl5v2a (2000 mA) whatever the source
    //     offered, because 0x28 was used as an unconditional FLOOR. A 5 V / 0.5 A source was told
    //     "500 mA" in the Request and then limited at 2000: four times its own contract.
    //   - r26 (9 V): the 9 V tier kept a floor of 0x28 for a different reason - "a malformed PDO must
    //     not starve the path" - with the same effect on a real source: a 9 V / 1.5 A PDO was asked for
    //     1500 mA and then limited at 2000. The defence was never needed at 0x28, because rounding a
    //     nonsense PDO to 0 is the one case the pdoMa == 0 guard above already covers, and 0x0A is the
    //     register's own smallest legal rung.
    // The over-draw the first correction was measured on is r14's: 0x32 (2500 mA) written to an Apple
    // 20 W source whose 9 V PDO promises 2220 mA, and the cell discharged at about -3.4 A - four times
    // the -770 mA of a round with no contract at all. A limit above the offer does not protect the
    // path, it provokes the source.
    //
    // The guards, and why each exists rather than being folded into the comparison:
    //   - rounded DOWN (integer division), so 2220 mA becomes 44 steps = 0x2C = 2200 mA and never 0x2D
    //     = 2250 mA, which would still be above the offer by 30 mA;
    //   - floored at kIcl5vMin (0x0A) on BOTH tiers, which is the register's own minimum and below
    //     anything a compliant source advertises - so it can only ever lift a number the byte cannot
    //     express, and it can never lift one past the offer on any real source;
    //   - 0x3C stays reachable: a 9 V / 3 A source gives 60 steps = 0x3C and the tier is 0x3C too.
    //
    // APPLE 20 W's 9 V PDO IS 2.22 A, so what this function returns for it is 0x2C (2200 mA): the
    // measured contract (icl_cfg=0x2c, chg arm step=1 val=0x2c) is this function's output, unchanged by
    // r26. What DID change is the 9 V PDO between 0x0A and 0x28, which now follows its own offer.
    uint8_t chgIclFor(unsigned mv, unsigned pdoMa) const {
        if (mv < kChgEnterMv) {
            // 5 V tier: the source's own offer, truncated down to 50 mA steps (500 -> 10 = 0x0A,
            // 1500 -> 30 = 0x1E) and clamped to the authorisation's 5 V span. 0x28 caps a source that
            // offers more than 2 A; 0x0A lifts a source that offers less than 500 mA to the smallest
            // rung the register is allowed to hold. The order matters: the ceiling is applied first so
            // a 3 A object cannot overflow the byte, and the floor second so it can never lower a legal
            // rung.
            if (pdoMa == 0u) return kIcl5v2a;                 // no usable offer: the safe default
            const unsigned steps5 = pdoMa / 50u;
            uint8_t byPdo5 = static_cast<uint8_t>(steps5 > kIcl5v2a ? kIcl5v2a : steps5);
            if (byPdo5 < kIcl5vMin) byPdo5 = kIcl5vMin;
            return byPdo5;
        }
        // 9 V tier: the SAME rule as 5 V - the source's own offer, truncated down to 50 mA steps
        // (2220 -> 44 = 0x2C, 1500 -> 30 = 0x1E, 3000 -> 60 = 0x3C) and clamped into the span the
        // authorisation permits at this voltage. The floor is kIcl5vMin, the register's own minimum,
        // and NOT kIcl5v2a: a floor at 2 A is exactly what made a 1.5 A contract run at 2 A, and the
        // malformed-PDO case it was defending is already covered by the pdoMa == 0 return above.
        if (pdoMa == 0u) return kIcl5v2a;                    // no usable offer: the safe default
        const unsigned steps = pdoMa / 50u;                  // 2220 -> 44 (=2200 mA)
        uint8_t byPdo = static_cast<uint8_t>(steps > kIcl9v30a ? kIcl9v30a : steps);   // clamp to 0x3C
        if (byPdo < kIcl5vMin) byPdo = kIcl5vMin;            // the register's floor, not the contract's
        // The tier rule, unchanged: a rung above 2500 mA is only reachable by a PDO that promises 3 A.
        // It can only lower what the two lines above produced, never raise it.
        const uint8_t tier = (pdoMa >= kChgPdo3aMa) ? kIcl9v30a : kIcl9v25a;
        return (byPdo < tier) ? byPdo : tier;
    }

    // The reverse order, and its last step deferred rather than done. The authorisation puts 0x1370
    // back only after the cable is known to be out, and nothing here can know that: the port's presence
    // bit is read by the report, 60 s apart, long after this returns (the pet has a 30 s gate of its own
    // but reads no INT_RT_STS). So the three permission bytes go back here, chgRestoreIcl remembers the
    // fourth, and pdReport() writes it on the first cycle that sees USBIN PLUGIN clear. A rollback that
    // guessed would write 0x1370 while a source is still attached - the state the order exists to avoid.
    //
    // THREE THINGS r20 GOT WRONG HERE, and together they made the worst state reachable:
    //   1. chgArmed was cleared FIRST. Any of the three stores below can fail - a refusal from the
    //      arbiter, a byte that stops answering - and a failed 0x1344 store then left the 9 V permission
    //      standing (0x02) with chgArmed already false. Every other rollback path in this file is gated
    //      on that flag, so nothing would ever take the permission down again: "the permission is there,
    //      the override is not" is exactly what the authorisation's order exists to make impossible.
    //      The flag is now cleared only AFTER all three stores landed.
    //   2. maskedWrite reads before it writes and skips the write when that read fails. 0x1344 is the
    //      one register the authorisation names a whole-byte value for in both directions (0x00/0x02),
    //      so a read cannot change what is written and writeByte stays the honest spelling there - the
    //      arm's own 0x1344 store uses it too. 0x1366 does NOT belong in that list: it is a bit field
    //      whose bit1 (USB51) has nothing to do with releasing the override, so step 3 is a maskedWrite
    //      of bit0, like the arm's. See applyHwAuto() for the lineage that reversed the record.
    //   3. Nothing retried. The incomplete rollback is now a STATE: a failure sets chgRollbackPending,
    //      leaves chgArmed exactly as it was, and the 2 s tier of sample() retries up to
    //      kChgRollRetryMax times. The event paths - unplug and Hard Reset - keep working because their
    //      gates accept the pending flag as well as the armed one.
    //
    // ALL THREE STEPS RUN even when one fails, which is the opposite of the arm's rule and for the
    // opposite reason: a half-written ARM leaves a state no register table describes, while a
    // half-written ROLLBACK moves toward safe at every step, and stopping at the first refusal would
    // leave the remaining permissions standing for the whole retry interval.
    //
    // Answers true when all three landed, i.e. when the caller may believe chgArmed is false and 0x1370
    // owes its restore; false when the permission may still be standing.
    bool pdChargerRollback(Sample &s) {
        unsigned bad = 0;
        unsigned step = 1;
        int rc = writeByte(kPpidUsb, kAdUsbinAllow9v, 0x00u, s);
        // Whether the PERMISSION came down is the one fact the failure path needs below: it is the
        // register chgArmed speaks for.
        const bool allowCleared = rc == 0;
        kprintf("DbyBattery: chg roll step=%u reg=0x1344 val=0x00 rc=%d\n", step, rc);
        pdEvent(kPdEvChgRoll, step, rc == 0 ? 0u : static_cast<unsigned>(rc));
        if (rc != 0) ++bad;
        step = 2;
        // 0x00 is one of the two whole-byte values the authorisation names for 0x1342 (0x00/0x01), so
        // the bit-masked read r20 did here bought nothing but a second way for the store not to happen.
        rc = writeByte(kPpidUsb, kAdCmdIclOverride, 0x00u, s);
        kprintf("DbyBattery: chg roll step=%u reg=0x1342 val=0x00 rc=%d\n", step, rc);
        pdEvent(kPdEvChgRoll, step, rc == 0 ? 0u : static_cast<unsigned>(rc));
        if (rc != 0) ++bad;
        step = 3;
        // NOT writeByte(0x02) ANY MORE - the third of the three stores r22 unified. 0x02 is bit1 =
        // USB51 (5 V/1 A) mode select, not "automatic", so the whole-byte store r21 wrote here did not
        // release anything: it selected a mode, and written after the arm's bit0 = 1 it produced 0x03.
        // bit0 = 1 behind a BIT(0) mask is what HW_AUTO does (smb5-reg.h:301-304, smb5-lib.c:196-205)
        // and is the same store pdChargerArm() step 2 makes, so the two exits cannot disagree about
        // this byte. Full lineage in applyHwAuto().
        // Same two-bit mask as the arm's step 2, and for the reason given there: a BIT0-only store leaves
        // an SDP's BIT1 in place and the teardown would hand the next owner 0x03 instead of 0x01.
        rc = maskedWrite(kPpidUsb, kAdUsbinIclOptions,
                         (1u << kIclOptionsModeChgBit) | (1u << kIclOptionsUsb51Bit),
                         1u << kIclOptionsModeChgBit, s);
        kprintf("DbyBattery: chg roll step=%u reg=0x1366 mode=0x01 rc=%d\n", step, rc);
        pdEvent(kPdEvChgRoll, step, rc == 0 ? 0u : static_cast<unsigned>(rc));
        if (rc != 0) ++bad;
        if (bad != 0) {
            chgRollbackPending = true;
            // chgArmed SPEAKS FOR 0x1344, SO IT FOLLOWS 0x1344. r21 kept the flag set through every
            // failed rollback, on the reasoning that the permission might still be standing - true when
            // step 1 failed, false when it landed. Left set after a landed step 1, the flag told
            // pdChargerArm() "a charger is armed" about a charger whose permission this function had
            // just taken down, and that is the half of the r21 defect that made a later PS_RDY silent.
            // The permission is now the flag's own evidence: landed step 1 -> nothing is armed; failed
            // step 1 -> the flag keeps exactly what it said before.
            if (allowCleared) chgArmed = false;
            kprintf("DbyBattery: chg roll incomplete failed=%u armed=%d allow_cleared=%d\n", bad,
                    chgArmed ? 1 : 0, allowCleared ? 1 : 0);
            return false;
        }
        // Only now is the contract really over, and only now does 0x1370 owe its restore.
        chgArmed = false;
        chgRestoreIcl = true;
        chgRollbackPending = false;
        chgRollbackTries = 0;
        chgRollGiveUp = false;
        kprintf("DbyBattery: chg rolled back; 0x1370=0x%02x waits for the cable to leave\n",
                static_cast<unsigned>(kIclRestore));
        return true;
    }

    // ══ THE RUNTIME TIER ═════════════════════════════════════════════════════════════════════════════
    // The receive path, on the sample timer instead of on the boot thread. Every function it calls
    // already existed; what is new is the SCHEDULING, and the two rules that come with it.
    //
    // RULE 1 - one tick does one thing. Exactly one of {consume one frame, open the receiver, send one
    // Get_Source_Cap, advance one deadline} happens per call, and nothing in here loops over frames,
    // over states, or over anything that is not the single frame being taken. The bound is the
    // arithmetic in kPdRtReadMax's note: at most kPdRtPsRdyReadMax reads and kPdRtWriteMax writes per
    // tick - 36 and 11, the PS-RDY and caps ticks respectively.
    //
    // RULE 2 - nothing here sleeps. The callbacks run on the default IOWorkLoop, which every other
    // driver in this kernel shares. The two settles the boot path spends go through pdSettle(), which
    // is the flag that turns them off while pdInTimer stands; since r28 the fast window's transmit does
    // not even reach that skip - it spends the settle as one tick (pdStageSend()).
    //
    // THE DEADLINE. r27 stated it as a limit and r28 fixes it with the fix r27 itself named: while
    // pdRtState is Open, Caps or Req a kPdRtFastMs (5 ms) timer polls the token, so a
    // Source_Capabilities latched just after a tick is seen within 5 ms and answered within two ticks -
    // well inside tSenderResponse (24-30 ms). The 2 s timer remains the tier's clock for everything
    // else: the plug edges, the receiver open, the ask cadence, the Request deadline and the contract
    // checks. What the window does NOT do is remove the 2 s tick as the backstop: if the fuse fires
    // (kPdRtFastMaxTicks or kPdRtFastMaxSec) or the timer could not be allocated, negotiation falls back
    // to exactly r27's behaviour, and the rows say so (`pd rt fast capped`, the startService row).
    //
    // WHAT REMAINS OPEN. This is still a software poll, not an interrupt: 200 Hz for at most ten
    // seconds per window, one read per empty tick and one frame per busy one, each tick a thread_call
    // wakeup that takes the loop's gate (the loop is this driver's own - IOWorkLoop.cpp:190-211 - but
    // the wakeups are real). A PD interrupt is not wired on this board and is the only thing that would
    // make the poll go away; the window is bounded by both fuses so its cost is a known ten seconds
    // rather than a property of the whole boot.
    // The 8 s boot tail still polls at 10 ms on the caller's thread, unchanged.
    // What the tier DOES fix, unconditionally, is the state that used to be dead code after
    // startService() returned: chgReqValid outliving its cable, a Hard Reset after the boot window
    // never being repaired, pdContract never being cleared, and a replug producing no PD traffic at all.
    //
    // WHAT EACH EDGE DOES, and where each state's exit leads:
    //   detach   sample()'s falling edge has ALREADY rolled the charger back (0x1344, 0x1342, 0x1366,
    //            with 0x1370 deferred to pdReport()'s cable-out test) and cleared pdContract and
    //            chgReqValid. The tier's own job is the receiver's half: go Idle, refund the episode's
    //            budgets, and do nothing else. A port with no cable has nothing to say.
    //   attach   RE-OPEN the receiver the way the boot opened it (pdRuntimeOpen: the three reads
    //            first - r32 added the 0x40 one - then the boot's four stores in the boot's order:
    //            0x40 shaped, 0x46 cleared-then-set, 0x4c stored, 0x4b released) and start waiting for
    //            caps. Until r33 this branch argued itself into read-first-and-store-only-a-
    //            disagreement on the grounds that a replug does not re-open a block that never closed.
    //            The r33 blob is the counter-evidence: a block that never closed is exactly one whose
    //            receiver was never restarted, and wrote=0 was that fact being read as health.
    //   caps     answered in the SAME tick through pdAnswerCaps() - the one function that owns the
    //            Request, the lock and the event rows - and the tier moves to Req.
    //   PS_RDY   consumed by the same logic the boot handshake ran: consume the lock, retry a pending
    //            rollback, arm, and take pdContract from the arm's own verdict.
    //   reset    pdHardResetRecover(), then back to Caps - the negotiation it belonged to is over.
    //   reject   release the lock and go back to waiting. A Request is never retried with a second PDO:
    //            the spec's answer to a refusal is to wait for new capabilities.

    // ── THE RESTART A REPLUG OWES (r34) ─────────────────────────────────────────────────────────────
    // The boot sequence, in the boot's own order, on the one path that used to skip it.
    //
    // WHAT BOOT DOES BEFORE IT WAITS FOR A FRAME, and this is the whole comparison:
    //   0x46 EN_CONTROL     bit0 = 0, read back, bit0 = 1, read back        (:2274-2311)
    //   0x4C FRAME_FILTER   store 0x21, read back                           (:2323-2339)
    //   0x4B RX_ACKNOWLEDGE store 0x00                                      (:2343)
    // and then stage A of pdphyGetSourceCap() shapes the fourth and reads the first back:
    //   0x40 MSG_CONFIG     read-modify-write bits 3:0 to 0b0001            (:2517)
    //   0x46 EN_CONTROL     read-modify-write bit0 to 1  (a no-op by then, :2520)
    //   0x4C FRAME_FILTER   read-modify-write to 0x21    (a no-op by then, :2525)
    //
    // WHAT THIS PATH DID UNTIL r33: read 0x4c and 0x46, store only a byte that DISAGREED, and read
    // 0x40 without ever writing it. A cable leaving does not reset this block - the replug rows show
    // 0x4c still 0x21 and 0x46 still enabled - so NOTHING disagreed and the open stored nothing at
    // all (`wrote=0`). The one thing the boot open gives the receiver that a replug needs and this
    // path never repeated is the 0 -> 1 transition on 0x46 bit0: at boot the block comes up with
    // 0x46 = 0x00 and the SET is the only change, and no later path ever walks that edge again.
    // That is the asymmetry r34 removes, and it is also why the release below matters: the same
    // argument applies to 0x4b, whose single store at boot hands the receive buffer back to the
    // hardware, and a token left latched by the PREVIOUS cable claims that buffer for the whole of
    // the next episode (pdReleaseRx).
    //
    // WHEN THE FORCE PATH RUNS, and the three "never"s are the idempotence guarantee:
    //   - never on the boot's own first tick. pdRtOpenFresh is false there; that tick follows
    //     pdphyGetSourceCap() on the same boot thread and the handshake it just ran is what this
    //     protects.
    //   - never on a retry. pdRtOpenFresh is consumed here, so one plug episode restarts the
    //     receiver at most once even when the open fails and kPdRtOpenTries re-enters.
    //   - never on a tick whose cable never moved. Only pdRuntime()'s up edge sets the flag.
    // So a second cable, a third, and a cable removed and put back inside the same report all walk
    // the same sequence from the same starting byte, which is what "idempotent" has to mean here:
    // the block ends holding exactly what it held before, plus the edge.
    //
    // WHY IT CANNOT BREAK A NEGOTIATION IN FLIGHT. It runs on the attach tick, and at that instant
    // this cable has never been negotiated by this tier: the falling edge already cleared pdContract
    // and chgReqValid, the transmit path is idle (nothing can be staged - staging needs a state this
    // tick has not reached yet), and 0x46 holds configuration only: it is not a counter and not a
    // status byte, so clear-then-set restores the byte this function read. Every bit outside bit0 is
    // put back exactly as read, in both stores, which is the boot's own shape.
    //
    // THE COST is at kPdRtOpenReadMax/kPdRtOpenWriteMax: 8 reads and 5 writes at the very worst,
    // 6 reads and 2 writes on a healthy replug, and the unchanged 3 reads when the tick is not an
    // edge. Nothing here polls and nothing sleeps: each read-back is one arbiter transaction, and
    // the three kinds of wait the boot path can afford (a self-clearing bit, a settle, a poll) are
    // all absent rather than shortened (pdSettle).
    bool pdRearmReceiver(uint8_t en, Sample &s) {
        const uint8_t on = static_cast<uint8_t>(1u << kPdEnControlEnableBit);
        if ((en & on) != 0u) {
            pdRtOpenRearm |= kPdRwWasOn;
            // The clear. Its address is already on this path's write set (r31 stored the SET byte),
            // and the value is the byte just read with bit0 removed - a read-modify-write by
            // construction, so no bit outside bit0 can move.
            if (writeByte(kPpidPdphy, kAdPdEnControl, static_cast<uint8_t>(en & ~on), s) != 0)
                return false;
            pdRtOpenRearm |= kPdRwCleared;
            uint8_t back = 0;
            if (readByte(kPpidPdphy, kAdPdEnControl, &back, s) == kWhyOk) {
                // Boot stops here (:2288) and so does this: a block that will not clear its enable
                // bit is not one that is going to latch a frame, and the caller's retry is a better
                // answer than a silent half-open. The row and rf= both keep the evidence.
                if ((back & on) != 0u) return false;
                en = back;              // set from what the block holds, as the boot path does
            }
            // A read-back that FAILED is not a clear that failed: the store above is already
            // acknowledged by the arbiter, so the next store is the same one either way. Boot has
            // nothing to lose and aborts; this path would spend one of kPdRtOpenTries and then turn
            // the tier off for the whole boot, which is worse than a restart that may not have
            // landed.
        }
        if (writeByte(kPpidPdphy, kAdPdEnControl, static_cast<uint8_t>(en | on), s) != 0) return false;
        pdRtOpenRearm |= kPdRwSet;
        uint8_t now = 0;
        if (readByte(kPpidPdphy, kAdPdEnControl, &now, s) == kWhyOk && (now & on) == 0u) return false;
        return true;
    }

    // The open an insert edge owes. Three reads (0x4c, 0x46 and 0x40) first and together, because
    // they are the record of what the open FOUND - `en` in particular must be 0x46 before any store
    // below touches it - then the boot's four stores in the boot's order, each conditional except
    // the restart. No poll, no wait.
    bool pdRuntimeOpen(Sample &s) {
        const bool fresh = pdRtOpenFresh;
        pdRtOpenFresh = false;          // one forced restart per episode, never one per retry
        pdRtOpenRearm = fresh ? kPdRwFresh : 0u;
        uint8_t filter = 0;
        Why w = readByte(kPpidPdphy, kAdPdFrameFilter, &filter, s);
        if (w != kWhyOk) return false;
        uint8_t en = 0;
        w = readByte(kPpidPdphy, kAdPdEnControl, &en, s);
        if (w != kWhyOk) return false;
        // r32 read this byte and never wrote it, and said so; r34 stores it, because the boot path
        // shapes it (pdShape(kAdPdMsgConfig, 0x0f, kPdMsgConfigSinkValue), :2517) and the owner's
        // authorisation of 2026-12-02 names exactly that read-modify-write. The pre-read is what
        // keeps the store conditional: a replug that finds the nibble already 0b0001 pays the one
        // read this path always paid, and pdShape() - which stores only a disagreeing byte and
        // always reads it back - is reached only on the path that is already wrong.
        uint8_t cfg = 0xffu;
        const Why cw = readByte(kPpidPdphy, kAdPdMsgConfig, &cfg, s);
        // 0xff in that field is "no answer here", and it is a safe sentinel rather than a claim: the
        // boot path's shape forces the low nibble of 0x40 to 0x1, so the only byte that reads as
        // 0xff is one this file never shaped - which is the same conclusion as a read that failed,
        // and the two bytes above are what say whether the block was answering at all.
        if (cw != kWhyOk) cfg = 0xffu;
        else if ((cfg & kPdMsgCfgFieldMask) != kPdMsgConfigSinkValue) {
            uint8_t shaped = cfg;
            const int sc = pdShape(kAdPdMsgConfig, kPdMsgCfgFieldMask, kPdMsgConfigSinkValue, &shaped, s);
            cfg = shaped;               // what this open left, whether the shape landed or not
            if (sc == 0) pdRtOpenRearm |= kPdRwCfgWr;
        }
        // 0x46 EN_CONTROL. A fresh episode gets the boot's clear-then-set; every other open keeps
        // the r31 shape, which stores the bit only when it is clear.
        const bool wasEnabled = (en & (1u << kPdEnControlEnableBit)) != 0u;
        if (fresh) {
            if (!pdRearmReceiver(en, s)) return false;
        } else if (!wasEnabled) {
            const int rc = writeByte(kPpidPdphy, kAdPdEnControl,
                                     static_cast<uint8_t>(en | (1u << kPdEnControlEnableBit)), s);
            if (rc != 0) return false;
        }
        // 0x4C FRAME_FILTER, unchanged from r31: only a byte that disagrees is stored.
        const bool filterOk = filter == kPdFrameFilterSinkValue;
        if (!filterOk) {
            const int rc = writeByte(kPpidPdphy, kAdPdFrameFilter, kPdFrameFilterSinkValue, s);
            if (rc != 0) return false;
        }
        // 0x4B RX_ACKNOWLEDGE, the boot's last store (:2343) and the one this path never made.
        // 0x00 is "no claim" (pdReleaseRx), so on a fresh episode this either frees a token the
        // previous cable left latched - which claims the receive buffer, so nothing new can be
        // latched into it and 0x44 is refused while the claim stands - or changes nothing at all.
        // It is read first and written only when a token is really there, so a clean buffer costs
        // one read and no store.
        if (fresh) {
            uint8_t tok = 0;
            const Why tw = readByte(kPpidPdphy, kAdPdRxAcknowledge, &tok, s);
            if (tw == kWhyOk && (tok & (1u << kPdRxBufferTokenBit)) != 0u) {
                if (pdReleaseRx(s) == 0) pdRtOpenRearm |= kPdRwTokRel;
            }
        }
        // r33: the three facts, kept for the export blob. See the member declaration for why the row
        // below is not enough (kprintf stops at 42 s and this defect shows up minutes in). `wrote` is
        // UNCHANGED IN MEANING - "the open found the block misconfigured" - so it stays the fact the
        // r33 blobs already carry, and r34's own action rides in the appended rf= instead: on a
        // replug, wrote=0 with rf bit1 set is the answer to "was the receiver still enabled, and did
        // the tier force the edge itself".
        pdRtMsgCfg = static_cast<unsigned>(cfg);
        pdRtOpenEn = static_cast<unsigned>(en);
        pdRtOpenWrote = (!filterOk || !wasEnabled) ? 1u : 0u;
        // The receiver is up and this is a new cable: the frame ring starts here (kPdRtFhMax's note).
        pdRtFhClear();
        // NOT a new kprintf: this is the row that has always been here, widened by the one byte r34
        // added. It runs inside the fast window already, so it adds no console write to that path.
        kprintf("DbyBattery: pd rt open filter=0x%02x en=0x%02x msgcfg=0x%02x wrote=%d rf=0x%02x\n",
                static_cast<unsigned>(filter), static_cast<unsigned>(en),
                static_cast<unsigned>(cfg), (!filterOk || !wasEnabled) ? 1 : 0, pdRtOpenRearm);
        return true;
    }

    // ── THE FRAME-HISTORY RING (r32): what the tier took, as opposed to how much --------------------
    // What ONE take left behind, decided from the frame and nothing else:
    //   - the header, whenever at least two bytes came back. That INCLUDES a take that failed after the
    //     bytes were already in the buffer (rc 2x: the 0x4b release or a store did not land) - which is
    //     one of the readings this ring exists to separate from "no frame arrived at all".
    //   - kPdRtFhNoHdr otherwise: 0x48/0x4a never answered (status then keeps pdTakeFrameFast()'s own
    //     0xff sentinel), a token too short to carry a header, or RX_STATUS's SOP'/SOP''/cable-reset
    //     bits, which signal a reset in place of a frame and carry no header at all. The 0xff test is
    //     what keeps that sentinel's low three bits from being read as a reset code.
    static unsigned pdRtFhOf(const PdFrame &f) {
        if (f.status != 0xffu && (f.status & kPdRxFrameTypeMask) != 0u) return kPdRtFhNoHdr;
        if (f.bytes < 2u) return kPdRtFhNoHdr;
        return static_cast<unsigned>(f.raw[0]) | (static_cast<unsigned>(f.raw[1]) << 8);
    }

    // GoodCRC is type 1 with NO objects; type 1 WITH objects is Source_Capabilities, the frame this
    // whole tier is waiting for. The same two-field test pdRuntimeFrame() applies, spelled again here so
    // the ring's filter cannot drift away from the dispatch's.
    static bool pdRtFhGoodCrc(unsigned h) {
        return h != kPdRtFhNoHdr && (h & kPdHdrTypeMask) == kPdMsgTypeGoodCrc &&
               ((h >> kPdHdrCntShift) & kPdHdrCntMask) == 0u;
    }

    // One entry per token, taken from the FRAME and not from the dispatch: a frame that never reached
    // the dispatch is exactly the one the ring is for. Pure memory - a few stores, no read, no console -
    // so it costs nothing at a point where a response deadline may be running.
    void pdRtFhNote(unsigned h) {
        pdRtFh[pdRtFhNext] = static_cast<uint16_t>(h);
        pdRtFhNext = (pdRtFhNext + 1u) & (kPdRtFhMax - 1u);
        if (pdRtFhUsed < kPdRtFhMax) ++pdRtFhUsed;
        ++pdRtFhSeq;
        // The one filter on the live row: GoodCRC is the most frequent message on this wire and the least
        // informative entry in the ring, and a row per GoodCRC would spend the episode's six on the frame
        // that proves the least. Everything else queues, a headerless token included.
        if (!pdRtFhGoodCrc(h) && pdRtFhRowed < kPdRtFhRows) {
            pdRtFhPend = true;
            pdRtFhPendHdr = h;
            pdRtFhPendSeq = pdRtFhSeq;
        }
    }

    // A new episode starts with an empty ring. Called from pdRuntimeOpen()'s success path and nowhere
    // else, so the ring's boundary and the tier's episode boundary are one event rather than two.
    void pdRtFhClear() {
        for (unsigned i = 0; i < kPdRtFhMax; ++i) pdRtFh[i] = kPdRtFhNone;
        pdRtFhNext = pdRtFhUsed = pdRtFhSeq = pdRtFhRowed = 0u;
        pdRtFhPend = false;
        pdRtFhPendHdr = pdRtFhPendSeq = 0u;
    }

    // The deferred live row, and why it is deferred instead of printed where the frame is taken. Between
    // a Source_Capabilities' take and the 0x44 store that answers it the two ends are one kPdRtFastMs
    // apart, and kprintf holds the console lock for milliseconds - the same measurement that keeps the
    // caps and Request rows silent while pdRtFastArmed stands. So this runs on the SLOW tick, at most
    // once per tick, and refuses while pdRtTxPending says an answer is still owed; pdRtFhPend survives
    // the refusal, so a frame taken inside a window prints on the tick after that window's answer has
    // landed. A queue of one is enough for the same reason the budget is six: this is the tier's console
    // allowance, not its record - the ring is the record, and the PDR1 blob carries it.
    void pdRtFhRow(unsigned at) {
        if (!pdRtFhPend) return;
        if (pdRtTxPending) return;
        if (pdRtFhRowed >= kPdRtFhRows) { pdRtFhPend = false; return; }
        const unsigned h = pdRtFhPendHdr, seq = pdRtFhPendSeq;
        pdRtFhPend = false;
        ++pdRtFhRowed;
        if (h == kPdRtFhNoHdr) {
            kprintf("DbyBattery: pd rt fh seq=%u hdr=none at=%us\n", seq, at);
            return;
        }
        kprintf("DbyBattery: pd rt fh seq=%u hdr=0x%04x type=%u cnt=%u id=%u at=%us\n", seq, h,
                h & kPdHdrTypeMask, (h >> kPdHdrCntShift) & kPdHdrCntMask,
                (h >> kPdHdrIdShift) & kPdHdrIdMask, at);
    }

    // A structured VDM, answered with the same NAK pdAnswerVdm() builds and without its four rows. The
    // decode is the same six lines because it is the same frame; what is dropped is the row budget,
    // which a 2 s timer does not have (see kPdRtNakMax).
    void pdRuntimeVdm(const PdFrame &f, unsigned hdr, Sample &s) {
        ++pdVdmSeen;
        uint32_t vdo = 0;
        if (f.bytes >= 6u)
            vdo = static_cast<uint32_t>(f.raw[2]) | (static_cast<uint32_t>(f.raw[3]) << 8) |
                  (static_cast<uint32_t>(f.raw[4]) << 16) | (static_cast<uint32_t>(f.raw[5]) << 24);
        const unsigned svid = static_cast<unsigned>((vdo >> 16) & 0xffffu);
        const unsigned structured = (vdo >> kPdVdoStructuredBit) & 1u;
        const unsigned cmdt = (vdo >> kPdVdoCmdtShift) & 0x3u;
        const unsigned cmd = vdo & kPdVdoCmdMask;
        // Enters the table even when nothing is sent: "the source asked and was not answered" is the
        // fact the table exists to keep, and kPdEvVdmRx is the code that folds its own repeats.
        pdEvent(kPdEvVdmRx, svid, cmd);
        const bool answer = f.bytes >= 6u && structured == 1u && svid == kPdSvidUsbPd &&
                            cmdt == kPdCmdtInit && cmd == kPdCmdDiscoverIdent &&
                            ((hdr >> 14) & 1u) == 0u;
        if (!answer || pdRtNak >= kPdRtNakMax) return;
        ++pdRtNak;
        const uint32_t nak = (vdo & ~(0x3u << kPdVdoCmdtShift)) | (kPdCmdtRspNak << kPdVdoCmdtShift);
        const unsigned msgid = pdNextMsgId();
        int wr = 0;
        // Staged only while the 5 ms window is really running, so the NAK spends the vendor's settle as
        // one tick instead of an IOSleep. No window means the immediate shape, exactly as in r27.
        // Quiet across the payload and the stage: writeByte()'s spelling-ladder diagnostic is a console
        // write, and a NAK is an answer under its own response deadline - the same bracket
        // pdAnswerCaps() wears around the Request.
        pdQuiet = true;
        const int rc = pdSendVdm(msgid, nak, &wr, s, pdRtFastArmed);
        pdQuiet = false;
        pdEvent(kPdEvNak, msgid, rc == 0 ? 0u : static_cast<unsigned>(rc));
        // The NAK is a PD answer under its own response deadline, and while the 5 ms window is armed
        // its send byte is written on the next tick: a success row here would spend part of that
        // window (pdStageSend()'s note). kPdEvNak above is the record; the failure keeps its row.
        if (rc != 0 || !pdRtFastArmed)
            kprintf("DbyBattery: pd rt vdm cmd=%u nak=%u rc=%d\n", cmd, msgid, rc);
    }

    // PS_RDY, and the only place the runtime tier claims a contract. The order is pdHandshake()'s and
    // it is kept for the invariant's sake: a rollback still owed is retried FIRST (arming on top of a
    // half-torn-down charger is how two contracts come to be described by one set of registers), then
    // the arm, and pdContract follows the arm's own verdict. A refusal anywhere in that leaves the
    // contract unclaimed and the tier back to waiting, which is the safe direction.
    //
    // WHICH REQUEST THIS ANSWERS is the locked triple, never the newest caps. There is deliberately NO
    // cur* fallback here, unlike the boot handshake: this tier is only ever in Req because it sent a
    // Request itself, so an empty lock at a PS_RDY means that Request was already consumed - by a
    // rejection, by a reset, or by an earlier PS_RDY - and there is nothing to arm for. Falling back to
    // zeros would call chgIclFor() for a 0 mV contract and write the 5 V tier's default ceiling with
    // 0x1344 = 0x00 for a contract that does not exist: the r19 over-draw with the sign reversed.
    void pdRuntimePsRdy(unsigned at, Sample &s) {
        if (!chgReqValid) {
            kprintf("DbyBattery: pd rt ps-rdy with no request at=%us\n", at);
            return;
        }
        const unsigned armedMv = chgReqMv, armedOp = chgReqOp, armedPdo = chgReqPdo;
        chgReqValid = false;               // one PS_RDY consumes the lock
        kprintf("DbyBattery: pd rt ps-rdy at=%us contract=%umV/%umA\n", at, armedMv, armedOp);
        pdEvent(kPdEvPsRdy, armedMv, armedOp);
        bool armed = true;
        if (chgRollbackPending) {
            armed = pdChargerRollback(s);
            if (!armed)
                kprintf("DbyBattery: pd rt ps-rdy: rollback incomplete, contract not claimed\n");
        }
        if (armed) armed = pdChargerArm(armedMv, armedOp, armedPdo, s);
        pdContract = armed;
        if (!armed) {
            kprintf("DbyBattery: pd rt contract given up mv=%u op=%umA\n", armedMv, armedOp);
            // a = 12, the same code the boot handshake's refusal uses: a contract the source believes
            // in and this file does not is a row in the report rather than an inference.
            pdEvent(kPdEvChgAbort, 12u, 0u);
        }
        // No deadline to restart here: this frame answered the Request, and the ask cadence is
        // pdRtAskAt's, which a PS_RDY does not move.
        pdRtState = armed ? kPdRtOn : kPdRtCaps;
    }

    // One latched frame, taken and answered, and then its rows. `at` is the tier's own second, i.e.
    // uptime: there is no window to measure against here, so the boot's own clock is the only one that
    // makes sense.
    void pdRuntimeFrame(unsigned at, Sample &s) {
        PdFrame f;
        pdQuiet = true;
        const int rc = pdTakeFrameFast(&f, s);
        pdQuiet = false;
        ++pdRtFrames;
        // The ring entry goes in BEFORE any branch decides what the frame is worth (kPdRtFhMax's note).
        // A take that failed, a token too short, a reset signalled instead of a frame - all of them are
        // recorded, because "the tier consumed two tokens and neither became caps" is the report this
        // exists to explain. A few stores, no register access, no console.
        pdRtFhNote(pdRtFhOf(f));
        if (rc != 0) {
            // The stand-down is the tick itself: the next look is 2 s away, so a take that failed has
            // already waited far longer than pdTailToken()'s poll ladder would make it wait. The row
            // budget is the same shared one, so a receiver that fails on every frame cannot flood.
            if (pdTakeRowAllowed()) {
                kprintf("DbyBattery: pd rt take rc=%d rel=%d at=%us\n", f.rc, f.rel, at);
                // The row above says the take failed and whether the buffer went back (rel); it cannot
                // say how much had arrived before it did. rc 1x is "0x48/0x4a never answered", rc 2x is
                // "the arbiter refused a store", and either way the bytes are the only thing on paper
                // that separates a receiver that is dead from one that was working and stopped. Same
                // budget slot, so this failure still costs one row of pdTakeRowAllowed()'s six.
                pdTakeDetailRow("pd rt take detail", at, f);
            }
            return;
        }
        if ((f.status & kPdRxFrameTypeMask) != 0u) {
            // Not SOP: a Hard Reset or a cable reset was signalled. Checked FIRST, exactly as in
            // pdHandleFrame(), because a reset carries no header and a byte pattern that parses as a
            // caps header must never be answered with a Request.
            const unsigned resetType = f.status & kPdRxFrameTypeMask;
            // THE EPISODE'S BUDGET, and the only branch in this tier that needs one: the repair it
            // calls restarts the port, so an input that keeps producing these frames keeps restarting
            // the contract. kPdRtHresetMax says what that input is - SOP' and SOP'' from an e-marker's
            // own Discover Identity are reported in the same three bits RX_STATUS uses for a reset -
            // and why the 8 s boot path never had to see it.
            //
            // Past the cap the frame is CONSUMED AND DROPPED, which is the whole point: no 0x46/0x4c
            // flip, no charger teardown, no ask window reopened, no state change. The tier stays where
            // it is and the next tick looks again, so a caps announcement that follows a real reset is
            // still taken and answered by the ordinary path. One row and one event, and only the
            // first frame past the cap writes them: a source that keeps signalling cannot spend the
            // console ring on this, which is the same reason kPdRtOpenTries turns the tier off.
            if (pdRtHreset >= kPdRtHresetMax) {
                if (!pdRtHresetCapped) {
                    pdRtHresetCapped = true;
                    kprintf("DbyBattery: pd rt reset capped type=%u spent=%u at=%us\n",
                            resetType, pdRtHreset, at);
                    pdEvent(kPdEvHresetCap, resetType, pdRtHreset);
                }
                return;
            }
            ++pdRtHreset;
            kprintf("DbyBattery: pd rt reset type=%u try=%u at=%us\n", resetType, pdRtHreset, at);
            pdHardResetRecover(resetType, s);
            pdRtState = kPdRtCaps;
            // A repaired reset asks on the next tick, which is what the boot path does after its own
            // repair. The subtraction is the "this is due now" spelling of a since-timestamp: it
            // wraps correctly and keeps the field's meaning (one second, not one tick).
            pdRtAskAt = at - kPdRtAskSec;
            return;
        }
        if (f.bytes < 2u) {
            // THE ROW THIS TIER EXISTS TO PRINT, and the reason it now carries the take's own bytes
            // instead of one count. "bytes=1" was read as an arithmetic fault in the take once already;
            // with `size` beside it the same line says which fault it is - size=0 is a token the block
            // raised before a frame was in the FIFO (the take then asks for its legal minimum of one
            // byte and gets one), while size=9 with bytes=1 is a FIFO that stopped answering at its
            // second read. pdTakeDetailRow() spells out the rest; see there for what `want`, `stop`
            // and `data` each rule out.
            //
            // Unconditional, as this row always was, and safe to print here: it can only fire when a
            // token was taken and the frame could not be used, so no Request is in flight and there is
            // no tSenderResponse window for a console write to spend. Nothing sleeps on this path.
            pdTakeDetailRow("pd rt short", at, f);
            return;
        }
        const unsigned hdr = static_cast<unsigned>(f.raw[0]) |
                             (static_cast<unsigned>(f.raw[1]) << 8);
        const unsigned n = (hdr >> kPdHdrCntShift) & kPdHdrCntMask;
        const unsigned type = hdr & kPdHdrTypeMask;
        const unsigned id = (hdr >> kPdHdrIdShift) & kPdHdrIdMask;
        // The same one id rule the boot window applies, with the same exemption: GoodCRC is identified
        // by BOTH fields, because type 1 is GoodCRC as a control and Source_Capabilities as data.
        const bool goodCrc = n == 0u && type == kPdMsgTypeGoodCrc;
        if (!goodCrc && pdDuplicateRx(id, type, at, s)) return;
        if (n != 0u && type == kPdMsgTypeVendorDef) {
            pdRuntimeVdm(f, hdr, s);
            return;
        }
        if (n != 0u && type == kPdMsgTypeSourceCap) {
            // NO ROW BEFORE THE ANSWER while the 5 ms window is armed: this is the one place a console
            // write would sit between the token and the Request that answers it (tSenderResponse), and
            // kprintf holds the console lock with interrupts off for the whole line. The frame is
            // still recorded - pdAnswerCaps() writes kPdEvCapsRx before any decision, and the 60 s
            // report replays it long after the ring has discarded rows - so what is lost is only the
            // immediate line. With no window armed (the 2 s tier's own shape) the row prints as
            // before, which is what keeps a boot whose fast timer never existed readable.
            if (!pdRtFastArmed)
                kprintf("DbyBattery: pd rt caps n=%u hdr=0x%04x at=%us\n",
                        (hdr >> kPdHdrCntShift) & kPdHdrCntMask, hdr, at);
            PdCaps c = {};
            // Quiet across the decode and the Request: writeByte()'s and readByte()'s spelling-ladder
            // diagnostics are console writes, and one of them landing between the token and the store
            // that answers it spends tSenderResponse - the same reason pdAnswerFrame() brackets.
            pdQuiet = true;
            // pdRtFastArmed decides the shape: staged (payload + 0x44 = 0 on this tick, send byte on
            // the next) only while the 5 ms timer is really running; otherwise the immediate r27 path.
            pdAnswerCaps(f, hdr, &c, s, pdRtFastArmed);
            pdQuiet = false;
            if (c.idx == 0u) {
                kprintf("DbyBattery: pd rt no-pdo objs=%u at=%us\n", c.objs, at);
                pdRtState = kPdRtCaps;
                return;
            }
            if (c.src != 0) {
                kprintf("DbyBattery: pd rt request abort rc=%d wr=%d at=%us\n", c.src, c.wr, at);
                pdRtState = kPdRtCaps;
                return;
            }
            // Likewise silent while armed: the Request's send byte is still one tick away, so a row
            // here delays the answer it describes. kPdEvReqTx and kPdEvPdoChosen are its record.
            if (!pdRtFastArmed)
                kprintf("DbyBattery: pd rt req v=%umV op=%umA pdo=%umA at=%us\n", c.v, c.op,
                        c.pdoMa, at);
            pdRtState = kPdRtReq;
            pdRtReqAt = at;                  // the deadline kPdRtReqSec is measured from here
            return;
        }
        if (type == kPdMsgTypePsRdy) {
            pdRuntimePsRdy(at, s);
            return;
        }
        if (type == kPdMsgTypeReject || type == kPdMsgTypeWait ||
            type == kPdMsgTypeNotSupported) {
            chgReqValid = false;
            kprintf("DbyBattery: pd rt reject type=%u at=%us\n", type, at);
            pdRtState = kPdRtCaps;
            pdRtAskAt = at;                  // the next ask waits one cadence, not zero
            return;
        }
        if (type == kPdMsgTypeAccept) {
            // The Accept only restarts the PS_RDY deadline; there is nothing else to do with it.
            pdRtReqAt = at;
            return;
        }
        // Everything else is dropped without a row. Deliberately not an event either: GoodCRC is the
        // most frequent message on the wire and the table is shared with the boot window's rows.
    }

    // The tier's entry point, called once per sample() - both tiers of it, so a stalled status timer
    // is not a PD blackout. The caller sets pdInTimer around this call; nothing inside it sleeps.
    void pdRuntime(Sample &s) {
        // The gate. pdListen is the owner's authorisation (dby-pd=1); pdPhyOk is the receiver this file
        // actually opened. A boot whose 0x46/0x4c stores failed half way has a block that is not
        // listening, and a timer that polled it every 2 s would spend reads to learn nothing.
        if (!pdListen || !pdPhyOk) return;
        // The cable's own byte decides every transition below, so without it this tick does nothing at
        // all. That is not the same as "treat it as out": the plug read is one byte the sample already
        // took, a failed read is a transient, and clearing a contract on a transient is the failure
        // this comment exists to prevent.
        if (!has(s, kFieldPlug)) return;
        const unsigned at = pdUpSec();

        // The one row this tier DEFERS (pdRtFhRow()): the header of the newest frame reaches the console
        // on the slow tick that follows it, never on the tick that took it, and never while a staged
        // answer is owed. Once per tick at most, six per plug episode.
        pdRtFhRow(at);

        // ---- the two edges, from sample()'s single edge test -----------------------------------------
        if (pdRtEdgeDown) {
            pdRtEdgeDown = false;
            ++pdRtPlugs;
            // The episode's budgets leave with the cable: asks, NAKs, opens - and the Hard Reset
            // repair's own, which is the one that has to be per episode rather than per boot.
            pdRtAsk = pdRtNak = pdRtOpenTries = pdRtHreset = 0u;
            pdRtHresetCapped = false;
            // r34: the restart belongs to the episode that is ending, so the request for one leaves
            // with it - a down edge that is never followed by an up edge must not leave a forced
            // clear-then-set waiting for the next open it never gets.
            pdRtOpenFresh = false;
            pdRtState = kPdRtIdle;
            kprintf("DbyBattery: pd rt detach at=%us\n", at);
            return;                          // one thing per tick
        }
        if (pdRtEdgeUp) {
            pdRtEdgeUp = false;
            ++pdRtPlugs;
            // A new cable is a new episode for every budget the tier keeps (kPdRtHresetMax says why
            // the repair's belongs in this list and not in the state machine).
            pdRtAsk = pdRtNak = pdRtOpenTries = pdRtHreset = 0u;
            pdRtHresetCapped = false;
            pdRtState = kPdRtOpen;
            // A DIFFERENT CABLE IS A DIFFERENT MESSAGE-ID SPACE, and the duplicate rule is the one piece
            // of receive state that survives a replug: the frame before the unplug was some id of the
            // OLD source's counter, and a new source that happens to start on that same (id, type) pair
            // would have its first frame dropped as a retransmission. Source_Capabilities is exempt from
            // the rule (see pdDuplicateRx), so the frame this tier cannot do without is safe either
            // way - but a control frame is not, and forgetting the history costs one line.
            pdRxLastId = -1;
            pdRxLastType = -1;
            // r34: the one tick in this episode that may force the receiver's 0 -> 1 edge. The open
            // below runs on THIS tick (pdRtState is Open from the line above), so the flag is
            // consumed by pdRuntimeOpen() a few lines down and is false for every later tick.
            pdRtOpenFresh = true;
        }
        if (s.plug == 0) {
            if (pdRtState != kPdRtIdle) kprintf("DbyBattery: pd rt cable out at=%us\n", at);
            pdRtState = kPdRtIdle;
            return;
        }
        // The first tick of a boot that had a cable in: startService()'s probe has already negotiated,
        // so the open below is read-only and lands the tier straight in On.
        if (pdRtState == kPdRtIdle) pdRtState = kPdRtOpen;
        if (pdRtState == kPdRtOpen) {
            if (pdRtOpenTries >= kPdRtOpenTries) {
                kprintf("DbyBattery: pd rt off: 0x4c/0x46 would not open in %u tries at=%us\n",
                        pdRtOpenTries, at);
                pdRtState = kPdRtOff;
                return;
            }
            ++pdRtOpenTries;
            if (!pdRuntimeOpen(s)) {
                kprintf("DbyBattery: pd rt open failed try=%u at=%us\n", pdRtOpenTries, at);
                return;                      // stays Open: the next tick retries
            }
            pdRtState = pdContract ? kPdRtOn : kPdRtCaps;
            // A freshly opened receiver asks on its first caps tick, which is what the zero-tick wait
            // this replaces meant: "due now" is the since-timestamp read backwards.
            pdRtAskAt = at - kPdRtAskSec;
            return;
        }

        // ---- one register, and the only byte this tier reads unconditionally -------------------------
        uint8_t ack = 0;
        const Why w = readByte(kPpidPdphy, kAdPdRxAcknowledge, &ack, s);
        if (w != kWhyOk) return;             // a failed read is not a state change: next tick asks again
        if ((ack & (1u << kPdRxBufferTokenBit)) != 0u) {
            pdRuntimeFrame(at, s);
            return;                          // one frame per tick, and this was it
        }

        // ---- the deadlines, at most one per tick ----------------------------------------------------
        // Both are compared against the boot's own clock instead of against a count of ticks, because
        // a tick is 2 s or 60 s depending on which timer drove it (kPdRtAskSec's note). The comparison
        // is unsigned, so it survives one wrap of the uptime counter.
        if (pdRtState == kPdRtOn && !pdContract) {
            // Something outside this tier ended the contract (the plug-edge clear, a rollback, a reset
            // repaired elsewhere). 0x1370/0x1344 belong to whatever comes next, so the tier goes back
            // to waiting rather than arming anything off a contract that no longer exists.
            pdRtState = kPdRtCaps;
            return;
        }
        if (pdRtState == kPdRtReq) {
            if (at - pdRtReqAt >= kPdRtReqSec) {
                chgReqValid = false;
                kprintf("DbyBattery: pd rt request expired at=%us\n", at);
                pdRtState = kPdRtCaps;
                pdRtAskAt = at;              // the next ask waits one cadence, not zero
            }
            return;
        }
        if (pdRtState != kPdRtCaps) return;

        // ---- the elicitation, on the cadence kPdRtAskSec/kPdRtAskMax bound --------------------------
        if (pdRtAsk >= kPdRtAskMax) return;
        if (at - pdRtAskAt < kPdRtAskSec) return;
        int stage = 5;
        // Staged while the fast window is armed, for the same reason the Request is: the window's tick
        // is the settle. With no window (the fuse fired, or the timer never existed) the ask takes the
        // boot path's immediate shape.
        const int rc = pdSendFrame(pdNextMsgId(), &stage, s, pdRtFastArmed);
        pdRtAskAt = at;
        ++pdRtAsk;
        if (rc == 0) kprintf("DbyBattery: pd rt ask#%u at=%us\n", pdRtAsk, at);
        else kprintf("DbyBattery: pd rt ask#%u rc=%d stage=%d at=%us\n", pdRtAsk, rc, stage, at);
    }

    // ── THE FAST NEGOTIATION WINDOW (r28) ──────────────────────────────────────────────────────────
    // The states the window exists for. Open is in the set because the window follows the state
    // machine, not because it has work there: pdRuntime() leaves Open inside its own call, so an Open
    // that survives a tick is a FAILED open, and the retry is the 2 s tier's (pdRuntimeOpen()). A fast
    // tick in Open therefore only ages the window.
    bool pdRtInFastWindow() const {
        return pdRtState == kPdRtOpen || pdRtState == kPdRtCaps || pdRtState == kPdRtReq;
    }

    // THE ONE PLACE THE WINDOW IS ARMED OR CANCELLED. Called at the end of every sample() and of every
    // fast tick. `restart` marks the two callers that are REPLACING a deadline they own: the tick
    // (whose deadline has just fired - a passive timer source is one-shot,
    // IOTimerEventSource.cpp:165-190) and pdStageSend() (whose 3 ms settle must be measured from the
    // staging instead of from the remainder of a period). Every other caller leaves an armed timer
    // alone, so a 2 s tick cannot push the window's cadence around.
    //
    // WHY ONE PLACE MATTERS. The fast timer has exactly one setTimeoutMS(), below, and four
    // cancelTimeout()s: the two window-closing branches here, the one that precedes a restart, and
    // pdRtFastFuse()'s. A deadline therefore exists iff pdRtFastArmed is true, and no second caller can
    // arm a source that already has one. A second arming point would either schedule two deadlines or
    // cancel one the tick was about to use.
    //
    // CONCURRENCY. All four event sources live on the one IOWorkLoop startService() created, and every
    // action runs with wl->closeGate() held for the WHOLE action (IOTimerEventSource.cpp:141-161), so
    // pdRtFastArmed, the counters and pdRtTxPending are never touched concurrently - there is nothing
    // to lock, and that is the whole reason this tier needs no lock anywhere. It is NOT because "a work
    // loop runs one event source at a time on one thread": runEventSources() skips every passive
    // source (IOWorkLoop.cpp:397-398) and each action reaches its owner on its own thread_call thread.
    // The gate is what serializes them.
    void pdRtFastSync(bool restart = false) {
        const bool want = pdRtFastTimer != nullptr && pdListen && pdPhyOk && pdRtInFastWindow();
        if (!want) {
            // Leaving the three states closes the window and resets BOTH fuses and the silent-tick
            // count. This is the only place the fuse is ever cleared, which is what makes it per plug
            // episode rather than per window (kPdRtFastMaxTicks's note).
            pdRtFastCapped = false;
            pdRtFastTicks = 0;
            pdRtFastAtSec = 0;
            pdRtFastSilentTicks = 0;
            if (pdRtFastArmed) {
                pdRtFastArmed = false;
                pdRtFastTimer->cancelTimeout();
                // A frame staged for the negotiation that just ended must not be sent into the next
                // one. Every exiting transition arrives here at the end of the same tick that made it
                // (a detach, a PS_RDY, a reset whose repair changed the state), i.e. before the send
                // tick could have run, so the payload is abandoned rather than delivered late.
                // pdRtTxPending is what keeps a later frame from inheriting the slot, and the
                // transition itself is the trace: each of those paths writes its own row or event.
                pdRtTxPending = false;
            }
            return;
        }
        if (pdRtFastCapped) {
            // This episode spent a fuse; the 2 s tier owns it now. The fuse cancels the timer itself;
            // this belt keeps "a deadline exists iff pdRtFastArmed" true if that ever changes.
            if (pdRtFastArmed) {
                pdRtFastArmed = false;
                pdRtFastTimer->cancelTimeout();
            }
            return;
        }
        if (pdRtFastArmed && !restart) return;
        // A RESTART MUST NOT INHERIT THE OLD DEADLINE. wakeAtTime() does replace a pending deadline
        // (thread_call.c:373-384 re-inserts the one callout at the new time, and 758-772 handles the
        // call that is running right now), so this pair is belt and braces - but the settle only
        // holds if the send tick is measured from NOW, and the cancel makes that a fact of this
        // function rather than of the facility.
        if (pdRtFastArmed) pdRtFastTimer->cancelTimeout();
        // The first arm after a leave: both counters were zeroed above, so this is also the second the
        // wall-clock fuse counts from (pdRtFastSpent()).
        const bool opening = pdRtFastTicks == 0u;
        pdRtFastArmed = true;
        if (opening) pdRtFastAtSec = pdUpSec();
        pdRtFastTimer->setTimeoutMS(kPdRtFastMs);
    }

    // One tick of the window. It does exactly one of these and then re-decides the window:
    //   - finish the frame staged on the previous tick (one store of 0x44 = kPdTxControlSend);
    //   - poll 0x4B ONCE, and when the token is set take and answer ONE frame;
    //   - in Open, nothing (the open belongs to the 2 s tier).
    // No loop over frames, no IOSleep, no IODelay: the whole tick is one read when the window is empty
    // and one take plus one staged transmit when it is not, which is the same bound pdRuntime() already
    // documents (kPdRtPsRdyReadMax reads / kPdRtWriteMax writes).
    //
    // WHY IT DOES NOT LOOK AT THE CABLE. sample() owns the plug edge - it is the only reader of
    // INT_RT_STS in the running system - and a second edge detector here could disagree with it. A
    // cable pulled between two 2 s ticks leaves this window polling for up to 2 s; the detach tick then
    // takes pdRtState to Idle and pdRtFastSync() closes it.
    //
    // pdInTimer covers the body: a take can reach pdHardResetRecover()'s 50 ms guard, and the flag is
    // the same belt the 2 s tier wears. Nothing in this file may sleep from a timer.
    void pdRuntimeFast() {
        pdInTimer = true;
        if (pdListen && pdPhyOk && pdRtInFastWindow()) pdRuntimeFastStep();
        pdInTimer = false;
        // The deadline this callback was invoked for has FIRED, so the sync is told to restart it.
        // That is the only difference between this call and sample()'s: the 2 s tick must not move a
        // deadline the fast timer already owns (pdRtFastSync()).
        pdRtFastSync(true);
    }

    // BOTH fuses of the window in one predicate (kPdRtFastMaxTicks's note): the tick count and the
    // uptime second the window was first armed in, in PARALLEL - either one closes it. The unsigned
    // subtraction is the same wrap-safe idiom pdRuntime()'s own deadlines use.
    bool pdRtFastSpent() {
        return pdRtFastTicks >= kPdRtFastMaxTicks ||
               pdUpSec() - pdRtFastAtSec >= kPdRtFastMaxSec;
    }

    // The fuse, in one place: close the window for the rest of this PLUG EPISODE and leave the 2 s
    // tier the clock. Never called from pdRtFastSync(), so a 2 s tick cannot spend the fuse on a
    // state it merely observed - only a tick of the window itself ages it. Three things fire it: the
    // tick gate, the wall clock, and kPdRtFastSilentMax consecutive silent-arbiter ticks. The row
    // prints the tick count, which says which one it was (kPdEvRtFastCap's note); a small count on a
    // silent window is explained by the "engine silent" row of the cycle that set the flag, or, when
    // the fast step's own poll found it, by the capped row itself.
    void pdRtFastFuse() {
        pdRtFastCapped = true;
        pdRtFastArmed = false;
        pdRtFastTimer->cancelTimeout();
        pdRtTxPending = false;
        kprintf("DbyBattery: pd rt fast capped ticks=%u state=%u at=%us\n",
                pdRtFastTicks, pdRtState, pdUpSec());
        pdEvent(kPdEvRtFastCap, pdRtFastTicks, pdRtState);
    }

    void pdRuntimeFastStep() {
        // Every tick ages the window, whatever it then does.
        ++pdRtFastTicks;
        // ---- 0. the arbiter is not answering ----------------------------------------------------
        // sample() copies its cycle's engineSilent verdict into pdRtEngineSilent, and step 3 does the
        // same for this step's own poll. While it stands this tick touches no register at all: every
        // access would spend another kPolls ladder (up to 1000 raw spins) on a bus that is not going
        // to say DONE, and a frame read from it could not be answered inside tSenderResponse anyway.
        // kPdRtFastSilentMax consecutive ticks of that end the window - the arbiter is silent, not
        // slow, and 200 Hz of nothing is worse than the 2 s tier.
        if (pdRtEngineSilent) {
            if (++pdRtFastSilentTicks >= kPdRtFastSilentMax) pdRtFastFuse();
            return;
        }
        pdRtFastSilentTicks = 0;
        Sample s = {};
        // ---- 1. the send byte of a frame staged on the previous tick ----------------------------
        // First, so a staged Request goes out at the top of the interval and the source's answer has
        // the whole interval to arrive. The fuses are tested AFTER this branch: a frame staged on the
        // boundary tick is delivered and the window closes at the end of the same tick, rather than
        // abandoning a frame pdStageSend() has already committed to the block.
        if (pdRtTxPending) {
            const unsigned kind = pdRtTxKind;
            const int rc = pdSendStaged(s);
            if (rc != 0 && kind == kPdTxKindRequest) {
                // The Request never reached the wire. Waiting out kPdRtReqSec for an Accept that
                // cannot come would keep the port in Req (and the window open) for six seconds; the
                // honest answer is the one a refused store gets: release the lock and wait for a fresh
                // Source_Capabilities.
                chgReqValid = false;
                pdRtState = kPdRtCaps;
            }
            if (pdRtFastSpent()) pdRtFastFuse();
            return;
        }
        // ---- the fuses, before any poll ---------------------------------------------------------
        if (pdRtFastSpent()) { pdRtFastFuse(); return; }
        // ---- 2. nothing to poll before the receiver is open -------------------------------------
        if (pdRtState == kPdRtOpen) return;
        // ---- 3. one token poll, at most one frame -----------------------------------------------
        uint8_t ack = 0;
        const Why w = readByte(kPpidPdphy, kAdPdRxAcknowledge, &ack, s);
        if (s.engineSilent) {
            // This tick's own poll is what found the arbiter silent. Record it for the next tick,
            // which will then skip the bus entirely (step 0), and let that tick's counter fuse the
            // window.
            pdRtEngineSilent = true;
            return;
        }
        if (w == kWhyOk && (ack & (1u << kPdRxBufferTokenBit)) != 0u)
            pdRuntimeFrame(pdUpSec(), s);
    }

    // The one receive path: the hardware take (silent), then the frame (memory, then a Request, then the
    // rows). Answers 1 when a frame was taken, 0 when the take itself failed. pdQuiet brackets all of it,
    // so the two ladder diagnostics writeByte()/readByte() can print cannot land between the token and
    // the Request that answers it.
    int pdAnswerFrame(unsigned frameNo, unsigned at, PdFrame *f, Sample &s) {
        pdQuiet = true;
        const int rc = pdTakeFrameFast(f, s);
        pdHandleFrame(frameNo, at, *f, s);
        pdQuiet = false;
        return rc == 0 ? 1 : 0;
    }

    // One token seen by the tail: take and answer it, or stand down for a while.
    //
    // The stand-down exists because of the console, not because of the protocol. A take that fails on
    // 0x48/0x4A/0x80 attempts the 0x4B release itself (pdReleaseRx), and in the common failure that
    // release LANDS: the token is clear, nothing is holding the buffer, and standing down would be
    // pure loss - the next frame may be the only Source_Capabilities the boot ever gets, and it waits
    // tSenderResponse (24-30 ms) for its Request. So a failure with `rel == 0` resets the ladder and
    // the next poll takes the next frame, 10 ms later.
    //
    // Only a take whose release ALSO failed - `rel != 0`, the same token still set - stands down, and
    // then skipping costs nothing: while the buffer is software-owned no new frame can be latched into
    // it. That skip is measured in polls by the loop (pdTakeBackoff), never in token events, so it
    // cannot freeze with no token left to tick it down.
    //
    // A receiver that keeps failing is written off, but only for kPdTakeStuckPolls: the forced retry
    // either clears the ladder or buys another 2 s of silence, and its own failure is silent
    // (pdRetrySilent). Every row this ladder can emit - taken, stuck, recovered - comes out of the one
    // shared budget (pdTakeRowAllowed), so a flapping receiver cannot cost more than kPdTakeRows rows
    // plus the single "capped" notice in the whole window.
    void pdTailToken(unsigned at, unsigned *frames, Sample &s) {
        if (pdTakeBackoff > 0u) return;
        pdRetrySilent = pdTakeStuck;
        PdFrame tf;
        const int taken = pdAnswerFrame(*frames + 1u, at, &tf, s);
        pdRetrySilent = false;
        if (taken != 0) {
            ++*frames;
            if ((pdTakeStuck || pdTakeStrikes > 0u) && pdTakeRowAllowed())
                kprintf("DbyBattery: pd rx recovered at=%us strikes=%u\n", at, pdTakeStrikes);
            pdTakeStrikes = 0;
            pdTakeStuck = false;
            pdTakeBackoff = 0;
            return;
        }
        if (tf.rel == 0) {
            // The buffer went back: this was a bad frame, not a broken receiver. Nothing to stand down
            // for, and any write-off is over the moment a take can release the buffer again.
            if (pdTakeStuck && pdTakeRowAllowed())
                kprintf("DbyBattery: pd rx recovered at=%us strikes=%u\n", at, pdTakeStrikes);
            pdTakeStrikes = 0;
            pdTakeStuck = false;
            pdTakeBackoff = 0;
            return;
        }
        ++pdTakeStrikes;
        if (pdTakeStrikes >= kPdTakeStrikes) {
            if (!pdTakeStuck) {
                pdTakeStuck = true;
                if (pdTakeRowAllowed())
                    kprintf("DbyBattery: pd rx stuck at=%us strikes=%u\n", at, pdTakeStrikes);
            }
            pdTakeBackoff = kPdTakeStuckPolls;
            return;
        }
        pdTakeBackoff = kPdTakeBackoff[pdTakeStrikes - 1u];
    }

    // One byte of one USID-2 peripheral, and the reason it did not come back.
    //
    // A failure gives up on the FIELD, the way sheng_battmgr_timeout() gives up on one field and lets
    // the next cycle read it again (ShengBattmgr.c:99-106). There is no boot-long latch any more, and
    // that is the fix for "the percentage is different every boot": one arbiter error bit at sample #62
    // of the 2026-11-06 capture (op=1 tx=1 clean=0 to=0 err=1) used to freeze every later read at tx=0,
    // so the published dictionary kept whatever the last live sample said - and which sample is the last
    // live one is not the same number on two boots.
    //
    // DONE with an error bit is the arbiter's own failure: the spelling goes back to the ladder. Only a
    // transaction that never signals DONE at all ends the cycle, and the cycle costs at most
    // kOpFormCount polls per field, never a whole boot.
    Why readByte(uint32_t ppid, uint8_t address, uint8_t *out, Sample &s) {
        if (!obs) return kWhyNoMap;
        const unsigned periph = ppid & 0xffu;
        if (periph >= kApidTable || apid[periph] < 0) return kWhyNoApid;
        const unsigned channel = static_cast<unsigned>(apid[periph]);
        ++s.txns;
        if (form >= 0) {
            const int r = spmiAttempt(channel, kOpForms[static_cast<unsigned>(form)], address, out, s);
            if (r == 1) { ++s.clean; return kWhyOk; }
            if (r == 0) { s.engineSilent = true; return kWhyTimeout; }
            form = -2;
        }
        for (unsigned i = 0; i < kOpFormCount; ++i) {
            const int r = spmiAttempt(channel, kOpForms[i], address, out, s);
            if (r == 1) {
                const bool changed = form != static_cast<int>(i);
                form = static_cast<int>(i);
                ++s.clean;
                if (changed && !pdQuiet)
                    kprintf("DbyBattery: read opcode=%u sid=%u answered ppid=0x%x addr=0x%x\n",
                          kOpForms[i].opcode, static_cast<unsigned>(kOpForms[i].withSid), ppid,
                          static_cast<unsigned>(address));
                return kWhyOk;
            }
            if (r == 0) { s.engineSilent = true; return kWhyTimeout; }
        }
        return kWhyError;
    }

    // False from the moment a transaction stops answering at all: the rest of the cycle would only cost
    // polls, and its fields are reported as timeouts rather than prettied up.
    bool live(Sample &s, bool &over) {
        if (over) return false;
        if (!s.engineSilent) return true;
        over = true;
        kprintf("DbyBattery: engine silent, cycle %u ends early; the next cycle re-walks the ladder\n",
              samples + 1u);
        return false;
    }

    // Two bytes little endian, plus the vendor's two refusal conditions: the shadow copy must agree
    // (fg-util.c reads both and returns -EINVAL when they do not) and the result must be possible.
    Why readPair16(uint32_t ppid, uint8_t lo, uint8_t hi, uint8_t cpLo, uint8_t cpHi, uint32_t *raw,
                   Sample &s) {
        uint8_t a = 0, b = 0, c = 0, d = 0;
        Why w = readByte(ppid, lo, &a, s);
        if (w == kWhyOk) w = readByte(ppid, hi, &b, s);
        if (w == kWhyOk) w = readByte(ppid, cpLo, &c, s);
        if (w == kWhyOk) w = readByte(ppid, cpHi, &d, s);
        if (w != kWhyOk) return w;
        if (a != c || b != d) return kWhyShadow;
        *raw = (static_cast<uint32_t>(b) << 8) | a;
        return kWhyOk;
    }

    // ---- one pass over the gauge and the charger ---------------------------------------------------

    // `full` is the 60 s tier: everything. The 2 s tier reads the presence, power-path, enable, health,
    // termination and current fields only, and every field it left alone carries kWhySlowOnly, so a fast
    // row can never be mistaken for a cycle whose slow fields timed out.
    void sample(bool full) {
        Sample s = {};
        for (unsigned f = 0; f < kFieldCount; ++f) noteWhy(s, f, full ? kWhyTimeout : kWhySlowOnly);
        s.soc = s.mv = s.ma = s.plug = s.online = s.suspend = s.enable = s.stage = -1;
        s.il = s.iclc = s.iclm = s.icl = s.flt = -1;
        s.cold = s.hot = s.terminalMissing = s.thermMissing = -1;
        // USBIN INT_RT_STS is one byte that carries PLUGIN bit 4, COLLAPSE bit 0, VASHDN bit 1, UV
        // bit 2 and OV bit 3 (smb5-reg.h:236-239), so the presence read below is also the byte the
        // input-current controller judges; keeping it costs the controller no extra transaction.
        s.rtRaw = -1;
        s.apsd = s.apsr = s.want = -1;
        s.engineSilent = false;
        bool over = false;
        uint8_t a = 0, b = 0;
        uint32_t raw = 0;
        Why w;

        // MSOC and its copy, fg-util.c:859-910. The slow tier's field.
        w = full ? readByte(kPpidFgSoc, kAdSoc, &a, s) : kWhySlowOnly;
        if (w == kWhyOk) w = readByte(kPpidFgSoc, kAdSocCp, &b, s);
        if (w != kWhyOk) noteWhy(s, kFieldSoc, w);
        else if (a != b) noteWhy(s, kFieldSoc, kWhyShadow);
        else {
            if (a == 255u) s.soc = 100;
            else if (a == 0u) s.soc = 0;
            else s.soc = static_cast<int>((((a - 1u) * kMsocSlope) + kMsocSpan / 2u) / kMsocSpan + 1u);
            noteWhy(s, kFieldSoc, kWhyOk);
        }

        // Voltage, VBAT against VBAT_CP.
        if (!full) w = kWhySlowOnly;
        else if (!live(s, over)) w = kWhyTimeout;
        else w = readPair16(kPpidFgInfo, kAdVbatt0, kAdVbatt1, kAdVbattCp0, kAdVbattCp1, &raw, s);
        if (w == kWhyOk) {
            const int mv = static_cast<int>(static_cast<uint64_t>(raw) * kVoltNum / kVoltDen);
            if (mv < kVoltMinMv || mv > kVoltMaxMv) noteWhy(s, kFieldV, kWhyRange);
            else { s.mv = mv; noteWhy(s, kFieldV, kWhyOk); }
        } else noteWhy(s, kFieldV, w);

        // Current. Negative means discharging, so the sign is part of the measurement and cannot
        // double as "no value".
        if (!live(s, over)) w = kWhyTimeout;
        else w = readPair16(kPpidFgInfo, kAdIbat0, kAdIbat1, kAdIbatCp0, kAdIbatCp1, &raw, s);
        if (w == kWhyOk) {
            int32_t signedRaw = static_cast<int32_t>(raw);
            if (signedRaw & 0x8000) signedRaw -= 0x10000;              // sign_extend32(raw, 15)
            const int ma = static_cast<int>(static_cast<int64_t>(signedRaw) * kCurrNum / kCurrDen);
            if (ma < -kCurrMaxMa || ma > kCurrMaxMa) noteWhy(s, kFieldI, kWhyRange);
            else { s.ma = ma; noteWhy(s, kFieldI, kWhyOk); }
        } else noteWhy(s, kFieldI, w);

        // Is a cable in? USBIN_PLUGIN_RT_STS bit 4 of the 0x1300 block's INT_RT_STS, which is the
        // vendor's usb_present (smblib_get_prop_usb_present, smb5-lib.c:3495 region).
        if (!live(s, over)) w = kWhyTimeout;
        else w = readByte(kPpidUsb, kAdIntRtSts, &a, s);
        if (w == kWhyOk) {
            s.plug = static_cast<int>((a >> kUsbinPlugBit) & 0x01u);
            s.rtRaw = static_cast<int>(a);
            // ---- and, on the falling edge, the contract's rollback ------------------------------
            // A cable that leaves takes the authorisation with it. This is the 2 s tier and the only
            // code that reads INT_RT_STS while the boot is running; pdReport() reads the same bit, but
            // once a minute is far too late to take a 9 V permission down. The rollback's own order
            // (0x1344, 0x1342, 0x1366, and 0x1370 only once the cable is out) is pdChargerRollback()'s
            // and is not touched from here - this only decides WHEN it runs.
            // TWO THINGS END AT THIS EDGE, and r21 let both of them outlive it.
            //   - the charger-side episode. The retry budget belongs to an episode and not to the
            //     boot (see chgRollGiveUp), and a cable that leaves ends the episode whatever state it
            //     reached. This is also the force-retry outside the report: a teardown that gave up is
            //     attempted again here, with the whole budget back, on the first unplug after it - the
            //     unplug is the one event that costs nothing to answer, because the rail is already
            //     off the source.
            //   - the Request lock. chgReqValid names a Request this sink put on the wire, and a
            //     Request cannot outlive the cable it was sent over: leaving it standing is how an
            //     unanswered 9 V/3 A triple reached the next source (see pdLockRequest()).
            if (plugLast && s.plug == 0) {
                const bool owed = chgArmed || chgRollbackPending || chgRollGiveUp;
                chgRollbackTries = 0;
                chgRollGiveUp = false;
                chgReqValid = false;
                // THE CONTRACT DIES WITH THE CABLE. Nothing clears pdContract today except a Hard Reset
                // and the PS_RDY verdict, so after one contract the report printed contract=1 for the rest
                // of the boot and the tail's "elicit caps" gate (!pdContract) never opened again. It is
                // also the amplifier that made the Request lock dangerous across a replug.
                pdContract = false;
                // ...AND THE RECEIVER'S HALF OF THE SAME EDGE. The runtime tier is told here rather
                // than deciding for itself, so the two cannot disagree about which tick the cable
                // moved: it is consumed inside this sample()'s own pdRuntime() call, two dozen lines
                // below, and it is what resets that tier to Idle and refunds its episode budgets.
                pdRtEdgeDown = true;
                if (owed) pdChargerRollback(s);
            } else if (!plugLast && s.plug != 0) {
                // A cable arriving starts a fresh episode as well. The first sample of a boot lands
                // here with plugLast false; both counters are already zero, so it costs nothing.
                chgRollbackTries = 0;
                chgRollGiveUp = false;
                chgReqValid = false;
                // The insert edge owes a receiver open and a fresh ask budget; pdRuntime() spends both
                // on this tick. It is the one edge that has to reach the PHY rather than wait for a
                // frame, because the block's own state may not have survived the detach.
                pdRtEdgeUp = true;
            }
            plugLast = s.plug != 0;
        }
        noteWhy(s, kFieldPlug, w);

        // ---- the contract's retry, and the one inconsistency worth a write -------------------------
        // Two jobs, both here rather than in the report because a minute is too late for either, and both
        // gated on chgEverArmed rather than chgArmed: 0x1344 may hold 0x02 because the FIRMWARE put it
        // there, and this file does not clear a permission it never asked for - the interesting case is
        // precisely the one where chgArmed is false.
        //   - chgRollbackPending: a rollback whose three stores did not all land (pdChargerRollback()).
        //     Retried at this tier, at most kChgRollRetryMax times per episode, so a register that refuses
        //     every write cannot turn a 2 s timer into a write loop for the rest of the boot. Each failed
        //     attempt leaves a kPdEvChgAbort row with a = 9, which is what makes a permission that
        //     survived every retry visible in the report instead of silent.
        //   - allow == 0x02 with chgArmed false: the 9 V permission standing with no contract behind it,
        //     i.e. the state r20 could leave behind when a rollback failed after clearing chgArmed. It is
        //     recorded (a = 10) and answered with one rollback attempt rather than a log line, because a
        //     log line does not take the permission down.
        if (chgEverArmed) {
            uint8_t allow = 0xffu;
            const Why aw = readByte(kPpidUsb, kAdUsbinAllow9v, &allow, s);
            const bool allowStanding = aw == kWhyOk && allow == 0x02u && !chgArmed;
            if (chgRollbackPending || allowStanding) {
                if (chgRollbackTries >= kChgRollRetryMax) {
                    // OUT OF RETRIES FOR THIS EPISODE - which is a state, not the end of the story.
                    // r21 dropped the pending flag here and did nothing else, so a teardown that never
                    // landed left 0x1344 = 0x02 with no owner: this tier entered on every 2 s pass and
                    // wrote nothing, the unplug gate did not match because chgArmed and the flag were
                    // both clear, reason 8 kept the watchdog unfed until it bit at ~128 s, and the
                    // whole state survived to the next boot. Three exits now, and each one is written
                    // where the state can actually change:
                    //   1. chgRollGiveUp is recorded (event a = 11) so "there is a permission this file
                    //      gave up on" is a fact in the report rather than an empty row;
                    //   2. the episode's own budget is what ran out - not the boot's - so the unplug
                    //      edge, the plug edge, a Hard Reset, a successful arm and a successful
                    //      rollback all reset it and the unplug edge re-runs the attempt immediately;
                    //   3. pdReport() makes ONE slow attempt per report while the give-up stands, so
                    //      the state also has a way out with nobody touching the cable. See the
                    //      last-resort block there.
                    // chgRollbackPending drops so this tier stops writing every 2 s; chgRollGiveUp is
                    // what keeps the state visible and what the other exits read.
                    if (!chgRollGiveUp) {
                        chgRollGiveUp = true;
                        chgRollbackPending = false;
                        // AND THE FLAG THE ARM GATE READS. Review finding, 2026-12-02: writeByte()'s rc=4
                        // means "DONE never came back", not "the byte was not written", so a timed-out
                        // step 1 can have landed. chgArmed=true then survives the give-up, the gate at
                        // pdChargerArm() sees the same (mv, pdoMa) and answers "already armed" without a
                        // single store, and pdContract is set on a charger whose permission is 0x00.
                        // Clearing the flag cannot make anything less safe: the permission register is
                        // what the hardware acts on, and a false flag only sends the next PS_RDY through
                        // the full sequence again.
                        chgArmed = false;
                        kprintf("DbyBattery: chg roll gave up after %u retries allow=0x%02x "
                                "(episode over; unplug or the report retries it)\n",
                                chgRollbackTries, static_cast<unsigned>(allow));
                        pdEvent(kPdEvChgAbort, 11u, chgRollbackTries);
                    }
                } else {
                    ++chgRollbackTries;
                    if (allowStanding) pdEvent(kPdEvChgAbort, 10u, static_cast<unsigned>(allow));
                    if (!pdChargerRollback(s)) pdEvent(kPdEvChgAbort, 9u, chgRollbackTries);
                }
            }
        }

        // ---- THE RUNTIME PD TIER, and why it hangs off this point ---------------------------------------
        // sample() is the only code that reads the plug bit while the machine runs, so it is also the
        // only place that can own the edge detection: the tier's two edge flags were set by the block
        // above and are consumed inside this call, in the same tick they were set. The 2 s status timer
        // is the tier's clock, and sample(true)'s 60 s tick drives it too, so a stalled status timer is
        // not a PD blackout.
        //
        // IT SITS AFTER THE CHARGER-SIDE RETRY BLOCK AND BEFORE runIcl(), and both halves of that are
        // load-bearing:
        //   - after the retry block, so a rollback pdRuntime() starts (a Hard Reset, or a PS_RDY that
        //     found chgRollbackPending) is not immediately retried a second time in the same tick by
        //     the block above - it gets its own 2 s of separation, exactly as it would have had;
        //   - before runIcl(), so an arm that completes in this tick has already set iclLocked, and the
        //     input-current ladder cannot rewrite 0x1370 in the same cycle it was written from a
        //     contract. Two controllers must not own one limit.
        //
        // pdInTimer is the tier's one rule as a flag: inside these lines nothing may IOSleep. It is set
        // and cleared HERE rather than inside pdRuntime() because that function has a dozen early
        // returns, and a flag cleared in a dozen places is a flag that will eventually be left standing
        // over a boot-path call. pdSettle() is its only reader.
        //
        // The `over` gate is the same one every read above obeys: a cycle whose arbiter has stopped
        // answering ends early rather than spending the poll ladder (kPolls) on one more field, and the
        // tier's token poll is one more field. It is not a PD blackout - 'over' is false again on the
        // next cycle, and the tier's state survives the gap untouched.
        if (!over) {
            pdInTimer = true;
            pdRuntime(s);
            pdInTimer = false;
        }
        // The fast window follows the state machine, and this call is what re-decides it after a 2 s
        // tick: with no window armed it opens one, with one armed it leaves the deadline to the
        // callback. Outside the `over` gate on purpose: a cycle that could not read the arbiter has
        // not changed pdRtState, so the window's fate is unchanged - and this cycle's engineSilent
        // verdict lands in pdRtEngineSilent before sample() returns, which is what makes the fast
        // step stand down instead of hammering a dead bus (pdRuntimeFastStep(), step 0).
        pdRtFastSync();

        // Is that cable actually feeding the board, and has something suspended the input? Both come out
        // of one byte: POWER_PATH_STATUS. This is the official ExternalConnected, and it is NOT the plug
        // bit - the vendor keeps those apart on purpose (smb5-lib.c:3515-3560 vs usb_present).
        if (live(s, over)) {
            w = readByte(kPpidDcdc, kAdPowerPath, &a, s);
            if (w == kWhyOk) {
                s.online = static_cast<int>(((a >> kUseUsbinBit) & 0x01u) &&
                                            ((a >> kValidInputStsBit) & 0x01u));
                s.suspend = static_cast<int>((a >> kUsbinSuspendStsBit) & 0x01u);
                noteWhy(s, kFieldOnline, w);
                noteWhy(s, kFieldSuspend, w);
            } else {
                noteWhy(s, kFieldOnline, w);
                noteWhy(s, kFieldSuspend, w);
            }
        }

        // Whether the input is suspended by vote rather than by echo, what the input limit was asked
        // to be, what ceiling the source detection allows, what the hardware applied, and where the
        // termination threshold sits. Read whether or not a cable is in, and none of them written:
        // this is the first time anything on this board has looked, and 电充不进去 has exactly four
        // official candidate answers - input_suspend left voted by the last Android pass, an ICL of
        // tens of milliamps, charging disabled, or a float voltage already under the cell.
        if (live(s, over)) {
            w = readByte(kPpidUsb, kAdUsbinCmdIl, &a, s);
            if (w == kWhyOk) s.il = static_cast<int>(a);
            noteWhy(s, kFieldInputCfg, w);
        }
        if (full && live(s, over)) {
            w = readByte(kPpidUsb, kAdUsbinIclCfg, &a, s);
            if (w == kWhyOk) s.iclc = static_cast<int>(a) * static_cast<int>(kIclStepMa);
            noteWhy(s, kFieldIclCfg, w);
        }
        if (full && live(s, over)) {
            w = readByte(kPpidDcdc, kAdIclMax, &a, s);
            if (w == kWhyOk) s.iclm = static_cast<int>(a) * static_cast<int>(kIclStepMa);
            noteWhy(s, kFieldIclMax, w);
        }
        if (full && live(s, over)) {
            w = readByte(kPpidDcdc, kAdIclStatus, &a, s);
            if (w == kWhyOk) s.icl = static_cast<int>(a) * static_cast<int>(kIclStepMa);
            noteWhy(s, kFieldIclNow, w);
        }
        if (full && live(s, over)) {
            w = readByte(kPpidChgr, kAdFloatVolt, &a, s);
            if (w == kWhyOk)
                s.flt = static_cast<int>(kFloatBaseMv) +
                        static_cast<int>(a) * static_cast<int>(kFloatStepMv);
            noteWhy(s, kFieldFloatVolt, w);
        }

        // The charger's health, enable and termination stage — all read, never written.
        // CHARGING_ENABLE_CMD bit 0 means enabled; the voter writes `chg_disable ? 0 : BIT(0)`
        // (smb5-lib.c:1812-1814), so the register mirror is read as the same polarity.
        if (live(s, over)) {
            w = readByte(kPpidChgr, kAdChgSts7, &a, s);
            if (w == kWhyOk) {
                s.cold = static_cast<int>((a >> kTempTooColdBit) & 0x01u);
                s.hot = static_cast<int>((a >> kTempTooHotBit) & 0x01u);
                noteWhy(s, kFieldHealth, w);
            } else noteWhy(s, kFieldHealth, w);
        }
        if (live(s, over)) {
            w = readByte(kPpidChgr, kAdChgEn, &a, s);
            if (w == kWhyOk) { s.enable = static_cast<int>(a & 0x01u); noteWhy(s, kFieldEnable, w); }
            else noteWhy(s, kFieldEnable, w);
        }
        // BATTERY_CHARGER_STATUS_1 bits 2:0. The vendor uses this byte for exactly one thing in the
        // status path: charge_done, i.e. stage == TERMINATE_CHARGE (smblib_get_prop_batt_charge_done,
        // smb5-lib.c:2533-2549). It is not a charging test on this board - see publish().
        if (live(s, over)) {
            w = readByte(kPpidChgr, kAdChgSts1, &a, s);
            if (w == kWhyOk) { s.stage = static_cast<int>(a & 0x07u); noteWhy(s, kFieldStage, w); }
            else noteWhy(s, kFieldStage, w);
        }

        // Battery and thermistor presence. BatteryInstalled derives from this and never from a gauge
        // that happened to return nothing.
        if (!live(s, over)) {
            noteWhy(s, kFieldTerminal, full ? kWhyTimeout : kWhySlowOnly);
            noteWhy(s, kFieldTherm, full ? kWhyTimeout : kWhySlowOnly);
        } else if (!full) {
            noteWhy(s, kFieldTerminal, kWhySlowOnly);
            noteWhy(s, kFieldTherm, kWhySlowOnly);
        } else {
            w = readByte(kPpidPdet, kAdIntRtSts, &a, s);
            if (w == kWhyOk) {
                s.terminalMissing = static_cast<int>((a >> kBatMissingShift) & 0x01u);
                s.thermMissing = static_cast<int>((a >> (kBatMissingShift + 1u)) & 0x01u);
            }
            noteWhy(s, kFieldTerminal, w);
            noteWhy(s, kFieldTherm, w);
        }

        // The controller is the last thing in the cycle: it judges the bytes this cycle read and its
        // own transactions are counted separately, so a row always says what was asked and what the
        // real-time status said afterwards.
        runIcl(s, full);

        // THE ARBITER'S VERDICT FOR THIS CYCLE, handed to the fast window. `over` is live()'s early exit;
        // s.engineSilent is the same fact for the reads and writes nothing gates - a cycle that could not
        // get DONE out of the arbiter is exactly what the fast step must not repeat 400 times a second
        // (pdRuntimeFastStep(), step 0).
        pdRtEngineSilent = s.engineSilent;
        ++samples;
        // Publish once per cycle and no more often: upstream's only publish point is the end of a cycle
        // (ShengBattery.cpp:150). That is the half of the charging-icon fix that has nothing to do with
        // which bits are read - a load transient shorter than a cycle cannot reach powerd at all.
        publish(s);
        logSample(s, full);
    }

    // The vendor's rule, transcribed, not re-derived. From the compiled branch of
    // smblib_get_prop_batt_status() in this tablet's own kernel (smb5-lib.c:2111-2162, Huawei's branch
    // because merge_kona_defconfig:5912 sets CONFIG_HUAWEI_POWER_EMBEDDED_ISOLATION=y):
    //
    //   status = (usb_present && !usb_icl_change_irq_enabled && !input_suspend)
    //            ? (chg_enable ? CHARGING : NOT_CHARGING) : DISCHARGING
    //   with health COLD or OVERHEAT (and OVERVOLTAGE, conditionally) rewritten to NOT_CHARGING.
    //
    // The SMB5 3-bit regulation stage is not in this rule - which is exactly what was wrong here. The
    // code this file carried tested `stage >= Trickle && stage <= Taper` and then `stage != Terminate`;
    // a load step such as the brightness slider walks that stage through INHIBIT or PAUSE for a sample
    // at a time, so the icon switched off while the cell was still taking current. The stage stays good
    // for one thing only: saying the cell is full.
    //
    // Of the terms that can produce CHARGING, two are invisible from here: the direct-charge stage
    // window (direct_charge_get_stage_status(), a driver-internal state machine) and the wireless
    // adapter type (chg->real_charger_type). Dropping a term from a disjunction can only answer
    // NOT_CHARGING where the vendor would say CHARGING, which is the safe direction for an icon - it
    // can lag a real charge, it cannot invent one.
    //
    // usb_icl_change_irq_enabled is not dropped but read as false, and that is the vendor's own steady
    // state rather than an assumption: SMB5's smblib_set_usb_suspend() suspends the ICL-change
    // interrupt through icl_irq_disable_votable (smb5-lib.c:767-785) and never touches this field, so
    // it keeps its zero-initialised false unless a writer sets POWER_SUPPLY_PROP_HIZ_MODE
    // (qpnp-smb5.c:2322). The third term is therefore the live path for a wired charge, which is what
    // makes it worth transcribing and what the 2026-11-06 icon loss had removed.
    //
    // The OVERVOLTAGE health term is left out. smblib_get_prop_batt_health() concludes OVERVOLTAGE
    // from the raw BAT_OV bit only after comparing the gauge's VOLTAGE_NOW with the float-voltage
    // votable plus 40 mV (smb5-lib.c:2413-2429); with no votable to read, honouring the bit would
    // assert a state the vendor itself refuses to. COLD (bit 2) and OVERHEAT (bit 3) need nothing but
    // STATUS_7, and both are read.
    bool chargingOf(const Sample &s) const {
        if (!has(s, kFieldPlug) || !has(s, kFieldEnable) || !has(s, kFieldInputCfg) ||
            !has(s, kFieldHealth))
            return false;
        // The vendor's rule, transcribed and nothing added to it. Under
        // CONFIG_HUAWEI_POWER_EMBEDDED_ISOLATION (merge_kona_defconfig:5912) the CHARGING branch of
        // smblib_get_prop_batt_status() is (smb5-lib.c:2129-2157):
        //     (dc stage in [ADAPTER_DETECT, CHARGE_DONE]) || wireless ||
        //     (usb_present && !chg->usb_icl_change_irq_enabled && !chg->input_suspend)  (:2137)
        //       -> chg_enable ? CHARGING : NOT_CHARGING
        //     health OVERVOLTAGE/OVERHEAT/COLD -> NOT_CHARGING
        // There is no fuel-gauge current anywhere in it, and the earlier `ma <= 0` veto that used to
        // sit here was the owner's 2026-11-06 complaint: on a 500 mA host port IBAT crosses zero with
        // every load transient, so the badge was erased a cycle after the AC notification raised it.
        // The gauge still answers for the capacity and the voltage; it just does not get a vote on
        // whether the charger is charging.
        //
        // chg->usb_icl_change_irq_enabled is declared at smb5-lib.h:582 and, grepped across the whole
        // qcom power tree, the smb5 driver writes it in exactly one place: qpnp-smb5.c:2323, a
        // power-supply property setter. It is not a register and it starts zero at probe, so in a boot
        // with no charger driver the term is false by construction rather than by assumption. The two
        // Huawei direct-charge terms are absent because direct_charge_get_stage_status() is a software
        // stage machine, and POWER_SUPPLY_TYPE_WIRELESS needs the wireless RX driver - neither is a
        // byte a host can read.
        const bool inputSuspend = ((s.il >> kInputSuspendBit) & 1) != 0;
        return s.plug != 0 && !inputSuspend && s.enable != 0 && s.cold == 0 && s.hot == 0;
    }

    // Upstream's external is the USB-online answer (ShengBattmgr.c:154, smb5-lib.c:3556-3560), but one
    // of its two terms is an enable mirror that nothing in this boot writes, so it cannot fall when
    // the cable does. The vendor keeps the real-time presence bit apart for exactly that case, so
    // external is the AND of the two hardware terms and says "no adapter" the moment plug does.
    bool externalOf(const Sample &s) const {
        // Presence, in the vendor's own sense: smblib_get_prop_usb_present() is USBIN INT_RT_STS
        // bit 4 and nothing else (smb5-lib.c:3499-3513), and it is that term - not usb_online - that
        // the charging test at :2137 gates on.  POWER_PATH_STATUS's USE_USBIN bit is the mirror of
        // the usbin_path_enable votable, i.e. a bit the charger driver writes; smblib_get_prop_-
        // usb_online() (:3515-3560) reads it because in Android the driver that answers for it is
        // running.  On this tablet with no charger driver in the boot it is whoever set it last, and
        // the owner's 2026-11-06 report is what that costs: the badge followed the first plug and
        // unplug pair, then a replug left the mirror down while VBUS came back, so external went
        // false and the charging icon vanished on a cable that was in.  online= stays in the row as
        // the mirror's own answer; it is simply no longer what says a cable is feeding the board.
        return has(s, kFieldPlug) && s.plug != 0;
    }

    // FullyCharged = feeding the board and (the vendor's charge_done stage, or 100 percent), which is
    // ShengBattmgr.c:158 with smb5-lib.c:2549's TERMINATE_CHARGE in place of the firmware's status 4.
    bool fullOf(const Sample &s) const {
        return externalOf(s) && ((has(s, kFieldStage) && s.stage == kStageTerminate) ||
                                 (has(s, kFieldSoc) && s.soc == 100));
    }

    // What powerd sees. Only fields with a reading are set — IOPMPowerSource's dictionary starts empty
    // and updateStatus() publishes exactly the keys that were set, so leaving a setter out is how
    // "unknown" is said. registerService() happens once, after the first dictionary is in place, the
    // way upstream's publish() does it (ShengBattery.cpp:136-141).
    void publish(const Sample &s) {
        if (!has(s, kFieldSoc) && !has(s, kFieldV) && !has(s, kFieldI) && !has(s, kFieldStage) &&
            !has(s, kFieldPlug) && !has(s, kFieldOnline) && !has(s, kFieldTerminal)) {
            return;   // nothing answered, so there is no power source to describe
        }
        // Upstream's order of dependency (ShengBattmgr.c:154-158): the cable decides everything else,
        // `charging = external && status == 1`. chargingOf() below is the vendor's own CHARGING-vs-
        // NOT_CHARGING rule (smb5-lib.c:2129-2157), in which the enable mirror only ever gets to say
        // "inhibited"; it cannot say "charging" with no input, which is why it sits behind this term.
        const bool external = externalOf(s);
        const bool charging = external && chargingOf(s);
        const bool full = fullOf(s);
                /* P0 of the charging specification: one greppable line every tenth cycle (a 2 s cycle, so about every 20 s).
         * The same facts are in the #N row, but that row is one diagnostic dump per cycle; this line exists to be read
         * back out of the log-replay buffer after a run with a wall charger attached, when no host is on the port and
         * the BootLog text block - which prints once per boot - cannot carry it. Read-only, and the port name is
         * apsdName()'s own verdict, so a wrong name cannot come from here. */
        {
            static unsigned chargerTick;
            if (++chargerTick % 10u == 0u) {
                const char *port = (s.apsd < 0 || s.apsr < 0)
                    ? "?" : apsdName(static_cast<uint8_t>(s.apsd), static_cast<uint8_t>(s.apsr));
                kprintf("[charger] port=%s apsd=%x res=%x il=%d cfg=%d iclmax=%d applied=%d want=%d"
                        " flt=%d susp=%d rt=%x stage=%d en=%d ma=%d step=%u stv=%u ev=%u\n",
                        port, s.apsd, s.apsr, s.il, s.iclc, s.iclm, s.icl, s.want, s.flt, s.suspend,
                        s.rtRaw, s.stage, s.enable, s.ma, iclStep, iclStarveTicks, iclStarveEvents);
            }
        }

        if (has(s, kFieldTerminal)) {
            setBatteryInstalled(s.terminalMissing == 0);
            if (s.terminalMissing) {
                const OSSymbol *error = OSSymbol::withCString("BatteryMissing");
                if (error) { setErrorCondition(const_cast<OSSymbol *>(error)); error->release(); }
            }
        }
        // The three presence booleans go out on every cycle, which is what upstream does with them
        // (ShengBattery.cpp:96-98) on a snapshot where an unreported property decodes as false rather
        // than as "keep the last value" (ShengBattmgr.c:152-159). Gating them on their reads is the
        // defect being fixed: a cycle in which the charger block did not answer left the previous
        // ExternalConnected/IsCharging=true pair published, and the only thing that could clear it was
        // another answered cycle - the icon outlived the cable. The numbers keep the opposite rule, an
        // unanswered field stays out of the dictionary, because those are the ones that must not be
        // invented.
        setExternalConnected(external);
        setExternalChargeCapable(external);
        setIsCharging(charging);
        setPSFlag("FullyCharged", full);
        if (has(s, kFieldSoc)) {
            setCurrentCapacity(static_cast<unsigned>(s.soc));
            setMaxCapacity(100);
        }
        // Upstream's critical (ShengBattmgr.c:159): on the battery and at or under two percent.
        if (has(s, kFieldTerminal) && has(s, kFieldOnline) && has(s, kFieldSoc))
            setAtCriticalLevel(s.terminalMissing == 0 && !external && s.soc <= 2);
        // Time to empty and time to full both live in the gauge's interleaved SRAM, read through
        // fg_sram_read() (qpnp-fg-gen4.c:874-878, :913-917), which this file must not write. 0xffff is
        // not a sentinel of mine: it is upstream's own unknown for this key (ShengBattery.cpp:105-106).
        setTimeRemaining(0xffffu);
        if (has(s, kFieldV)) setVoltage(static_cast<unsigned>(s.mv));
        if (has(s, kFieldI)) {
            setAmperage(s.ma);
            // The telemetry daemons read InstantAmperage rather than Amperage; it is the same
            // measurement, which is why upstream publishes both (ShengBattery.cpp:118).
            setPSNumber("InstantAmperage", s.ma);
        }

        // Upstream's gate, same shape as ShengBattery.cpp:139 (`!published && !s.charge_known`): do
        // not put a power source in front of powerd before the gauge has actually answered for its
        // state of charge. With CurrentCapacity absent, iOS falls back to its own voltage-curve guess,
        // which is why the first boots of this port showed a different number every time.
        if (!published && !has(s, kFieldSoc)) return;
        if (!published) {
            published = true;
            registerService();
            native_battery_stats[0] = 4;
            kprintf("DbyBattery: published soc=%d mv=%d ma=%d plug=%d on=%d en=%d sus=%d st=%d\n",
                  s.soc, s.mv, s.ma, s.plug, s.online, s.enable, s.suspend, s.stage);
        }
        updateStatus();

        // Telling the registry is not telling the OS: updateStatus()'s message has no consumer in this
        // kernel (IOPMPowerSource.cpp:211 is the only sender, IOPM.h:865 the only other mention), and the
        // path that does reach userland is the root domain's AC branch, which posts
        // IOUserServer::powerSourceChanged() (IOPMrootDomain.cpp:8472, IOUserServer.cpp:5496-5509).
        // receivePowerNotification() queues onto pmPowerStateQueue (:8311) rather than doing the work on
        // this work loop, so the call is safe from the timer. Driven by presence, on an edge only.
        if (acTold != (external ? 1 : 0)) {
            IOPMrootDomain *root = getPMRootDomain();
            if (root) {
                root->receivePowerNotification(kIOPMSetACAdaptorConnected |
                                               (external ? kIOPMSetValue : 0u));
                acTold = external ? 1 : 0;
            }
        }

        // Upstream's indices (ShengBattery.cpp:34-37), re-pointed at this transport: [4] temperature,
        // [10] adapter type, [11] full mAh, [12] design mAh and [13] cycles are the five the header
        // says this path cannot read, so they stay -1 rather than taking a plausible value.
        // A 2 s cycle does not read the gauge numbers, and writing -1 over a measured one would make the
        // array disagree with the dictionary the UI is showing. Slots that were not read keep their value.
        if (has(s, kFieldSoc)) native_battery_stats[1] = s.soc;
        if (has(s, kFieldV)) native_battery_stats[2] = s.mv;
        if (has(s, kFieldI)) native_battery_stats[3] = s.ma;
        native_battery_stats[4] = -1;
        // Upstream's bit meanings unchanged (ShengBattery.cpp:131): present, external, charging, full,
        // notifications enabled. Bit 4 is 0 because no PMIC interrupt path reaches this service - the
        // periodic cycle is the only thing that refreshes it - and bit 2 is now the vendor's rule rather
        // than the stage window it used to restate.
        native_battery_stats[5] = (has(s, kFieldTerminal) && !s.terminalMissing)
            | (external ? 1 : 0) << 1
            | (charging ? 1 : 0) << 2
            | (full ? 1 : 0) << 3;
        native_battery_stats[6] = static_cast<int32_t>(samples);
        native_battery_stats[7] = static_cast<int32_t>(s.clean);
        native_battery_stats[8] = static_cast<int32_t>(s.timeouts | (s.errors << 16));
        native_battery_stats[9] = 0;     // no PMIC interrupt path is wired to this service yet
        native_battery_stats[10] = -1;
        native_battery_stats[11] = -1;
        native_battery_stats[12] = -1;
        native_battery_stats[13] = -1;
        // These two slots are board-local, not upstream's: [14] is shadow|range and [15] is
        // noApid|noMap, 16 bits per half, because what this transport refuses is more useful than the
        // dropped|ignored pair and the send-refusal count upstream puts here. BootLog.c's `[battery]`
        // row prints them as why/why2 so the labels say what the numbers are.
        native_battery_stats[14] = static_cast<int32_t>(countWhy(s, kWhyShadow) |
                                                        (countWhy(s, kWhyRange) << 16));
        native_battery_stats[15] = static_cast<int32_t>(countWhy(s, kWhyNoApid) |
                                                        (countWhy(s, kWhyNoMap) << 16));
    }

    static unsigned countWhy(const Sample &s, uint32_t reason) {
        unsigned n = 0;
        for (unsigned field = 0; field < kFieldCount; ++field) {
            if (s.why[field] == reason) ++n;
        }
        return n;
    }

    void setPSFlag(const char *key, bool value) {
        const OSSymbol *symbol = OSSymbol::withCString(key);
        if (symbol) setPSProperty(symbol, value ? kOSBooleanTrue : kOSBooleanFalse);
        OSSafeReleaseNULL(symbol);
    }

    void setPSNumber(const char *key, int64_t value) {
        const OSSymbol *symbol = OSSymbol::withCString(key);
        OSNumber *number = OSNumber::withNumber(static_cast<unsigned long long>(value), 32);
        if (symbol && number) setPSProperty(symbol, number);
        OSSafeReleaseNULL(number);
        OSSafeReleaseNULL(symbol);
    }

    // One line per sample, on the console this board already carries. Every field that did not answer
    // is named with its reason, so a missing number and a zero cannot be confused by a reader.
    // One row per cycle. `why=` is the reason byte of every field in table order, one hex digit each,
    // so 0000000000000000 is a cycle in which all sixteen fields answered; the named pairs after it
    // are only the fields that did not. The on/plug/en/sus/cfg/icl/flt/st/chg/full words are the
    // vendor's own status inputs and its answer, printed so a charging-icon judgement needs no second
    // instrument and a "why will it not charge" judgement needs no write.
    void logSample(const Sample &s, bool full) const {
        static const char *const names[kFieldCount] = {"soc", "v", "i", "plug", "on", "sus", "cfg",
                                                       "iclc", "iclm", "icl", "flt", "en", "health",
                                                       "stage", "term", "therm"};
        kprintf("DbyBattery: #%u tier=%d op=%d tx=%u clean=%u to=%u err=%u why=", samples,
              full ? 1 : 0,
              form >= 0 ? static_cast<int>(kOpForms[static_cast<unsigned>(form)].opcode) : -1, s.txns,
              s.clean, s.timeouts, s.errors);
        for (unsigned field = 0; field < kFieldCount; ++field) {
            kprintf("%x", static_cast<unsigned>(s.why[field]) & 0xfu);
        }
        kprintf(" soc=%d mv=%d ma=%d plug=%d on=%d sus=%d en=%d st=%d cold=%d hot=%d chg=%d full=%d"
                " cfg=0x%02x iclc=%d iclm=%d icl=%d flt=%d",
              s.soc, s.mv, s.ma, s.plug, s.online, s.suspend, s.enable, s.stage, s.cold, s.hot,
              chargingOf(s) ? 1 : 0, fullOf(s) ? 1 : 0, s.il, s.iclc, s.iclm, s.icl, s.flt);
        // The input-current half of the row, only when the write tier is on. want= is what this
        // service asked the source for, apsd/aprd are the two APS-D bytes decoded and raw, rt= is
        // USBIN INT_RT_STS in full, and step/good/ph/latch say where the controller is. ceiling/aicl0
        // are the measured limit and the pre-re-run copy of AICL_ICL_STATUS in mA, snk is the DAM field
        // of TYPE_C_SNK_STATUS (-1 unread), reran says the AICL re-run was issued, and ib+/ib- count
        // the sign of IBAT across the cycles, which is the outcome no write of ours produced.
        // w[...] is the
        // request channel's own tally: ops/ok/timeout/error plus the denials, which are the ownership
        // rule refusing us rather than the hardware misbehaving.
        if (iclWrite) {
            kprintf(" want=%d apst=%d aprd=0x%02x rt=0x%02x step=%u good=%u ph=%u latch=%d"
                    " ceiling=%d aicl0=%d snk=%d reran=%d ib+=%u ib-=%u"
                    " w[op=%d ops=%u ok=%u to=%u er=%u deny=%u]",
                  s.want, s.apsd, s.apsr < 0 ? 0xffu : static_cast<unsigned>(s.apsr),
                  s.rtRaw < 0 ? 0u : static_cast<unsigned>(s.rtRaw), iclStep, iclGood, iclPhase,
                  iclLocked ? 1 : 0, iclCeiling, iclAicl0, iclSnk, iclReran ? 1 : 0,
                  ibPos, ibNeg,
                  wForm >= 0 ? static_cast<int>(kWriteForms[static_cast<unsigned>(wForm)].opcode)
                             : -1,
                  s.wOps, s.wOk, s.wTimeouts, s.wErrors, s.wDenied);
        }
        for (unsigned field = 0; field < kFieldCount; ++field) {
            if (s.why[field] == kWhyOk) continue;
            kprintf(" %s=%u", names[field], static_cast<unsigned>(s.why[field]));
        }
        kprintf("\n");
    }

    // ---- the tables: which APID carries which peripheral ------------------------------------------
    //
    // The scan bound is the vendor driver's, not a guess: pmic_arb_read_apid_map_v5 stops when the
    // computed offset leaves the mapped window (spmi-pmic-arb.c:910-912) and core_size is the DT `reg`
    // size (:1200). With a 0x1100-byte core window and the v5 base of 0x900 that is
    // (0x1100-0x900)/4 = 512 entries, which is also PMIC_ARB_MAX_PERIPHS (:92), so both bounds are
    // derived and the smaller of the two is what the loop uses.
    bool census() {
        for (unsigned i = 0; i < kApidTable; ++i) {
            apid[i] = -1;
            writeEe[i] = 0xffu;   // unknown until the ownership table answers for this channel
        }
        volatile uint32_t *core = mapWindow(kCoreBase, kCoreSize, &coreMap);
        if (!core) {
            kprintf("DbyBattery: no core window at 0x%x\n", static_cast<unsigned>(kCoreBase));
            return false;
        }
        // Identity first: a window that answers garbage never gets a second window mapped and never
        // gets a table walked. A zero read (window not answering) and 0xffffffff (dead bus) are both
        // outside the v5 range, which is the point of the test.
        const uint32_t version = rd32(reinterpret_cast<uintptr_t>(core), kRegVersion);
        if (version < kVersionV5Min || version >= kVersionMaxExclusive) {
            kprintf("DbyBattery: arbiter version %08x is not v5, stopping\n", version);
            return false;
        }
        volatile uint32_t *cnfg = mapWindow(kCnfgBase, kCnfgSize, &cnfgMap);
        if (!cnfg) kprintf("DbyBattery: cnfg window unreadable, ownership not reported\n");

        unsigned entries = static_cast<unsigned>((kCoreSize - kApidMapBase) / 4u);
        if (entries > kMaxApids) entries = kMaxApids;
        unsigned usid2 = 0, own = 0, irqOwner = 0, fgWriteEe = 0, fgIrq = 0;
        for (unsigned i = 0; i < entries; ++i) {
            const uint32_t map = rd32(reinterpret_cast<uintptr_t>(core), kApidMapBase + 4u * i);
            if (!map) continue;                                       // spmi-pmic-arb.c:915-916
            const uint32_t ppid = (map >> kPpidShift) & kPpidMask;    // :917
            if ((ppid >> 8) != kPmicUsid) continue;
            ++usid2;
            const unsigned irq = (map & kApidIrqOwnerBit) ? 1u : 0u;  // :46 / :918
            if (irq) ++irqOwner;
            int owner = -1;
            if (cnfg) {
                owner = static_cast<int>(rd32(reinterpret_cast<uintptr_t>(cnfg),
                                             kOwnershipBase + 4u * i) & kWriteEeMask);  // :920-922
            }
            // One channel per peripheral id: this EE's own if there is one, else the first mapping,
            // which is what "First PPID mapping or one for this EE" (:930-932) comes down to when a
            // single EE is asking. The ownership word is why a transaction can come back DENIED: a
            // non-zero value means another EE wrote the table for this channel.
            const unsigned periph = ppid & 0xffu;
            if (periph < kApidTable && (apid[periph] < 0 || owner == static_cast<int>(kOwnEe))) {
                apid[periph] = static_cast<int>(i);
                writeEe[periph] = owner < 0 ? 0xffu : static_cast<unsigned>(owner);
                if (owner == static_cast<int>(kOwnEe)) ++own;
                if (ppid == kPpidFgSoc) { fgWriteEe = owner < 0 ? 0xffu : static_cast<unsigned>(owner);
                                          fgIrq = irq; }
            }
        }
        // usbwe/miscwe are the two write-owner cells this boot consumes: whether the request channel
        // for the USBIN block and the one for the MISC block belong to this EE. Anything other than
        // ee0 there is spmi-pmic-arb.c's -EPERM (:1007-1011) and this file will not fight it.
        kprintf("DbyBattery: arb=%08x slots=%u usid2=%u ee%u-owned=%u irq-owner=%u fg[wee=%u iq=%u] "
              "chgr=%d dcdc=%d usb=%d pdet=%d info=%d usbwe=%u misc=%d miscwe=%u\n",
              version, entries, usid2, kOwnEe, own, irqOwner, fgWriteEe, fgIrq,
              apid[kPpidChgr & 0xffu], apid[kPpidDcdc & 0xffu], apid[kPpidUsb & 0xffu],
              apid[kPpidPdet & 0xffu], apid[kPpidFgInfo & 0xffu],
              static_cast<unsigned>(writeEe[kPpidUsb & 0xffu]), apid[kPpidMisc & 0xffu],
              static_cast<unsigned>(writeEe[kPpidMisc & 0xffu]));
        // This is only the selected numeric USID-2 PPID peripheral -> APID / write-EE map already
        // collected above. It assigns no function to an unrecognized peripheral and does not include
        // duplicate APID entries that the selection rule discarded.
        kprintf("DbyBattery: usid2map=");
        bool firstMap = true;
        for (unsigned periph = 0; periph < kApidTable; ++periph) {
            if (apid[periph] < 0) continue;
            kprintf("%s0x%02x:%d/ee=0x%02x", firstMap ? "" : ",", periph, apid[periph],
                  writeEe[periph]);
            firstMap = false;
        }
        if (firstMap) kprintf("none");
        kprintf("\n");
        if (usid2 == 0) {
            kprintf("DbyBattery: no APID for USID 2: the battery PMIC is invisible to this EE\n");
            return false;
        }
        if (apid[kPpidFgSoc & 0xffu] < 0 && apid[kPpidChgr & 0xffu] < 0) {
            kprintf("DbyBattery: USID 2 is mapped but neither the gauge nor the charger has a channel\n");
            return false;
        }
        obs = mapWindow(kObsBase, kObsSize, &obsMap);
        if (!obs) {
            kprintf("DbyBattery: observer window did not map, no transaction can be issued\n");
            return false;
        }
        // One read-only probe of this unit's PD PHY node (`qcom,usb-pdphy@1700`, peripheral 0x17).
        // It runs once, here, because the observer engine is mapped by now and the sample loop must
        // not grow a transaction per cycle. A byte that does not answer prints -1 and its reason,
        // never 0: an unanswered register is unknown, and this file has no basis to pretend
        // otherwise. The three bytes are the ones whose reads are known harmless; see the note at
        // the constants for why RX_STATUS, the FIFO window and (outside the dby-pd=1 watch) the
        // RX_ACKNOWLEDGE token are excluded. This probe stays three bytes whatever that gate says.
        {
            Sample probe = {};
            static const uint8_t kPdRegs[3] = {kAdPdMsgConfig, kAdPdTxControl, kAdPdEnControl};
            static const char *const kPdNames[3] = {"msgcfg", "txctl", "enctl"};
            kprintf("DbyBattery: pdphy apid=%d", apid[kPpidPdphy & 0xffu]);
            for (unsigned i = 0; i < 3; ++i) {
                uint8_t v = 0;
                const int why = static_cast<int>(readByte(kPpidPdphy, kPdRegs[i], &v, probe));
                if (why == static_cast<int>(kWhyOk)) kprintf(" %s=0x%02x", kPdNames[i], v);
                else kprintf(" %s=-1(why=%d)", kPdNames[i], why);
            }
            kprintf("\n");
        }
        return true;
    }

    // ---- the periodic report -------------------------------------------------------------------------
    //
    // Why a timer and not a thread of its own, which is the first question this design has to answer.
    // This file owns no thread: every periodic thing in it is an IOTimerEventSource on IOKit's shared
    // work loop, and the two sample timers have run that way since the file existed. A report thread
    // would issue SPMI transactions CONCURRENTLY with those timers on the same observer channel, and
    // spmiAttempt() writes one command word and polls one STATUS register with no lock anywhere (see
    // kPolls): two threads interleaving there would corrupt the samples this report exists to describe.
    // The work loop serialises the report against both sample timers for free, which is what "holds no
    // lock" has to mean here, and the report sleeps in the timer rather than in a thread. The price is
    // that the work must stay short - eleven register reads and at most one write, the same order as one
    // sample(false) cycle that already runs every two seconds on this same loop.
    //
    // It starts after the probe, because that is when there is something to report, and repeats every
    // kReportMs until the machine goes down. One report is a header, the whole event table, one charger
    // line, one watchdog line, and - only once, after an unplug - the deferred 0x1370 restore. About
    // 1.8 KB in the worst case (40 event rows, kPdEvMax), 60 s apart, plus the one stage row the end of
    // the function writes.
    //
    // Nothing here is written back into the published sample: a report is an observation of the same
    // registers at a moment the sample loop is not looking, so it gets its own Sample and its own
    // tallies, and a report can never make a healthy 2 s cycle look deaf.
    static unsigned repU(int v) { return v < 0 ? 0xffffffffu : static_cast<unsigned>(v); }
    // The panel row's width guarantee, as a clamp rather than a hope. BootProgress.c prints one entry
    // as "stage: %.106s" into a BP_COLS == 120 row, so a line of at most 100 characters can never be
    // cut - and three of that line's fields are counters whose width is not fixed by their type. rt is
    // one digit by construction (0..5, the PdRt enum), while rx and pl are "since the last report" and
    // are therefore bounded by the number of 2 s ticks in a minute (30) - but a reader should not have
    // to know either of those to trust that the row is whole, so the row is what is bounded here.
    static unsigned repC3(unsigned v) { return v > 999u ? 999u : v; }

    void pdReport() {
        Sample s = {};
        const unsigned t = pdUpSec();
        kprintf("DbyBattery: rep t=%us events=%u contract=%u pdreq=%u\n", t, pdEvCount,
                pdContract ? 1u : 0u, pdReqCount);
        for (unsigned i = 0; i < pdEvCount; ++i)
            kprintf("DbyBattery: ev %u at=%us code=%u a=%u b=%u n=%u\n", i + 1u, pdEv[i].at,
                    pdEv[i].code, pdEv[i].a, pdEv[i].b, pdEv[i].n);
        if (pdEvDropped != 0u)
            kprintf("DbyBattery: ev full dropped=%u kept=%u\n", pdEvDropped,
                    static_cast<unsigned>(kPdEvMax));

        // The charger line. Every field is a register this file already reads - the report adds no read
        // surface of its own - and VADC (ppid 0x231) is deliberately absent: this tree's evidence is
        // that it has no free-run mode, so a VBUS measurement would need the 0x42..0x47 conversion
        // sequence, i.e. a write surface this round does not open. CHGR 0x1006/0x100D/0x1042 are the
        // same bytes the 2 s sample reads, and 0x1106/0x1108 are the same ceiling pair the input-current
        // controller judges, so the line and the controller can never describe different hardware.
        bool readsOk = true;
        uint32_t raw = 0;
        int vbatMv = -1;
        if (readPair16(kPpidFgInfo, kAdVbatt0, kAdVbatt1, kAdVbattCp0, kAdVbattCp1, &raw, s) ==
            kWhyOk) {
            const int mv = static_cast<int>(static_cast<uint64_t>(raw) * kVoltNum / kVoltDen);
            if (mv >= kVoltMinMv && mv <= kVoltMaxMv) vbatMv = mv;
            else readsOk = false;
        } else readsOk = false;
        int ibatMa = -1;
        if (readPair16(kPpidFgInfo, kAdIbat0, kAdIbat1, kAdIbatCp0, kAdIbatCp1, &raw, s) ==
            kWhyOk) {
            int32_t signedRaw = static_cast<int32_t>(raw);
            if (signedRaw & 0x8000) signedRaw -= 0x10000;              // sign_extend32(raw, 15)
            const int ma = static_cast<int>(static_cast<int64_t>(signedRaw) * kCurrNum / kCurrDen);
            if (ma >= -kCurrMaxMa && ma <= kCurrMaxMa) ibatMa = ma;
            else readsOk = false;
        } else readsOk = false;
        const int iclMaxMa = statusMa(kPpidDcdc, kAdIclMax, s);
        const int aiclMa = statusMa(kPpidDcdc, kAdIclStatus, s);
        uint8_t chg1 = 0xff, chg7 = 0xff, usbin = 0xff, chgen = 0xff;
        if (readByte(kPpidChgr, kAdChgSts1, &chg1, s) != kWhyOk) readsOk = false;
        if (readByte(kPpidChgr, kAdChgSts7, &chg7, s) != kWhyOk) readsOk = false;
        if (readByte(kPpidUsb, kAdIntRtSts, &usbin, s) != kWhyOk) readsOk = false;
        if (readByte(kPpidChgr, kAdChgEn, &chgen, s) != kWhyOk) readsOk = false;
        // The three bytes the charger-side write leaves behind are read back only once something has
        // been written. Before the first arm they hold the firmware's state and not this file's, and
        // 0xff says "nothing was written" more honestly than their current value would.
        //
        // chgRollbackPending AND chgEverArmed belong in that condition since r21, for the same reason as
        // each other: 0x1344 has to be observed exactly while this file may own it. A rollback that
        // failed leaves chgArmed false with the permission possibly still standing, and a rollback that
        // succeeded leaves chgArmed false as well - the allow= column below is how a reader tells those
        // two apart, so the read has to outlive the flag that used to gate it.
        uint8_t iclCfg = 0xff, override = 0xff, allow = 0xff;
        if (chgArmed || chgRestoreIcl || chgRollbackPending || chgEverArmed) {
            if (readByte(kPpidUsb, kAdUsbinIclCfg, &iclCfg, s) != kWhyOk) readsOk = false;
            if (readByte(kPpidUsb, kAdCmdIclOverride, &override, s) != kWhyOk) readsOk = false;
            if (readByte(kPpidUsb, kAdUsbinAllow9v, &allow, s) != kWhyOk) readsOk = false;
        }
        kprintf("DbyBattery: chg ibat=%dmA vbat=%umV icl_max=%umA aicl=%umA chgsts1=0x%02x "
                "chgsts7=0x%02x usbin_int=0x%02x chgen=0x%02x icl_cfg=0x%02x override=0x%02x "
                "allow=0x%02x\n", ibatMa, repU(vbatMv), repU(iclMaxMa), repU(aiclMa),
                static_cast<unsigned>(chg1), static_cast<unsigned>(chg7),
                static_cast<unsigned>(usbin), static_cast<unsigned>(chgen),
                static_cast<unsigned>(iclCfg), static_cast<unsigned>(override),
                static_cast<unsigned>(allow));

        // ---- the last resort: one teardown attempt per report, only while a give-up stands ----------
        // The 2 s tier stops writing after kChgRollRetryMax, and r21 left it at that: a teardown that
        // never landed kept 0x1344 = 0x02 (or a half-restored 0x1342/0x1366) with nothing left in the
        // file that would try again until a cable moved, so the only way out of a failed teardown was a
        // physical one. This is the other exit, and it is deliberately the slowest tier in the file:
        // once a minute, at most, and only while chgRollGiveUp stands, i.e. only while a teardown this
        // file owes is still owed.
        //
        // It is NOT the "timer-only PMIC write" the record forbids. It runs on an observed state, the
        // same way the deferred 0x1370 restore below does and for the same reason - and it moves in the
        // safe direction only: 0x1344 to 0x00, 0x1342 to 0x00, 0x1366 to bit0 = 1. A store that lands
        // clears the give-up and refunds the 2 s tier's budget (pdChargerRollback()); a store that does
        // not leaves the give-up standing and is tried again next minute. Nothing here can raise a
        // limit, and it cannot reach a live contract either: chgRollGiveUp is only ever set by a failed
        // teardown, and any arm that completes clears it, so a contract that is actually armed cannot be
        // standing behind this flag. pdContract is deliberately NOT part of the condition - it is the
        // WIRE's flag, not the charger's, and nothing clears it when a cable leaves (only a Hard Reset
        // does), so gating on it would have blocked this retry in exactly the case that needs it: an
        // unplug whose rollback did not land.
        if (chgRollGiveUp && chgEverArmed) {
            const bool landed = pdChargerRollback(s);
            kprintf("DbyBattery: chg roll slow retry ok=%d allow=0x%02x\n",
                    landed ? 1 : 0, static_cast<unsigned>(allow));
            if (!landed) pdEvent(kPdEvChgAbort, 9u, chgRollbackTries);
        }

        // The watchdog. porting.toml records the rule this pet answers to in the words it was raised in:
        // do not add a timer-only PMIC write. So the pet goes out only when this cycle holds all of:
        // a report has answered every read at least once, the MISC write channel is this EE's, USBIN says
        // a cable is in, the charge-enable byte is one of the two values the authorisation names for it,
        // the temperature byte answered and the battery is not reporting itself too hot, 0x1344 is not
        // standing with no contract behind it - plus the spacing, which has its own constant since r21.
        //
        // "AT LEAST ONCE" IS THE r21 CORRECTION, and it is not a slackening of the safety conditions.
        // r20 required THIS cycle's reads to all answer, and the pet rides on the report: one failed read
        // skipped the pet for a full 60 s, so the run that skipped twice left the watchdog unfed for
        // 180 s against the cutoff porting.toml records near 128 s (review item F4). What is relaxed is
        // the completeness of the DIAGNOSTIC reads - the gauge pair, the two ceiling bytes, 0x1006 - a
        // failure in which says nothing about whether the charger may be fed. The three bytes a pet
        // actually depends on are still demanded from THIS cycle: the cable bit, the enable byte and the
        // temperature byte each have their own way of failing below, so an unreadable board never pets.
        // The failures are still counted (wdReadFails, printed on the row), because "relaxed" must not
        // become "unobserved".
        //
        // TEMPERATURE IS THE CONDITION r19 DID NOT HAVE, and it is the one that matters most to a
        // watchdog: the firmware watchdog is the last thing that stops a charge the PMIC's own
        // protection no longer stops, so a hot battery is exactly the cycle that must not be fed. It is
        // read from the SAME byte this report already took for its health field (0x160D, TOO_HOT bit 3,
        // decoded by kTempTooHotBit - the constant the 2 s sample uses for s.hot), so the gate costs no
        // transaction and can never disagree with the sample. There is no raw temperature read anywhere
        // in this file to use instead: this board's gauge, charger and PMIC expose health bits, not
        // degrees, so the threshold is the PMIC's own and is inherited rather than invented here.
        // Voltage and the FULL policy are still deliberately NOT conditions - the same-model Linux
        // port's README lists a temperature gate among them, which is now the one this file has.
        //
        // A cycle that does not qualify is counted, and its reason enters the event table only when the
        // reason CHANGES - a skip reason repeating every report would fill the table with one row and
        // push the PD events out, which is the failure this table was built to prevent.
        // Reasons: 1 no report has ever completed its reads (or the temperature byte did not answer),
        // 2 no cable, 3 the enable byte is not 0x00/0x01, 4 the MISC channel is not this EE's,
        // 5 the spacing is not met yet, 6 the write was refused, 7 the battery reports TOO_HOT,
        // 8 the 9 V permission is standing with no contract behind it. 8 is r21's: it is the state a
        // failed rollback leaves, and a pet is exactly what would keep a charger alive behind it.
        const bool usbIn = usbin != 0xffu && ((usbin >> kUsbinPlugBit) & 0x01u) != 0u;
        const bool enLegal = chgen == 0x00u || chgen == 0x01u;
        const bool regmap = apid[kPpidMisc & 0xffu] >= 0 && writeEe[kPpidMisc & 0xffu] == kOwnEe;
        const uint64_t now = mach_absolute_time();
        uint64_t sinceNs = 0;
        absolutetime_to_nanoseconds(now - wdLastPetAt, &sinceNs);
        // kPetIntervalMs, not kReportMs: the spacing is the authorisation's floor and not the report's
        // period, so a report skipped for reasons of its own cannot starve the pet (see kPetIntervalMs).
        const bool due = wdLastPetAt == 0 || sinceNs >= static_cast<uint64_t>(kPetIntervalMs) * 1000000ull;
        // The temperature verdict, taken from the byte the health field above already read. chg7 is
        // 0xff only when its read failed, and that is a DIFFERENT answer from "not hot": an unknown
        // temperature is a reason not to pet, which is why tempKnown is its own term below rather than
        // being folded into tooHot. The threshold is the PMIC's own health bit, as the paragraph above
        // explains - nothing here invents a degree.
        const bool tempKnown = chg7 != 0xffu;
        const bool tooHot = tempKnown && ((chg7 >> kTempTooHotBit) & 0x01u) != 0u;
        // The read verdicts. readsOk is this cycle's; wdReadsOkSeen is the sticky one the gate uses, and
        // wdReadFails is what keeps the relaxation observable.
        if (readsOk) wdReadsOkSeen = true;
        else ++wdReadFails;
        // 8: the 9 V permission standing while nothing is armed. chgEverArmed keeps a value the firmware
        // wrote out of this verdict, and allow is 0xff unless the three charger bytes were read at all -
        // which is "unknown", not 0x02.
        const bool allowStanding = chgEverArmed && allow == 0x02u && !chgArmed;
        // ...AND REASON 8 IS ONLY WORTH REFUSING THE PET WHILE THIS FILE CAN STILL TAKE THE BYTE DOWN.
        // r21 refused for as long as the byte stood, which after a give-up was the rest of the boot: the
        // watchdog then bit at ~128 s, charging stopped and only a replug brought it back. Two facts
        // make that a bad trade, and both are the record's own:
        //   - what 0x1344 = 0x02 MEANS is borrowed, not measured (see kAdUsbinAllow9v: no vendor driver
        //     in this tree names the address, and it had never been written on this unit before this
        //     round), while the bite's cost is recorded;
        //   - the pet changes nothing about the byte. It keeps the charger alive exactly as the PMIC is
        //     already configured; it raises no limit and enables no path. The wire either holds 0x02 or
        //     it does not, and withholding the pet does not take it down - the retry does.
        // So the refusal is kept where it is actionable: while the 2 s tier still has budget, i.e. for
        // at most kChgRollRetryMax x 2 s, which is far inside the cutoff even stacked on one report's
        // own spacing. Once the tier has given up, refusing can only guarantee the bite, so the gate is
        // released and the one action that CAN still change the byte - pdReport()'s slow retry below -
        // takes over. The state itself never stops being visible: the allow= column keeps showing it,
        // the gave-up row is in the event table (a = 11), and this skip reason returns the moment a new
        // episode gives the file a budget again.
        const bool allowStuck = allowStanding && !chgRollGiveUp;
        unsigned skip = 0;
        if (!wdReadsOkSeen || !tempKnown) skip = 1;
        else if (!regmap) skip = 4;
        else if (!usbIn) skip = 2;
        else if (!enLegal) skip = 3;
        else if (tooHot) skip = 7;
        else if (allowStuck) skip = 8;
        else if (!due) skip = 5;
        if (skip != 0) {
            ++wdSkips;
            if (wdSkipWhy != skip) {
                wdSkipWhy = skip;
                pdEvent(kPdEvPetSkip, skip, 0u);
            }
        } else {
            // writeByte, not maskedWrite, and the reason is the register rather than a shortcut: 0x1643
            // is a STROBE, and the authorisation names the whole byte (0x01). A read-modify-write would
            // put a read of a strobe on the wire - a byte whose read side nothing here has measured -
            // and could carry back bits of somebody else's function. The gate above is what makes the
            // blind store safe: the address is the authorisation's, the value is the authorisation's,
            // the channel is this EE's, and the cycle that sends it is a cycle whose cable, enable and
            // temperature bytes all answered - the three a pet actually depends on.
            const int petRc = writeByte(kPpidMisc, kAdWdPet, 0x01u, s);
            wdLastRc = petRc;
            if (petRc == 0) {
                ++wdPets;
                wdLastPetAt = now;
                wdSkipWhy = 0;
            } else {
                ++wdSkips;
                if (wdSkipWhy != 6u) {
                    wdSkipWhy = 6u;
                    pdEvent(kPdEvPetSkip, 6u, static_cast<unsigned>(petRc));
                }
            }
        }
        // rf is the count of reports whose reads did not all answer. It is the term that keeps the
        // relaxed read gate honest: a board whose gauge stopped answering shows a climbing rf while the
        // pet keeps going, and a reader can then see that the relaxation is what is happening rather
        // than a healthy board.
        kprintf("DbyBattery: wd pets=%u skips=%u skip=%u rc=%d rf=%u\n", wdPets, wdSkips, wdSkipWhy,
                wdLastRc, wdReadFails);

        // The deferred last rollback step, and the only place in the file that can take it: the
        // authorisation puts 0x1370 back only once the cable is out, and this is the code that reads
        // the port's presence bit long after the boot. A cable that is still in leaves the flag
        // standing, so the restore happens on the first report after the unplug and never on a guess.
        if (chgRestoreIcl && usbin != 0xffu && !usbIn) {
            const int rrc = maskedWrite(kPpidUsb, kAdUsbinIclCfg, 0xFFu, kIclRestore, s);
            kprintf("DbyBattery: chg roll step=4 reg=0x1370 val=0x%02x rc=%d cable=out\n",
                    static_cast<unsigned>(kIclRestore), rrc);
            pdEvent(kPdEvChgRoll, 4u, rrc == 0 ? 0u : static_cast<unsigned>(rrc));
            if (rrc == 0) chgRestoreIcl = false;
        }

        // The panel's stage row, and why this is not one more kprintf. The r11b run on the tablet
        // (rounds=345 uptime=689s, pd=1 pdphy_watch=1, no "report timer refused") showed every
        // timestamped line - console and SHLOG message block alike, 1807 of them - falling between
        // uptime 20 s and 42 s while the diagnostic page kept redrawing once a second for the whole
        // eleven and a half minutes. From about 42 s the only channel still moving is the page's stage
        // block (rows 5..11, written by boot_progress_stage()) together with the SHLOG writer that
        // archives the page into a slot every 2 s. One compact line per report therefore lands where the
        // console no longer does, and the field order is a contract because the reader is a script:
        //     pdchg t=%us ctr=%u rt=%u rx=%u pl=%u req=%u ib=%d chg=%02x cl=%02x al=%02x ev=%u
        // t is uptime, ctr whether a contract exists, req the Requests stored, ib the battery current
        // in mA with its sign, ev the event rows. chg/cl/al are the three bytes the charger-side write
        // leaves behind - 0x1042, 0x1370 and 0x1344 as read at the top of this report - and stay 0xff
        // until chgArmed or chgRestoreIcl makes those reads happen at all, which is the same "nothing
        // was written" 0xff the chg line above prints. ib is that same line's ibat and prints -1 when
        // the pair did not answer, because %d has no 0xff and a byte that was never measured must not
        // read as one.
        //
        // THE THREE RUNTIME-TIER FIELDS, and why the row needed them at all: until the tier existed
        // there was nothing after startService() that could consume a frame, so a row that said
        // contract=0 was indistinguishable from a row printed by a machine whose receive path was dead.
        // These three make "the tier is running" a number instead of an inference.
        //   rt  the runtime state machine's state (PdRt above the class), 0..5. 0 is off, 1 no cable,
        //       3 waiting for caps, 4 a Request out, 5 a live contract. A reader that sees 3 forever on
        //       a board with a PD source has found the defect without a console at all.
        //   rx  frames this tier CONSUMED since the previous report. It advances on any token, including
        //       one whose take failed - the token was there either way. 0 across two reports with a
        //       cable in is "the receiver is not being fed", which is a different answer from "the
        //       source has nothing to say" only because pl and rt are on the same row.
        //   pl  plug EDGES since the previous report, in either direction. Two replug cycles in a
        //       minute read as 4; a cable that never moved reads as 0.
        // Both counters are reset at the end of this function, so they are "since the last report" and
        // not boot totals: a boot total looks identical on a live board and on one whose receiver died
        // at 20 s. The export blob below carries the same numbers uncapped.
        //
        // WHY THEY SIT THIRD AND NOT LAST (r27, and this is the whole point of the move). The panel
        // does not see this row whole: BootProgress.c stamps a stage entry as "pid=%d %.31s %.70s"
        // (BootProgress.c:688) and draws it as "stage: %.106s" (BootProgress.c:295), so exactly SEVENTY
        // characters of this format reach the panel - the remainder exists only in the export blob.
        // r26 appended rt/rx/pl after ev, which on a report at 689 s put them at characters 58..73,
        // and at 81..99 for a row with every field at its format maximum: cut, i.e. the one thing the
        // three fields exist to prove was the one thing the panel could not show. Moving them to just
        // before ev (the other candidate) fixes the typical row - 52..67 - but not a five-digit uptime
        // with a three-digit req and a five-character ib, where pl lands on 69..75. Only a position
        // whose prefix is BOUNDED survives every row, and the bounded prefix here is the tag, t and
        // ctr - t is an unsigned printed in at most ten digits and ctr is one digit. So:
        //     rt   characters 19..23 on the r11b report (t=689 s, ctr=1), 26..30 at t's ten-digit max
        //     rx   24..29 on that report, 31..37 at the maximum (three digits, repC3()'s ceiling)
        //     pl   30..34 on that report, 38..44 at the maximum
        // i.e. 26 characters of margin against the 70 the panel shows, for every value the earlier
        // fields can take. Everything after them keeps its r26 order among itself, so a reader that
        // parses name=value pairs only has to know that these three moved - and the fields that CAN be
        // cut (cl, al, ev) are the ones whose numbers also appear on the chg, wd and chg arm rows.
        //
        // pdQuiet cannot be open here, which is what makes the call safe to place on this path at all.
        // It brackets only pdAnswerFrame(), whose callers are pdphyListen() and its tail - all of them
        // reached from startService() on the boot thread, before the report timer is armed (:4373), and
        // every path this file runs afterwards is one of the three IOTimerEventSources, none of which
        // takes a frame. The call is on the report path and nowhere else.
        {
            // 101, and the number is the guarantee rather than a guess: BootProgress.c prints a ring
            // entry as "stage: %.106s" into a BP_COLS == 120 row, so 100 characters always fit with the
            // wrapper (the RING keeps all 100; the PANEL shows only the 70 the pid/name stamp leaves,
            // per the note above). The longest line this format can produce, with every field at its
            // maximum (t and req at ten digits, ib at the int's -2147483648, the three bytes at 0xff, ev at
            // kPdEvMax = 40, rt at one digit and rx/pl at the repC3() ceiling), is 99 characters:
            //   6 "pdchg " + 5 " rt=" + 7 " rx=" + 7 " pl=" + 13 "t=" + "s" + 6 " ctr=" + 15 " req=" +
            //   15 " ib=" + 7 " chg=" + 6 " cl=" + 6 " al=" + 6 " ev=" = 99,
            // so snprintf writes 99 and the clamp never fires a second time, and no reader is ever
            // handed half a row. The margin is one character on purpose: it is the smallest buffer
            // that covers the worst case with the NUL, and repC3() is what keeps the case finite.
            char line[101];
            snprintf(line, sizeof line,
                     "pdchg t=%us ctr=%u rt=%u rx=%u pl=%u req=%u ib=%d chg=%02x cl=%02x al=%02x ev=%u",
                     t, pdContract ? 1u : 0u, pdRtState, repC3(pdRtFrames), repC3(pdRtPlugs),
                     pdReqCount, ibatMa, static_cast<unsigned>(chgen),
                     static_cast<unsigned>(iclCfg), static_cast<unsigned>(allow), pdEvCount);
            if (&boot_progress_stage) boot_progress_stage(line);
        }

        // The export row, and why the stage row above is not enough on its own. The r17 run read the
        // slot ring back over 128 slots (256 s) and found no pdchg row at all: boot_progress_stage()
        // keeps six entries (BP_HISTORY), the boot writes enough stage rows to flush that ring long
        // before the 2 s archive, and a 60 s report therefore leaves no trace past the first minute.
        // The channel the tree already provides for this case is boot_log_export_put(): it writes a
        // blob into the export region below the log window, the writer's next header names it, and the
        // next boot's replay prints its rows back (package/BootLog.c, "PDR1"). Every field is one this
        // report has already read - cs is chg1 (0x1006) and vb is vbatMv, both from the top of this
        // function - so the export opens no new register access, and it runs after every existing row,
        // so no output order or format above it changes. The generation counts from 1 (0 is refused)
        // and may wrap; one piece, so offset is 0 and total is the blob's length.
        {
            static uint32_t exportGen = 0, exportFails = 0;
            // 256, NOT 200: r33's three receiver bytes (mc=/en=/wr=) added 23 characters to the widest
            // row the format can produce, which took it to 199 of the old 200 - inside the guard but by
            // one byte, and "the guard happens to hold" is not a property worth shipping. The reader
            // accepts any row shorter than the replay budget (BootLog.c caps a row at 900 bytes and the
            // export read at 16 blocks), so a wider buffer costs nothing and removes the arithmetic.
            char blob[256];
            // The three runtime-tier fields are carried here UNCAPPED, and that is the second half of
            // the panel row's repC3() compromise: the panel has 100 characters and a reader that stops
            // at ev, this blob has 256 bytes and no reader that predates it, so the exact counters live
            // here. ITS ORDER IS DELIBERATELY NOT THE PANEL'S (r27): nothing truncates this row, so the
            // three have no reason to move, and this region is REPLAYED ACROSS BOOTS - the blobs
            // already written to this tablet carry them after ev, and a replay that printed one format
            // in two orders would be exactly the defect "the reader is a script" exists to prevent.
            // Both rows are name=value pairs, so one reader takes either.
            //
            // r32 APPENDS fh0..fh3 AND MOVES NOTHING ELSE. The four are the episode's most recent tokens
            // as raw headers, oldest first (kPdRtFhMax's note), and they go AFTER pl rather than beside
            // rt/rx/pl for the reason above: this region is replayed across boots, every blob already on
            // this tablet ends at pl, and a format that inserted fields in the middle would read one
            // position under two meanings depending on which boot wrote it.
            //
            // THE LENGTH, COMPUTED RATHER THAN HOPED FOR (the guard below is n + 1 < sizeof blob, which
            // is 256 since r33). r33 APPENDED mc=/en=/wr= after fh3, so add its 23 characters - eight for
            // " mc=0x" plus two hex, eight for " en=0x" plus two hex, and seven for " wr=" plus the widest
            // value %u can be fed here (0xff writes 255) - to the 175 below: 198, plus the NUL, 199 of a
            // 200-byte buffer had it stayed at 200. That is why the buffer grew; the arithmetic below is
            // left standing for the fields it describes.
            //
            // r34 APPENDS rf=0x%02x AFTER wr=, the same way and for the same reason: six characters for
            // " rf=0x" plus two hex and no wider case, because kPdRw takes six bits. 175 + 23 + 8 = 206 of
            // 256 with the NUL, so the buffer does not move again this round.
            // Widest row the format can produce, sum of the literals plus each field at its type's maximum:
            //   literals 57  = "PDR1 t=" 7, " ctr=" 5, " req=" 5, " ib=" 4, " chg=" 5, " cl=" 4, " al=" 3,
            //                  " cs=" 4, " vb=" 4, " ev=" 4, " rt=" 4, " rx=" 4, " pl=" 4
            //   fields  73  = t 10, ctr 1, req 10, ib 11 (-2147483648), chg/cl/al/cs 2 each, vb 10,
            //                  ev 2 (kPdEvMax is 40), rt 1, rx 10, pl 10      -> 131 without the new ones
            //   fh      44  = four " fhN=0x" plus four hex digits each, and %04x has no wider case
            // i.e. 175 + the NUL = 176, 24 bytes inside the buffer - and 183 + 1 even if ev somehow
            // reached ten digits, so the guard is not resting on ev's cap.
            uint16_t fh[kPdRtFhExport];
            for (unsigned i = 0; i < kPdRtFhExport; ++i) {
                // Oldest of the four first: back=3 is three entries behind the newest.
                const unsigned back = kPdRtFhExport - 1u - i;
                fh[i] = static_cast<uint16_t>(
                    pdRtFhUsed > back
                        ? pdRtFh[(pdRtFhNext + kPdRtFhMax - 1u - back) & (kPdRtFhMax - 1u)]
                        : kPdRtFhNone);
            }
            const int n = snprintf(blob, sizeof blob,
                                   "PDR1 t=%u ctr=%u req=%u ib=%d chg=%02x cl=%02x al=%02x cs=%02x vb=%u "
                                   "ev=%u rt=%u rx=%u pl=%u fh0=0x%04x fh1=0x%04x fh2=0x%04x fh3=0x%04x "
                                   "mc=0x%02x en=0x%02x wr=%u rf=0x%02x",
                                   t, pdContract ? 1u : 0u, pdReqCount, ibatMa,
                                   static_cast<unsigned>(chgen), static_cast<unsigned>(iclCfg),
                                   static_cast<unsigned>(allow), static_cast<unsigned>(chg1),
                                   repU(vbatMv), pdEvCount, pdRtState, pdRtFrames, pdRtPlugs,
                                   static_cast<unsigned>(fh[0]), static_cast<unsigned>(fh[1]),
                                   static_cast<unsigned>(fh[2]), static_cast<unsigned>(fh[3]),
                                   pdRtMsgCfg, pdRtOpenEn, pdRtOpenWrote, pdRtOpenRearm);
            // A refusal - a boot that did not link BootLog.c, a plugin blob that owns the region, a
            // failed write - is counted and dropped, never retried and never printed: a row per
            // report would bury the stage ring the rows above depend on, and the rows that exist are
            // a contract with the reader. A truncated blob is not exported at all for the same reason.
            // n + 1, NOT n: the reader in BootLog.c walks rows with strnlen() and requires the row to
            // END IN THE BUFFER (its "take < room" test), so a blob exported without its terminating NUL
            // is read back as one unterminated row and skipped. That is why every replay until 2026-12-02
            // printed "export 82 byte(s)" followed by "export scan end (0 line(s))": the bytes were on the
            // medium and the terminator was the one byte never written.
            if (n > 0 && static_cast<unsigned>(n) + 1u < sizeof blob && &boot_log_export_put) {
                ++exportGen;
                if (boot_log_export_put(exportGen, static_cast<uint32_t>(n) + 1u, 0u, blob,
                                        static_cast<uint32_t>(n) + 1u) < 0)
                    ++exportFails;
            }
            (void)exportFails;
        }

        // The two runtime counters are per REPORT, so they are cleared here - at the very end, after the
        // only two rows that print them, so a reader that sees rx=0 next time knows the tier consumed
        // nothing in that minute rather than that this function forgot to count. pdRtPlugs is otherwise
        // an edge tally of its own; pdRtFrames counts tokens, taken or not.
        pdRtFrames = 0u;
        pdRtPlugs = 0u;
    }

    static void reportTickAction(OSObject *owner, IOTimerEventSource *sender) {
        DbyBattery *self = OSDynamicCast(DbyBattery, owner);
        if (!self) return;
        self->pdReport();
        sender->setTimeoutMS(kReportMs);
    }

    static void tickAction(OSObject *owner, IOTimerEventSource *sender) {
        DbyBattery *self = OSDynamicCast(DbyBattery, owner);
        if (!self) return;
        self->sample(true);
        sender->setTimeoutMS(kRefreshMs);
    }

    static void statusTickAction(OSObject *owner, IOTimerEventSource *sender) {
        DbyBattery *self = OSDynamicCast(DbyBattery, owner);
        if (!self) return;
        self->sample(false);
        sender->setTimeoutMS(kStatusMs);
    }

    // One tick of the negotiation window. The callback does NOT re-arm the timer itself any more: it
    // runs the tick and leaves the deadline to pdRtFastSync(), the file's only arming point, which
    // restarts it because this one has fired. Arming here as well is what used to put two owners on
    // one deadline.
    static void fastTickAction(OSObject *owner, IOTimerEventSource *sender) {
        (void)sender;      // the arm belongs to pdRtFastSync(), not to the source that fired
        DbyBattery *self = OSDynamicCast(DbyBattery, owner);
        if (!self) return;
        self->pdRuntimeFast();
    }

public:
    // The census runs here, on the caller's thread, because it is a table walk with no transaction in
    // it; the first sample, which is the one that publishes, runs on the timer.
    bool startService() {
        loop = IOWorkLoop::workLoop();
        timer = IOTimerEventSource::timerEventSource(this, &DbyBattery::tickAction);
        statusTimer = IOTimerEventSource::timerEventSource(this, &DbyBattery::statusTickAction);
        if (!loop || !timer || !statusTimer ||
            loop->addEventSource(timer) != kIOReturnSuccess ||
            loop->addEventSource(statusTimer) != kIOReturnSuccess) {
            native_battery_stats[0] = -2;
            return false;
        }
        // The report timer is created after that gate and outside it on purpose: a report is evidence,
        // and a machine that cannot allocate a fourth event source must still publish the battery. A
        // failure here costs the PD report for this boot and nothing else, and the row says so.
        reportTimer = IOTimerEventSource::timerEventSource(this, &DbyBattery::reportTickAction);
        if (reportTimer && loop->addEventSource(reportTimer) != kIOReturnSuccess) {
            kprintf("DbyBattery: report timer refused by the work loop; no pd report this boot\n");
            reportTimer = nullptr;
        }
        // The fast negotiation window is created on the report timer's rule, not the battery's: an
        // event source that cannot be allocated costs the 24-30 ms deadline and nothing else. Until it
        // exists pdRtFastSync() is a no-op and the tier negotiates on the 2 s cadence exactly as it did
        // in r27; the row says which boot got that. It is NOT armed here - pdRtFastSync() arms it when
        // the state machine first enters Open/Caps/Req.
        pdRtFastTimer = IOTimerEventSource::timerEventSource(this, &DbyBattery::fastTickAction);
        if (!pdRtFastTimer) {
            kprintf("DbyBattery: pd fast timer unavailable; negotiation stays on the 2 s tier\n");
        } else if (loop->addEventSource(pdRtFastTimer) != kIOReturnSuccess) {
            kprintf("DbyBattery: pd fast timer refused by the work loop; negotiation stays on 2 s\n");
            pdRtFastTimer = nullptr;
        }
        if (!census()) {
            native_battery_stats[0] = -3;
            return false;
        }
        native_battery_stats[0] = 2;   // the census ran: this EE can address the battery PMIC
        // dby-battery=2 is the write tier. The owner's instruction of 2026-11-06 was explicit about
        // its boundary: raising the input current limit through the PMIC's charger configuration is
        // allowed, inventing a mechanism is not - so every register, bit, value, order and rollback
        // state above is quoted from this tablet's own kernel tree, and =1 still means this tier writes
        // nothing and maps no request channel. The one separate exception is the PD PHY gate below
        // (dby-pd, owner authorisation of 2026-11-30), which is not part of that tier and does not widen
        // it: the vendor's open sequence, one Get_Source_Cap, the Request that answers the source's
        // capabilities, and the receiver's answer.
        unsigned tier = 0;
        PE_parse_boot_argn("dby-battery", &tier, sizeof tier);
        iclWrite = tier >= 2;
        kprintf("DbyBattery: tier=%u writes=%d\n", tier, iclWrite ? 1 : 0);
        // dby-pd is a second gate rather than a tier, and the difference is deliberate: it is not a
        // wider licence to write this PMIC, it is the owner-authorised exception for the PD PHY
        // (2026-11-30), and it buys the block's open sequence, one Get_Source_Cap and whatever the
        // source answers. It is parsed here, beside the argument it extends, so a reader sees both
        // decisions on one screen; absent or 0 leaves the 0x1700 window exactly as the probe found it,
        // which is what every boot before that round was.
        unsigned pd = 0;
        PE_parse_boot_argn("dby-pd", &pd, sizeof pd);
        pdListen = pd >= 1;
        kprintf("DbyBattery: pd=%u pdphy_watch=%d\n", pd, pdListen ? 1 : 0);
        // The one-shots run on THIS thread, before the timers are armed, and both halves of that are on
        // purpose. pdphyListen() can sleep up to kPdWatchPolls * kPdWatchMs = 3.2 s,
        // pdphyGetSourceCap() adds up to three 500 ms attempts and the eight-second tail, and the four
        // event sources created above are passive timers: an action runs on a thread_call thread with
        // the loop's gate held for its whole duration (IOTimerEventSource.cpp:141-161), so a sleep in
        // one would block every other source on that loop - the hold this file has already been fixed
        // for once (see kPolls). That is also why the tail cannot be moved onto a timer to hide its
        // cost: eight seconds of polls inside one action is that same hold, only longer.
        //
        // The caller is the boot path, not a timer, and the difference is the whole cost: startService()
        // is reached from sheng_battery_probe(), which native_legacy_display_late_probe()
        // (package/LegacyDisplayProbe.cpp:940) calls synchronously, and bsd_init.c:1314-1315 calls that
        // function inside bsd_autoconf(). Nothing below yields to the boot: the ~13 s of 3.2 s listen +
        // <= 1.5 s of attempts + 8 s tail therefore lands inside bsd_autoconf(), before the kernel
        // finishes configuring itself, so boot and userland startup both move about 13 s later - not
        // just this service's first published sample. That is the price of the evidence on a boot whose
        // owner asked for both gates (board.toml passes dby-battery=2 and dby-pd=1), and the tallies of
        // this probe land in `watch`, never in a published sample.
        if (pdListen) {
            Sample watch = {};
            pdphyListen(watch);
            pdphyGetSourceCap(watch);
            // After the frame stages, not before them: the row then describes the port this file has
            // just asked, so a port that changed state under the attempt is visible, and the two PD rows
            // above are read against the state they actually left. One row per boot, read-only.
            pdPortStatus(watch);
        }
        // The report begins here, at the end of the probe, and only under the gate that gave it
        // something to report. With dby-pd=0 nothing in this round has been written, so a report would be
        // an empty table plus a watchdog pet - two new behaviours bought by a gate defined as "touch
        // nothing". Under dby-pd=1 it repeats until the machine goes down.
        if (pdListen && reportTimer) reportTimer->setTimeoutMS(kReportMs);
        timer->setTimeoutMS(kFirstMs);
        // After the first full cycle, so the first publish is still the one that carries the gauge.
        statusTimer->setTimeoutMS(kFirstMs + kStatusMs);
        return true;
    }
};
OSDefineMetaClassAndStructors(DbyBattery, IOPMPowerSource)

// Called by BatteryProbe.cpp once this file's classes are registered. The object stays attached to the
// platform: release() at the end drops the constructor reference and the platform's attachment keeps
// it alive, which is upstream's sheng_battery_start() (ShengBattery.cpp:227-241) unchanged in shape.
extern "C" void dby_battery_start(void) {
    DbyBattery *battery = OSTypeAlloc(DbyBattery);
    if (!battery || !battery->init() || !battery->attach(IOService::getPlatform())) {
        if (battery) battery->release();
        native_battery_stats[0] = -1;
        return;
    }
    native_battery_stats[0] = 1;       // the class is up and attached
    if (!battery->startService()) {
        battery->detach(IOService::getPlatform());
        battery->release();
        return;                        // startService() recorded which step failed
    }
    // A first sample that finds no number at all leaves the service un-published, by design: stage 2
    // says the census ran, and a later sample can still get to 4.
    battery->release();
}
