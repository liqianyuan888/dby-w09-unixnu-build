#!/usr/bin/env python3
"""Build the Wi-Fi stack of dby_w09 (QCA6390 hw2.0 on SM8250 PCIe0) into build/dby-wifi/libDbyWifi.a.

The driver is Linux v7.0.14 drivers/net/wireless/ath/ath11k (PCI, MHI, QMI) on the UniXNU Ath12kWifi module's shared ABI
(include/nw_abi.h) and Linux runtime shim, with the module's mainline cfg80211/mac80211, MHI host, QMI, QRTR and crypto objects
exactly as UniXNU-sheng links them (scripts/build-ath12k-wifi.py, tools/sources.txt), but with the ath12k transport replaced by
ath11k and nw_wifi.c/nw_debug.c by package/DbyAth11k.c. The recipe is gts7xlwifi's scripts/build-t970-wifi.py -- the same QCA6390
hw2.0 on the same silicon -- with the board names changed. The ath11k patch table below is gts's, verbatim, because the module's
deps/ checkout is the same Linux commit (458c6079, v7.0.14); a count assertion that fails means the checkout or the patch has
moved, and the answer is the report, not a looser assertion.

The default build includes the DBY network interface. DBY_WIFI_ONLY=ath11k stops after the driver objects.

No Linux source is copied into the repository: everything Linux is generated under build/dby-wifi from the module's deps/ checkout.

The module directory comes from DBY_ATH12K_WIFI_DIR, else drivers/Ath12kWifi in the tree, else <device repo>/sources/periph/Ath12kWifi.

Usage:
  python3 scripts/build-dby-wifi.py
  DBY_WIFI_ONLY=ath11k python3 scripts/build-dby-wifi.py                 # driver objects only, then stop
  DBY_CLANG=<clang> DBY_LLVM_BIN=<llvm bin> python3 scripts/build-dby-wifi.py
"""

import argparse
import hashlib
import json
import os
import re
import shlex
import shutil
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
# kernel_target.py belongs to the core UniXNU checkout; this repository has no copy of it.  Without the core the kernel's
# default target is used, and an object is checked the same way (Mach-O arm64, MH_OBJECT, iOS 17.0 deployment).
CORE = Path(os.environ.get('DBY_UNIXNU_CORE') or ROOT.parent / 'UniXNU')
for _scripts in (ROOT / 'scripts', CORE / 'scripts'):
    if _scripts.is_dir():
        sys.path.insert(0, str(_scripts))
try:
    from kernel_target import TRIPLE, check_object  # noqa: E402
except ImportError:
    import struct as _struct
    TRIPLE = 'arm64-apple-ios17.0'
    _DEPLOYMENT = (2, 17 << 16)

    def check_object(data, what):
        magic, cpu, subtype, kind, count = _struct.unpack_from('<5I', data)
        if (magic, cpu, subtype & 0xff, kind) != (0xfeedfacf, 0x100000c, 0, 1):
            raise SystemExit(f'{what}: not an arm64 object')
        offset, deployment = 32, None
        for _ in range(count):
            command, length = _struct.unpack_from('<II', data, offset)
            if command == 0x32:
                deployment = _struct.unpack_from('<II', data, offset + 8)
            offset += length
        if deployment != _DEPLOYMENT:
            raise SystemExit(f'{what}: deployment {deployment}, expected {_DEPLOYMENT}')

# The kernel links an archive out of {tree} (defconfig's CONFIG_XNU_EXTRA_LD_ARCHIVES), while a
# development run wants it beside the sources.  --tree writes it where the kernel build looks for
# it, and the default keeps the repository path so every earlier command line still works.
_parser = argparse.ArgumentParser(description='Build libDbyWifi.a for dby_w09.')
_parser.add_argument('--tree', default=os.environ.get('DBY_UNIXNU_TREE'),
                     help='kernel tree: the archive lands in {tree}/build/dby-wifi')
_args = _parser.parse_args()
OUT = (Path(_args.tree) / 'build/dby-wifi') if _args.tree else (ROOT / 'build/dby-wifi')
RAW = OUT / 'raw'


def require(value, message):
    if not value:
        raise SystemExit('build-dby-wifi: ' + message)


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def run(cmd, **kw):
    return subprocess.run([str(c) for c in cmd], check=True, **kw)


# The board package is package/ beside this script when the repository runs it, and kits/dby_w09/ (a
# symlink the kernel build makes into the same directory) when the assembled tree runs its copy of
# this recipe.  DbyAth11k.c is what has to be there, so the lookup keys on it.
def package_dir():
    candidates = [os.environ.get('DBY_DEVICE_PACKAGE'), ROOT / 'package', ROOT / 'kits/dby_w09']
    for candidate in candidates:
        if candidate and (Path(candidate) / 'DbyAth11k.c').is_file():
            return Path(candidate).resolve()
    raise SystemExit('build-dby-wifi: DbyAth11k.c not found under: ' +
                     ', '.join(str(c) for c in candidates if c))


PACKAGE = package_dir()


def module_dir():
    for candidate in (os.environ.get('DBY_ATH12K_WIFI_DIR'), ROOT / 'drivers/Ath12kWifi',
                      ROOT / 'sources/periph/Ath12kWifi'):
        if candidate and (Path(candidate) / 'src/nw_mainline.c').is_file():
            return Path(candidate).resolve()
    raise SystemExit('build-dby-wifi: the Ath12kWifi module with the mainline runtime (src/nw_mainline.c) was not found; '
                     'set DBY_ATH12K_WIFI_DIR')


MODULE = module_dir()
LINUX = MODULE / 'deps/linux'
ATH11K = LINUX / 'drivers/net/wireless/ath/ath11k'
require((ATH11K / 'pci.c').is_file(), f'{ATH11K}/pci.c missing: the module checkout has no ath11k (tools/fetch-sources.sh)')
OUT.mkdir(parents=True, exist_ok=True)
RAW.mkdir(exist_ok=True)
(OUT / 'build-report.json').unlink(missing_ok=True)
(OUT / 'compile-errors.txt').unlink(missing_ok=True)

# The module's own generated trees (pinned headers, mac80211/cfg80211/crypto copies, MHI and QMI with their OS patches).
# The module's own generators: they were run when the module was cloned, and DBY_WIFI_SKIP_PREPARE=1 is a development shortcut
# that saves their few seconds without changing what is built.
if not os.environ.get('DBY_WIFI_SKIP_PREPARE'):
    run(['bash', MODULE / 'tools/fetch-sources.sh'], stdout=subprocess.DEVNULL)
    run(['bash', MODULE / 'tools/prepare.sh'], stdout=subprocess.DEVNULL)


# ---- the ath11k tree: links to the v7.0.14 sources, generated copies where this port changes one ----------------------------
GEN = OUT / 'ath11k-src'
if GEN.exists():
    shutil.rmtree(GEN)
GEN.mkdir()
for f in sorted(ATH11K.iterdir()):
    if f.suffix in ('.c', '.h') and f.name != 'trace.h':
        (GEN / f.name).symlink_to(f)
(OUT / 'spectral_common.h').unlink(missing_ok=True)
(OUT / 'spectral_common.h').symlink_to(ATH11K.parent / 'spectral_common.h')   # spectral.h: "../spectral_common.h"
traces = sorted({t for f in ATH11K.glob('*.[ch]') for t in re.findall(r'\btrace_ath11k_[a-z0-9_]+', f.read_text())})
(GEN / 'trace.h').write_text('#ifndef DBY_ATH11K_TRACE_H\n#define DBY_ATH11K_TRACE_H\n' +
                             ''.join(f'#define {t}(...) ' + ('0' if t.endswith('_enabled') else '((void)0)') + '\n' for t in traces) +
                             '#endif\n')
patches = []


def patch(name, edits):
    """Replace GEN/name (a link) by a copy with each (old, new, count) edit applied exactly count times."""
    target = GEN / name
    text = (ATH11K / name).read_text()
    for old, new, count in edits:
        require(text.count(old) == count, f'{name}: v7.0.14 text differs at {old[:60]!r} ({text.count(old)} != {count})')
        text = text.replace(old, new)
    target.unlink()
    target.write_text(text)
    patches.append({'file': name, 'upstream_sha256': sha(ATH11K / name), 'output_sha256': sha(target), 'edits': len(edits)})


# The shim's vsnprintf has no %pV, so ath11k_info/err/warn/dbg printed the va_format's address ("0x...V", combo1b): the
# message is formatted here first. Debug lines also print when nw_wifi_dby_dbg (DbyAth11k.c, boot-arg dby-wifi-dbg) has the mask.
T970_FMT = '\t{ va_list t970c; char t970b[224]; va_copy(t970c, args); vsnprintf(t970b, sizeof t970b, fmt, t970c); va_end(t970c);\n\t  %s }\n'
patch('debug.c', [
    ('\tdev_info(ab->dev, "%pV", &vaf);\n', T970_FMT % 'dev_info(ab->dev, "%s", t970b);', 1),
    ('\tdev_err(ab->dev, "%pV", &vaf);\n', T970_FMT % 'dev_err(ab->dev, "%s", t970b);', 1),
    ('\tdev_warn_ratelimited(ab->dev, "%pV", &vaf);\n', T970_FMT % 'dev_warn(ab->dev, "%s", t970b);', 1),
    ('\tif (ath11k_debug_mask & mask)\n\t\tdev_printk(KERN_DEBUG, ab->dev, "%s %pV", ath11k_dbg_str(mask), &vaf);\n',
     '\t{ extern volatile unsigned int nw_wifi_t970_dbg;\n\t  if ((ath11k_debug_mask | nw_wifi_t970_dbg) & mask)\n'
     + T970_FMT % 'dev_printk(KERN_DEBUG, ab->dev, "%s %s", ath11k_dbg_str(mask), t970b);' + '\t}\n', 1),
])
# A kernel-wide jiffies macro cannot also name this statistics member (as UniXNU-pong build-pong-ath11k.py).
patch('core.h', [('unsigned long jiffies;', 'unsigned long bp_jiffies;', 1)])
# The board files of this tablet are Qualcomm's CNSS2 names (bdwlan.elf, bdwlan.eNN), not Linux's board-2.bin container: the default
# board file request becomes the file the firmware's QMI board ID selects (UniXNU-pong's rule; cnss2 cnss_get_bdf_file_name).
patch('core.c', [('\tbd->fw = ath11k_core_firmware_request(ab, name);', '\tchar t970_bdf[48];\n\tif (!strcmp(name, ATH11K_DEFAULT_BOARD_FILE)) {\n\t\tu32 id = ab->qmi.target.board_id;\n\t\tif (id == 0xff)\n\t\t\tsnprintf(t970_bdf, sizeof(t970_bdf), "bdwlan.elf");\n\t\telse if (id < 0xff)\n\t\t\tsnprintf(t970_bdf, sizeof(t970_bdf), "bdwlan.e%02x", id);\n\t\telse\n\t\t\tsnprintf(t970_bdf, sizeof(t970_bdf), "bdwlan%02x.e%02x", (id >> 8) & 0xff, id & 0xff);\n\t\tname = t970_bdf;\n\t\tath11k_info(ab, "t970: board file %s for board id 0x%x\\n", name, id);\n\t}\n\tbd->fw = ath11k_core_firmware_request(ab, name);', 1)])
# QCA6390 does not use caldata even when BDF is raw BIN (dby_fem_lx9_bdwlan.bin, bdf_type=0).
patch("qmi.c", [
    ('\tif (bdf_type == ATH11K_QMI_BDF_TYPE_ELF || bdf_type == ATH11K_QMI_BDF_TYPE_REGDB)\n\t\tgoto out;\n', '\tif (bdf_type == ATH11K_QMI_BDF_TYPE_ELF || bdf_type == ATH11K_QMI_BDF_TYPE_REGDB ||\n\t    ab->hw_rev == ATH11K_HW_QCA6390_HW20) {\n\t\tath11k_info(ab, "dby: skip caldata for qca6390 bdf_type %d\\n", bdf_type);\n\t\tgoto out;\n\t}\n', 1),
    # Flush cached M3 buffer to DRAM before QMI_WLANFW_M3_INFO_REQ_V01 (266 KiB > cleanArenaBlocks 64 KiB cap).
    ('\tmemcpy(m3_mem->vaddr, m3_data, m3_len);\n\tm3_mem->size = m3_len;\n', '\tmemcpy(m3_mem->vaddr, m3_data, m3_len);\n\tdma_sync_single_for_device(ab->dev, m3_mem->paddr, m3_len, DMA_TO_DEVICE);\n\tath11k_info(ab, "dby: m3 dma_sync pa=%llx len=%zu\\n", (unsigned long long)m3_mem->paddr, m3_len);\n\tm3_mem->size = m3_len;\n', 1),
])
# Statistics member rename, its one use.
# Flush CPU-written SRC/CE descriptors (ring_size is in u32 dwords) before publishing head pointer.
patch('hal.c', [('\tif (srng->flags & HAL_SRNG_FLAGS_LMAC_RING) {\n', '\tif (srng->ring_dir == HAL_SRNG_DIR_SRC && srng->ring_base_paddr && srng->ring_size) {\n\t\tstatic bool dby_srng_logged;\n\t\tdma_sync_single_for_device(ab->dev, srng->ring_base_paddr, (size_t)srng->ring_size << 2, DMA_TO_DEVICE);\n\t\tif (!dby_srng_logged) {\n\t\t\tdby_srng_logged = true;\n\t\t\tath11k_info(ab, "dby: srng src sync id=%u pa=%llx bytes=%zu\\n", srng->ring_id, (unsigned long long)srng->ring_base_paddr, (size_t)srng->ring_size << 2);\n\t\t}\n\t}\n\tif (srng->flags & HAL_SRNG_FLAGS_LMAC_RING) {\n', 1)])
# Read-only CE RX posting timeline.  Every line carries the dest ring's real write_index and the device consumer
# pointer tp: for a SRC-direction ring (CE DST is one) srng_setup sets u.src_ring.tp_addr = &ab->hal.rdp.vaddr[ring_id]
# (hal.c:1052), i.e. a u32 in the coherent RDP shadow page that the device DMA-writes -- not the BAR register window.
# So "did the device consume any of the buffers we posted" is read, not inferred.  tp=ffffffff is the sentinel printed
# when the shadow page or the ring is not readable (never dereferenced then).  ms is lx_now_ms(): the shim's live
# millisecond clock (lx.h:299; jiffies itself is only assigned inside lx_now_ms() -- lx_rt.c:130 -- so reading it here
# would print a frozen value).  done is 510 - rem on the 512-entry dest rings (CE1/CE2/CE5, ce.c:941) and the ring's
# own count elsewhere.  Observation only: no register write, no change to rx_buf_needed, no delay, no early return.
patch('dp_rx.c', [('bp_stats->jiffies', 'bp_stats->bp_jiffies', 1)])
# t970-wifi-quirks bit 16: no RDDM. mhi_prepare_for_power_up then neither allocates the dump table nor rings the BHIe RX vector
# doorbell (BAR 0x284..0x294) before the boot loader is offered; int10/int11's write trace shows stage 6 making those writes
# while the passing stage 5 makes none.
patch('mhi.c', [('\tmhi_ctrl->rddm_size = RDDM_DUMP_SIZE;\n',
                 '\t{ extern volatile int nw_wifi_t970_quirks; mhi_ctrl->rddm_size = (nw_wifi_t970_quirks & 16) ? 0 : RDDM_DUMP_SIZE; }\n', 1)])
# The PCI driver's module entry points become callable.
patch('pci.c', [('\tclear_bit(ATH11K_FLAG_DEVICE_INIT_DONE, &ab->dev_flags);\n\tath11k_pci_sw_reset(ab_pci->ab, true);\n',
                 # t970-wifi-quirks bit 0 (nw_wifi_t970_quirks, package/DbyAth11k.c): no sw_reset before MHI power-up
                 '\tclear_bit(ATH11K_FLAG_DEVICE_INIT_DONE, &ab->dev_flags);\n'
                 '\t{ extern volatile int nw_wifi_t970_quirks; if (!(nw_wifi_t970_quirks & 1)) ath11k_pci_sw_reset(ab_pci->ab, true); }\n', 1),
                ('\tval &= ~QFPROM_PWR_CTRL_VDD4BLOW_MASK;\n',
                 # cnss2 set_wlaon_pwr_ctrl (and stage 5, periph23) clears SHUTDOWN_EN (bit 0) as well as VDD4BLOW (bit 2)
                 '\tval &= ~(QFPROM_PWR_CTRL_VDD4BLOW_MASK | 0x1);\n', 1),
                ('module_exit(ath11k_pci_exit);\n', 'module_exit(ath11k_pci_exit);\n\n'
                 'int t970_ath11k_pci_init(void);\nvoid t970_ath11k_pci_exit(void);\n'
                 'int t970_ath11k_pci_init(void) { return ath11k_pci_init(); }\n'
                 'void t970_ath11k_pci_exit(void) { ath11k_pci_exit(); }\n', 1),
                ('\tif (msi_desc->pci.msi_attrib.is_64) {\n\t\tpci_read_config_dword(pci_dev, pci_dev->msi_cap + PCI_MSI_ADDRESS_HI,\n\t\t\t\t      &ab->pci.msi.addr_hi);\n\t} else {\n\t\tab->pci.msi.addr_hi = 0;\n\t}\n', '\t{\n\t\tu32 dby_mctl = 0;\n\t\tpci_read_config_dword(pci_dev, pci_dev->msi_cap, &dby_mctl);\n\t\tif (msi_desc->pci.msi_attrib.is_64 && ((dby_mctl >> 23) & 1u)) {\n\t\t\tpci_read_config_dword(pci_dev, pci_dev->msi_cap + PCI_MSI_ADDRESS_HI,\n\t\t\t\t\t      &ab->pci.msi.addr_hi);\n\t\t} else {\n\t\t\tab->pci.msi.addr_hi = 0;\n\t\t}\n\t\tath11k_info(ab, "dby-msi mctl=%08x is64=%u lo=%08x hi=%08x data=%04x\\n",\n\t\t\t    dby_mctl, (dby_mctl >> 23) & 1u,\n\t\t\t    ab->pci.msi.addr_lo, ab->pci.msi.addr_hi, ab->pci.msi.ep_base_data);\n\t}\n', 1)])
# A radio whose firmware reports no valid address (or Qualcomm's random 00:03:7f default) takes the board's (nw_board_mac in
# package/DbyAth11k.c: wlan_mac.bin, else an address derived from /chosen/unique-chip-id), as the module does for ath12k.
patch('mac.c', [('#include "mac.h"\n', '#include "mac.h"\nvoid nw_board_mac(u8 *a);\n', 1),
                ('\t\t\tar->mac_addr[4] += i;\n\t\t}\n',
                 '\t\t\tar->mac_addr[4] += i;\n\t\t}\n\t\tif (!is_valid_ether_addr(ar->mac_addr) ||\n'
                 '\t\t    (!ar->mac_addr[0] && ar->mac_addr[1] == 0x03 && ar->mac_addr[2] == 0x7f)) {\n'
                 '\t\t\tnw_board_mac(ar->mac_addr);\n\t\t\tar->mac_addr[4] += i;\n\t\t}\n', 1)])

# combo8 (int24): after "wlan mode req mode 0" no HTC READY came on CE pipe 2 and QMI went quiet; at that timeout the board logs
# the MHI state/EE and every copy engine's ring pointers (package/DbyAth11k.c t970_htc_dump).
patch('htc.c', [('\t\tath11k_warn(ab, "ctl_resp never came in (%d)\\n", status);\n',
                 '\t\tath11k_warn(ab, "ctl_resp never came in (%d)\\n", status);\n'
                 '\t\t{ extern void t970_htc_dump(struct ath11k_base *); t970_htc_dump(ab); }\n', 1)])

# package/DbyAth11k.c defines the board entry points and globals under the board's name, while the edits above are gts's text and
# name them the gts way (they have to, or they would not match upstream).  The five names are translated in the generated copies
# by the sweep that follows them all (see "the board's names in every generated copy" below); every one of them must still appear:
# an edit that stopped naming one would leave package/DbyAth11k.c exporting something nothing calls, which is a build failure
# rather than a silent leftover.
BINDINGS = {'t970_ath11k_pci_init': 'dby_ath11k_pci_init',    # pci.c: the two module entry points made callable
            't970_ath11k_pci_exit': 'dby_ath11k_pci_exit',
            't970_htc_dump': 'dby_htc_dump',                  # htc.c: the CE/MHI state dump at an HTC timeout
            'nw_wifi_t970_dbg': 'nw_wifi_dby_dbg',            # debug.c: the board's debug-mask bits
            'nw_wifi_t970_quirks': 'nw_wifi_dby_quirks'}      # mhi.c, pci.c, boot.c: the board's quirk bits

# MHI's boot.c (the module's generated copy, with its pre-load hook) once more: the BHI boot loader buffer is announced to the
# board (nw_wifi_bhi_next, package/DbyAth11k.c) right before it is allocated, so the arena can put it at IOVA 0xa0000000 as stage 5
# did. ath11k's RDDM table (nine 512 KiB segments, allocated earlier by mhi_prepare_for_power_up) otherwise takes that spot (int6).
MHI_BOOT = OUT / 'mhi-src/boot.c'
MHI_BOOT.parent.mkdir(exist_ok=True)
boot = (MODULE / 'out/mhi-src/boot.c').read_text()
mark = '\tfw_load_type = mhi_fw_load_type_get(mhi_cntrl);\n'
require(boot.count(mark) == 1, 'MHI boot.c: the load-type mark differs')
boot = boot.replace(mark, '\t{ extern volatile int nw_wifi_bhi_next; nw_wifi_bhi_next = 1; }\n' + mark)
# t970-wifi-quirks bit 1: no pre-load hook (the module's 200 ms settle and MHI context programming before BHI, a WCN7850 finding)
hook = '\t{ extern void nw_mhi_pre_load(struct mhi_controller *); nw_mhi_pre_load(mhi_cntrl); }\n'
require(boot.count(hook) == 1, 'MHI boot.c: the pre-load hook differs')
boot = boot.replace(hook, '\t{ extern void nw_mhi_pre_load(struct mhi_controller *); extern volatile int nw_wifi_t970_quirks;\n'
                          '\t  if (!(nw_wifi_t970_quirks & 2)) nw_mhi_pre_load(mhi_cntrl); }\n')
MHI_BOOT.write_text(boot)

# MHI's main.c: combo4 (int20) stopped the BDF download after 4 of 10 chunks on a transfer event with code 0x11 (BAD_TRE),
# printed only as "Unknown event 0x11". Say which channel, the event's words, the ring's read/write offsets and the TRE the event
# names (read back by the CPU), so the next run shows whether the TRE the device rejected is the one the host wrote.
MHI_MAIN = OUT / 'mhi-src/main.c'
main_c = (MODULE / 'out/mhi-src/main.c').read_text()
mark = '\tdefault:\n\t\tdev_err(dev, "Unknown event 0x%x\\n", ev_code);\n\t\tbreak;\n'
require(main_c.count(mark) == 1, 'MHI main.c: the unknown-event mark differs')
main_c = main_c.replace(mark, '''\tdefault:
\t{
\t\tdma_addr_t t970p = MHI_TRE_GET_EV_PTR(event);
\t\tstruct mhi_ring_element *t970t = is_valid_ring_ptr(tre_ring, t970p) ? mhi_to_virtual(tre_ring, t970p) : NULL;
\t\tdev_err(dev, "Unknown event 0x%x ch %u ev %llx %08x %08x ring %llx+%x rp %x wp %x\\n", ev_code, mhi_chan->chan,
\t\t\t(unsigned long long)le64_to_cpu(event->ptr), le32_to_cpu(event->dword[0]), le32_to_cpu(event->dword[1]),
\t\t\t(unsigned long long)tre_ring->iommu_base, (unsigned)tre_ring->len,
\t\t\t(unsigned)((u8 *)tre_ring->rp - (u8 *)tre_ring->base), (unsigned)((u8 *)tre_ring->wp - (u8 *)tre_ring->base));
\t\tif (t970t)
\t\t\tdev_err(dev, "t970: TRE %llx %08x %08x\\n", (unsigned long long)le64_to_cpu(t970t->ptr),
\t\t\t\tle32_to_cpu(t970t->dword[0]), le32_to_cpu(t970t->dword[1]));
\t\t{\t/* int24: the channel context as the device left it (combo7: rp read 0x100000001) and the TREs around the rejected one */
\t\t\tconst __le32 *w = (const __le32 *)&mhi_cntrl->mhi_ctxt->chan_ctxt[mhi_chan->chan];
\t\t\tdev_err(dev, "t970: ctxt %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x\\n", le32_to_cpu(w[0]), le32_to_cpu(w[1]),
\t\t\t\tle32_to_cpu(w[2]), le32_to_cpu(w[3]), le32_to_cpu(w[4]), le32_to_cpu(w[5]), le32_to_cpu(w[6]), le32_to_cpu(w[7]),
\t\t\t\tle32_to_cpu(w[8]), le32_to_cpu(w[9]), le32_to_cpu(w[10]));
\t\t\tif (t970t) {
\t\t\t\tsize_t n = tre_ring->len / sizeof(*t970t), i = (size_t)(t970t - (struct mhi_ring_element *)tre_ring->base);
\t\t\t\tfor (size_t k = 0; k < 5; k++) {
\t\t\t\t\tconst struct mhi_ring_element *e = (const struct mhi_ring_element *)tre_ring->base + (i + n - 3 + k) % n;
\t\t\t\t\tdev_err(dev, "t970: TRE[%zu] %llx %08x %08x\\n", (i + n - 3 + k) % n, (unsigned long long)le64_to_cpu(e->ptr),
\t\t\t\t\t\tle32_to_cpu(e->dword[0]), le32_to_cpu(e->dword[1]));
\t\t\t\t}
\t\t\t}
\t\t}
\t\tbreak;
\t}
''')
MHI_MAIN.write_text(main_c)

# The module's QRTR name service (src/nw_qrtr.c) sends a broadcast HELLO when the endpoint comes up and, having sent one, never
# answers the remote's HELLO. Linux's qrtr_ns answers every remote HELLO, and the firmware announces its servers (WLFW 0x45) to a
# node only once that node's HELLO reaches its name service. combo2b/combo5 (and int19's combo2): our HELLO went out 0.5 ms
# after the channels started, the firmware sent one packet (its HELLO) and nothing more, so QMI never began. combo4 got HELLO and
# NEW_SERVER together and worked. The firmware's first HELLO is now answered once, whatever we sent before, and each control
# packet from the remote is logged.
NW_QRTR = OUT / 'nw-src/nw_qrtr.c'
NW_QRTR.parent.mkdir(exist_ok=True)
qrtr_c = (MODULE / 'src/nw_qrtr.c').read_text()
for old, new in [
        ('static int g_hello_sent;\n', 'static int g_hello_sent;\nstatic int g_hello_answered;   /* T970: remote HELLOs answered */\n'),
        ('    if (src_node != LOCAL_NODE && !g_hello_sent) { g_hello_sent = 1; send_remote(',
         '    if (src_node != LOCAL_NODE && (!g_hello_sent || !g_hello_answered)) { g_hello_sent = 1; g_hello_answered = 1;\n'
         '      lx_log(6, "qrtr: HELLO from node %u answered", src_node); send_remote('),
        ('  g_xmit = 0; g_hello_sent = 0;\n', '  g_xmit = 0; g_hello_sent = 0; g_hello_answered = 0;\n'),
        ('  g_xmit = xmit; g_ctx = ctx; g_hello_sent = xmit != 0;\n',
         '  g_xmit = xmit; g_ctx = ctx; g_hello_sent = xmit != 0; g_hello_answered = 0;\n'),
        ('  if (len < sizeof *p) return;\n  switch (le32_to_cpu(p->cmd)) {\n',
         '  if (len < sizeof *p) return;\n'
         '  if (src_node != LOCAL_NODE) lx_log(6, "qrtr: ctrl %u from %u:%u svc %x", le32_to_cpu(p->cmd), src_node, src_port,\n'
         '                                     le32_to_cpu(p->server.service));\n'
         '  switch (le32_to_cpu(p->cmd)) {\n')]:
    require(qrtr_c.count(old) == 1, f'nw_qrtr.c: text differs at {old[:50]!r}')
    qrtr_c = qrtr_c.replace(old, new)
NW_QRTR.write_text(qrtr_c)

# The board's names in every generated copy: the eight patched ath11k files above, plus the three the module's own generators write
# for this port (MHI's boot.c, its main.c and QRTR's name service).  mhi-src/boot.c is the one that matters besides the patches --
# the pre-load quirk bit it reads is nw_wifi_t970_quirks in gts's text -- but all three are swept so that no generated copy imports
# a name package/DbyAth11k.c no longer defines.
copies = [*(GEN / entry['file'] for entry in patches), MHI_BOOT, MHI_MAIN, NW_QRTR]
binds = {}
for target in copies:
    require(not target.is_symlink(), f'{target.name}: a generated copy is a link')
    text = target.read_text()
    for old, new in BINDINGS.items():
        count = text.count(old)
        if count:
            binds[old] = binds.get(old, 0) + count
            text = text.replace(old, new)
    target.write_text(text)
for entry in patches:
    entry['output_sha256'] = sha(GEN / entry['file'])
missing = sorted(name for name in BINDINGS if name not in binds)
require(not missing, 'the generated copies no longer name ' + ' '.join(missing))
left = sorted({name for target in copies for name in BINDINGS if name in target.read_text()})
require(not left, 'the gts spelling of a board symbol is left in ' + ' '.join(left))

# ---- compile ------------------------------------------------------------------------------------------------------------------
def find_clang():
    """The compiler the kernel itself was built with (its recorded argv0), else the Xcode toolchain, else PATH.

    The order matters on a Linux host: xcrun exists there as a stub that resolves to whatever clang is on PATH (15.0.6 on the
    UniXNU build host), and that compiler rejects two constructs the kernel's clang-24 accepts -- mac80211's BUILD_BUG_ON (a
    _Static_assert) after a case label in cfg.c/rx.c/parse.c/status.c, and a static const array initialiser inside one in
    parse.c.  On a macOS host /opt/unixnu-linux/llvm does not exist and xcrun is the real Xcode clang, which is how the gts
    recipe used it.
    """
    if os.environ.get('DBY_CLANG'):
        return os.environ['DBY_CLANG']
    for candidate in ('/opt/unixnu-linux/llvm/bin/clang-24',):
        if Path(candidate).is_file():
            return candidate
    if shutil.which('xcrun'):
        found = subprocess.run(['xcrun', '-f', 'clang'], capture_output=True, text=True)
        if found.returncode == 0 and found.stdout.strip():
            return found.stdout.strip()
    found = shutil.which('clang')
    require(found, 'no clang: set DBY_CLANG to the compiler the kernel was built with')
    return found


clang = find_clang()
resource = subprocess.run([clang, '-print-resource-dir'], check=True, capture_output=True, text=True).stdout.strip() + '/include'
COMPAT = PACKAGE / 'ath11k-compat'
# The module's kernel flags (UniXNU-sheng build-ath12k-wifi.py) plus the ath11k configuration: PCI only, no debugfs/tracing/thermal/
# spectral/testmode/coredump (their objects are not built and their headers compile them out).
flags = ['-target', TRIPLE, '-mkernel', '-O2', '-g0', '-ffreestanding', '-fno-builtin', '-fno-common', '-fno-strict-aliasing', '-fwrapv',
         '-fno-stack-protector', '-Wno-incompatible-pointer-types', '-Wno-error', '-fno-delete-null-pointer-checks', '-mgeneral-regs-only',
         '-momit-leaf-frame-pointer', '-std=gnu11', '-w',
         '-DCONFIG_CFG80211=1', '-DCONFIG_MAC80211=1', '-DCONFIG_MAC80211_STA_HASH_MAX_SIZE=0', '-DCONFIG_MAC80211_RC_DEFAULT=""',
         '-DCONFIG_ATH11K_PCI=1',
         '-nostdinc', '-isystem', str(MODULE / 'shim/libc'), '-isystem', resource, '-include', 'lx_pci.h',
         '-I', str(COMPAT), '-I', str(MODULE / 'shim/include'), '-I', str(MODULE / 'include'), '-I', str(MODULE / 'out/pinned'),
         '-I', str(MODULE / 'src'), '-I', str(MODULE / 'out')]
ath11k_tree = ['-DCONFIG_ATH11K_DEBUG=1', '-include', 'DbyAth11kCompat.h', '-I', str(GEN), '-I', str(ATH11K.parent)]
trees = {'mhi': ['-I', str(MODULE / 'out/mhi-src')], 'qmi': ['-I', str(MODULE / 'out/os-src')],
         'mac80211': ['-I', str(MODULE / 'out/mac80211')], 'cfg80211': ['-I', str(MODULE / 'out/cfg80211')]}
trees['generated'] = trees['cfg80211']
trees['crypto'] = ['-I', str(MODULE / 'shim/crypto'), '-I', str(MODULE / 'out/crypto')]
# Module sources replaced here: the ath12k transport and its start/debug glue (nw_wifi.c, nw_debug.c -> package/DbyAth11k.c).
REPLACED = {'src/nw_wifi.c', 'src/nw_debug.c'}
jobs = []
for line in (MODULE / 'tools/sources.txt').read_text().splitlines():
    line = line.strip()
    if not line or line.startswith('#'):
        continue
    tree, _, name = line.partition(':') if ':' in line else ('', '', line)
    if tree == 'ath12k' or line in REPLACED:
        continue
    if tree == 'mhi':
        src = {'boot.c': MHI_BOOT, 'main.c': MHI_MAIN}.get(name, MODULE / 'out/mhi-src' / name)
    elif tree == 'qmi':
        src = MODULE / 'out/os-src' / name
    elif tree in ('mac80211', 'cfg80211', 'crypto'):
        src = MODULE / 'out' / tree / name
    elif tree == 'generated':
        src = MODULE / 'out' / name
    else:
        src = NW_QRTR if name == 'src/nw_qrtr.c' else MODULE / name
    obj = OUT / ((tree + '_' if tree else '') + src.stem + '.o')
    extra = trees.get(tree, [])
    # src/ files that see driver headers saw ath12k's in the module build; here they see ath11k's (only nw_mhi/nw_pci/nw_qrtr
    # look at them, through the MHI controller and lx_pci.h).
    if name.startswith('src/') and not extra:
        extra = ath11k_tree
    if name.startswith('src/nw_cfg80211_'):
        extra = trees['cfg80211']
    if name == 'src/nw_fils.c':
        extra = trees['mac80211']
    if name == 'src/nw_crypto_mac80211.c':
        extra = trees['crypto'] + trees['mac80211']
    if tree == 'crypto' and name == 'aes-siv.c':
        extra = [*extra, '-Daes_siv_encrypt=nw_aes_siv_encrypt', '-Daes_siv_decrypt=nw_aes_siv_decrypt']
    jobs.append((src, obj, extra))
ATH11K_OBJECTS = 'core hal hal_tx hal_rx wmi mac reg htc qmi dp dp_tx dp_rx debug ce peer dbring hw pcic fw p2p mhi pci'.split()
jobs += [(GEN / (n + '.c'), OUT / ('ath11k_' + n + '.o'), ath11k_tree) for n in ATH11K_OBJECTS]
jobs.append((PACKAGE / 'DbyAth11k.c', OUT / 'DbyAth11k.o', ath11k_tree))
jobs.append((MODULE / 'src/nw_crypto.c', OUT / 'nw_crypto.o', []))
jobs.append((PACKAGE / 'DbyWifiSupplicant.c', OUT / 'DbyWifiSupplicant.o', []))
names = [o.name for _, o, _ in jobs]
require(len(names) == len(set(names)), 'two sources map to one object name')

# Development: compile the sources matching this regular expression only, then stop.  Matching is case-insensitive, so 'ath11k'
# also catches package/DbyAth11k.c (gts's T970_WIFI_ONLY matched only the ath11k-src links, never its T970Ath11k.c).
only = os.environ.get('DBY_WIFI_ONLY')


def build(job):
    src, obj, extra = job
    raw_obj = RAW / obj.name
    deps = raw_obj.with_suffix('.d')
    identity = raw_obj.with_suffix('.inputs.json')
    command = [clang, '-c', *extra, *flags, '-MD', '-MF', str(deps), str(src), '-o', str(raw_obj)]
    if raw_obj.exists() and identity.exists():
        record = json.loads(identity.read_text())
        if record.get('command') == command and record.get('object_sha256') == sha(raw_obj) and all(
                Path(p).is_file() and sha(p) == d for p, d in record.get('dependencies', {}).items()):
            return None
    r = subprocess.run(command, capture_output=True, text=True)
    if r.returncode:
        return f'{src}\n{r.stderr}'
    headers = shlex.split(deps.read_text().replace('\\\n', '').partition(':')[2])
    identity.write_text(json.dumps({'command': command, 'object_sha256': sha(raw_obj),
                                    'dependencies': {str(Path(p).absolute()): sha(p) for p in headers}}, sort_keys=True) + '\n')
    return None


selected = [j for j in jobs if not only or re.search(only, str(j[0]), re.IGNORECASE)]
with ThreadPoolExecutor(os.cpu_count() or 8) as pool:
    failures = [f for f in pool.map(build, selected) if f]
if failures:
    (OUT / 'compile-errors.txt').write_text('\n\n'.join(failures))
    for f in failures[:6]:
        sys.stderr.write(f[:6000] + '\n')
    raise SystemExit(f'build-dby-wifi: {len(failures)} of {len(selected)} sources failed (build/dby-wifi/compile-errors.txt)')
if only:
    raise SystemExit(0)

# The Mach-O tools for the rename and the archive: llvm-nm/objcopy/ar/objdump from next to the compiler used, else from the kernel
# toolchain's bin, else from PATH.
def llvm_tools():
    """llvm-nm/objcopy/ar/objdump: next to the compiler used, else the kernel toolchain's bin, else PATH."""
    wanted = ('llvm-nm', 'llvm-objcopy', 'llvm-ar', 'llvm-objdump')
    for directory in (os.environ.get('DBY_LLVM_BIN'), str(Path(clang).parent), '/opt/unixnu-linux/llvm/bin'):
        if directory and all((Path(directory) / tool).is_file() for tool in wanted):
            return Path(directory)
    require(all(shutil.which(tool) is not None for tool in wanted),
            'no llvm-nm/llvm-objcopy/llvm-ar/llvm-objdump (set DBY_LLVM_BIN)')
    return Path('')


llvm = llvm_tools()
nm, objcopy = llvm / 'llvm-nm', llvm / 'llvm-objcopy'
# ---- namespace the module: its Linux names (sock_release, kernel_sendmsg, mutex_lock ...) are common in a kernel ------------------
# Every defined global becomes _dbyw<name> except the board boundary: nw_wifi_* (nw_abi.h, nw_control_endpoint.h).
module_objects = [o for _, o, _ in jobs]
defined, undefined = set(), set()
for o in module_objects:
    out = subprocess.run([nm, '-g', str(RAW / o.name)], check=True, capture_output=True, text=True).stdout
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 3 and parts[1] != 'U':
            defined.add(parts[2])
        elif len(parts) == 2 and parts[0] == 'U':
            undefined.add(parts[1])
kept = sorted(n for n in defined if n.startswith('_nw_wifi_') or n.startswith('_dby_supplicant_'))
mapping = OUT / 'rename.txt'
mapping.write_text(''.join(f'{n} _dbyw{n}\n' for n in sorted(defined) if n not in kept))
for o in module_objects:
    shutil.copyfile(RAW / o.name, o)
    run([objcopy, f'--redefine-syms={mapping}', o])
    check_object(o.read_bytes(), o.name)
imports = sorted(undefined - defined)
# The XNU functions the module may import: libc names the shim maps to the kernel's own. Anything else is a missing implementation.
ALLOWED = {'_bzero', '_memcmp', '_memcpy', '_memmove', '_memset', '_snprintf', '_sscanf', '_strchr', '_strcmp', '_strlen', '_strncmp',
           '_strncpy', '_strtoul', '_vsnprintf', '_dby_bhi_diag_cmp', '_dby_pcie_cfg_read', '_nw_bhi_img_addr',
           '_nw_bhi_low_img_buf', '_nw_bhi_low_owner',
           # [fixedbuf] the image buffer at the arena's fixed offset and the answer the free path asks
           '_nw_bhi_fixed_img_buf', '_nw_bhi_fixed_owner'}
require(not set(imports) - ALLOWED, 'module imports not provided by XNU: ' + ' '.join(sorted(set(imports) - ALLOWED)))

# ---- the board half: not in this archive yet ---------------------------------------------------------------------------------
# gts compiles package/T970WifiStack.cpp and package/T970WifiNet.cpp here, with the kernel's own C++ recipe (the recorded
# IOPlatformExpert.cpo.json command): lx_platform/nw_board callbacks, the DMA arena in the stage-5 private SMMU context, the
# DesignWare iMSI window, the control endpoint's worker and the IOService net classes.  Both need package/DbyWifiProbe.cpp --
# the stage-6 boot-argument reader that owns that SMMU context and the boot-argument names -- and this repository has no such
# file, so this archive carries the driver half only: it defines nw_wifi_start/nw_wifi_step/nw_wifi_stop and the nw_wifi_*
# diagnostics, and only a board caller that does not exist yet can enter it.
board, board_objects = [], []
TREE = Path(_args.tree).resolve() if _args.tree else ROOT
cpo_record_path = TREE / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/iokit/DEVELOPMENT/IOPlatformExpert.cpo.json'
require(cpo_record_path.is_file(), f'{cpo_record_path} missing: build kernel bootstrap before libDbyWifi.a')
cpo_record = json.loads(cpo_record_path.read_text().strip().rstrip(','))
cpo_args = cpo_record['arguments']


def board_object(source, obj):
    staged = OUT / 'staged' / source.name
    staged.parent.mkdir(exist_ok=True)
    shutil.copyfile(source, staged)
    command, suppressions, i = [], [], 0
    while i < len(cpo_args):
        value = cpo_args[i]
        if value == cpo_record['file']:
            command.append(str(staged))
        elif value == '-I' and i + 1 < len(cpo_args):
            if Path(cpo_args[i + 1]).is_dir():
                command += ['-I', cpo_args[i + 1]]
            i += 1
        elif value in ('-o', '-MF', '-MT', '-MJ'):
            if value == '-o':
                command += ['-o', str(obj)]
            i += 1
        elif value == '-Xclang' and i + 1 < len(cpo_args) and cpo_args[i + 1].startswith('-W'):
            i += 1
        elif value == '-Weverything':
            pass
        elif value.startswith('-Wno-'):
            suppressions.append(value)
        elif not value.startswith(('-W', '-DXNU_BOOT_PROGRESS=')):
            command.append(value)
        i += 1
    command += ['-mgeneral-regs-only', '-Wall', '-Wextra', '-Werror', '-Wno-unused-parameter', '-Wno-c99-designator',
                '-Wno-reorder-init-list', '-Wno-deprecated-enum-enum-conversion', '-Wno-missing-designated-field-initializers',
                '-Wno-unnecessary-virtual-specifier',
                '-I', str(cpo_record['directory']), '-I', str(TREE / '.cache/xnu-work/osfmk'),
                '-I', str(MODULE / 'include'), *suppressions]
    r = subprocess.run(command, cwd=cpo_record['directory'], capture_output=True, text=True)
    if r.returncode:
        sys.stderr.write(r.stderr[:12000])
        raise SystemExit(f'build-dby-wifi: {source.name} failed to compile')
    return {'source': str(source), 'source_sha256': sha(staged), 'command': command}


board.append(board_object(PACKAGE / 'DbyWifiNet.cpp', OUT / 'DbyWifiNet.o'))
run([objcopy, '--remove-section=__DATA,__mod_init_func',
     '--globalize-symbol=__GLOBAL__sub_I_DbyWifiNet.cpp',
     OUT / 'DbyWifiNet.o', OUT / 'DbyWifiNet.late.o'])
board_objects = [OUT / 'DbyWifiNet.late.o']
for o in board_objects:
    check_object(o.read_bytes(), o.name)
net_syms = subprocess.run([nm, '-g', str(OUT / 'DbyWifiNet.late.o')], check=True, capture_output=True, text=True).stdout
require('__GLOBAL__sub_I_DbyWifiNet.cpp' in net_syms, 'DbyWifiNet.late.o missing global __GLOBAL__sub_I_DbyWifiNet.cpp')
require('_dby_wifi_net_start_auto' in net_syms, 'DbyWifiNet.late.o missing _dby_wifi_net_start_auto')
for o in [*module_objects, *board_objects]:   # the default boot must not run any of it: no static initialiser anywhere
    sections = subprocess.run([llvm / 'llvm-objdump', '--section-headers', str(o)], check=True, capture_output=True, text=True).stdout
    require('__mod_init_func' not in sections, f'{o.name} would run a static initialiser at boot')

archive = OUT / 'libDbyWifi.a'
archive.unlink(missing_ok=True)
run([llvm / 'llvm-ar', 'rcs', archive, *module_objects, *board_objects])
(OUT / 'build-report.json').write_text(json.dumps({
    'driver': 'Linux v7.0.14 ath11k (PCI/MHI/QMI), QCA6390 hw2.0', 'runtime': 'Ath12kWifi mainline (cfg80211/mac80211)',
    'module': str(MODULE), 'module_revision': subprocess.run(['git', '-C', str(MODULE), 'rev-parse', 'HEAD'], capture_output=True,
                                                             text=True).stdout.strip(),
    'source_identity': json.loads((MODULE / 'out/source-identity.json').read_text()),
    'ath11k_patches': patches, 'board_bindings': binds, 'module_imports': imports, 'kept_symbols': kept, 'renamed_symbols': len(defined) - len(kept),
    'objects': [{'path': str(o), 'source': str(s), 'source_sha256': sha(s), 'object_sha256': sha(o)} for s, o, _ in jobs],
    'board': board, 'archive': str(archive), 'archive_sha256': sha(archive),
    'hardware_verified': False, 'runs_with': 'dby-wifi=6',
}, indent=2) + '\n')
print(f'build-dby-wifi: {archive} ({len(module_objects)} module objects, {len(board_objects)} board objects, '
      f'{len(kept)} nw_wifi_* exports, imports {" ".join(imports)})')
