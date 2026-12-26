#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Build libDbyWifiProbe.a, the archive the DBY-W09 kernel links for the board-level WiFi entry.

`package/DbyWifiProbe.cpp` is stage F2-a of the Wi-Fi bring-up: the skeleton that proves
`dby_wifi_probe()` is reachable from the boot thread and prints one read-only fact about the boot it
was reached in.  It parses `dby-wifi=N`, latches once, reports the PCIe0 census's stage/rc mirror
(package/DbyPcie.cpp:129,131) beside the two ABI sizes the module is compiled against, and at N >= 6
says the ladder's first rung is not wired yet.  It maps nothing, writes nothing and calls into no
module code.

One translation unit, one object, one archive:

    DbyWifiProbe.cpp -> libDbyWifiProbe.a

Compiled with a command the kernel build recorded for a C++ file, so the headers, defines and ABI
flags are exactly the ones the kernel was built with:

    DbyWifiProbe.cpp <- build/xnu/ios-obj/.../iokit/DEVELOPMENT/*.json  (C++)

One flag is added to that command besides the ones scripts/build-dby-pcie.py adds: `-I
<module>/include`, because `nw_abi.h` belongs to the WiFi module and not to the kernel tree (the
tree does not carry a copy under drivers/Ath12kWifi).  The module directory comes from
`--module-dir`, then `$DBY_ATH12K_WIFI_DIR`, then `{tree}/drivers/Ath12kWifi`, then the default
install path, so `--tree` alone is enough on this host.

This is the same recipe as scripts/build-dby-pcie.py: the kernel tree is only read (compile record,
headers), and every output lands under {tree}/build/dby-wifi-probe/.  The defconfig force-loads it
through CONFIG_XNU_EXTRA_LD_ARCHIVES:

    -Wl,-force_load,{tree}/build/dby-wifi-probe/libDbyWifiProbe.a

force_load, not a plain archive path: every reference to this probe is a WEAK import
(`package/BootProgress.c` declares `dby_wifi_probe` weak), so a plain archive path leaves the linker
with nothing undefined to pull and the object never enters the link.  That is the defect
scripts/build-gpu-smmu-probe.py:29-34 records for the GPU probe.  `package/BootProgressStubs.c`
carries the weak stub, so deleting the defconfig word still links.

Usage:
  python3 scripts/build-dby-wifi-probe.py --tree /root/unixnu-out/.../tree
  python3 scripts/build-dby-wifi-probe.py --tree <tree> --source-dir package
  python3 scripts/build-dby-wifi-probe.py --tree <tree> --module-dir /path/to/Ath12kWifi
  python3 scripts/build-dby-wifi-probe.py --tree <tree> --no-verify    # skip the symbol check
"""
import argparse
import hashlib
import json
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT_NAME = 'build/dby-wifi-probe'
ARCH = 'DEVELOPMENT_ARM64_BCM2837'

SOURCES = ('DbyWifiProbe.cpp', 'DbyWifiStack.cpp')
RECORD = 'iokit/DEVELOPMENT/IOPlatformExpert.cpo.json'
ARCHIVE = 'libDbyWifiProbe.a'

# Where the module header lives when nothing names it: the board handout, in this host's layout.
DEFAULT_MODULE = Path(__file__).resolve().parents[1] / 'drivers/Ath12kWifi'

# The symbols the kernel link must see defined by this archive.  A typo, a missing extern "C" or a
# renamed entry point would otherwise only show up as "the [dby-wifi] rows never appear" on hardware.
EXPORTS = ('dby_wifi_probe', 'dby_wifi_stack_start')

# The module entry points the board half is allowed to call.  DbyWifiProbe.cpp references none of
# them; DbyWifiStack.cpp hands the module its two tables and then drives nw_wifi_step, so exactly
# these names may be undefined here and are resolved by libDbyWifi.a.  Any other module-prefixed
# undefined name is a stray include that pulled module code in, and is refused.
ALLOWED_MODULE_REFS = frozenset({
    'nw_wifi_start', 'nw_wifi_step', 'nw_wifi_stop', 'nw_wifi_poll', 'nw_wifi_irq_mode',
    'nw_wifi_irq_pending', 'nw_wifi_wait_ms', 'nw_wifi_stats', 'nw_wifi_control_transport_set',
    'nw_wifi_dby_dbg', 'nw_wifi_dby_quirks', 'nw_wifi_pre_bhi',
})
FORBIDDEN_PREFIX = 'nw_wifi'

DEMOTIONS = [
    '-Wno-missing-designated-field-initializers',
    '-Wno-c99-designator',
    '-Wno-reorder-init-list',
    '-Wno-unnecessary-virtual-specifier',
]

DROPPED = {'-Weverything'}


def module_include(override, tree):
    """The directory holding nw_abi.h: the one flag this recipe adds to the kernel's recorded command."""
    candidates = []
    if override:
        candidates.append(Path(override))
    if os.environ.get('DBY_ATH12K_WIFI_DIR'):
        candidates.append(Path(os.environ['DBY_ATH12K_WIFI_DIR']))
    candidates += [tree / 'drivers/Ath12kWifi', DEFAULT_MODULE]
    for candidate in candidates:
        if (candidate / 'include' / 'nw_abi.h').is_file():
            return (candidate / 'include').resolve()
    raise SystemExit('nw_abi.h not found under: ' + ', '.join(str(c) for c in candidates))


def build_command(record_path, source, obj, source_dir, include_dir):
    """Reuse the kernel's own recorded command, with -Werror in front and the demotions last."""
    record = json.loads(Path(record_path).read_text().strip().rstrip(','))
    args = list(record['arguments'])
    command = [args[0], '-Werror']
    i = 1
    skipped_includes = []
    while i < len(args):
        arg = args[i]
        if arg in DROPPED:
            i += 1
            continue
        if arg == record['file']:
            command.append(str(source))
        elif arg == '-I' and i + 1 < len(args):
            directory_arg = args[i + 1]
            if Path(directory_arg).is_dir():
                command += [arg, directory_arg]
            else:
                skipped_includes.append(directory_arg)
            i += 1
        elif arg in ('-o', '-MF', '-MT', '-MJ'):
            if arg == '-o':
                command += ['-o', str(obj)]
            i += 1
        else:
            command.append(arg)
        i += 1
    command += ['-Wall', '-Wextra', *DEMOTIONS, '-I', str(source_dir), '-I', str(include_dir)]
    if '-o' not in command:
        command += ['-o', str(obj)]
    return command, record['directory'], skipped_includes


def nm_listing(archive):
    """A symbol listing from an nm that can read a Mach-O archive (see build-gpu-smmu-probe.py)."""
    attempts = (['llvm-nm', '-g', '-P'], ['xcrun', 'nm', '-g', '-P'], ['nm', '-g', '-P'])
    last = 'none tried'
    for prefix in attempts:
        try:
            listing = subprocess.check_output([*prefix, str(archive)], text=True, timeout=60,
                                              stderr=subprocess.DEVNULL)
        except (OSError, subprocess.SubprocessError) as error:
            last = f'{prefix[0]}: {error}'
            continue
        if listing.strip():
            return listing, ' '.join(prefix[:-3]) or prefix[0]
        last = f'{prefix[0]}: printed no symbols'
    raise SystemExit(f'no nm could read {archive} ({last}).')


def verify_archive(archive):
    listing, tool = nm_listing(archive)
    defined = {}
    undefined = []
    for line in listing.splitlines():
        fields = line.split()
        if len(fields) < 2 or line.endswith(':'):
            continue
        name = fields[0][1:] if fields[0].startswith('_') else fields[0]
        if fields[1] == 'U':
            undefined.append(name)
            continue
        defined[name] = fields[1]
    missing = [name for name in EXPORTS if defined.get(name) not in ('T', 'D', 'S', 'B', 't', 'd', 's', 'b')]
    if missing:
        raise SystemExit(f'archive does not define (listed by {tool}): ' + ', '.join(missing))
    pulled = [name for name in undefined
              if name.startswith(FORBIDDEN_PREFIX) and name not in ALLOWED_MODULE_REFS]
    if pulled:
        raise SystemExit(f'archive references module symbols it may not call (listed by {tool}): '
                         + ', '.join(pulled))
    return {name: defined[name] for name in EXPORTS}, undefined


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--tree', type=Path,
                        default=Path(os.environ['UNIXNU_TREE']) if os.environ.get('UNIXNU_TREE') else None,
                        help="assembled kernel tree; defaults to this script's own tree root "
                             "(what `unixnu` uses when it runs an archive recipe) or $UNIXNU_TREE")
    parser.add_argument('--source-dir', type=Path,
                        help='directory holding DbyWifiProbe.cpp; defaults to the documented lookup order')
    parser.add_argument('--module-dir', type=Path,
                        help='the Ath12kWifi module directory holding include/nw_abi.h; defaults to '
                             '$DBY_ATH12K_WIFI_DIR, then {tree}/drivers/Ath12kWifi, then '
                             + str(DEFAULT_MODULE))
    parser.add_argument('--no-verify', action='store_true',
                        help='skip the post-build symbol check (nm)')
    args = parser.parse_args()

    tree = (args.tree or ROOT).resolve()
    if not (tree / 'build/xnu/ios-obj' / ARCH).is_dir():
        raise SystemExit(f'{tree} has no build/xnu/ios-obj/{ARCH}: point --tree at the assembled tree')
    out = tree / OUT_NAME

    candidates = [args.source_dir] if args.source_dir else [
        tree / 'package',
        tree / 'kits/dby_w09',
        ROOT / 'package',
    ]
    source_dir = next((c.resolve() for c in candidates if c and (c / SOURCES[0]).is_file()), None)
    if source_dir is None:
        raise SystemExit(f'{SOURCES[0]} not found in: ' + ', '.join(str(c) for c in candidates))
    sources = []
    for name in SOURCES:
        path = source_dir / name
        if not path.is_file():
            raise SystemExit(f'{path} missing: the board half is built from these sources together')
        sources.append(path)

    include_dir = module_include(args.module_dir, tree)

    record_path = tree / 'build/xnu/ios-obj' / ARCH / RECORD
    if not record_path.is_file():
        raise SystemExit(f'{record_path} missing: build the kernel once before this archive')

    out.mkdir(parents=True, exist_ok=True)
    objects = []
    skipped = []
    for source in sources:
        obj = out / (source.stem + '.o')
        command, directory, skipped_here = build_command(record_path, source, obj, source_dir, include_dir)
        skipped += skipped_here
        (out / f'compile-command-{source.stem}.json').write_text(json.dumps(command, indent=2) + '\n')
        subprocess.run(command, cwd=directory, check=True, timeout=180)
        objects.append(obj)
    if skipped:
        print('note: skipped missing include dirs: ' + ', '.join(sorted(set(skipped))))

    archive = out / ARCHIVE
    archive.unlink(missing_ok=True)
    subprocess.run(['xcrun', 'ar', 'rcs', str(archive), *[str(o) for o in objects]], check=True, timeout=60)

    symbols, undefined = {} if args.no_verify else verify_archive(archive)

    report = {
        'tree': str(tree),
        'source_dir': str(source_dir),
        'module_include': str(include_dir),
        'sources': {s.name: hashlib.sha256(s.read_bytes()).hexdigest() for s in sources},
        'compile_record': str(record_path),
        'objects': {o.name: o.stat().st_size for o in objects},
        'archive': archive.name,
        'archive_bytes': archive.stat().st_size,
        'archive_sha256': hashlib.sha256(archive.read_bytes()).hexdigest(),
        'exported_symbols': symbols,
        'undefined_symbols': undefined,
        'dropped_flags': sorted(DROPPED),
        'added_flags': ['-Wall', '-Wextra', *DEMOTIONS, '-I', str(include_dir)],
        'skipped_include_dirs': skipped,
        # What this archive is, so a build report says which stage it carries without the source.
        'stage': 'F2-b (board platform, arena allocator and worker thread)',
        'opt_in_arg': 'dby-wifi=N (N >= 1 census; N >= 2 starts the stack thread)',
        'prints': [
            '[dby-wifi] run=#1 arg=<N> pcie_stage=<n> pcie_rc=<n>',
            '[dby-wifi] abi lx_platform=<n> nw_board=<n>',
            '[dby-wifi] start skipped: skeleton (F2-a)   (N >= 6 only)',
        ],
        'abi_expectations': {
            'sizeof(lx_platform)': '17 * sizeof(void*)',
            'offsetof(lx_platform, fw_get)': '11 * sizeof(void*)',
            'sizeof(nw_board)': 56,
            'offsetof(nw_board, cfg_read)': 24,
        },
        'writes': False,
        'hardware_execution': False,
    }
    (out / 'build-report.json').write_text(json.dumps(report, indent=2) + '\n')
    print('PASS: ' + ARCHIVE + ' built from ' + str(source_dir))
    print(f'      archive {archive} ({report["archive_bytes"]} bytes)')
    print(f'      module include: {include_dir}')
    if not args.no_verify:
        print('      symbols: ' + ', '.join(f'{n}={t}' for n, t in symbols.items()))
        print('      undefined: ' + (', '.join(undefined) if undefined else 'none'))
    print('      link it with CONFIG_XNU_EXTRA_LD_ARCHIVES="-Wl,-force_load,'
          f'{tree / OUT_NAME / ARCHIVE}"')
    print('      then re-run: ./unixnu defconfig dby_w09_defconfig -D ../UniXNU-dby_w09')


if __name__ == '__main__':
    main()
