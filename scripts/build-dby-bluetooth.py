#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Build libDbyBluetooth.a with UniXNU/QcaBluetooth (QCA6390/QCA6391) + DBY-W09 board glue."""
import argparse
import json
import os
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT_NAME = 'build/dby-bluetooth'
ARCH = 'DEVELOPMENT_ARM64_BCM2837'
CPP_RECORD = 'iokit/DEVELOPMENT/IOPlatformExpert.cpo.json'
BSD_RECORD = 'bsd/DEVELOPMENT/kern_exec.o.json'
ARCHIVE = 'libDbyBluetooth.a'
QBT_DIR = Path(os.environ.get('DBY_QCA_BLUETOOTH_DIR') or ROOT / 'drivers/QcaBluetooth')

DEMOTIONS = [
    '-Wno-missing-designated-field-initializers',
    '-Wno-c99-designator',
    '-Wno-reorder-init-list',
    '-Wno-unnecessary-virtual-specifier',
]
DROPPED = {'-Weverything'}


def find_source_dir(override, tree):
    if override:
        return Path(override)
    for c in (os.environ.get('DBY_DEVICE_PACKAGE'), tree / 'kits/dby_w09', tree / 'package', ROOT / 'package'):
        if c and (Path(c) / 'DbyBluetooth.cpp').is_file():
            return Path(c).resolve()
    raise SystemExit('DbyBluetooth.cpp not found')


def run(cmd, cwd=None):
    subprocess.run(cmd, cwd=cwd, check=True)


def compile_c(bsd_rec, src, obj, inc_flags):
    cmd, a, j = [], list(bsd_rec['arguments']), 0
    while j < len(a):
        v = a[j]
        if v == bsd_rec['file']:
            cmd.append(str(src))
        elif v in ('-o', '-MF', '-MT', '-MJ'):
            if v == '-o':
                cmd += ['-o', str(obj)]
            j += 1
        elif v == '-Xclang' and j + 1 < len(a) and a[j + 1].startswith('-W'):
            j += 1
        elif not v.startswith('-W'):
            cmd.append(v)
        j += 1
    cmd += inc_flags + ['-I', str(src.parent), '-Werror', '-Wno-unused-parameter', '-Wno-sign-compare', '-mgeneral-regs-only']
    run(cmd, cwd=bsd_rec['directory'])


def compile_cpp(cpp_rec, src, obj, inc_flags):
    args = list(cpp_rec['arguments'])
    cmd = [args[0], '-Werror']
    i = 1
    while i < len(args):
        arg = args[i]
        if arg in DROPPED:
            i += 1
            continue
        if arg == cpp_rec['file']:
            cmd.append(str(src))
        elif arg == '-I' and i + 1 < len(args):
            if Path(args[i + 1]).is_dir():
                cmd += [arg, args[i + 1]]
            i += 1
        elif arg in ('-o', '-MF', '-MT', '-MJ'):
            if arg == '-o':
                cmd += ['-o', str(obj)]
            i += 1
        else:
            cmd.append(arg)
        i += 1
    cmd += ['-Wall', '-Wextra', *DEMOTIONS] + inc_flags
    if '-o' not in cmd:
        cmd += ['-o', str(obj)]
    run(cmd, cwd=cpp_rec['directory'])


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--tree', type=Path, default=ROOT)
    p.add_argument('--source-dir', type=Path)
    p.add_argument('--no-verify', action='store_true')
    args = p.parse_args()

    tree = args.tree.resolve()
    src_dir = find_source_dir(args.source_dir, tree)
    out = tree / OUT_NAME
    out.mkdir(parents=True, exist_ok=True)

    if not (QBT_DIR / 'src/qbt_core.c').is_file():
        raise SystemExit(f'QcaBluetooth missing at {QBT_DIR}')
    if not (QBT_DIR / 'out/linux/btqca.c').is_file():
        run(['python3', str(QBT_DIR / 'tools/prepare-linux.py')])

    qbt_linux = (QBT_DIR / 'src/qbt_linux.c').read_text()
    if qbt_linux.count('QCA_WCN7850') != 2:
        raise SystemExit('qbt_linux.c expected QCA_WCN7850 exactly twice')
    qbt_6390 = out / 'qbt_linux_qca6390.c'
    qbt_6390.write_text('/* Generated for QCA6390/QCA6391 on DBY-W09. */\n' + qbt_linux.replace('QCA_WCN7850', 'QCA_QCA6390'))

    bsd_rec = json.loads((tree / 'build/xnu/ios-obj' / ARCH / BSD_RECORD).read_text().strip().rstrip(','))
    cpp_rec = json.loads((tree / 'build/xnu/ios-obj' / ARCH / CPP_RECORD).read_text().strip().rstrip(','))

    qbt_inc = []
    for d in ('include', 'src', 'shim', 'out/linux'):
        qbt_inc += ['-I', str(QBT_DIR / d)]

    objs = []
    for c_src in (QBT_DIR / 'src/qbt_core.c', QBT_DIR / 'src/qbt_geni.c', qbt_6390, QBT_DIR / 'out/linux/btqca.c', QBT_DIR / 'src/qbt_transport.c'):
        obj = out / ('qbt-' + c_src.stem + '.o')
        compile_c(bsd_rec, c_src, obj, qbt_inc)
        objs.append(obj)

    cpp_obj = out / 'DbyBluetooth.o'
    compile_cpp(cpp_rec, src_dir / 'DbyBluetooth.cpp', cpp_obj, qbt_inc + ['-I', str(src_dir)])
    objs.append(cpp_obj)

    archive = out / ARCHIVE
    archive.unlink(missing_ok=True)
    run(['llvm-ar', 'rcs', str(archive)] + [str(o) for o in objs])
    print(f'PASS: {ARCHIVE} built ({archive.stat().st_size} bytes, {len(objs)} objects)')


if __name__ == '__main__':
    main()
