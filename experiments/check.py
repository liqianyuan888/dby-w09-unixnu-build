"""Verify optional patches on isolated source copies. No build tree or tablet needed."""
import argparse
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import tomllib

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
PARENTS = {
    141: 144, 142: 141, 143: 142, 145: 141, 146: 141, 147: 146,
    148: 141, 149: 141, 150: 141, 151: 141, 152: 146, 153: 152,
    154: 153, 155: 148, 157: 154, 158: 141, 159: 141, 160: 143,
    161: 141, 162: 141, 163: 160, 164: 144, 165: 144, 166: 144,
    167: 166, 168: 144, 169: 168, 170: 165,
}
# R165 and R170 reuse R142 and R143 kernels with the R144 board.
ALIASES = {165: 142, 170: 143}


def apply(directory, patch):
    for flags in (['--check'], []):
        subprocess.run(['git', 'apply', '--whitespace=nowarn', *flags, str(patch)],
                       cwd=directory, check=True)


def series(number):
    if number == 144:
        return []
    steps = series(PARENTS[number])
    steps.append(HERE / 'patches' / f'r{ALIASES.get(number, number)}.patch')
    return steps


def prepare(stage):
    baseline = stage / '144'
    baseline.mkdir()
    patches = HERE / 'patches'
    for patch in patches.glob('*.patch'):
        for line in patch.read_text().splitlines():
            if line.startswith('--- a/'):
                name = line[6:]
                if (ROOT / name).is_file():
                    (baseline / name).parent.mkdir(exist_ok=True, parents=True)
                    shutil.copyfile(ROOT / name, baseline / name)
    for number, parent in PARENTS.items():
        folder = stage / str(number)
        shutil.copytree(stage / str(parent), folder)
        apply(folder, patches / f'r{ALIASES.get(number, number)}.patch')
        config = tomllib.loads((folder / 'board.toml').read_text())
        subtype = config['adt']['product']['u32'].get('artwork-device-subtype')
        assert subtype == (2160 if number < 164 else None), number
    print(f'PASS {len(PARENTS)} variant recipes (R156 rejected)', flush=True)


def main():
    if not __debug__:
        sys.exit('Assertions required')
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--apply', type=int, choices=sorted(PARENTS),
                        help='apply a single recipe to a clean checkout after validation')
    parser.add_argument('--wifi', type=Path, help='Ath12kWifi checkout at the documented pin')
    parser.add_argument('--usb', type=Path, help='clean QcomXnuUsbDebug checkout at the documented pin')
    parser.add_argument('--patches-only', action='store_true', help='skip host compiler tests')
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as temporary:
        stage = Path(temporary)
        prepare(stage)
        if args.apply:
            if subprocess.check_output(['git', 'status', '--porcelain'], cwd=ROOT):
                sys.exit('Use a clean checkout for one experiment at a time')
            for patch in series(args.apply):
                apply(ROOT, patch)
            print(f'Applied R{args.apply} source changes. See experiments/README.md for build options.')
            return
        if args.patches_only:
            return
        tests = HERE / 'tests'
        subprocess.run([sys.executable, tests / 'touch.py', stage], check=True)
        subprocess.run([sys.executable, tests / 'hid_io.py', stage], check=True)
        if args.wifi:
            for test in ['wifi_target.py', 'wifi_scan.py']:
                subprocess.run([sys.executable, tests / test, stage, args.wifi.resolve()], check=True)
        if args.usb:
            usb = stage / 'QcomXnuUsbDebug'
            shutil.copytree(args.usb, usb, ignore=shutil.ignore_patterns('.git'))
            apply(usb, HERE / 'usb/qcom-usb.patch')
            exe = stage / 'test-domain'
            subprocess.run(['gcc', '-std=c11', '-O2', '-Wall', '-Werror', '-I', usb,
                            '-DQUD_SOC_HEADER="soc/Sm8250.h"', '-ffunction-sections', '-Wl,--gc-sections',
                            HERE / 'usb/test-domain.c', usb / 'soc/QcomUsbDmaDomain.c',
                            '-o', exe], check=True)
            subprocess.run([exe], check=True)


if __name__ == '__main__':
    main()
