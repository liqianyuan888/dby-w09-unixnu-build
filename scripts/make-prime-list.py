#!/usr/bin/env python3
'''List every .metallib of the target OS and SystemOS images for shader priming.

The addon's priming list is the absolute path of every Metal library as the render
server sees it.  Without a list PrimeShaders.h scans the directories it can reach,
which holds a CPU for seconds and stalls frames; with the list it stats each path
and primes only the libraries that exist.

Usage: make-prime-list.py --images UniXNU/out/ipsw/21H461 --output TREE/build/prime-list.txt

The directory holds the OS and Cryptex1,SystemOS disk images.  This script mounts
each read-only with hdiutil (macOS, where the addon is built), walks the system
library and application trees, and unmounts it again.  It never writes to an image.
'''
import argparse
import os
import plistlib
import subprocess
import sys
import tempfile
from pathlib import Path

OS_ROOTS = ('System/Library', 'Applications', 'System/Cryptexes/OS/System/Library')
CRYPTEX_ROOTS = ('System/Library', 'Applications')


def attach(image, mount):
    report = plistlib.loads(subprocess.check_output([
        'hdiutil', 'attach', '-readonly', '-nobrowse', '-mountpoint', str(mount), '-plist', str(image)
    ]))
    devices = [entry['dev-entry'] for entry in report.get('system-entities', []) if entry.get('dev-entry')]
    if not devices:
        raise RuntimeError(f'hdiutil attached {image} without a device')
    return devices


def detach(devices):
    for device in reversed(devices):
        subprocess.run(['hdiutil', 'detach', device], check=False, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def libraries(root, prefix, bases):
    found = set()
    for base in bases:
        start = Path(root) / base
        if not start.is_dir():
            continue
        for directory, _dirs, files in os.walk(start):
            for name in files:
                if name.endswith('.metallib'):
                    relative = Path(directory, name).relative_to(root).as_posix()
                    found.add('/' + relative if not prefix else prefix.rstrip('/') + '/' + relative)
    return found


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--images', type=Path, required=True, help='directory holding the fetched OS and SystemOS .dmg images')
    parser.add_argument('--output', type=Path, required=True, help='prime-list.txt for the assembled build tree')
    args = parser.parse_args()
    images = sorted(args.images.glob('*.dmg'))
    if not images:
        sys.exit(f'no .dmg images in {args.images}')
    all_paths = set()
    for image in images:
        with tempfile.TemporaryDirectory(prefix='prime-list-') as temporary:
            mount = Path(temporary) / 'mount'
            mount.mkdir()
            devices = attach(image, mount)
            try:
                if (mount / 'sbin/launchd').is_file():
                    kind = 'OS'
                    found = libraries(mount, '', OS_ROOTS)
                elif (mount / 'System/Library').is_dir():
                    kind = 'SystemOS'
                    found = libraries(mount, '/System/Cryptexes/OS', CRYPTEX_ROOTS)
                else:
                    kind = 'unknown'
                    found = set()
                print(f'{image.name}: {kind}, {len(found)} .metallib')
            finally:
                detach(devices)
        all_paths.update(found)
    if not all_paths:
        sys.exit('no .metallib paths found in the supplied images')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text('\n'.join(sorted(all_paths)) + '\n')
    print(f'{args.output}: {len(all_paths)} unique .metallib paths')


if __name__ == '__main__':
    main()
