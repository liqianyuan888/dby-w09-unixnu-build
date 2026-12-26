"""Check the manifest against the build, private inputs and actual FAT members."""
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import tomllib

out, inputs, device = map(Path, sys.argv[1:])
image = out / 'payload/payload.img'
record = json.loads(image.with_suffix('.json').read_text())
board = tomllib.loads((device / 'board.toml').read_text())
args = record['kernel_args']
if args.split() != board['payload']['kernel_args'] or len(args.encode()) > 1000:
    sys.exit('Kernel argument mismatch or overflow')


def check(path, field):
    with path.open('rb') as stream:
        actual = hashlib.file_digest(stream, 'sha256').hexdigest()
    if actual != record[field]:
        sys.exit(f'{path.name} differs from {field}')
    print('PASS', path.name, actual)


check(out / 'kernel/kernel.macho', 'kernel_sha256')
check(image, 'payload_sha256')
if image.stat().st_size != record['payload_bytes']:
    sys.exit('Unexpected image size')
with tempfile.TemporaryDirectory() as tmp:
    for member, field, source in [
        ('kernel.macho', 'payload_kernel_sha256', None),
        ('kernel.macho.adt', 'adt_sha256', None),
        ('kernel.macho.trustcache', 'trust_cache_sha256', 'owner-trust.bundle'),
        ('kernel.macho.gpuaddon', 'gpu_addon_sha256', 'gpuaddon.bin'),
        ('scratch-data.img', 'data_ramdisk_sha256', 'data.dbr'),
    ]:
        target = Path(tmp) / member
        subprocess.run(['mcopy', '-i', image, '::/EFI/UniXNU/Payloads/' + member, target], check=True)
        check(target, field)
        if source:
            check(inputs / source, field)
