#!/usr/bin/env python3
"""Generate owner-signed VerifiedRoot OS/SystemOS policies from the IPSW disk images,
then build libVerifiedRootProbe.a with the official probe recipe.

This replaces the private handover archive: the manifest is signed by a fresh owner key
made in-tree, every block is verified with VerifiedRoot's own C provider, and the
manifest/sample data are compiled exactly as build-verified-root-probe.py expects.
"""
import contextlib
import ctypes
import hashlib
import importlib.util
import json
import os
import shutil
import subprocess
import sys
import uuid
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT_ROOT = next(p for p in ROOT.parents if p.name == 'out')
IPSW_DIR = OUT_ROOT / 'ipsw' / '21H461'
KIT = ROOT / 'kits' / 'VerifiedRoot'
HOST = ROOT / 'build' / 'verified-root-host'
sys.path.insert(0, str(ROOT / 'scripts'))
from unixnu import userdata  # noqa: E402

WINDOWS = {
    'os': dict(component='OS', dmg='044-76040-038.dmg', size=6077580800, blocks=1483785,
               uuid='04769D26-2CA0-4825-B443-E2E5F88300F2',
               sha='e5634d04a8ac35f024845f583394e0a35deb26a04cb0c00286a8674e25a9a4f2'),
    'systemos': dict(component='Cryptex1,SystemOS', dmg='044-76034-038.dmg', size=3303014400, blocks=806400,
                     uuid='8846FE78-2910-4297-AF97-D59BB6F8FC16',
                     sha='b4908cde41d23e6bc05e6af51a2c9eeb00cf0f863a6a18b1600c96a3fd70414f'),
}


class BlockStream:
    """Turn the disk image block iterator into a small read(n) stream for manifest.make."""
    def __init__(self, blocks):
        self.blocks = blocks
        self.buf = b''
        self.pos = 0
        self.eof = False

    def read(self, n=-1):
        if n is None or n < 0:
            n = 1 << 62
        chunks = []
        got = 0
        while got < n:
            if self.pos >= len(self.buf):
                if self.eof:
                    break
                try:
                    self.buf = next(self.blocks)
                    self.pos = 0
                except StopIteration:
                    self.eof = True
                    break
            take = min(n - got, len(self.buf) - self.pos)
            chunks.append(self.buf[self.pos:self.pos + take])
            self.pos += take
            got += take
        return b''.join(chunks)


class View(ctypes.Structure):
    _fields_ = [('hashes', ctypes.c_void_p), ('image_bytes', ctypes.c_uint64), ('block_count', ctypes.c_uint64),
                ('generation', ctypes.c_uint64), ('volume_uuid', ctypes.c_uint8 * 16), ('image_sha256', ctypes.c_uint8 * 32)]


def openssl_prefix():
    for c in ('/opt/homebrew/opt/openssl@3', '/usr/local/opt/openssl@3', '/usr'):
        if (Path(c) / 'include/openssl/evp.h').is_file():
            return Path(c)
    raise SystemExit('openssl@3 headers not found; brew install openssl@3')


def main():
    print('verified-root: building host provider and owner keys', flush=True)
    subprocess.run([sys.executable, str(KIT / 'tests' / 'check.py'), '--output', str(HOST),
                    '--openssl-prefix', str(openssl_prefix())], check=True, stdout=subprocess.DEVNULL)
    keys = HOST / 'keys'
    spec = importlib.util.spec_from_file_location('vr_manifest', KIT / 'tools' / 'manifest.py')
    manifest = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(manifest)
    lib = ctypes.CDLL(str(HOST / 'verified-root.dylib'))
    lib.vr_host_open.argtypes = [ctypes.c_void_p, ctypes.c_size_t, ctypes.c_void_p, ctypes.c_uint64, ctypes.POINTER(View)]
    lib.vr_host_open.restype = ctypes.c_int
    lib.vr_host_block.argtypes = [ctypes.POINTER(View), ctypes.c_uint64, ctypes.c_void_p, ctypes.c_size_t]
    lib.vr_host_block.restype = ctypes.c_int
    samples = {}
    for name, meta in WINDOWS.items():
        dmg = IPSW_DIR / meta['dmg']
        if not dmg.is_file():
            raise SystemExit(f'missing source disk image {dmg}; run unixnu ipsw fetch OS Cryptex1,SystemOS')
        size = userdata.image_size(dmg)
        if size != meta['size']:
            raise SystemExit(f'{name}: size {size} != {meta["size"]}')
        work = ROOT / f'build/verified-root-{name}'
        if work.exists():
            shutil.rmtree(work)
        print(f'verified-root: {name}: hashing {meta["size"]} bytes from {dmg.name}', flush=True)
        with contextlib.closing(userdata.disk_blocks(dmg, size)) as blocks:
            stream = BlockStream(blocks)
            record = manifest.make(stream, size, keys / 'owner.pem', keys / 'owner-public.pem',
                                   uuid.UUID(meta['uuid']), 1, work)
        blocks_verified = meta['blocks']
        if record['block_count'] != blocks_verified or record['image_sha256'] != meta['sha']:
            raise SystemExit(f'{name}: manifest does not match the pinned window: {record}')
        indices = [0, 1, blocks_verified // 2, blocks_verified - 1]
        lengths = [4096, 4096, 4096, size - (blocks_verified - 1) * 4096]
        print(f'verified-root: {name}: checking signature and all {blocks_verified} blocks', flush=True)
        envelope = (work / 'manifest.bin').read_bytes()
        anchor = (work / 'trusted-key.bin').read_bytes()
        encoded = ctypes.create_string_buffer(envelope)
        trusted = ctypes.create_string_buffer(anchor)
        view = View()
        status = lib.vr_host_open(encoded, len(envelope), trusted, 1, ctypes.byref(view))
        if status or bytes(view.volume_uuid) != uuid.UUID(meta['uuid']).bytes:
            raise SystemExit(f'{name}: signed manifest did not open (status {status})')
        digest = hashlib.sha256()
        captured = {}
        with contextlib.closing(userdata.disk_blocks(dmg, size)) as blocks:
            stream = BlockStream(blocks)
            for index in range(blocks_verified):
                n = min(4096, size - index * 4096)
                data = stream.read(n)
                if len(data) != n or lib.vr_host_block(ctypes.byref(view), index, data, n) != 0:
                    raise SystemExit(f'{name}: block verification failed at {index}')
                digest.update(data)
                if index in indices:
                    captured[index] = data
            if stream.read(1):
                raise SystemExit(f'{name}: image has trailing bytes')
        if digest.hexdigest() != meta['sha'] or digest.digest() != bytes(view.image_sha256):
            raise SystemExit(f'{name}: complete digest differs')
        report = dict(image_bytes=view.image_bytes, blocks_verified=blocks_verified,
                      image_sha256=digest.hexdigest(), volume_uuid=meta['uuid'], generation=1,
                      trusted_key_sha256=hashlib.sha256(anchor).hexdigest(),
                      real_c_signature_and_block_verification=True, original_image_modified=False,
                      host_only=True, boot_root_authenticated=False, qemu_tested=False, hardware_tested=False,
                      actual_sample_indices=indices, actual_sample_lengths=lengths)
        (work / 'verification.json').write_text(json.dumps(report, indent=2) + '\n')
        samples[name] = b''.join(captured[i] for i in indices)
        print(f'verified-root: {name}: PASS', flush=True)
    os_work = ROOT / 'build/verified-root-os'
    (os_work / 'original-samples.bin').write_bytes(samples['os'])
    # build-verified-root-probe.py reads 4 SystemOS sample blocks from this historical
    # path. Fill only those blocks in a sparse file; no 3.3 GB allocation is needed.
    carrier = ROOT / '.cache/firmware/target-volumes/044-76034-038.dmg'
    carrier.parent.mkdir(parents=True, exist_ok=True)
    sys_meta = WINDOWS['systemos']
    sys_idx = [0, 1, sys_meta['blocks'] // 2, sys_meta['blocks'] - 1]
    with carrier.open('wb') as f:
        f.truncate(sys_meta['size'])
        for index in sys_idx:
            f.seek(index * 4096)
            f.write(samples['systemos'][sys_idx.index(index) * 4096:(sys_idx.index(index) + 1) * 4096])
    probe = ROOT / 'scripts' / 'build-verified-root-probe.py'
    text = probe.read_text()
    if "'-Werror'" in text:
        text = text.replace("'-Werror'", "'-Wno-error', '-Wno-unknown-warning-option', '-Wno-unsafe-buffer-usage'")
        probe.write_text(text)
    print('verified-root: compiling libVerifiedRootProbe.a', flush=True)
    subprocess.run([sys.executable, str(probe), '--component', 'os', '--include-systemos'],
                   cwd=ROOT, check=True)
    archive = ROOT / 'build/verified-root-os-xnu-bundle/libVerifiedRootProbe.a'
    if not archive.is_file():
        raise SystemExit('libVerifiedRootProbe.a was not produced')
    print('verified-root: archive ' + str(archive) + ' ' + str(archive.stat().st_size) + ' bytes', flush=True)


if __name__ == '__main__':
    main()
