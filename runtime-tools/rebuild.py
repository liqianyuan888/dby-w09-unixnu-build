#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Reconstruct the paired DBY-W09 R144 runtime inputs from private local assets."""
import argparse
import hashlib
import plistlib
import struct
import subprocess
import tempfile
import uuid
import zlib
from pathlib import Path

HERE = Path(__file__).resolve().parent
ADDON = '9ca068f3375b200bcc5b103ca37ae45a74b233c7495287c73b52d67feca27c48'
TRUST = '1efd095e33d56948aeed9a151258ea24a31b330b2b63aa1007e82bba2cfecce6'


def sha(data):
    return hashlib.sha256(data).digest()


def check(condition, message):
    if not condition:
        raise ValueError(message)


def unpack(path):
    data = path.read_bytes()
    magic, count, zero, total = struct.unpack_from('<8sIIQ', data)
    check((magic, zero, total) == (b'NGPUADD2', 0, len(data)), f'bad addon {path}')
    at = 24
    entries = {}
    for _ in range(count):
        n, mode, length, compressed = struct.unpack_from('<IIQQ', data, at)
        at += 24
        check(n > 1 and data[at+n-1] == 0, 'bad entry name')
        name = data[at:at+n-1].decode()
        at += (n+7) & ~7
        body = zlib.decompress(data[at:at+compressed])
        check(len(body) == length and name not in entries, f'bad entry {name}')
        entries[name] = body
        at += (compressed+7) & ~7
    check(at == total, 'incorrect archive size')
    return entries


def record(name, body, mode=0o644):
    key = name.encode() + b'\0'
    blob = zlib.compress(body, 9)
    header = struct.pack('<IIQQ', len(key), mode, len(body), len(blob))
    return header + key + bytes(-len(key) % 8) + blob + bytes(-len(blob) % 8)


def directory(data, detached=None):
    """Locate the primary SHA-256 CodeDirectory and check the signed page hashes."""
    if detached is None:
        check(data[:4] == bytes.fromhex('cffaedfe'), 'expected a thin little-endian Mach-O')
        at = 32
        for _ in range(struct.unpack_from('<I', data, 16)[0]):
            command, size = struct.unpack_from('<II', data, at)
            if command == 29:
                start = struct.unpack_from('<I', data, at+8)[0]
                break
            at += size
        else:
            raise ValueError('missing LC_CODE_SIGNATURE')
        sig = data
        limit = start
    else:
        sig, start, limit = detached, 0, len(data)
    magic, size, count, kind, off = struct.unpack_from('>5I', sig, start)
    check(magic == 0xfade0cc0 and count > 0 and kind == 0 and start+size <= len(sig),
          'bad signature')
    cd = start + off
    magic, n, version, flags, first, _, special, pages, signed = struct.unpack_from('>9I', sig, cd)
    check(magic == 0xfade0c02 and signed == limit and sig[cd+36:cd+38] == bytes([32, 2]),
          'unexpected CodeDirectory')
    page = 1 << sig[cd+39]
    check(pages == (limit+page-1)//page and first+32*pages <= n <= size-off,
          'bad CodeDirectory bounds')
    for i in range(pages):
        slot = cd + first + 32*i
        block = data[i*page:min(limit, (i+1)*page)]
        check(sha(block) == sig[slot:slot+32], f'invalid page {i}')
    return sha(sig[cd:cd+n])[:20], cd+first, special, page, flags


def metal(turnip, plugin):
    base = 'addons/NativeAdrenoMetal.bundle/'
    names = ['Info.plist', 'NativeAdrenoMetal', '_CodeSignature/CodeResources',
             'gpu-build.json', 'libvulkan_freedreno.dylib']
    info, exe, seal, meta, dll = names
    old, new = unpack(turnip), unpack(plugin)
    entries = {k: new[base+k] for k in names}
    check(b'R117 encoder' in entries[exe], 'missing R117 scheduling code')
    _, slot, special, _, flags = directory(entries[exe])
    check(special >= 3 and flags == 2, 'expected ad hoc bundle signature')
    check(entries[exe][slot-32:slot] == sha(entries[info]) and
          entries[exe][slot-96:slot-64] == sha(entries[seal]), 'bad original resource seal')
    manifest = plistlib.loads(entries[seal])
    original = plistlib.loads(old[base+seal])
    entries[dll] = old[base+dll]
    for key, digest, field in [('files', hashlib.sha1, None), ('files2', hashlib.sha256, 'hash2')]:
        manifest[key][dll] = original[key][dll]
        for name, item in manifest[key].items():
            expected = item[field] if field else item
            check(digest(entries[name]).digest() == expected, f'bad sealed resource {name}')
    entries[seal] = plistlib.dumps(manifest)
    image = entries[exe]
    entries[exe] = image[:slot-96] + sha(entries[seal]) + image[slot-64:]
    ids = [directory(entries[name])[0] for name in (exe, dll)]
    records = [record(base+k, entries[k], 0o755 if k in (exe, dll) else 0o644) for k in names]
    records.append(record('addons/NativeAdrenoMetal.publish', b'1\n'))
    return records, ids


def daemon(source):
    """Reapply R132, R138, R139 and R141 to the T970-prepared 21H461 daemon."""
    _, first, _, page, flags = directory(source)
    check(page == 4096 and flags == 2 and
          sha(source[:0x952f00]).hex() == 'eb1de3a9b0ef146dd0fedb363396e22f148cfe3cfcd18b5ee4c59a22d3bd44dc',
          'expected the prepared 21H461 bluetoothd with the five T970 adaptations')
    data = bytearray(source)
    # For H4 the pre-shutdown callback is absent. Preserve other dispatches.
    struct.pack_into('<4I', data, 0x15f244, 0x7100053f, 0x54fffc09, 0xf9403100, 0xd61f0000)
    # Preserve the primary address object across both optional error-log calls.
    for at, word in [(0x20ed6c, 0xaa0003f4), (0x20ed7c, 0xaa1403e0),
                     (0x20edd0, 0xaa0003f4), (0x20edfc, 0xaa1403e0),
                     (0x20edf0, 0x14000000 | (((0x20ebf8-0x20edf0)//4) & 0x3ffffff))]:
        struct.pack_into('<I', data, at, word)
    # Use the native static address on status 103 only.
    with tempfile.TemporaryDirectory() as tmp:
        obj, raw = Path(tmp)/'fallback.o', Path(tmp)/'fallback.bin'
        subprocess.run(['llvm-mc', '-triple=aarch64', '-filetype=obj',
                        HERE/'r139-address.s', '-o', obj], check=True)
        subprocess.run(['llvm-objcopy', '-O', 'binary', '--only-section=.text', obj, raw], check=True)
        code = raw.read_bytes()
    check(len(code) == 72 and code[-4:] == bytes.fromhex('0a000014'), 'bad R139 assembly')
    data[0x20f7d8:0x20f820] = code
    # Select the single-advertiser GAP initialization path.
    struct.pack_into('<I', data, 0x5a4110, 0x2a1f03e2)
    for index in (0x15f, 0x20e, 0x20f, 0x5a4):
        slot = first + index*32
        data[slot:slot+32] = sha(data[index*page:(index+1)*page])
    return data, directory(data)[0]


def module(ids):
    hashes = sorted(set(ids))
    name = 'org.unixnu.owner:' + ''.join(h.hex() for h in hashes)
    ident = uuid.uuid5(uuid.NAMESPACE_URL, name).bytes
    return struct.pack('<I16sI', 2, ident, len(hashes)) + b''.join(h+b'\2\0\0\0' for h in hashes)


def bundle(base, bt, gpu, reference):
    if sha(base).hex() == '7416ca4f8377146626bb284e2133c76bee6cb4e3ee0af5d648b186235a7323a7':
        # The historical image retained an older Metal and Vulkan module too.
        # Do not grant those two unused entries in a fresh development build.
        if not reference:
            return (struct.pack('<5I', 4, 20, 59516, len(base)+8, len(base)+8+len(module(bt)))
                    + base[12:] + module(bt) + module(gpu))
        prior = module([bytes.fromhex('a6c78eb05f0e5f618b6f27919eff01c87d448991'),
                        bytes.fromhex('c386bca9bb94ccf6cc5d3412e71f9cac2351e116')])
        base = struct.pack('<4I', 3, 16, 59512, 61360) + base[12:] + prior
    check(reference, 'for development supply the original static + System trust bundle')
    check(sha(base).hex() == 'd27ce41c53abf69d9e488fcd16e078993b5c1d6c76b5652c5d140c608cd9075b',
          'expected the original three-module 21H461 owner input')
    count, *offsets = struct.unpack_from('<4I', base)
    bluetooth = module(bt)
    header = struct.pack('<6I', count+2, *(o+8 for o in offsets),
                         len(base)+8, len(base)+8+len(bluetooth))
    return header + base[16:] + bluetooth + module(gpu)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('turnip', 'metal', 'bt', 'wallpaper', 'trust', 'out'):
        parser.add_argument('--'+key, type=Path, required=True)
    parser.add_argument('--reference', action='store_true', help='require both exact R144 hashes')
    args = parser.parse_args()
    records, gpu = metal(args.turnip, args.metal)
    blue = (args.bt/'bin/BlueTool').read_bytes()
    service, daemon_id = daemon((args.bt/'bin/bluetoothd').read_bytes())
    cache = (args.bt/'xpc/launchd.plist').read_bytes()
    signature = (args.bt/'xpc/launchd.plist.sig').read_bytes()
    jobs = plistlib.loads(cache)['LaunchDaemons']
    for label, binary in [('org.unixnu.bluetooth.bluetool', 'BlueTool'), ('com.apple.bluetoothd', 'bluetoothd')]:
        job = jobs[f'/System/Library/LaunchDaemons/{label}.plist']
        check(job['ProgramArguments'][0] == '/private/var/ngpu/bt-bin/'+binary, f'wrong job {label}')
    bt = [directory(blue)[0], daemon_id, directory(cache, signature)[0]]
    records.extend([record('bt-bin/BlueTool', blue, 0o755),
                    record('bt-bin/bluetoothd', service, 0o755),
                    record('wifi-xpc/launchd.plist', cache),
                    record('wifi-xpc/launchd.plist.sig', signature)])
    for name in ['index.xml', 'assetManifest.caml', 'main.caml', 'J120.png', 'J120-Dark.png']:
        data = (args.wallpaper/name).read_bytes()
        if name == 'main.caml':
            for stem in (b'J120', b'J120-Dark'):
                data = data.replace(b'assets/'+stem+b'.HEIC', stem+b'.png')
        records.append(record('wallpaper/'+name, data))
    records.append(record('tu_debug', b'nocb\n'))
    records.append(record('addons/NativeAdrenoMetal.primelist', (HERE/'t970-prime-list.txt').read_bytes()))
    body = b''.join(records)
    addon = struct.pack('<8sIIQ', b'NGPUADD2', len(records), 0, len(body)+24) + body
    trust = bundle(args.trust.read_bytes(), bt, gpu, args.reference)
    outputs = [('gpuaddon.bin', addon, ADDON), ('owner-trust.bundle', trust, TRUST)]
    for name, data, expected in outputs:
        digest = sha(data).hex()
        print(digest, name, 'R144' if digest == expected else 'local build')
        check(not args.reference or digest == expected, f'{name} differs from R144')
    args.out.mkdir(parents=True, exist_ok=False)
    for name, data, _ in outputs:
        (args.out/name).write_bytes(data)


if __name__ == '__main__':
    main()
