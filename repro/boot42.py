"""Reproduce the DBY-W09 HarmonyOS 4.2 boot DTB replacement from two known images."""
import argparse
import hashlib
from pathlib import Path
import struct


def checked(path, expected):
    data = path.read_bytes()
    if hashlib.sha256(data).hexdigest() != expected:
        raise SystemExit(f'Unsupported input: {path}')
    return data


def segment(data):
    def u32(offset):
        return struct.unpack_from('<I', data, offset)[0]
    page = u32(36)
    offset = page + sum((u32(i) + page - 1) // page * page for i in (8, 16, 24))
    return offset, u32(0x670), page


parser = argparse.ArgumentParser(description=__doc__)
for key in ('mu', 'stock42', 'output'):
    parser.add_argument(key, type=Path)
args = parser.parse_args()
mu = checked(args.mu, '5655f75e7104a1579e729fe0a25bb2eb5b778e2bd79eba19742b4c45aa793047')
stock = checked(args.stock42, '027f88fd6f318523925ca27a4d681d17a9bbca904b0c471ccc05e651d3da19b8')
base, _, page = segment(mu)
start, size, _ = segment(stock)
image = bytearray(mu[:base])
struct.pack_into('<I', image, 0x670, size)
image.extend(stock[start:start + size])
image.extend(bytes(-len(image) % page))
digest = hashlib.sha256(image).hexdigest()
if digest != '1dd21c4406ced50d4b8d44d2d4548069997d2b420b80cbf1e718de8d71b7665d':
    raise SystemExit('Unexpected boot image')
with args.output.open('xb') as f:
    f.write(image)
print(digest, args.output)
