#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Convert an extracted 7570 wallpaper directory to the five R144 assets."""
import argparse
import hashlib
from pathlib import Path
import shutil
import subprocess
import tempfile
from PIL import Image

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('source', type=Path, help='extracted 7570 .ca directory')
parser.add_argument('output', type=Path, help='new private output directory')
args = parser.parse_args()
args.output.mkdir(parents=True, exist_ok=False)
for name in ('index.xml', 'assetManifest.caml', 'main.caml'):
    shutil.copyfile(args.source/name, args.output/name)
with tempfile.TemporaryDirectory() as tmp:
    for stem in ('J120', 'J120-Dark'):
        original = args.source/'assets'/(stem+'.HEIC')
        decoded = Path(tmp)/(stem+'.png')
        output = args.output/decoded.name
        subprocess.run(['heif-convert', original, decoded], check=True)
        with Image.open(decoded) as image:
            if image.size != (3416, 3416):
                raise ValueError(f'unexpected wallpaper dimensions {image.size}')
            thumb = image.convert('RGB').resize((2048, 2048), Image.Resampling.LANCZOS)
            thumb.info.clear()
            thumb.save(output, optimize=True)
        print(hashlib.sha256(output.read_bytes()).hexdigest(), output.name)
