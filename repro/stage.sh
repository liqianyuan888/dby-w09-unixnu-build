#!/usr/bin/env bash
# Invoked from build.sh after verifying the input set.
set -euo pipefail
b="$O/tree/build"
mkdir -p "$b"/{verified-root-os-xnu-bundle,xnu-prelink,display-analysis} "$D/.cache/firmware/"{novatek,kernelcache.macho}
cp "$I/libVerifiedRootProbe.a" "$b/verified-root-os-xnu-bundle/"
cp "$D/repro/reference/mobile-graphics-legacy-abi.json" "$b/display-analysis/"
for stem in native-owner-mobile-graphics native-owner-ufs-cpu-desktop-v9-hid-init; do
    for ext in json macho; do
        cp "$I/reference.$ext" "$b/xnu-prelink/$stem-candidate.$ext"
    done
done
cp "$I"/novatek/nt36523_Z{1100,1300,2700}.bin "$D/.cache/firmware/novatek/"
cp "$I/kernelcache.decompressed" "$D/.cache/firmware/kernelcache.macho/kernelcache.release.ipad7.decompressed"
export UNIXNU_KERNELCACHE="$I/kernelcache.decompressed"
