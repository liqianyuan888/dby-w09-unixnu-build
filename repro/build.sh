#!/usr/bin/env bash
set -euo pipefail
D=$(cd "$(dirname "$0")/.." && pwd)
W=$(realpath -m "${DBY_WORK:-$D/.local-work}")
I=$(realpath -m "${DBY_INPUTS:-$W/inputs}")
export UNIXNU_UEFI="$W/uefi" DBY_UNIXNU_CORE="$W/core"
export DBY_ATH12K_WIFI_DIR="$W/drivers/Ath12kWifi" DBY_DEVICE_PACKAGE="$D/package"
export DBY_QCA_BLUETOOTH_DIR="$W/drivers/QcaBluetooth"
export XNU_VERIFIED_ROOT_ARCHIVE="$I/libVerifiedRootProbe.a"
export PATH="$D/repro/host/bin:$PATH"
unset UNIXNU_OUT
case "${1:-kernel}" in
  payload) : "${UNIXNU_UNIQUE_CHIP_ID:?set your own seed}"
    for f in data.dbr gpuaddon.bin owner-trust.bundle; do
      test -s "$I/$f" || { echo "Missing $I/$f" >&2; exit 1; }
    done ;;
  kernel) ;;
  *) echo "Usage: repro/build.sh [kernel|payload]" >&2; exit 2 ;;
esac
(cd "$I" && sha256sum -c "$D/repro/kernel-inputs.sha256")
bash "$D/repro/deps.sh"
extra=()
if grep -q '"dby-usb=1"' "$D/board.toml"; then
  extra=(--local-module "QcomXnuUsbDebug=${DBY_USB_TRIAL:?See experiments/README.md}/QcomXnuUsbDebug")
fi
cd "$W/core"
O=$PWD/out/dby-w09/ipados-17.7.11-21H461/dby_w09
source "$D/repro/stage.sh"
python3 "$D/repro/headers.py" "$O"
bash "$DBY_ATH12K_WIFI_DIR/tools/prepare.sh"
./unixnu defconfig dby_w09_defconfig -D "$D"
./unixnu build kernel -j "${JOBS:-8}" -D "$D" --uefi "$UNIXNU_UEFI" --local-package "$D/package" --local-module "ShengHidInput=$D/drivers/ShengHidInput" --local-module "ShengUfs=$D/drivers/ShengUfs" "${extra[@]}"
grep -q "PASS: ordinary ARM64" "$O"/logs/archive-*-build-platform-power.log || { echo "PMGR bridge audit failed" >&2; exit 1; }
sha256sum "$O/kernel/kernel.macho"
if [[ ${1:-kernel} == payload ]]; then
  ./unixnu build payload -D "$D" --uefi "$UNIXNU_UEFI" --kernel "$O/kernel/kernel.macho" --data-ramdisk "$I/data.dbr" --owner-trust-cache "$I/owner-trust.bundle" --gpu-addon "$I/gpuaddon.bin" --unique-chip-id "${UNIXNU_UNIQUE_CHIP_ID:?set your own seed}"
  python3 "$D/repro/verify.py" "$O" "$I" "$D"
fi
