#!/usr/bin/env bash
set -euo pipefail
D=$(cd "$(dirname "$0")/.." && pwd)
W=$(realpath -m "${DBY_WORK:-$D/.local-work}")
pin() {
    local dir=$W/$1 sha=$2 url=$3
    if [[ ! -e "$dir" ]]; then
        git init -q "$dir"
        git -C "$dir" remote add origin "$url"
    fi
    [[ -d "$dir/.git" ]] || { echo "Not a dependency checkout: $dir" >&2; exit 1; }
    if ! git -C "$dir" rev-parse --verify HEAD >/dev/null 2>&1; then
        git -C "$dir" fetch --depth=1 origin "$sha"
        git -C "$dir" checkout -q --detach FETCH_HEAD
    fi
    [[ $(git -C "$dir" rev-parse HEAD) == "$sha" ]] || { echo "Wrong revision in $dir. Use a fresh DBY_WORK." >&2; exit 1; }
}
pin core 7b5551f27d0eb576b4b6cb38b63c76c7d1361c77 https://gitee.com/uni-xnu-dby-w09/UniXNU.git
pin uefi 423e222159dfa159d788769554007455d34e6193 https://gitee.com/uni-xnu-dby-w09/uefi-dby_w09.git
pin drivers/Ath12kWifi 28de7b91d7a880682b777e0e3564245a99dbc3f5 https://github.com/UniXNU/Ath12kWifi.git
wifi=$W/drivers/Ath12kWifi
if [[ $(sha256sum "$wifi/tools/prepare.sh" | cut -d' ' -f1) == 82180265050a53a230321cac24a36fe419b93bd3a7df4bb77d2f83bc96cee7b5 ]]; then
    git -C "$wifi" apply "$D/repro/patches/ath12k.patch"
fi
echo "eadc7bc3fe347df72e807f614fc3210e1956b8975f9173dbd417b9dab81ea85f  $wifi/tools/prepare.sh" | sha256sum -c -
# Only redirect the pinned core's UniXNU modules for this invocation.
git -C "$W/core" -c url.https://gitee.com/uni-xnu-dby-w09/.insteadOf=https://github.com/UniXNU/ \
    submodule update --init --recursive --jobs 4
python3 "$D/repro/sparse.py" "$wifi"
bash "$wifi/tools/fetch-sources.sh"
q=$W/drivers/QcaBluetooth
mkdir -p "$q"
cp -R "$D/drivers/QcaBluetooth/." "$q/"
python3 "$q/tools/prepare-linux.py"
