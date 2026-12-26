# DBY-W09 board reference

[Project home](../README.md) · [Build guide](../repro/README.md) · [Hardware progress](PROGRESS.zh-CN.md)

Device repository for the **DBY-W09** (Huawei MatePad 11, Qualcomm SM8250 / kona). It carries
the board description, the board device tree and XNU patch order, the kernel defconfig, the board
package and build scripts, the firmware selection, the partition layout and the porting record.
Shared XNU, driver and kit implementations come from [UniXNU](https://github.com/UniXNU/UniXNU);
the SM8250 hardware description comes from the pinned feed. The build selects the local UFS and HID revisions.

Memory and storage are not fixed on this model. MatePad 11 units ship with 6 or 8 GiB of RAM and
with 128 or 256 GiB of UFS, so both are per-unit inputs rather than board constants, and this
record was measured on one 6 GiB / 128 GiB unit.

Target software: iPadOS 17.7.11 (build 21H461) with the donor identity `iPad7,1` / `j120ap`, the
same verified combination as the official [sheng](https://github.com/UniXNU/UniXNU-sheng) port.
Chip ID `0x8011`, board ID `12`.

- [Documentation](https://unixnu.com) · [Porting](https://unixnu.com/porting/) ·
  [Building](https://unixnu.com/building) · [Device record](../porting.toml)

## Per-device settings

Check these values against the target tablet before boot. The development configuration uses the LP8556 backlight path. The earlier Gitee configuration used RT8555. Check the vendor panel record before selecting a driver.

| Value | Where it is written | Read it from |
| --- | --- | --- |
| DRAM size | `board.toml` `[payload] dram_size`, and the `memory@80000000` cell in `dts/dby_w09.dts` | The unit itself. The two must be equal or the ADT generator refuses the pair, and `dram_size` is the value the payload hands DarwinBoot. |
| `userdata` LBA range | `board.toml` `[userdata]` `first_lba` / `last_lba` | A full backup of that unit's GPT (`gpt_main0.bin`, LUN 0). Never the numbers here: they describe one 128 GiB tablet's table. |
| Data volume UUID | `configs/dby_w09_defconfig` `CONFIG_XNU_OWNER_DATA_VOLUME_UUID` | The APFS volume UUID inside the Data seed you build or reuse for that unit. A seed grown from an existing one keeps its UUID; a fresh fixture does not, and then the kernel must be rebuilt. |
| Platform seed | `--unique-chip-id` at payload build time, or `UNIXNU_UNIQUE_CHIP_ID` | Per-image, not per-unit-persistent: it seeds the device tree the payload carries. Never commit it. |
| Touch firmware project | `package/DbyTouch/DbyTouchFw.h` picks among `W2599Z1100` / `1300` / `2700` at run time | The unit's own `oeminfo` partition. The driver scans it and selects; the default is this record's panel. The three images themselves come from the unit's stock package (see `proprietary-files.txt`). |

Two of these interact: the Data seed's volume UUID is compiled into the kernel, so replacing the
seed without rebuilding the kernel produces `offline scratch Data mount failed: 2`.

The kernel command line is limited to 1,000 bytes. Review the generated payload after changing `board.toml`.

## Layout

```text
repro/                      Linux dependency pins, input manifest, build and FAT verification
experiments/                optional patches, selector and host regression tests
runtime-tools/              private GPU, Bluetooth and wallpaper assembly
docs/PROGRESS.zh-CN.md      hardware observations and experiment history
board.toml                  schema 2: board, SoC feed, OS profile, [components], firmware, payload
feeds.toml                  this board's git pins: the sm8250 SoC feed and the ShengUfs driver
unixnu.lock                 resolved git sources, written by `unixnu fetch`
dts/dby_w09.dts             board device tree; the SoC feed supplies dts/sm8250.dtsi
patches/xnu/series          board XNU patch order
configs/dby_w09_defconfig   kernel configuration (owner Data volume UUID is compiled in)
configs/dby_w09_abiaudit_defconfig
                            variant used to record the storage ABI bindings
package/                    board C/C++ sources built into the kernel (boot progress, probes, policy)
scripts/                    board build recipes, ADT generator, XNU patchers, checks
proprietary-files.txt       Apple inputs and their hashes; never committed
local.toml.example          machine-specific source overrides (copy to the ignored local.toml)
porting.toml                porting record: areas, statuses and evidence
```

`package/` appears in the assembled tree as `kits/dby_w09`.

## Historical firmware boot message

Earlier builds printed `Error: Image at … start failed: Not Found` before UniXNU started.
That was Mu's `MsBootPolicy.efi`: a BDS boot option (`UefiApplicationEntryPoint`) whose entry
point returns the boot-policy status, because Silicium's `MsBootPolicyLibGetBootSequence`
returns `EFI_UNSUPPORTED`, so Mu falls back to the hardcoded HDD → USB → PXE scan and reports
`EFI_NOT_FOUND`. It is a boot-option retry, not a UniXNU failure. Wiring `UniXNUDxe` so the
platform BDS loads `UniXNU.efi` from the firmware volume by GUID (`4e07b0b`), keeping only the
official silent `SecurityLockAuditLib` instance (`bfe74bc`) and pinning `PcdDebugPrintErrorLevel`
to the errors-only value (`042a4e4`) took it off the boot path; the panel now shows the boot
menu without a log band over it (`423e222`).

## Historical porting notes

These observations describe the November firmware work. See the [current build guide](../repro/README.md) for the 21H461 input manifest.

- **The firmware FD is not byte-reproducible, and that is not a defect of this port.** The
  firmware embeds `__TIME__` and lld writes a fresh random CodeView GUID into every PDB
  reference, so no FD hash can be pinned. The equivalent proof was run per FFS: building
  `423e222` through `unixnu build firmware` and comparing the volume against the FD extracted
  from the flashed `boot` partition gives 106 of 107 FFS entries byte-identical, the outlier
  being `PcdDx_.ffs`, 8 bytes of PDB GUID after the `RSDS` signature.
- The Mu workflow `.github/workflows/active_devices.yml` inherited from the firmware upstream
  still builds all platforms and fails here; it is not this board's entry point. The board
  entry is `./unixnu build firmware --uefi <uefi checkout> --edk2 <fetched mu_basecore>
  -D ../UniXNU-dby_w09 --jobs 4` with `scripts/check-dby_w09.py` as preflight.
- Storage ABI bindings are consumed from a recorded static table
  (`scripts/build-storage-bindings.py`); the live audit that would regenerate it on this board is
  not yet wired.
- The verified-root policy and probe inputs come from a macOS-only producer; the Linux build requires
  an external two-policy archive.
- `porting.toml` is validated by `scripts/porting-record.py` from a current UniXNU checkout, and
  `.github/workflows/porting-record.yml` calls the reusable workflow from `UniXNU/UniXNU`.
