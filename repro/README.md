# 从干净目录构建 DBY-W09

目标是 MatePad 11 DBY-W09、iPad7,1 / j120ap、iPadOS 17.7.11（21H461）。本流程生成预链接内核和 preload 镜像。它不会写设备，也不生成 userdata。已知硬件差异和验收范围见[开发进度](../docs/PROGRESS.zh-CN.md)。

## 1. 先检查源码

使用 Ubuntu 24.04 或该版本的 WSL，工作区放在区分大小写的 Linux 文件系统上，路径避免空格。先安装 Git、Python 3.11 以上版本、GCC、G++、UBSan、rsync、mtools、openssl、patch、llvm-18 和 device-tree-compiler。以下命令从设备仓根目录执行。

```bash
python3 scripts/check-repository.py --quiet
python3 experiments/check.py
export DBY_WORK="$HOME/dby-21H461"
export DBY_INPUTS="$HOME/dby-private/21H461"
mkdir -p "$DBY_INPUTS/novatek"
bash repro/deps.sh
```

`DBY_WORK` 专供本次构建使用，默认在本仓被忽略的 `.local-work` 下。不要指向共享源码树。`DBY_INPUTS` 默认为 `$DBY_WORK/inputs`。实验版本先按[实验说明](../experiments/README.md)选择，另用干净目录。已有同名依赖但版本不符时，脚本会停止。

[依赖脚本](deps.sh)固定 UniXNU core `7b5551f`、UEFI `423e222` 和 Ath12kWifi `28de7b9`，按 Git 子模块及 `unixnu.lock` 解析其余依赖。核心、UEFI、20 个核心子模块及设备仓 feeds 通过 [Gitee 组织](../docs/REPOSITORIES.md)获取。子模块地址仅对本次 Git 命令重定向，不改全局配置。Ath12kWifi 仍从 GitHub 获取。核心会在首次编译时继续下载 feeds 和 LLVM、Libc 参考源码。网络需要能访问 Gitee、GitHub、kernel.org 和上游归档站点。Linux、FreeBSD 使用模块锁文件中的完整提交，QcaBluetooth 的 Linux 文件按 SHA-256 检查。仓内保留板级 HID、UFS 与蓝牙适配及各自许可。Wi-Fi 的 MHI 修改应用到 `tools/prepare.sh`，不依赖现成的 `boot.c`。

## 2. 准备工具链和外部输入

Linux 使用 core 的定制 clang 和 Darwin 工具。已有可用环境可跳过安装。安装脚本需要管理员权限，会安装软件包并向系统写入 xcrun 等工具，适合独立的开发环境。`--check` 检查主机依赖。板级 Mach-O 辅助工具使用 Ubuntu 的 `/usr/lib/llvm-18/bin/llvm-objcopy`。

```bash
python3 "$DBY_WORK/core/scripts/linux/setup-toolchain.py" --check
sudo python3 "$DBY_WORK/core/scripts/linux/setup-toolchain.py" /opt/unixnu-linux
```

**完整构建需要私有输入。** 请从有权使用的 21H461 构建交接包和厂商固件中准备以下文件。仓库不提供 Apple 镜像、原机分区、私钥或装机种子。只有公开源码时可运行第一节的主机测试。缺少参考内核和真实双卷归档时，现有 Linux 构建链不能独立生成它们。

| `$DBY_INPUTS/` 下的路径 | 取自何处 |
| --- | --- |
| `reference.macho`、`reference.json` | 同一次合格预链接产生的内核及映射计划。历史构建树 `tree/build/xnu-prelink/native-owner-ufs-cpu-desktop-v9-hid-init-candidate.{macho,json}`。HID、显示及 PMGR 共用这对文件。原版 kernelcache 不能替代。 |
| `kernelcache.decompressed` | 从目标 IPSW 的 KernelCache 解包出的 arm64 Mach-O，对照 `board.toml` 的预链接摘要。 |
| `libVerifiedRootProbe.a` | `tree/build/verified-root-os-xnu-bundle/` 中真实 OS 与 SystemOS 双策略归档。上游生成流程涉及 macOS 和原始卷，空实现无法启动。 |
| `novatek/nt36523_Z1100.bin`、`nt36523_Z1300.bin`、`nt36523_Z2700.bin` | 三份均放在 `novatek/`，来源见 [proprietary-files.txt](../proprietary-files.txt) 和 [触控提取工具](../scripts/extract-afe-firmware.py)。 |
| `data.dbr` | 仅打包需要。保留本人安装的 APFS Data 种子，首次生成需 macOS。卷 UUID 必须与 `configs/dby_w09_defconfig` 一致，变更后重建内核。 |
| `gpuaddon.bin`、`owner-trust.bundle` | 仅打包需要。使用[运行时说明](../runtime-tools/README.md)生成配套文件。重现 R144 需用 `--reference`。 |

[七项内核输入校验表](kernel-inputs.sha256)限定这套参考构建。历史参考文件在不同机器上可能使用不同名称。先核对摘要，不要用旧编译缓存填补缺失项。

```bash
(cd "$DBY_INPUTS" && sha256sum -c "$OLDPWD/repro/kernel-inputs.sha256")
bash repro/build.sh kernel
```

## 3. 构建和验收 payload

直接运行 `payload` 目标也会重新编译内核。示例每次生成新平台种子，已有安装应使用自己的既有值。不要把种子写入 Git。`JOBS` 默认 8，可按内存调整。

```bash
export UNIXNU_UNIQUE_CHIP_ID="$(openssl rand -hex 8)"
JOBS=8 bash repro/build.sh payload
out="$DBY_WORK/core/out/dby-w09/ipados-17.7.11-21H461/dby_w09"
python3 repro/verify.py "$out" "$DBY_INPUTS" "$PWD"
python3 "$DBY_WORK/core/scripts/porting-record.py" check --device "$PWD"
```

产物为 `$out/kernel/kernel.macho`、`$out/payload/payload.img` 和旁边的 `payload.json`。失败先看 `$out/logs/`。首次 bootstrap 用于产生编译记录，可能在缺少归档处停止，最终链接及预链接必须成功。脚本要求 PMGR 通过真实绑定审计，并用 mtools 从 FAT 重新读取内核、ADT、trust、GPU 附件和 Data，对照清单与本次输入。入口补丁使 FAT 中的内核与预链接输出拥有不同的摘要。构建种子和路径会影响结果。

**独立的 4.2 boot 重打包**只接受已记录的 Mu 镜像和同一版原厂 boot。工具核对输入及结果，替换整段四棵 FDT，保留原 UEFI 内核，拒绝覆盖已有文件。不会修改 dtbo。不是 UEFI 从源码编译的替代流程。

```bash
python3 repro/boot42.py Mu-dby_w09-stockdtb-debug.img boot-4.2.img Mu-dby_w09-42dtb.img
```

## 4. 验收记录 · 2026-12-14

### 从 Gitee 默认分支复建

从 `main` 全新克隆 `5d75326`，用 Gitee 下载的核心、UEFI 和 20 个子模块构建。4 条板级 feed 的锁定提交另经 Git 拉取核对。复用了已安装的工具链、部分 feed 源码缓存、无线驱动源码及上述私有输入。未做全新主机安装或刷机。运行 `bash repro/build.sh payload` 后，FAT 内嵌文件校验通过。旧回归仍为 86/94，失败项与下方记录一致。

| 产物 | SHA-256 |
| --- | --- |
| 预链接内核 | `ba1463c85e3946f1a451c5f5cc07cc1250cb3cb051986a8ee31a5a6ae1205bb4` |
| preload（208 MiB） | `de947db48b5071986e417a274e30e29f9a2b45ad2c14498a93facc054a2802d6` |

### 早期离线构建

在 Ubuntu 24.04 的全新设备仓克隆 `911d09d` 上，清空编译输出后以 `unshare -n` 隔离网络运行 `bash repro/build.sh payload`。复用了本地固定版本的源码依赖、已装工具链和表列私有输入。随后补充了稀疏检出锁定和 4.2 重打包工具。本轮没有从空主机联网安装全部依赖，也未重跑 macOS 工具链。

| 检查 | 结果 |
| --- | --- |
| 内核 | `9e0a32bc2d4093f4518fa2699f8d3befed55bfb805de40e36613eabf003c1085` |
| preload | 218,103,808 字节，`d71cde1bcc4ec4b98e82bf602beafbe3da343ad50c0612efba260ceec3302e5a` |
| boot 重打包 | 与历史 4.2 镜像逐字节相同，`1dd21c4406ced50d4b8d44d2d4548069997d2b420b80cbf1e718de8d71b7665d` |
| 仓库、移植记录和实验 | 463 项检查、16 个区域、28 组可选实验通过。完整 Wi-Fi 和 USB 主机测试需传入依赖目录。 |
| 旧版 `python3 scripts/check-regression.py --out "$out"` | **86/94 通过**。原门禁和基准文件均已保留，未通过实机发布验收。 |

旧门禁报告 3 项关键参数差异（暂停 `dby-pa=3`、CPU 模式从 3 改到 4、缺少 `dby-torch=1`）、1 项参数集合差异（还涉及 `offline-legacy-retire=1`）、3 项运行时输入摘要变化及 1 项 ADT 长度变化（14,736 到 16,052 字节）。当前参数为 977 字节。新镜像只完成离线验证，不可据此宣称原有功能全部正常。未操作设备，未生成或写入 userdata。
