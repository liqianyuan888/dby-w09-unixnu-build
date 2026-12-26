# UniXNU · DBY-W09 组织仓库导航

开发华为 MatePad 11（DBY-W09，SM8250）时，请从[设备仓 21H461 开发线](https://gitee.com/uni-xnu-dby-w09/UniXNU-dby_w09/tree/main)进入。默认实验基线为 R144。先查看[开发进度](https://gitee.com/uni-xnu-dby-w09/UniXNU-dby_w09/blob/main/docs/PROGRESS.zh-CN.md)，按[构建说明](https://gitee.com/uni-xnu-dby-w09/UniXNU-dby_w09/blob/main/repro/README.md)准备工具与私有输入。只做[离线回归](https://gitee.com/uni-xnu-dby-w09/UniXNU-dby_w09/blob/main/experiments/README.md)无需连接平板。

下表覆盖 2026-12-14 的 32 个公开仓库。链接指向各仓首页，右栏记录 21H461 参考构建的版本及板级覆盖关系。短提交号供核对，正式构建以设备仓依赖脚本、锁文件和核心子模块为准。只修改同名仓库的默认分支不会自动更新设备构建。

## 设备和构建入口

| 仓库 | 职责 | 21H461 构建来源 |
| --- | --- | --- |
| [UniXNU-dby_w09](https://gitee.com/uni-xnu-dby-w09/UniXNU-dby_w09) | 板级配置、驱动、补丁、构建、验证 | 默认分支 `main` 提供复现入口 |
| [UniXNU](https://gitee.com/uni-xnu-dby-w09/UniXNU) | 核心构建工具、系统配置、组件目录 | [核心快照](https://gitee.com/uni-xnu-dby-w09/UniXNU/commit/7b5551f27d0eb576b4b6cb38b63c76c7d1361c77) `7b5551f` |
| [uefi-dby_w09](https://gitee.com/uni-xnu-dby-w09/uefi-dby_w09) | Mu-Silicium UEFI 与平台启动 | `423e222`，4.2 boot 重打包还需原始镜像 |
| [UniXNU-sm8250-common](https://gitee.com/uni-xnu-dby-w09/UniXNU-sm8250-common) | SM8250 设备树与共享平台定义 | `feeds.toml` 固定 Gitee 镜像的 `a6e7e36` |

## 启动、处理器与存储

| 仓库 | 职责 | 21H461 构建来源 |
| --- | --- | --- |
| [DarwinBoot](https://gitee.com/uni-xnu-dby-w09/DarwinBoot) | UEFI 到 Darwin 的启动交接 | 核心子模块 `5243c68` |
| [ArmDTPlatform](https://gitee.com/uni-xnu-dby-w09/ArmDTPlatform) | ARM 设备树平台服务 | 核心子模块 `e8bd8d5` |
| [ArmCpu](https://gitee.com/uni-xnu-dby-w09/ArmCpu) | CPU、中断控制器和定时器 | 生成树指向核心子模块 `d90e457` |
| [ArmCpu-dby](https://gitee.com/uni-xnu-dby-w09/ArmCpu-dby) | DBY 早期中断与定时器适配 | 保留 feed 版本 `a9c4585`，生成树实际使用 ArmCpu |
| [ArmSmmu4K](https://gitee.com/uni-xnu-dby-w09/ArmSmmu4K) | 4 KiB 页的 SMMU 支持 | 核心子模块 `83969cd` |
| [XnuPrelink](https://gitee.com/uni-xnu-dby-w09/XnuPrelink) | XNU 预链接工具 | 核心子模块 `440589b` |
| [VerifiedRoot](https://gitee.com/uni-xnu-dby-w09/VerifiedRoot) | 根卷验证策略 | 核心子模块 `974f043`，还需配套私有归档 |
| [AppleKeyStoreState](https://gitee.com/uni-xnu-dby-w09/AppleKeyStoreState) | KeyStore 状态接口 | 核心子模块 `6ff4f11` |
| [SoftwareAES](https://gitee.com/uni-xnu-dby-w09/SoftwareAES) | AES 软件实现 | 核心子模块 `da07dd5` |
| [NativeUfs-alioth](https://gitee.com/uni-xnu-dby-w09/NativeUfs-alioth) | SM8250 UFS 参考实现 | 设备仓 `drivers/ShengUfs` 由构建脚本显式指定 |
| [RamBlock](https://gitee.com/uni-xnu-dby-w09/RamBlock) | 内存块设备 | 核心子模块 `4be2d7e` |
| [VirtioMmioBlock](https://gitee.com/uni-xnu-dby-w09/VirtioMmioBlock) | Virtio MMIO 块设备与存储接口 | 核心子模块 `4e1013e` |

## 显示与图形

| 仓库 | 职责 | 21H461 构建来源 |
| --- | --- | --- |
| [GopFramebuffer](https://gitee.com/uni-xnu-dby-w09/GopFramebuffer) | GOP 帧缓冲与显示交接 | 设备仓 `drivers/GopFramebuffer` |
| [Adreno740](https://gitee.com/uni-xnu-dby-w09/Adreno740) | Adreno GPU 内核驱动 | 本机为 A650，使用设备仓 `drivers/Adreno740` 和对应板级脚本 |
| [AdrenoMetal](https://gitee.com/uni-xnu-dby-w09/AdrenoMetal) | Metal 前端 | 运行时使用 R117 Metal 和 R90 Turnip，见[组装说明](https://gitee.com/uni-xnu-dby-w09/UniXNU-dby_w09/blob/main/runtime-tools/README.md) |
| [AdrenoFirmware](https://gitee.com/uni-xnu-dby-w09/AdrenoFirmware) | GPU 固件支持 | 核心子模块 `20ad3d7` |
| [AdrenoPM4](https://gitee.com/uni-xnu-dby-w09/AdrenoPM4) | PM4 命令支持 | 核心子模块 `282606b` |
| [AirNir](https://gitee.com/uni-xnu-dby-w09/AirNir) | AIR 到 NIR 的着色器编译支持 | 核心收录，未列入本次内核生成树的 kits |

## 外设、音频与供电

| 仓库 | 职责 | 21H461 构建来源 |
| --- | --- | --- |
| [QcomGeniSpi](https://gitee.com/uni-xnu-dby-w09/QcomGeniSpi) | GENI SPI 总线与触控传输 | 核心子模块 `eac47ba` |
| [QcomGeniI2c](https://gitee.com/uni-xnu-dby-w09/QcomGeniI2c) | GENI I²C 主控制器 | Gitee 组件 `b1dd985` |
| [QcomXnuUsbDebug](https://gitee.com/uni-xnu-dby-w09/QcomXnuUsbDebug) | DWC3 CDC-ACM 调试串口 | Gitee 组件 `62b2888`。原生 USB2 实验另用覆盖目录 |
| [ShengGpr](https://gitee.com/uni-xnu-dby-w09/ShengGpr) | 高通音频消息编解码 | Gitee 组件 `479e1b2` |
| [ShengAudioReach](https://gitee.com/uni-xnu-dby-w09/ShengAudioReach) | AudioReach 音频图管理 | Gitee 组件 `abb1f03` |
| [ShengCs35l43](https://gitee.com/uni-xnu-dby-w09/ShengCs35l43) | CS35L43 功放控制 | Gitee 组件 `cbb9877`，板级 SmartPA 仍暂停启用 |
| [ShengPlatformPower](https://gitee.com/uni-xnu-dby-w09/ShengPlatformPower) | PMGR 电源接口适配 | Gitee 组件 `2132395` |

Wi-Fi 和蓝牙的板级入口分别在设备仓的 `package/DbyWifiStack.cpp` 和 `package/DbyBluetooth.cpp`。Wi-Fi 依赖 Ath12kWifi `28de7b9` 与设备仓的 MHI 补丁。蓝牙适配在 `drivers/QcaBluetooth`，触控 HID 在 `drivers/ShengHidInput`。

## 其他平台与参考组件

| 仓库 | 职责 | 与当前设备的关系 |
| --- | --- | --- |
| [ArmVirtPlatform](https://gitee.com/uni-xnu-dby-w09/ArmVirtPlatform) | ARM 虚拟平台 | 当前平板配置使用 ArmDTPlatform |
| [VirtioMmioConsole](https://gitee.com/uni-xnu-dby-w09/VirtioMmioConsole) | Virtio MMIO 控制台 | 当前平板使用 QcomXnuUsbDebug |
| [QcomBaseband](https://gitee.com/uni-xnu-dby-w09/QcomBaseband) | 高通蜂窝基带 | DBY-W09 为 Wi-Fi 机型，未选择该组件 |

## 修改后如何确认生效

1. 在设备仓核对 `board.toml`、`feeds.toml`、`unixnu.lock` 和 `repro/deps.sh`。核心提供的组件另查其 `components.toml` 和 Git 子模块提交。
2. 生成构建树后检查 `tree/drivers` 与 `tree/kits` 的符号链接。板级覆盖和本地模块会改变实际使用的目录。
3. 修改共享组件时，记录新的提交、对应调用方和主机验证结果。切换设备仓引用后再做干净构建。将硬件观测和离线结果分开写入移植记录。
