# UniXNU · 华为 MatePad 11（DBY-W09）

面向高通 SM8250（kona）的 iPadOS 17.7.11（21H461）移植。当前开发基线为 **R144**，使用 Metal、60 Hz 显示和 2732 键盘资源配置。

[组织仓库导航](docs/REPOSITORIES.md) · [开发进度](docs/PROGRESS.zh-CN.md) · [构建指南](repro/README.md) · [实验与测试](experiments/README.md) · [文档索引](docs/README.md) · [参与开发](CONTRIBUTING.md)

## 当前状态

| 功能 | 已观察到 | 待验证 |
| --- | --- | --- |
| 显示与输入 | 进入桌面，软键盘可弹出 | 数字键切换、触控释放、高刷稳定性 |
| Wi-Fi | 能扫描到热点 | 加密网络加入及联网稳定性 |
| 蓝牙 | 鼠标显示已连接 | 指针移动、点击和重连 |

已用干净克隆、缓存的依赖源码和私有输入构建 208 MiB preload 镜像。**当前镜像未上机**，旧版回归检查通过 86/94 项。[查看 8 项差异](repro/README.md)及[各轮实机证据](docs/PROGRESS.zh-CN.md)。

## 快速检查

在 Linux 或 WSL 的 Linux 文件系统中运行。需要 Git、Python 3.11+、GCC、G++ 和 UBSan。以下检查无需设备或私有镜像。

```bash
git clone https://gitee.com/uni-xnu-dby-w09/UniXNU-dby_w09.git
cd UniXNU-dby_w09
python3 scripts/check-repository.py --quiet
python3 experiments/check.py
```

## 构建与开发

1. 按[构建指南](repro/README.md)准备工具链、参考内核、VerifiedRoot 归档和厂商固件。打包还需 Data 种子和[配套运行时文件](runtime-tools/README.md)。
2. 保留默认 R144，或按[实验说明](experiments/README.md)从 28 组对照中选择一组。R156 未通过审阅，已排除。
3. 运行 `bash repro/build.sh kernel` 生成内核，或运行 `bash repro/build.sh payload` 编译并校验镜像。两条命令均不会刷机。

**上机前请核对硬件。** 当前分支使用 LP8556 背光路径，原 Gitee 基线使用 RT8555。还需核对触控、内存、分区范围和 Data 卷 UUID。详见[板级配置](docs/BOARD.md)和[移植记录](porting.toml)。

本仓采用 [BSD-2-Clause-Patent](LICENSE) 许可。第三方组件沿用各自的许可和版权声明。
