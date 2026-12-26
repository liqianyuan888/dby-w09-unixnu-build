# DBY-W09 文档索引

[项目首页](../README.md) · [组织仓库导航](REPOSITORIES.md) · [开发进度与实机证据](PROGRESS.zh-CN.md) · [板级配置与目录结构](BOARD.md)

## 开发入口

| 任务 | 文档 |
| --- | --- |
| 准备依赖，构建内核和 preload | [Linux 构建与验收](../repro/README.md) · [私有输入来源](../proprietary-files.txt) |
| 组装蓝牙、GPU 与壁纸资源 | [运行时输入重建](../runtime-tools/README.md) |
| 复现实验，运行主机测试 | [版本依赖和测试方法](../experiments/README.md) |
| 提交更改，查找各模块证据 | [贡献指南](../CONTRIBUTING.md) · [移植记录](../porting.toml) |

## 2026 年 11 月历史资料

以下资料保留原路径，便于追溯移植记录中的引用。旧文档中的刷写步骤、参数和功能状态仅适用于当时的构建。

| 分类 | 资料 |
| --- | --- |
| 启动与调试 | [首次构建](build-2026-11-15-first-boot-image.md) · [硬件调试](debug-2026-11-15-hardware.md) · [历史刷写记录](flash-runbook-2026-11-15.md) |
| 屏幕与触控 | [白线排查](display-white-lines-2026-11-16.md) · [显示研究](display-research-merge-2026-11-19.md) · [GENI SPI 补丁](patches/qcom-genispi-rx-underflow.patch) |
| GPU 与显示输出 | [SM8250 方案调研](gpu-8250-approach-survey-2026-11-21.md) · [直接扫描输出](gpu-direct-scanout-plan.md) |
| 高刷新率 | [规格](gpu-120fps-spec-2026-11-24.md) · [规格审阅](gpu-120fps-spec-review-2026-11-24.md) · [实施计划](gpu-120fps-plan-2026-11-24.md) · [S0a 审阅](gpu-120fps-s0a-review.md) |
| 无线 | [调研摘要](wireless-research-2026-11-24-brief.md) · [完整调研](wireless-research-2026-11-24.md) |
| 电源与充电 | [基线](charging-baseline-2026-11-26.md) · [充电规格](charging-spec-2026-11-24.md) · [USB-PD](charging-usb-pd-spec-2026-11-26.md) · [超级快充](charging-supercharge-spec-2026-11-26.md) |
| 验证与审阅 | [审计处置](audit-2026-11-13-disposition.md) · [验证记录](verification-2026-11-14.md) · [提交复核](commit-review-2026-11-25.md) |
| 原始交接 | [触控与 GPU 交接包说明](handover/README.md) |

部分旧代码注释提到 11 月 20 日的无线规格与实施计划。当前仓库未收录这两份原文，阶段记录见 [porting.toml](../porting.toml) 的 `wireless` 区域。

交接包保留原始文件和 Windows 路径分隔符。Linux 下可在设备仓根目录执行以下命令核验内容。

```bash
for dir in docs/handover/20*/; do
  (cd "$dir" && tr '\\' '/' < SHA256SUMS.txt | sha256sum --quiet -c -) || exit 1
done
```
