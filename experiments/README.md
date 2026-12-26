# 21H461 实验分支

本仓以 R144 的键盘配置和 R141 的内核功能为对照。后续试验按问题分组，编号不表示累积升级。请先看[实机进度](../docs/PROGRESS.zh-CN.md)。以下步骤不访问平板，也不会刷机。

## 在干净克隆中检查

主机需安装 Git、Python 3.11 或更高版本、GCC 和 G++（含 UBSan）。在仓库根目录运行。未指定外部路径时只检查补丁、触控和蓝牙 HID。

```sh
python3 experiments/check.py --patches-only
python3 experiments/check.py
```

完整检查还需 Ath12kWifi 的 Git 检出目录（`28de7b91d7a880682b777e0e3564245a99dbc3f5`，允许本仓修改的 prepare.sh）及原版 QcomXnuUsbDebug。可复用已有依赖或单独下载。第二个命令里的目录应位于仓库工作区之外，避免影响后面的干净检查。

```sh
deps=$(mktemp -d)
git clone https://github.com/UniXNU/Ath12kWifi.git "$deps/wifi"
git -C "$deps/wifi" checkout --detach 28de7b91d7a880682b777e0e3564245a99dbc3f5
git clone https://gitee.com/uni-xnu-dby-w09/QcomXnuUsbDebug.git "$deps/usb"
git -C "$deps/usb" checkout --detach 62b2888c5fe57c35ebb8427802c78ac5c7fe4f7b
python3 experiments/check.py --wifi "$deps/wifi" --usb "$deps/usb"
```

程序在临时目录复制涉及的源文件，按依赖顺序执行 `git apply --check` 和 `git apply`，解析 28 组 TOML，随后编译实际代码片段并注入模拟事件。正常退出码为 0。结果可对照下表。

| 范围 | 可复测的主机结果 |
| --- | --- |
| R144 → R166 → R167 | 6,400 组快速重按中漏报中间抬手 3,200 → 1,600 → 0 次。R167 另测 58,025 组多指组合。 |
| R163 | 模拟 8 线程共 262,144 次 HID 调用，核对 72 条采样及原始返回值。 |
| R164 | 122,880 组指定目标比较中，旧版 19,968 次替换为同名热点，新版为 0。 |
| R144 → R168 → R169 | 过期回执误重置 40 → 0 → 0 次。初始化回执迟到时，成功路径扫描次数 2 → 2 → 1。 |
| USB | 3,072 个映射块及内核、页表保护范围。 |

这些结果只覆盖构造的状态。无线射频、接入点认证、实际触控手势、鼠标指针和主机枚举仍需单独验收。

## 只选择一个版本

R144 直接沿用仓库默认设置。其他版本先在新的干净克隆中选择一次，再按[仓库构建说明](../README.md)准备依赖和私有输入。下例选择 R169，自动包含 R168，没有合入 R164。脚本会修改当前克隆的工作区，不提交。需要切换时换用另一份干净克隆，避免误删工作区文件。

```sh
python3 experiments/check.py --apply 169
git status --short
git diff --stat
```

| 版本 | 对照和改动 |
| --- | --- |
| R141、R145 | R141 恢复 2160 覆盖。R145 在 R141 参数首位加入 `sheng-log-replay=1`，与历史打包参数顺序一致。回放可能含私人日志。 |
| R142 → R143 → R160 → R163 | 从 R141 延长 HID 采样，加普通鼠标匹配、服务关联、调用状态计数。 |
| R165 → R170 | 在 R144 保留 2732 的条件下，依次复用 R142、R143 的 HID 源码改动。 |
| R148 → R155 | 从 R141 增加系统级结果计数及经典蓝牙配对诊断。 |
| R158 | 从 R141 移除蓝牙音频插件入口修补，有音频服务崩溃风险。 |
| R149、R150、R161 | 分别从 R141 试验 60 Hz 属性发布、120 Hz 扫描和显示分段计时。R150 没有自动回退，曾有高刷挂起历史。 |
| R151、R159、R162 | 分别从 R141 记录布局访问、对照单屏判断、对照键盘自动收起。多屏或外接键盘行为可能改变。 |
| R164、R168 → R169 | 从 R144 分别修正指定目标和扫描回执归属。两条线相互独立。 |
| R166 → R167 | 从 R144 处理触控报告分配失败及编号复用。 |
| R146 → R147 或 R146 → R152 → R153 → R154 → R157 | 从 R141 试验 USB2 设备模式。R147 是独立的通知试验，另一条线依次涉及配置、插拔、传输和充电协商保护。 |

**R156 审阅未通过，禁止刷入。** 额外的端口采样可能使 PD 快速协商提前取消待发请求。因此这里排除 R156，R157 直接相对 R154 提供修正。

## USB 分支的附加步骤

仅对 R146、R147、R152、R153、R154、R157 执行。设备模式会替代调试串口，不支持 OTG。先用上述 `--apply` 选择版本，再将干净的 USB 依赖复制到独立目录并应用驱动补丁。以下假设前文的 `$deps/usb` 仍在。

```sh
export DBY_USB_TRIAL="$PWD/experiments/usb"
git clone --no-local "$deps/usb" "$DBY_USB_TRIAL/QcomXnuUsbDebug"
git -C "$DBY_USB_TRIAL/QcomXnuUsbDebug" checkout --detach 62b2888c5fe57c35ebb8427802c78ac5c7fe4f7b
git -C "$DBY_USB_TRIAL/QcomXnuUsbDebug" apply --check "$DBY_USB_TRIAL/qcom-usb.patch"
git -C "$DBY_USB_TRIAL/QcomXnuUsbDebug" apply "$DBY_USB_TRIAL/qcom-usb.patch"
```

核对内核构建命令包含 `--local-module "QcomXnuUsbDebug=$DBY_USB_TRIAL/QcomXnuUsbDebug"`。使用普通配置时取消这个环境变量。USB 分支校验覆盖补丁、板级配置及主机模拟，尚未逐个从发布克隆重建镜像。
