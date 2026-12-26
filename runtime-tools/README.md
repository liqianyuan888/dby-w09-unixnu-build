# R144 运行时输入重建

`rebuild.py` 从开发者本地持有的文件生成配套的 `gpuaddon.bin` 和
`owner-trust.bundle`。最终组装在 Linux 上验证过，依赖 Python 3.10+、zlib、
`llvm-mc` 和 `llvm-objcopy`。两个输出都含有或引用专有内容，请保存到仓库外。
如果已有经过核对的配套输入，可以跳过本页。

## 准备材料

以下命令从设备仓库根目录运行。`PRIVATE` 是仓库外的私有工作目录。
`CORE` 指向构建所用的 UniXNU 源码目录，
`OS` 是本地解出的 iPad7,1 / 21H461 系统根目录。变量都使用绝对路径。

1. **原始 trust**。准备 21H461 的两个原始 trustcache，运行下方命令。
   脚本校验 Static 和 System 两个模块。原始 bundle 的 SHA-256 为
   `7416ca4f8377146626bb284e2133c76bee6cb4e3ee0af5d648b186235a7323a7`。

   ```sh
   python3 scripts/prepare-trust-inputs.py --ipsw-dir "$CORE/out/ipsw/21H461"
   ```

2. **GPU**。在 macOS 上分别按以下两个固定提交的
   `.github/workflows/build-a650-gpuaddon.yml` 构建。两次都用
   `UniXNU-core-dby-w09` 提交 `7b5551f27d0eb576b4b6cb38b63c76c7d1361c77`。
   把各自生成的 `gpuaddon-a650.bin` 按表中名称存入 `$PRIVATE`。
   组装时取 R90 的 Turnip 和 R117 的 Metal，重算资源清单和 ad hoc
   CodeDirectory 的资源槽。R117 单独构建的 Vulkan 库与历史内核实验所用库有差异。

   | 文件 | 构建源码和工作流 | 历史输入 SHA-256 |
   | --- | --- | --- |
   | `r90.bin` | [R90](https://github.com/bangbang0822/dby-w09-build/tree/61b7a93c1b31f6d96ae44793b796336c22b35e74) | `ade916a2b90904879f91ff948c1d37b8c297dfe1cecd275b02d31a6d6ec60e51` |
   | `r117.bin` | [R117](https://github.com/bangbang0822/dby-w09-build/tree/870b694ffb5c0f57288f8f9bf320980c9a4af464) | `d8b20b66a5299649cf78b4181c26e4c4e0bba7f814bcce06d83a9171d41f8629` |

3. **蓝牙和 XPC**。在 macOS 上用 21H461 原版 `bluetoothd`、
   `launchd.plist` 和 [T970 参考实现](https://github.com/rui12366B/UniXNU-gts7xlwifi/tree/88b34f97100a01aab4ea6b86dc9c748b2114c382) 生成以下四项。
   参考脚本会清空自己的输出目录，务必使用全新路径。历史
   `QcaBluetooth/userland/BlueTool.c` SHA-256 为
   `452fbd09d87ef97d4e0537458650122f8e1d3a26bcffb7d99b10c8806bf0481c`。
   该过程针对 iOS 17 arm64。QcaBluetooth 的 iOS 27 工具链使用另一套输入。

   ```sh
   git clone https://github.com/rui12366B/UniXNU-gts7xlwifi.git "$PRIVATE/t970"
   git -C "$PRIVATE/t970" checkout --detach 88b34f97100a01aab4ea6b86dc9c748b2114c382
   test ! -e "$PRIVATE/bt" && UNIXNU_DIR="$CORE" T970_QCA_BLUETOOTH_DIR="$PWD/runtime-tools" \
     python3 "$PRIVATE/t970/scripts/build-t970-bluetool.py" \
       --out "$PRIVATE/bt" --cache-in "$OS/System/Library/xpc/launchd.plist" \
       --bluetoothd "$OS/usr/sbin/bluetoothd" --volatile-root-keys
   ```

   | 相对 `$PRIVATE/bt` | 历史输入 SHA-256 |
   | --- | --- |
   | `bin/BlueTool` | `2a98d9d8c8a704545486228e5e36a33165a5f4b02538b8c97fcde793501cc28f` |
   | `bin/bluetoothd` | `6a6c037bd779becc070778e95a2be02d45a4ab4abd9fb72368daff51c14f3a20` |
   | `xpc/launchd.plist` | `4ecc693831f1483e06ae6ad6f98ac274a1e04ad866d3cd9a6064d95f307c261a` |
   | `xpc/launchd.plist.sig` | `3e352042aca4422e1616379939b8eb6f96e82561e8b41a3006daa46a77b599e7` |

   本地组装脚本先验证准备后的守护进程代码摘要和签名页，再应用 R132、
   R138、R139 和 R141 的 H4、地址和 GAP 初始化改动。R139 在地址生成
   返回 103 时尝试静态地址，可能影响隐私。T970 的临时密钥选项会影响重启
   后的配对持久性。仅用于开发和回归。

4. **壁纸**。从系统卷的
   `/Library/Wallpaper/Collections/iPadOS_17~ipad.wallpaperCollection/Wallpapers/7570.iPadOS_17_Flat-1024w-1366h@2x~ipad.wallpaper/7570.iPadOS_17_Flat_Background-1024w-1366h@2x~ipad.ca`
   提取完整目录到 `$PRIVATE/stock-7570`，保留 `assets/`。使用 Ubuntu 24.04 的
   `libheif-examples` 和 `python3-pil` 转换图像。组装时脚本自动更新 CAML 中的路径。

   ```sh
   python3 runtime-tools/wallpaper.py "$PRIVATE/stock-7570" "$PRIVATE/wallpaper"
   ```

## 组装和比对

```sh
python3 runtime-tools/rebuild.py \
  --turnip "$PRIVATE/r90.bin" --metal "$PRIVATE/r117.bin" \
  --bt "$PRIVATE/bt" --wallpaper "$PRIVATE/wallpaper" \
  --trust build/original-static-system-trust/original-static-system.bundle \
  --out "$PRIVATE/runtime"
```

默认按实际打包的文件生成蓝牙和 GPU 两个新 trust 模块，保留原始两个模块。
仅为复现历史产物时，在命令末尾加 `--reference` 并使用全新输出目录。
此模式还保留 R144 原有的旧 GPU 模块，并在任何输出摘要不符时停止。
始终成对使用同一次生成的两个文件。不要把开发模式的 trust 与参考版混用。

| R144 输出 | 字节数 | SHA-256 |
| --- | ---: | --- |
| `gpuaddon.bin` | 23093760 | `9ca068f3375b200bcc5b103ca37ae45a74b233c7495287c73b52d67feca27c48` |
| `owner-trust.bundle` | 61608 | `1efd095e33d56948aeed9a151258ea24a31b330b2b63aa1007e82bba2cfecce6` |

2026-12-14 在 Linux 用保留的 CI、蓝牙和壁纸输入，以及从历史 trust 中提取的
原始双模块进行组装。参考模式的两个文件与 R144 分别通过 `cmp`。
开发模式仅去掉旧 GPU 模块，使用相同材料时 trust 摘要为
`68c3286e196a518cfbd2c0db4b7fed75b3d3a3a9b47e59a9796fdd8c64bb1c87`。
已用 libheif 1.17.6 和 Pillow 10.2.0 从原始 HEIC 还原两份 PNG。未重新运行 macOS CI 和签名，也未在真机测试开发模式。

`userland/BlueTool.c` 来自 UniXNU/QcaBluetooth，沿用文件中的 BSD-2-Clause-Patent 许可。

`t970-prime-list.txt` 来自上述 T970 提交的 `scripts/data/`，
版权与许可见 [LICENSE.gts7xlwifi](LICENSE.gts7xlwifi)。
