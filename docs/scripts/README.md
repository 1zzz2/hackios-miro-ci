# run52 用到的本地脚本

这些脚本是 **2026-12-24 run52** 实际跑的那一份，路径都是当时机器上的绝对值（Windows 用户 `18246`，
WSL 的 `/root/hackios`，`D:\hackios`）。换机器时要改路径。

| 脚本 | 跑在哪 | 作用 |
|---|---|---|
| `run_wsl_build.sh` | WSL | 把 `xnu-src/xnu-12377.121.6` 拷到 `/root/wslbuild/xnu-src`，盖 `xnu/files` + `xnu26/files` overlay，做三处本地工具链适配，调 `/root/hackios/ref-pkr110/scripts/wsl/build_xnu26_wsl.sh` 编译，约 5 分钟 |
| `take_local_kernel.sh` | WSL | 把编出来的内核复制到 `/mnt/d/hackios/out/gpu-kernel-local/`，打印 sha256 和若干标记计数 |
| `build-fdAI.sh` | WSL | 内核 + `annibale-wifi4.apfs` ramdisk + cmdline → `payload-up30.bin` → `fdAI.img`（`mirowdt=0`） |
| `run-snap.ps1` | Windows PowerShell | `adb reboot bootloader` → `fastboot boot` → `xnuloader` → `oem run` → 定时抓 log 到 `D:\hackios\out\<Tag>\liveN.txt` |

本地构建脚本依赖 `/root/hackios/ref-pkr110`（pkr110 的 WSL 构建）和 `/root/wslbuild` 里的 deps/SDK，
它们不在本仓库里。CI 的 Xcode 26.5 构建仍用 `xnu26/build-macos.sh`。
