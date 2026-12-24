# 构建产物

| 目录 | 内核 | 镜像 | 说明 |
|---|---|---|---|
| `run52/` | `mach.development.bcm2837` | `fdAI.img` | 本地内核（clang-19 + iPhoneOS 16.5 SDK），能进 iOS 桌面（SpringBoard）；见 [docs/miro-status.md](../docs/miro-status.md) |

每个目录里的 `SHA256SUMS` 可以用 `sha256sum -c SHA256SUMS` 校验，`live1.txt` 是那次启动的 loader 日志。

`fdAI.img` 是 `fastboot boot` 用的内存启动整包（内核 + `annibale-wifi4.apfs` ramdisk + cmdline），**不要 flash**；
启动步骤见 [docs/miro-status.md](../docs/miro-status.md)，辅助脚本在 [docs/scripts](../docs/scripts/)。
