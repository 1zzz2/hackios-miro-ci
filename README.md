# hackios-miro-ci — REDMI K80 Pro (miro) HackiOS XNU 内核的 GitHub Actions 构建

公开工作仓库：在 GitHub Actions 的 macOS 26 runner（Xcode 26.5）上，用 K80 移植作者公开的源码快照
+ 上游 `hackios-xnu-kernel` (`k90-port`, commit `c810294`) 的构建脚本，编译 miro 的 XNU 内核
（`mach.development.bcm2837`）。

## 内容来源

- `xnu26/`、`tools/`、`wifi/`、`common/`、`xnuloader/` 等：来自
  [iola1999/hackios-xnu-kernel](https://github.com/iola1999/hackios-xnu-kernel) 的 `k90-port` 分支
  commit `c810294`。
- `xnu26/patches/`、`xnu26/files/`、`xnu/files/`：替换为 K80 作者公开快照
  [fangliyan473-svg/hackios-redmi-k80Pro-miro](https://github.com/fangliyan473-svg/hackios-redmi-k80Pro-miro)
  的 `patches-local/current-20261216`（92 个补丁）与 `current-20261218` 覆盖层。
- `xnu-src/xnu-12377.121.6/`：Apple `apple-oss-distributions/xnu` tag `xnu-12377.121.6`
  （commit `ac9718f`），已按快照 README 的步骤打上 `current-20261216/xnu26/patches` 的 92 个补丁，
  再覆盖 `current-20261216` 与 `current-20261218` 的 `xnu/files`、`xnu26/files` 与 `xnu-src` 文件。

## 构建

`.github/workflows/build-kernel.yml`（`workflow_dispatch` 或 push 到 `main` 触发）：

1. `xcode-select` 到 Xcode 26.5
2. `brew install make unifdef`，加一个 `nproc` shim
3. `xnu26/deps-macos.sh --stage1`
4. `xnu26/build-macos.sh exporthdrs installhdrs`
5. `xnu26/deps-macos.sh --stage2`
6. `NO_WIFI=1 xnu26/build-macos.sh`（第一轮先不带 ath12k）
7. 上传 `mach.*` 与 `logs/*.log` 为 artifact

## 现状

miro 本地内核目前已能进入 iOS 桌面（SpringBoard）：见 [docs/miro-status.md](docs/miro-status.md)。

## 许可

- XNU 源码与衍生作品：Apple Public Source License 2.0（见各文件头与 `LICENSE`）。
- 其余脚本与补丁沿用各自上游的许可。
- 本仓库仅用于构建实验；不含 iOS 系统文件、厂商固件或可刷写镜像。
