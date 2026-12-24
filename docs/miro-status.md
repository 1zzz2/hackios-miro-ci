# miro 本地内核现状（run52，2026-12-24）

这份文档记录 **能进 iOS 桌面的那份本地内核**：它是什么、哪些功能有日志证据、还差什么，以及从源码到上机的完整步骤。

- 内核：`mach.development.bcm2837`，20,299,448 字节，sha256 `2b614ae78b2a6af87745f98d957bf3df4b8fddf89d5b0ad5ed2bc7587776390d`（2026-12-24 19:07）
- 镜像：`fdAI.img`，35,340,288 字节，sha256 `429be015bbeb4692c7c77fb82fcdbfcdc13d2502894f6e9d18f310d7d3871e77`（19:09）
- 工具链：clang-19 + iPhoneOS 16.5 SDK（WSL2 本地构建，pkr110 的 `build_xnu26_wsl.sh`）
- 启动：`mirowdt=0`（看门狗不再把内核踢回 loader）
- 运行记录：`/mnt/d/hackios/out/run52/live1.txt`（14,386 行）

- 产物文件：[artifacts/run52/](../artifacts/run52/)（内核、镜像、日志、SHA256SUMS），脚本：[docs/scripts/](scripts/)

## 一句话

能起完整 SpringBoard 桌面：GPU/Metal、显示、触摸、电池、实体按键、音频、相机、APFS 系统卷+数据卷、Wi-Fi 射频与扫描都工作。
**Wi-Fi 仍然连不上**：钥匙串（keybag）没建起来，卡在 AppleKeyStore 的 selector `0x44`（见下文）。

## 进系统后正常的功能（run52 日志计数）

| 功能 | 日志证据 |
|---|---|
| 桌面 | `systemShellDidFinishLaunching` 1 次；`System shell connected: SpringBoard.30` |
| GPU / Metal | `adreno8: 1…23 completed` 23 步全过；`AnnibaleGPU registered`；BO 失败 0；Metal 相关行 93 条 |
| 显示 | `IOMFBDisplayRefresh`、fence/frame 行持续输出（`frame 6947` 量级） |
| 触摸 | `fts: focaltech touch screen ready`；`TouchEvents` 21 条 |
| 电池 | `AnnibaleBattery` 2 条（电源状态） |
| 按键 | `buttons: step 5: watching power volume-up volume-down` |
| 音频 | ADSP 6 条；`the actuator plays` 12 条 |
| 相机 | `cameracaptured` 4 条 |
| 存储 | 系统卷 + 数据卷挂载；`apfs: space for "Data" … total 51506053120 bytes, available 31363067904 bytes (from the data volume)` |
| Wi-Fi | `wifid` 229 条；`SCAN_REQ` 3 次；`SCAN_RESULT` answered 15 次；`a scan is over` |
| 稳定性 | 无 panic、无 watchdog 重启 |

## 还差什么

- **keybag / 钥匙串**：`systembag.kb` 还是没建出来。链路走到：
  ```
  MKB_INIT: APFSVolumePayloadGet failed with 49154
  MKB_INIT: Not cookie in this volume, attempting to write it
  MiniAppleKeyStore: keybagd[14] selector 0x44 not implemented (scalars 1 in, 0 out; structure 24 in, 34 out)
  MKB_INIT: Failed to get keybag Cookie from AKS:0xe00002c7
  MiniAppleKeyStore: selector 0x41 (keybag for a volume): ...  → SUCCESS
  ****** DONE MKB_INIT ****
  ```
  下一步就是实现 selector `0x44`（`aks_copy_volume_cookie`）：24 字节结构入、34 字节结构出。
- **Wi-Fi 连网**：扫得到 AP，请求没有到达内核的 join 分支——卡在上面的 keybag。
- **蓝牙**：这一版 `bt=0` 故意关闭。
- **基带**：没带 `modem=` 参数，`modem=0`。
- **硬件 SHA-512**：本地这条 toolchain 下那段内联汇编算错，构建时关掉了 CE 分支，走软件 SHA-512（功能等价，性能略差；CI 的 Xcode 26.5 那份才带硬件加速，但 CI 内核目前还没这批补丁）。
- **「关于本机」容量显示 0**：这一版只是把容量诊断加上调用者（`asked by <进程>[pid]`），还没确认显示已修好。驱动报给 iOS 的是总 51.5 GB / 可用约 31.4 GB（数据卷）。

## 本轮补丁（已提交）

1. `xnu/files/bsd/miscfs/apfs/apfs_vfsops_mount.inc`：挂载加 `MNT_CPROTECT`（没有它 MKB_INIT 直接拒绝做 keybag）。
2. `xnu/files/iokit/Kernel/AnnibaleBT.cpp`：`AppleAPFSContainer` 挂上用户客户端 `AppleAPFSContainerUserClient`：
   - selector `0xa`：卷 payload 的 get/set（真机上卷级 keybag cookie 存在这里）。
     get 无数据时返回 `49154`（keybagd 的"这个卷没有 cookie"码）。
   - selector `0x9`：卷角色查询，**输出只有 2 字节**（`APFSVolumeRole`/`APFSVolumeRoleFind`
     传的输出长度就是 2，按 8 字节要求会返回 `kIOReturnNoSpace`）。
   - 每个卷补 `RoleValue` 属性（16 位）与 IOService plane 的 location `1`/`2`/`3`
     （`APFSVolumeRoleFind` 用 location 减一算卷号）。
3. `xnu/files/iokit/Kernel/MiniAppleKeyStore.cpp`：selector `0x41`
   （`aks_set_keybag_for_volume_with_cookie`）先回成功。
4. `xnu/files/bsd/miscfs/apfs/apfs_vfsops_sync.inc`：容量诊断行加上调用者进程。

## 步骤：源码 → 编译 → 打包 → 上机

### 1. 本地编译（WSL）

```sh
wsl -e bash /mnt/c/Users/18246/Documents/deepseek-harness/default-workspace/.tmp/run_wsl_build.sh
```

脚本做的事（环境变量、路径都在里面）：

1. `rsync` 把 `/root/hackios/ci-wifi/xnu-src/xnu-12377.121.6/` 拷到 `/root/wslbuild/xnu-src/`
   并把 `xnu/files`、`xnu26/files` 两套 overlay 盖上去；
2. 只对本地这份 scratch 树做的三处"工具链适配"（不进仓库）：
   - `OSData.h` 的 data-only `static_assert` 关掉（clang-19 不接受）；
   - 从 `iokit/conf/files` 去掉 `TestDextRematch` 测试服务（iig 输出不全）；
   - `mc_digests.c` 关掉 CE SHA-512 分支（那段内联汇编在这个汇编器下算错，自检会 panic）；
3. `bash /root/hackios/ref-pkr110/scripts/wsl/build_xnu26_wsl.sh`（JOBS=8）编译；
4. 产物：`/root/wslbuild/xnu-src/BUILD/obj/DEVELOPMENT_ARM64_BCM2837/mach.development.bcm2837`。

编译约 5 分钟（19:02 开始，19:07 出）。

### 2. 打包成可启动镜像

```sh
wsl -e bash /mnt/c/Users/.../.tmp/take_local_kernel.sh     # 内核 → /mnt/d/hackios/out/gpu-kernel-local/
wsl -e bash /mnt/d/hackios/build-fdAI.sh                   # 内核 + ramdisk + cmdline → fdAI.img
```

`build-fdAI.sh`：用 `mkpayload.py` 把内核、`annibale-wifi4.apfs` ramdisk 和 cmdline 打成
`payload-up30.bin`，再 `mkimg3.py` 出 `fdAI.img`，复制到 `/mnt/d/hackios/out/fdAI.img`。

cmdline（关键项）：`rootdev=md0 ionvram=0 … mirowdt=0 ufs=2 … apfs_volume=ufs_darwin …
amfi_get_out_of_my_way=1 launchd_unsecure_cache=1 adreno8=23 … touchscreen=3 buttons=1 battery=1 …
pcie=11 pcie_power=1 … nw_pk=1 nw_pk_bd=1 bt=0 wifi_mac=a8:2b:d5:da:24:0a`

### 3. 上机（Windows PowerShell）

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File D:\hackios\run-snap.ps1 `
  -Image D:\hackios\out\fdAI.img -Tag run52 -Snaps 6 -GapSeconds 20
```

`run-snap.ps1`：`adb reboot bootloader` → `fastboot boot fdAI.img` → 等 `xnuloader` →
`fastboot -s xnuloader oem run` → 每次间隔 20 秒 `oem log` + `get_staged`，快照存
`D:\hackios\out\<Tag>\liveN.txt`。

### 4. 看日志

```sh
F=/mnt/d/hackios/out/run52/live1.txt
grep -a 'AnnibaleAPFS\|MiniAppleKeyStore\|MKB_INIT' "$F" | head -40
grep -a 'systemShellDidFinishLaunching\|adreno8: .*completed\|TouchEvents' "$F" | head
grep -a 'apfs: space for' "$F" | sort | uniq -c | sort -rn | head
```

## 与 CI（Xcode 26.5）内核的关系

- 同一份源码（`wifi` 分支）：CI 用 `xnu26/build-macos.sh`（Xcode 26.5 + 硬件 SHA-512），
  本地用 pkr110 的 WSL 脚本（clang-19，SHA-512 走软件）。
- 本轮 keybag 补丁刚提交；此前磁盘上那份 CI 内核（12:55）**不含**这些补丁，也不含已提交的容量诊断，
  不能用来验证 keybag。要用 CI 版需再跑一次 workflow 并上机确认。
- 本地这一版只用于快速迭代验证，正式版仍以 CI 为准。

## Wi-Fi 连网（12-24 晚，run53–run56）：卡在 Auth 帧 NO_ACK

run53 之后，开放的手机热点（SSID `iQOO Neo9`，iQOO 手机开的热点）点加入时请求真的进了驱动：

```
nw: pk: iOS asks to join iQOO Neo9 (open)
nw: pk: selected 2e:2f:ff:34:1c:7a at 2412 MHz, -31 dBm
nw: pk: WMI vdev start status/pdev 0 0x1
nw: pk: WMI mgmt tx id/done-status 0x4 0x3
...
nw: pk: association: -3 (station phase 6, on-air status 0, ...)
nw: pk: connection failed -3 ...
```

- `-3` = `PeachMhiTimeout`，到失败正好 3.04 s = `authenticate()` 三次 1 s 等 Auth Response；
- run54 加了诊断（`PeachWmi.c`：mgmt TX 的完成状态、收到的 auth/assoc 帧），看到每次 join 发 3 个 Auth 帧，
  **完成状态全是 3 = `WMI_MGMT_TX_COMP_TYPE_COMPLETE_NO_ACK`**（0 OK / 1 DISCARD / 2 INSPECT / 3 NO_ACK）。
  即：帧由固件发出去了，但 AP 一个空口 ACK 都没回，之后当然等不到 Auth Response。
- 用 cmdline 关掉 HE（`nw_pk_he=0`，run55）和再关 HT（`nw_pk_ht=0`，run56）结果都一样 NO_ACK。
- 所以开放网络也连不上，卡在驱动的 802.11 认证发送/空口这一层，**不是钥匙串**；
  带密码的网络另外还卡在 keychain（`systembag.kb` 没建出来，AKS 0x41 是空壳）。

复现：`run53`–`run56` 日志在 `/mnt/d/hackios/out/run5{3,4,5,6}/`，诊断补丁见 `xnu/files/bsd/dev/pk/PeachWmi.c`
（`report(w, "WMI mgmt tx id/done-status", ...)` 与 `"WMI RX mgmt frame subtype/bytes"`）。
