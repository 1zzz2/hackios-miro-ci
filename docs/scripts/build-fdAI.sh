#!/bin/bash
# fdAI: the locally built kernel (pkr110's WSL2 pipeline, clang-19 + iPhoneOS 16.5 SDK) carrying the
# capacity diagnostic and the keybag answers, on the Wi-Fi ramdisk.
#
# The local build is a different toolchain from the CI one, so this first boot keeps a watchdog:
# if it hangs we get the panic and the log instead of a dead phone.
set -e
cd /root/hackios/mu2

KERNEL=/mnt/d/hackios/out/gpu-kernel-local/mach.development.bcm2837
E=/mnt/d/hackios/out/v8a/extracted
RAMDISK=/root/hackios/mu2/ramdisk/annibale-wifi4.apfs

ls -l "$KERNEL"
sha256sum "$KERNEL"
ls -l "$RAMDISK"

# mirowdt=0: the kernel stays up. (run51 carried mirowdt=240 and the watchdog simply returned it to
# the loader after four minutes, which is the "waiting for host" screen.)
CMD='rootdev=md0 ionvram=0 autounlock=1 cpus=8 mirowdt=0 ufs=2 darwin_ufs=1 apfs_volume=ufs_darwin apfs_volume_at=/annibale root_apfs=ufs_darwin ufs_native=1 bootcpu=1 amfi_get_out_of_my_way=1 launchd_unsecure_cache=1 adreno8=23 adreno8_pause=0 adreno8_fine=0 adreno8_keep=1 adreno8_return=0 adreno8_speed=10 adreno8_floor=5 adreno8_secure_preflight=4 adreno8_ifpc=1 adreno8_watch=0 gpu_coherent=1 gpu_recover=1 metal=1 touchscreen=3 buttons=1 battery=1 touch_lat=1 fts_confirm=1 fts_release=1 fts_jump_px=1000 pcie=11 pcie_power=1 pcie_bdf=bd_p81.elf pcie_features=6 pcie_qdss=1 pcie_aux_uc=1 pcie_iova=1 nw_pk=1 nw_pk_bd=1 bt=0 wifi_mac=a8:2b:d5:da:24:0a'
echo "cmdline: $CMD"

python3 lb/latest/xnuloader/mkpayload.py -o payload-up30.bin \
  --cmdline "$CMD" --identity v57 --memsize 300000000 \
  kernel="$KERNEL" \
  ramdisk="$RAMDISK" \
  rdimage=$E/w94_payload_rdimage.bin
ls -l payload-up30.bin

python3 mkimg3.py miro-fd-logbig2.fd payload-up30.bin /root/hackios/mu2/fdAI
ls -l fdAI.img
sha256sum fdAI.img
cp -f fdAI.img /mnt/d/hackios/out/fdAI.img
echo "== done =="
