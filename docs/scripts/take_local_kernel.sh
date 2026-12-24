#!/bin/bash
set -u
K=/root/wslbuild/xnu-src/BUILD/obj/DEVELOPMENT_ARM64_BCM2837/mach.development.bcm2837
D=/mnt/d/hackios/out/gpu-kernel-local
mkdir -p "$D"
cp -f "$K" "$D/mach.development.bcm2837"
ls -l "$D/mach.development.bcm2837"
sha256sum "$D/mach.development.bcm2837"
echo
echo "=== markers in the locally built kernel"
python3 - <<'PY'
d = open('/mnt/d/hackios/out/gpu-kernel-local/mach.development.bcm2837', 'rb').read()
for m in [b'hakios_pk_start', b'pk:', b'brhbtfw', b'bt_skip_nvm',
          b'adreno8: BO health check:', b'apfs: space for', b'kAKSNotifyState',
          b'the Adreno 830 of SM8750, step by step',
          b'AnnibaleGPU registered with A830 BOs', b'IODTNVRAM::start bypassed',
          b'miro: no progress for', b'focaltech touch screen ready']:
    print('  %-42s %d' % (m.decode(), d.count(m)))
PY
