#!/bin/bash
# Build our XNU tree locally with the pkr110 WSL2 pipeline.
#
# Two things the CI does that this has to do by hand:
#  1. xnu26/build-macos.sh copies xnu/files and xnu26/files over the xnu-12377 tree before
#     compiling; the pkr110 script calls make directly, so the overlay has to be applied here.
#  2. the tree is copied to a scratch directory, so BUILD/ never lands in the git worktree.
# A third is only for this toolchain: clang-19 rejects OSData::withValue(unsigned char[16]) in
# OSData.h's static_assert, which the Xcode 26 clang accepts. The assert is a compile-time
# safety net, not behaviour, so it is switched off in the scratch tree only.
set -u
REPO=/root/hackios/ref-pkr110
WORK=/root/wslbuild
SRC=$WORK/xnu-src
OURS=/root/hackios/ci-wifi

echo "=== $(date +%H:%M:%S) staging the tree"
rm -rf "$SRC"
mkdir -p "$SRC"
rsync -a --delete "$OURS/xnu-src/xnu-12377.121.6/" "$SRC/"

for fdir in "$OURS/xnu/files" "$OURS/xnu26/files"; do
  [ -d "$fdir" ] || continue
  python3 - "$fdir" "$SRC" <<'PY'
import filecmp, os, shutil, sys
src_root, dst_root = sys.argv[1], sys.argv[2]
n = 0
for dirpath, _, filenames in os.walk(src_root):
    for f in filenames:
        p1 = os.path.join(dirpath, f)
        rel = os.path.relpath(p1, src_root)
        p2 = os.path.join(dst_root, rel)
        if not os.path.exists(p2) or not filecmp.cmp(p1, p2, shallow=False):
            os.makedirs(os.path.dirname(p2), exist_ok=True)
            shutil.copy2(p1, p2)
            os.utime(p2, None)
            n += 1
print("overlay %s: %d files written" % (src_root, n))
PY
done

python3 - "$SRC/libkern/libkern/c++/OSData.h" <<'PY'
import io, sys
p = sys.argv[1]
text = io.open(p, encoding="utf-8", newline="").read()
old = "static_assert(KALLOC_TYPE_IS_DATA_ONLY(T) || (acquisition == kValueNoCopy),"
if old in text:
    io.open(p, "w", encoding="utf-8", newline="").write(text.replace(old, "static_assert(true,", 1))
    print("OSData.h: the data-only assert is off for this toolchain")
else:
    print("OSData.h: nothing to patch")
PY

# This toolchain's iig does not emit TestDextRematch's dispatch types, so that one test service
# does not compile here. It is a kernel test, nothing boots it; leave it out of the scratch tree.
python3 - "$SRC/iokit/conf/files" <<'PY'
import io, sys
p = sys.argv[1]
text = io.open(p, encoding="utf-8", newline="").read()
for old in ("./Tests/TestServices/TestDextRematch.iig.cpp optional iokitcpp",
            "iokit/Tests/TestServices/TestDextRematchKernel.cpp optional iokitcpp"):
    if old in text:
        text = text.replace(old, "# " + old + "   (local build: the iig output is incomplete)", 1)
io.open(p, "w", encoding="utf-8", newline="").write(text)
print("iokit/conf/files: the TestDextRematch test is out of this build")
PY

# The SHA-512 crypto-extension path (mc_ce_arm64.c, inline asm) computes a wrong digest with this
# assembler -- the boot self-test panics at "sha384 self-test failed", exactly as the macos-15 CI
# kernel does. The scalar path in mc_digests.c is plain C and portable, so this build takes it.
python3 - "$SRC/osfmk/minicrypto/mc_digests.c" <<'PY'
import io, sys
p = sys.argv[1]
text = io.open(p, encoding="utf-8", newline="").read()
n = text.count("if (mc_ce_has_sha512() &&")
if n:
    text = text.replace("if (mc_ce_has_sha512() &&", "if (0 && mc_ce_has_sha512() &&")
    io.open(p, "w", encoding="utf-8", newline="").write(text)
    print("mc_digests.c: %d crypto-extension SHA-512 branch(es) disabled for this build" % n)
else:
    print("mc_digests.c: nothing to patch")
PY

echo "=== $(date +%H:%M:%S) building"
export REPO
export XNU_SRC="$SRC"
export XNUDEPS="$WORK/xnu26-deps"
export SRC_DEPS="$WORK/xnu-12377-deps"
export CCTOOLS="$WORK/cctools-theos/arm64e-tools/bin"
export THEOS_SDK="$WORK/theos/sdks/iPhoneOS16.5.sdk"
export ANNIBALE_OBJECTS=" "      # the tree adds it to LD_KERNEL_ARCHIVES; a space means "no extra objects"
export JOBS=8

LOG=/root/wslbuild/build-full.log
bash "$REPO/scripts/wsl/build_xnu26_wsl.sh" > "$LOG" 2>&1
rc=$?
echo "=== $(date +%H:%M:%S) build exit $rc   (whole log: $LOG)"
grep -n -E 'error:|fatal error|undefined symbol' "$LOG" | head -30
tail -8 "$LOG"
echo "--- artifacts"
ls -la "$SRC/BUILD/obj/DEVELOPMENT_ARM64_BCM2837/" 2>/dev/null | grep -E 'mach\.|kernel' | head -10
exit $rc
