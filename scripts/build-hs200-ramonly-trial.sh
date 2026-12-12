#!/bin/sh
set -eu

if [ "$#" -ne 4 ]; then
  printf '%s\n' \
    'usage: build-hs200-ramonly-trial.sh /path/to/linux-7.3.4 /abs/path/to/output /path/to/initramfs.cpio.xz /path/to/initramfs.uImage' >&2
  exit 64
fi

tree=$(CDPATH= cd -- "$1" && pwd)
out=$(CDPATH= cd -- "$2" && pwd)
cpio_xz=$(CDPATH= cd -- "$(dirname -- "$3")" && printf '%s/%s' "$(pwd)" "$(basename -- "$3")")
uimage=$(CDPATH= cd -- "$(dirname -- "$4")" && printf '%s/%s' "$(pwd)" "$(basename -- "$4")")
root=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)

test -s "$out/.config"
test -s "$out/kernelrelease"
test -s "$out/rtd1295-quastation-hs200.dtb"
test -s "$cpio_xz"
test -s "$uimage"

release=$(cat "$out/kernelrelease")
kbuild="$out/hs200-ramonly-build"
bundle="$out/usb-rescue-hs200"

# Pre-validate that the initramfs uImage is well-formed, matches release, and
# carries the exact same XZ payload we are about to embed into the RAM-only kernel.
python3 - "$root/image/verify-hs200-trial-bundle.py" "$cpio_xz" "$uimage" "$release" <<'PY'
import importlib.util, sys
from pathlib import Path

spec = importlib.util.spec_from_file_location('v', sys.argv[1])
v = importlib.util.module_from_spec(spec)
spec.loader.exec_module(v)

cpio_xz = Path(sys.argv[2]).read_bytes()
uimage = Path(sys.argv[3]).read_bytes()
release = sys.argv[4]
if uimage[64:] != cpio_xz:
    raise SystemExit('ERROR: initramfs uImage payload does not match initramfs.cpio.xz')
v.validate_legacy_ramdisk_uimage(uimage, expected_release=release, max_bytes=15534 * 512)
print('PRECHECK_INITRAMFS_OK', release, len(uimage))
PY

mkdir -p "$kbuild"
cp "$out/.config" "$kbuild/.config"

SAFE_CMDLINE="console=ttyS0,115200 earlycon=uart8250,mmio32,0x98007800 loglevel=8 net.ifnames=0 rdinit=/init root=/dev/null ro clk_ignore_unused"

"$tree/scripts/config" --file "$kbuild/.config" \
  --set-str CMDLINE "$SAFE_CMDLINE" \
  --disable CMDLINE_FROM_BOOTLOADER \
  --disable CMDLINE_EXTEND \
  --enable CMDLINE_FORCE \
  --enable BLK_DEV_INITRD \
  --enable RD_XZ \
  --set-str INITRAMFS_SOURCE "$cpio_xz" \
  --enable INITRAMFS_FORCE \
  --enable DEBUG_FS \
  --enable DEBUG_FS_ALLOW_ALL \
  --enable IKCONFIG \
  --enable IKCONFIG_PROC

jobs=$(nproc)
make -C "$tree" ARCH=arm64 CROSS_COMPILE="${CROSS_COMPILE:-aarch64-linux-gnu-}" \
  O="$kbuild" olddefconfig

for opt in CMDLINE_FORCE INITRAMFS_FORCE BLK_DEV_INITRD RD_XZ IKCONFIG IKCONFIG_PROC DEBUG_FS MMC_RTK_QUASTATION; do
  if ! grep -Eq "^CONFIG_${opt}=y$" "$kbuild/.config"; then
    echo "ERROR: standalone RAM-only kernel missing CONFIG_${opt}=y" >&2
    exit 1
  fi
done

make -C "$tree" ARCH=arm64 CROSS_COMPILE="${CROSS_COMPILE:-aarch64-linux-gnu-}" \
  O="$kbuild" -j"$jobs" Image

trial_release=$(cat "$kbuild/include/config/kernel.release")
if [ "$trial_release" != "$release" ]; then
  echo "ERROR: standalone RAM-only kernel release mismatch ($trial_release != $release)" >&2
  exit 1
fi

rm -rf "$bundle"
mkdir -p "$bundle"

python3 "$root/scripts/make-legacy-uboot-image.py" \
  "$kbuild/arch/arm64/boot/Image" \
  "$bundle/Image-hs200-ramonly-legacy-uboot.gz"
cp "$out/rtd1295-quastation-hs200.dtb" "$bundle/rtd1295-quastation-hs200.dtb"
cp "$uimage" "$bundle/QuaStation-maintenance-initramfs.uImage"
printf '%s\n' "$release" > "$bundle/kernelrelease"

python3 "$root/image/make-rescue-profile.py" --ram-only-trial \
  --initrd "$bundle/QuaStation-maintenance-initramfs.uImage" \
  "$bundle/Image-hs200-ramonly-legacy-uboot.gz" \
  "$bundle/rtd1295-quastation-hs200.dtb" \
  "$bundle/rescue-profile.json"

python3 "$root/image/verify-hs200-trial-bundle.py" "$bundle"

python3 - "$bundle" <<'PY'
import json, sys
from pathlib import Path

d = Path(sys.argv[1])
p = json.loads((d / 'rescue-profile.json').read_text())
ra = p['raw_artifacts']
vd = p['verified_details']

lines = [
    'KDDI Qua Station HS200 Standalone RAM-Only Trial Bundle (VERIFIED)',
    '==================================================================',
    f'Kernel release:         {p["kernelrelease"]}',
    f'Profile nonce:          {p["nonce"]}',
    f'Standalone RAM kernel:  {p["standalone_ramonly_kernel"]} (NEVER flash to 6 MiB eMMC slot)',
    f'CONFIG_CMDLINE_FORCE:   {p["cmdline_forced"]} (immune to U-Boot production env bootargs overwrite)',
    f'Built-in initramfs:     {p["initramfs_builtin"]} (CONFIG_INITRAMFS_FORCE={p["initramfs_forced"]})',
    f'Writable eMMC root:     PROHIBITED (forced root=/dev/null ro)',
    f'Uncompressed Image:     {vd["kernel_image_bytes"]} B (header image_size=0x{vd["kernel_image_size_header"]:x} < 0x3000000)',
    f'HS200 DTB slot room:    {vd["dtb_slot_headroom"]} B free of 15872 B',
    f'Initramfs verified:     {vd["initrd_entries"]} cpio entries, /init mode={vd["initrd_init_mode"]}, modules={vd["initrd_module_releases"]}',
    '',
    'Forced kernel command line (hard-compiled via CONFIG_CMDLINE_FORCE=y):',
    '  ' + p['normal']['bootargs'],
    '',
    'Artifacts (exact bytes / hex length / CRC32 for U-Boot usbrecv / SHA-256):',
]
for key, name_key in (('kernel', 'kernel_filename'), ('dtb', 'dtb_filename'), ('initrd', 'initrd_filename')):
    fname = p[name_key]
    rec = ra[key]
    lines.append(
        f'  {fname}: {rec["bytes"]} bytes (0x{rec["bytes"]:x}) '
        f'crc32={rec["crc32"]} sha256={rec["sha256"]}'
    )

lines += [
    '',
    'RAM-only load addresses (qua-rescue-uboot CDC ACM console, ZERO eMMC writes):',
    f'  usbrecv 0x26000000 0x{ra["kernel"]["bytes"]:x}   # {p["kernel_filename"]} (verify crc32={ra["kernel"]["crc32"]})',
    f'  usbrecv 0x23000000 0x{ra["dtb"]["bytes"]:x}      # {p["dtb_filename"]} (verify crc32={ra["dtb"]["crc32"]})',
    f'  # Optional (kernel already embeds identical initramfs with CONFIG_INITRAMFS_FORCE=y):',
    f'  # usbrecv 0x30000000 0x{ra["initrd"]["bytes"]:x} # {p["initrd_filename"]} (verify crc32={ra["initrd"]["crc32"]})',
    '  boot',
    '',
    'If usbrecv reports any byte-count or crc32 mismatch, DO NOT run boot; re-send or reset.',
]
(d / 'TRIAL-BOOT-INFO.txt').write_text('\n'.join(lines) + '\n')
PY

echo "STANDALONE_HS200_RAMONLY_BUNDLE_READY: $bundle"
