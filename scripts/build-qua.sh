#!/bin/sh
set -eu
if [ "$#" -ne 2 ]; then
  printf '%s\n' 'usage: build-qua.sh /path/to/linux-7.3.4 /absolute/path/to/output' >&2
  exit 64
fi
tree=$(CDPATH= cd -- "$1" && pwd)
mkdir -p "$2"
out=$(CDPATH= cd -- "$2" && pwd)
root=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
"$root/scripts/install-kernel-overlay.sh" "$tree"
cp "$root/configs/qua-sd-fs.config" "$out/.config"
if [ -n "${QUA_LOCALVERSION:-}" ]; then
  "$tree/scripts/config" --file "$out/.config" --set-str LOCALVERSION "$QUA_LOCALVERSION"
fi
"$tree/scripts/config" --file "$out/.config" --set-str EXTRA_FIRMWARE_DIR "$root/firmware" \
  --module ATA --module SATA_AHCI_PLATFORM --module AHCI_QUASTATION \
  --module GPIO_QUASTATION_ISO_GLUE --module USB_DWC2_QUASTATION_GLUE \
  --enable USB_DWC2_DUAL_ROLE \
  --enable NEW_LEDS --enable LEDS_CLASS --enable LEDS_GPIO
  # Container support: Docker and Podman
"$tree/scripts/config" --file "$out/.config" \
  --enable POSIX_MQUEUE \
  --enable CFS_BANDWIDTH \
  --enable BLK_DEV_THROTTLING \
  --enable EXT4_FS_SECURITY \
  --module OVERLAY_FS \
  --module VETH \
  --module BRIDGE \
  --module BRIDGE_NETFILTER \
  --enable BRIDGE_VLAN_FILTERING \
  --module VLAN_8021Q \
  --module DUMMY \
  --module MACVLAN \
  --module IPVLAN \
  --module TUN

# Netfilter and connection tracking
"$tree/scripts/config" --file "$out/.config" \
  --enable NETFILTER \
  --enable NETFILTER_ADVANCED \
  --module NF_CONNTRACK \
  --enable NF_CONNTRACK_MARK \
  --enable NF_CONNTRACK_ZONES \
  --enable NF_CONNTRACK_EVENTS \
  --module NF_NAT

# nftables and iptables-nft support
"$tree/scripts/config" --file "$out/.config" \
  --module NF_TABLES \
  --enable NF_TABLES_INET \
  --enable NF_TABLES_IPV4 \
  --enable NF_TABLES_IPV6 \
  --enable NF_TABLES_NETDEV \
  --module NFT_CT \
  --module NFT_NAT \
  --module NFT_MASQ \
  --module NFT_REDIR \
  --module NFT_REJECT \
  --module NFT_COMPAT \
  --module NFT_NUMGEN \
  --module NFT_FIB_IPV4 \
  --module NFT_FIB_IPV6 \
  --module NFT_FIB_INET \
  --module NFT_FWD_NETDEV \
  --module NFT_LIMIT \
  --module NFT_LOG

# Legacy iptables compatibility
"$tree/scripts/config" --file "$out/.config" \
  --module NETFILTER_XTABLES \
  --enable NETFILTER_XTABLES_LEGACY \
  --module NETFILTER_XT_MATCH_ADDRTYPE \
  --module NETFILTER_XT_MATCH_CONNTRACK \
  --module NETFILTER_XT_MATCH_COMMENT \
  --module NETFILTER_XT_MARK \
  --module NETFILTER_XT_NAT \
  --module NETFILTER_XT_TARGET_MASQUERADE \
  --module IP_NF_IPTABLES_LEGACY \
  --module IP_NF_FILTER \
  --module IP_NF_MANGLE \
  --module IP_NF_RAW \
  --module IP_NF_NAT \
  --module IP_NF_TARGET_MASQUERADE \
  --module IP_NF_TARGET_REDIRECT \
  --module IP6_NF_IPTABLES_LEGACY \
  --module IP6_NF_FILTER \
  --module IP6_NF_MANGLE \
  --module IP6_NF_RAW \
  --module IP6_NF_NAT \
  --module IP6_NF_TARGET_MASQUERADE
# Diagnostics and kernel config introspection; keep DRM core modular (matching
# DRM_PANFROST=m) so Image-legacy-uboot.gz stays within the 6 MiB kernel slot.
"$tree/scripts/config" --file "$out/.config" \
  --module DRM \
  --enable DEBUG_FS \
  --enable DEBUG_FS_ALLOW_ALL \
  --enable IKCONFIG \
  --enable IKCONFIG_PROC
jobs=$(nproc)
make -C "$tree" ARCH=arm64 CROSS_COMPILE="${CROSS_COMPILE:-aarch64-linux-gnu-}" O="$out" olddefconfig
# Verify essential container and diagnostics kernel features
for option in \
  DEBUG_FS \
  IKCONFIG \
  IKCONFIG_PROC \
  POSIX_MQUEUE \
  CGROUP_BPF \
  OVERLAY_FS \
  VETH \
  BRIDGE \
  BRIDGE_NETFILTER \
  NETFILTER \
  NF_CONNTRACK \
  NF_NAT \
  NF_TABLES \
  NF_TABLES_IPV4 \
  NF_TABLES_IPV6 \
  NFT_CT \
  NFT_NAT \
  NFT_MASQ \
  NFT_FIB_IPV4 \
  NFT_FIB_IPV6 \
  NFT_COMPAT
do
  if ! grep -Eq "^CONFIG_${option}=(y|m)$" "$out/.config"; then
    echo "ERROR: CONFIG_${option} is missing" >&2
    exit 1
  fi
done
make -C "$tree" ARCH=arm64 CROSS_COMPILE="${CROSS_COMPILE:-aarch64-linux-gnu-}" O="$out" -j"$jobs" \
  Image realtek/rtd1295-quastation.dtb realtek/rtd1295-quastation-hs200.dtb modules
${CC:-${CROSS_COMPILE:-aarch64-linux-gnu-}gcc} -static -Os \
  -o "$out/usb-only-exec" "$root/image/maintenance/usb-only-exec.c"
release=$(cat "$out/include/config/kernel.release")
cp "$out/arch/arm64/boot/Image" "$out/Image"
cp "$out/arch/arm64/boot/dts/realtek/rtd1295-quastation.dtb" "$out/rtd1295-quastation.dtb"
cp "$out/arch/arm64/boot/dts/realtek/rtd1295-quastation-hs200.dtb" "$out/rtd1295-quastation-hs200.dtb"
printf '%s\n' "$release" > "$out/kernelrelease"
python3 "$root/scripts/make-legacy-uboot-image.py" "$out/Image" "$out/Image-legacy-uboot.gz"
python3 "$root/image/make-rescue-profile.py" "$out/Image-legacy-uboot.gz" \
  "$out/rtd1295-quastation.dtb" "$out/rescue-profile.json"
hs200_cpio="$(dirname "$out")/QuaStation-maintenance-initramfs.cpio.xz"
hs200_initrd="$(dirname "$out")/QuaStation-maintenance-initramfs.uImage"
if [ -s "$hs200_cpio" ] && [ -s "$hs200_initrd" ]; then
  rm -rf "$out/usb-rescue-hs200-staging"
  "$root/scripts/build-hs200-ramonly-trial.sh" "$tree" "$out" "$hs200_cpio" "$hs200_initrd"
else
  # Never emit a bootable usb-rescue-hs200/rescue-profile.json without a
  # verified maintenance initramfs and standalone CONFIG_CMDLINE_FORCE kernel.
  rm -rf "$out/usb-rescue-hs200"
  mkdir -p "$out/usb-rescue-hs200-staging"
  cp "$out/rtd1295-quastation-hs200.dtb" "$out/usb-rescue-hs200-staging/rtd1295-quastation-hs200.dtb"
  cp "$out/kernelrelease" "$out/usb-rescue-hs200-staging/kernelrelease"
  cat > "$out/usb-rescue-hs200-staging/INCOMPLETE-STAGING.txt" <<EOF
INTERMEDIATE STAGING ONLY - NOT A BOOTABLE RAM-ONLY TRIAL BUNDLE
================================================================
Kernel release: $release

A verified maintenance initramfs has not been built yet. Do NOT boot the
production kernel (Image-legacy-uboot.gz) with HS200 DTB for RAM-only trials
because qua-rescue-uboot's fdt_chosen(dtb, 1) can overwrite /chosen/bootargs
with production environment variables.

Build the complete standalone RAM-only HS200 trial bundle (CONFIG_CMDLINE_FORCE=y
+ built-in verified maintenance initramfs + CONFIG_INITRAMFS_FORCE=y) via:
  1. scripts/build-maintenance-initramfs.sh
  2. scripts/build-hs200-ramonly-trial.sh "$tree" "$out" "$hs200_cpio" "$hs200_initrd"
EOF
fi
for module in gpu gpu/i2c gpu/dma-limit video/ve1 video/ion; do
  mkdir -p "$out/qua-modules/$module"
  make -C "$tree" ARCH=arm64 CROSS_COMPILE="${CROSS_COMPILE:-aarch64-linux-gnu-}" \
    O="$out" -j"$jobs" M="$root/modules/$module" MO="$out/qua-modules/$module" modules
done
