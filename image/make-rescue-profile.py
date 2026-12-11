#!/usr/bin/env python3
"""Generate a public rescue profile from the official image boot artifacts."""
import argparse
import hashlib
import json
from pathlib import Path
import zlib

parser = argparse.ArgumentParser()
parser.add_argument('kernel', type=Path, help='legacy U-Boot-compatible Image.gz')
parser.add_argument('dtb', type=Path)
parser.add_argument('output', type=Path)
parser.add_argument('--ram-only-trial', action='store_true',
                    help='generate a RAM-only experimental profile that prohibits mounting writable eMMC rootfs')
parser.add_argument('--initrd', type=Path, default=None,
                    help='optional legacy uImage maintenance initramfs to bind into the profile')
args = parser.parse_args()
kernel, dtb = args.kernel.read_bytes(), args.dtb.read_bytes()
kernelrelease = (args.kernel.parent / 'kernelrelease').read_text().strip()
if not kernelrelease.startswith('7.3.4-huggy-'):
    raise SystemExit('unexpected kernel release')
layout = json.loads(Path(__file__).with_name('boot-slot-layout.json').read_text())
kernel_capacity = layout['slots']['kernel']['sectors'] * layout['sector_bytes']
dtb_sectors = layout['slots']['dtb']['sectors']
initrd_capacity = layout['slots']['initrd']['sectors'] * layout['sector_bytes']
if not kernel or len(kernel) > kernel_capacity or not dtb or len(dtb) > dtb_sectors * 512:
    raise SystemExit('boot artifact exceeds the verified slot')
kernel_raw_len, dtb_raw_len = len(kernel), len(dtb)
kernel += bytes(kernel_capacity - len(kernel))
dtb += bytes(dtb_sectors * 512 - len(dtb))

def record(data):
    return {'bytes': len(data), 'sha256': hashlib.sha256(data).hexdigest(),
            'crc32': f'{zlib.crc32(data):08x}'}

buffers = {
    'kernel': record(kernel),
    'dtb': record(dtb),
    'stage2': {'bytes': 1048576, 'crc32': '33727ec5',
               'sha256': 'ef69d76e331043dc25b4848def2522d7cc8cd82d49219abcaa4066f895eeaeae'},
    'base_env': {'bytes': 131072, 'crc32': '00000000'},
}

initrd_data = None
if args.initrd is not None:
    initrd_data = args.initrd.read_bytes()
    if not initrd_data.startswith(bytes.fromhex('27051956')) or len(initrd_data) > initrd_capacity:
        raise SystemExit('unexpected or oversized legacy ramdisk')
    buffers['initrd'] = record(initrd_data)
    nonce = hashlib.sha256(bytes.fromhex(buffers['kernel']['sha256']) +
                           bytes.fromhex(buffers['dtb']['sha256']) +
                           bytes.fromhex(buffers['initrd']['sha256'])).hexdigest()[:16]
else:
    nonce = hashlib.sha256(kernel + dtb).hexdigest()[:16]

if args.ram_only_trial:
    # Strictly prohibit falling back to writable production rootfs (/dev/mmcblk0p2).
    # If the maintenance initramfs is absent or /init fails, root=/dev/null ro
    # causes a clean kernel panic instead of mounting eMMC read-write.
    bootargs = (
        'console=ttyS0,115200 earlycon=uart8250,mmio32,0x98007800 '
        'loglevel=8 net.ifnames=0 rdinit=/init root=/dev/null ro '
        'clk_ignore_unused'
    )
else:
    bootargs = (
        'console=ttyS0,115200 earlycon=uart8250,mmio32,0x98007800 '
        'loglevel=8 net.ifnames=0 root=/dev/mmcblk0p2 rootfstype=btrfs '
        'rootflags=subvol=@,compress=zstd:3,nodiscard rootwait rw clk_ignore_unused '
        'rtl8192ee.aspm=0 rtl8192ee.ips=0 rtl8192ee.fwlps=0 rtl8192ee.swlps=0 '
        'rtl8192ee.msi=0 rtl8192ee.debug_level=5 rtl8192ee.debug_mask=7'
    )

plan = {
    'nonce': nonce,
    'kernelrelease': kernelrelease,
    'device_specific_environment': True,
    'normal': {'bootargs': bootargs},
    'buffers': buffers,
    'boot_slots': layout['slots'],
    'trial_slot': {'start_sector': 210944, 'sectors': 512, 'base_env_sector': 211184,
                   'first_loader_sector': 211454, 'second_loader_sector': 211455,
                   'candidate_max_sectors': 240},
}
if args.ram_only_trial:
    plan['ram_only_trial'] = True
    plan['writable_emmc_root_prohibited'] = True
    plan['initrd_required'] = True
    plan['initrd_bundled'] = initrd_data is not None
    plan['raw_sizes'] = {'kernel': kernel_raw_len, 'dtb': dtb_raw_len}
    if initrd_data is not None:
        plan['raw_sizes']['initrd'] = len(initrd_data)

args.output.parent.joinpath('kernel-slot.bin').write_bytes(kernel)
args.output.parent.joinpath('dtb-slot.bin').write_bytes(dtb)
args.output.write_text(json.dumps(plan, indent=2) + '\n')
print('RAM_ONLY_TRIAL_PROFILE' if args.ram_only_trial else 'PUBLIC_RESCUE_PROFILE', nonce)
