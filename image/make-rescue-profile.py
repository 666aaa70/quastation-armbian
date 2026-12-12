#!/usr/bin/env python3
"""Generate a public rescue profile from official image boot artifacts,
or a strictly validated RAM-only HS200 experimental trial profile.
"""
import argparse
import hashlib
import importlib.util
import json
from pathlib import Path
import sys
import zlib


def load_verifier():
    vpath = Path(__file__).with_name('verify-hs200-trial-bundle.py')
    spec = importlib.util.spec_from_file_location('qua_bundle_verifier', vpath)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def record(data: bytes) -> dict:
    return {
        'bytes': len(data),
        'sha256': hashlib.sha256(data).hexdigest(),
        'crc32': f'{zlib.crc32(data) & 0xffffffff:08x}',
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument('kernel', type=Path, help='legacy U-Boot-compatible Image.gz')
    parser.add_argument('dtb', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--ram-only-trial', action='store_true',
                        help='generate a strictly verified RAM-only experimental profile '
                             '(never written to eMMC slots; prohibits mounting writable eMMC rootfs)')
    parser.add_argument('--initrd', type=Path, default=None,
                        help='legacy uImage maintenance initramfs (REQUIRED for --ram-only-trial)')
    parser.add_argument('--allow-external-initrd-only', action='store_true',
                        help='for --ram-only-trial: allow forced-cmdline kernel without embedded initramfs')
    args = parser.parse_args()

    kernel_raw = args.kernel.read_bytes()
    dtb_raw = args.dtb.read_bytes()
    kernelrelease = (args.kernel.parent / 'kernelrelease').read_text().strip()
    if not kernelrelease.startswith('7.3.4-huggy-'):
        raise SystemExit('unexpected kernel release: ' + kernelrelease)

    layout = json.loads(Path(__file__).with_name('boot-slot-layout.json').read_text())
    kernel_capacity = layout['slots']['kernel']['sectors'] * layout['sector_bytes']
    dtb_capacity = layout['slots']['dtb']['sectors'] * layout['sector_bytes']
    initrd_capacity = layout['slots']['initrd']['sectors'] * layout['sector_bytes']

    verifier = load_verifier()

    if args.ram_only_trial:
        if args.initrd is None or not args.initrd.is_file():
            raise SystemExit(
                'REFUSED: --ram-only-trial requires a verified --initrd '
                '(QuaStation-maintenance-initramfs.uImage); refusing to emit an incomplete bootable profile'
            )
        initrd_raw = args.initrd.read_bytes()
        try:
            initrd_info = verifier.validate_legacy_ramdisk_uimage(
                initrd_raw, expected_release=kernelrelease, max_bytes=initrd_capacity
            )
            require_builtin = not args.allow_external_initrd_only
            kernel_info = verifier.validate_ramonly_kernel(
                kernel_raw,
                expected_release=kernelrelease,
                expected_initramfs_payload=initrd_raw[64:] if require_builtin else None,
                require_builtin_initramfs=require_builtin,
            )
            dtb_info = verifier.validate_hs200_dtb(args.dtb, max_bytes=dtb_capacity)
        except verifier.BundleValidationError as exc:
            raise SystemExit(f'REFUSED: RAM-only trial validation failed: {exc}')

        raw_artifacts = {
            'kernel': record(kernel_raw),
            'dtb': record(dtb_raw),
            'initrd': record(initrd_raw),
        }
        nonce = hashlib.sha256(
            bytes.fromhex(raw_artifacts['kernel']['sha256']) +
            bytes.fromhex(raw_artifacts['dtb']['sha256']) +
            bytes.fromhex(raw_artifacts['initrd']['sha256'])
        ).hexdigest()[:16]

        plan = {
            'nonce': nonce,
            'kernelrelease': kernelrelease,
            'ram_only_trial': True,
            'standalone_ramonly_kernel': True,
            'cmdline_forced': True,
            'initramfs_builtin': kernel_info['initramfs_builtin'],
            'initramfs_forced': kernel_info['initramfs_forced'],
            'writable_emmc_root_prohibited': True,
            'initrd_required': True,
            'initrd_bundled': True,
            'bootable_bundle_verified': True,
            'kernel_filename': args.kernel.name,
            'dtb_filename': args.dtb.name,
            'initrd_filename': args.initrd.name,
            'normal': {'bootargs': kernel_info['forced_cmdline']},
            'raw_artifacts': raw_artifacts,
            'verified_details': {
                'kernel_image_bytes': kernel_info['image_bytes'],
                'kernel_image_size_header': kernel_info['image_size_header'],
                'dtb_slot_headroom': dtb_info['slot_headroom'],
                'initrd_entries': initrd_info['entries_count'],
                'initrd_init_mode': initrd_info['init_mode'],
                'initrd_module_releases': initrd_info['module_releases'],
            },
            'boot_slots': layout['slots'],
        }
        args.output.write_text(json.dumps(plan, indent=2) + '\n')
        sha_lines = [
            f"{raw_artifacts['kernel']['sha256']}  {args.kernel.name}",
            f"{raw_artifacts['dtb']['sha256']}  {args.dtb.name}",
            f"{raw_artifacts['initrd']['sha256']}  {args.initrd.name}",
        ]
        args.output.parent.joinpath('SHA256SUMS').write_text('\n'.join(sha_lines) + '\n')
        print('RAM_ONLY_TRIAL_PROFILE_VERIFIED', nonce)
        return 0

    # Production eMMC slot rescue profile (strictly enforces verified fixed slots)
    if not kernel_raw or len(kernel_raw) > kernel_capacity or not dtb_raw or len(dtb_raw) > dtb_capacity:
        raise SystemExit('boot artifact exceeds the verified slot')

    kernel_padded = kernel_raw + bytes(kernel_capacity - len(kernel_raw))
    dtb_padded = dtb_raw + bytes(dtb_capacity - len(dtb_raw))

    buffers = {
        'kernel': record(kernel_padded),
        'dtb': record(dtb_padded),
        'stage2': {'bytes': 1048576, 'crc32': '33727ec5',
                   'sha256': 'ef69d76e331043dc25b4848def2522d7cc8cd82d49219abcaa4066f895eeaeae'},
        'base_env': {'bytes': 131072, 'crc32': '00000000'},
    }

    if args.initrd is not None:
        initrd_raw = args.initrd.read_bytes()
        try:
            verifier.validate_legacy_ramdisk_uimage(
                initrd_raw, expected_release=kernelrelease, max_bytes=initrd_capacity
            )
        except verifier.BundleValidationError as exc:
            raise SystemExit(f'REFUSED: invalid legacy ramdisk uImage: {exc}')
        buffers['initrd'] = record(initrd_raw)
        nonce = hashlib.sha256(
            bytes.fromhex(buffers['kernel']['sha256']) +
            bytes.fromhex(buffers['dtb']['sha256']) +
            bytes.fromhex(buffers['initrd']['sha256'])
        ).hexdigest()[:16]
    else:
        nonce = hashlib.sha256(kernel_padded + dtb_padded).hexdigest()[:16]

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

    args.output.parent.joinpath('kernel-slot.bin').write_bytes(kernel_padded)
    args.output.parent.joinpath('dtb-slot.bin').write_bytes(dtb_padded)
    args.output.write_text(json.dumps(plan, indent=2) + '\n')
    print('PUBLIC_RESCUE_PROFILE', nonce)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
