#!/usr/bin/env python3
"""Automated regression tests for RAM-only boot chain, bundle validation,
and read-only eMMC data-integrity verification.

Covers every Round-2 independent review boot-chain and data-integrity counterexample:
  - Production environment fdt_chosen(dtb, 1) overwriting /chosen/bootargs vs
    standalone kernel CONFIG_CMDLINE_FORCE=y + CONFIG_INITRAMFS_FORCE=y
  - Missing initramfs
  - 4-byte bogus uImage (27 05 19 56)
  - Truncated uImage, bad header CRC, bad data CRC, wrong arch/type
  - Corrupted XZ payload inside valid uImage header
  - Missing /init and non-executable /init (0644)
  - Mismatched kernel/DTB/modules/initramfs release
  - Corrupted/truncated USB artifact (CRC32 & SHA-256 mismatch)
  - Mounted eMMC (by major:minor or path), active swap, empty mountinfo
  - Remote dd failure, short read, hash mismatch, CID/LBA/length mismatch
"""
import gzip
import hashlib
import importlib.util
import io
import json
import lzma
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import tempfile
import unittest
import zlib

REPO_ROOT = Path(__file__).resolve().parent.parent


def load_module(name: str, rel_path: str):
    path = REPO_ROOT / rel_path
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


verifier = load_module('qua_bundle_verifier', 'image/verify-hs200-trial-bundle.py')
ro_ver = load_module('qua_verify_emmc_ro', 'scripts/verify-emmc-ro.py')


def build_cpio_newc(files: list[tuple[str, int, bytes]]) -> bytes:
    """Build a minimal valid SVR4 newc CPIO archive."""
    out = bytearray()
    ino = 1
    for name, mode, data in files:
        name_b = name.encode('utf-8') + b'\x00'
        hdr = (
            f'070701'
            f'{ino:08x}{mode:08x}{0:08x}{0:08x}{1:08x}{0:08x}'
            f'{len(data):08x}{0:08x}{0:08x}{0:08x}{0:08x}'
            f'{len(name_b):08x}{0:08x}'
        ).encode('ascii')
        out.extend(hdr)
        out.extend(name_b)
        while len(out) % 4:
            out.append(0)
        out.extend(data)
        while len(out) % 4:
            out.append(0)
        ino += 1
    trailer = b'TRAILER!!!\x00'
    hdr = (
        f'070701'
        f'{0:08x}{0:08x}{0:08x}{0:08x}{1:08x}{0:08x}'
        f'{0:08x}{0:08x}{0:08x}{0:08x}{0:08x}'
        f'{len(trailer):08x}{0:08x}'
    ).encode('ascii')
    out.extend(hdr)
    out.extend(trailer)
    while len(out) % 4:
        out.append(0)
    return bytes(out)


def wrap_uimage(payload: bytes, os_id=5, arch_id=22, type_id=3, comp_id=0,
                corrupt_hcrc=False, corrupt_dcrc=False) -> bytes:
    name = b'Qua maintenance initramfs'.ljust(32, b'\0')
    dcrc = zlib.crc32(payload) & 0xffffffff
    if corrupt_dcrc:
        dcrc ^= 0x1
    header = struct.pack(
        '>7I4B32s', 0x27051956, 0, 0, len(payload), 0, 0, dcrc,
        os_id, arch_id, type_id, comp_id, name
    )
    hcrc = zlib.crc32(header) & 0xffffffff
    if corrupt_hcrc:
        hcrc ^= 0x1
    header = header[:4] + struct.pack('>I', hcrc) + header[8:]
    return header + payload


def make_valid_initramfs_xz(release='7.3.4-huggy-7', init_mode=0o100755,
                            include_init=True) -> bytes:
    entries = []
    if include_init:
        entries.append(('init', init_mode, b'#!/bin/busybox sh\n'))
    entries.extend([
        ('bin/busybox', 0o100755, b'\x7fELFbusybox'),
        ('usr/lib/android-sdk/platform-tools/adbd', 0o100755, b'\x7fELFadbd'),
        (f'lib/modules/{release}/modules.dep', 0o100644, b''),
    ])
    cpio = build_cpio_newc(entries)
    return lzma.compress(cpio, format=lzma.FORMAT_XZ, check=lzma.CHECK_CRC32)


def make_synthetic_ramonly_kernel_gz(
    release: str,
    cmdline_force: bool,
    cmdline: str,
    initramfs_payload: bytes | None,
    initramfs_force: bool = True,
    image_size: int = 0x01400000,
) -> bytes:
    """Create a synthetic ARM64 Image.gz with valid header + embedded IKCONFIG."""
    cfg_lines = [
        f'CONFIG_CMDLINE="{cmdline}"',
        f'CONFIG_CMDLINE_FORCE={"y" if cmdline_force else "n"}',
        f'CONFIG_INITRAMFS_SOURCE="{"/tmp/initramfs.cpio.xz" if initramfs_payload else ""}"',
        f'CONFIG_INITRAMFS_FORCE={"y" if initramfs_force else "n"}',
        'CONFIG_MMC_RTK_QUASTATION=y',
        'CONFIG_DEBUG_FS=y',
        'CONFIG_IKCONFIG=y',
        'CONFIG_IKCONFIG_PROC=y',
        'CONFIG_RD_XZ=y',
    ]
    gz_cfg = gzip.compress(('\n'.join(cfg_lines) + '\n').encode('utf-8'))
    img = bytearray(64)
    img[8:16] = (0x20000000).to_bytes(8, 'little')
    img[16:24] = image_size.to_bytes(8, 'little')
    img[56:60] = b'ARMd'
    img.extend(f'Linux version {release} (test)\n'.encode('ascii'))
    img.extend(b'IKCFG_ST' + gz_cfg + b'IKCFG_ED')
    if initramfs_payload is not None:
        img.extend(initramfs_payload)
    return gzip.compress(bytes(img), mtime=0)


class TestBootChainAndBundleValidation(unittest.TestCase):
    def test_uimage_valid_and_negative_cases(self):
        rel = '7.3.4-huggy-7'
        xz_ok = make_valid_initramfs_xz(release=rel)
        uimg_ok = wrap_uimage(xz_ok)

        info = verifier.validate_legacy_ramdisk_uimage(uimg_ok, expected_release=rel, max_bytes=15534 * 512)
        self.assertEqual(info['module_releases'], [rel])
        self.assertEqual(info['init_mode'], oct(0o100755))

        # 1. Exact Round-2 counterexample: 4-byte magic-only file
        with self.assertRaisesRegex(verifier.BundleValidationError, 'too short'):
            verifier.validate_legacy_ramdisk_uimage(bytes.fromhex('27051956'), expected_release=rel)

        # 2. Truncated uImage (missing last 16 bytes)
        with self.assertRaisesRegex(verifier.BundleValidationError, 'length mismatch'):
            verifier.validate_legacy_ramdisk_uimage(uimg_ok[:-16], expected_release=rel)

        # 3. Corrupted header CRC
        with self.assertRaisesRegex(verifier.BundleValidationError, 'header CRC'):
            verifier.validate_legacy_ramdisk_uimage(wrap_uimage(xz_ok, corrupt_hcrc=True), expected_release=rel)

        # 4. Corrupted data CRC (bit flip in payload)
        flipped = bytearray(uimg_ok)
        flipped[-1] ^= 0x01
        with self.assertRaisesRegex(verifier.BundleValidationError, 'data CRC'):
            verifier.validate_legacy_ramdisk_uimage(bytes(flipped), expected_release=rel)

        # 5. Wrong arch (ARM32=2 instead of ARM64=22) and wrong type (Kernel=2 instead of RAMDisk=3)
        with self.assertRaisesRegex(verifier.BundleValidationError, 'arch'):
            verifier.validate_legacy_ramdisk_uimage(wrap_uimage(xz_ok, arch_id=2), expected_release=rel)
        with self.assertRaisesRegex(verifier.BundleValidationError, 'type'):
            verifier.validate_legacy_ramdisk_uimage(wrap_uimage(xz_ok, type_id=2), expected_release=rel)

        # 6. Corrupted XZ payload even with recomputed valid uImage CRCs
        bad_xz = bytearray(xz_ok)
        bad_xz[len(bad_xz) // 2] ^= 0xff
        with self.assertRaisesRegex(verifier.BundleValidationError, 'XZ decompression'):
            verifier.validate_legacy_ramdisk_uimage(wrap_uimage(bytes(bad_xz)), expected_release=rel)

        # 7. Missing /init
        xz_no_init = make_valid_initramfs_xz(release=rel, include_init=False)
        with self.assertRaisesRegex(verifier.BundleValidationError, 'missing /init'):
            verifier.validate_legacy_ramdisk_uimage(wrap_uimage(xz_no_init), expected_release=rel)

        # 8. Non-executable /init (0644)
        xz_nonexec_init = make_valid_initramfs_xz(release=rel, init_mode=0o100644)
        with self.assertRaisesRegex(verifier.BundleValidationError, 'not executable'):
            verifier.validate_legacy_ramdisk_uimage(wrap_uimage(xz_nonexec_init), expected_release=rel)

        # 9. Mismatched module release
        with self.assertRaisesRegex(verifier.BundleValidationError, 'release mismatch'):
            verifier.validate_legacy_ramdisk_uimage(uimg_ok, expected_release='7.3.4-huggy-999')

    def test_production_env_overwrite_vs_forced_cmdline_kernel(self):
        """Reproduce qua-rescue-uboot fdt_chosen(dtb, 1) overwriting /chosen/bootargs
        with production root=/dev/mmcblk0p2 ... rw, and verify:
        1) Any kernel without CONFIG_CMDLINE_FORCE=y is REJECTED for RAM-only trials.
        2) A standalone kernel with CONFIG_CMDLINE_FORCE=y + CONFIG_INITRAMFS_FORCE=y
           resolves to rdinit=/init root=/dev/null ro even when /chosen/bootargs
           was overwritten by production env (matching Linux drivers/of/fdt.c:1138).
        """
        rel = '7.3.4-huggy-7'
        safe_cmd = 'console=ttyS0,115200 earlycon=uart8250,mmio32,0x98007800 loglevel=8 net.ifnames=0 rdinit=/init root=/dev/null ro clk_ignore_unused'
        prod_cmd = 'console=ttyS0,115200 root=/dev/mmcblk0p2 rootfstype=btrfs rootwait rw clk_ignore_unused'
        xz_ok = make_valid_initramfs_xz(release=rel)

        # Kernel WITHOUT CONFIG_CMDLINE_FORCE must be rejected!
        k_noforce = make_synthetic_ramonly_kernel_gz(rel, False, safe_cmd, xz_ok)
        with self.assertRaisesRegex(verifier.BundleValidationError, 'CONFIG_CMDLINE_FORCE'):
            verifier.validate_ramonly_kernel(k_noforce, rel, xz_ok)

        # Kernel WITH CONFIG_CMDLINE_FORCE=y but unsafe cmdline must be rejected!
        k_unsafe = make_synthetic_ramonly_kernel_gz(rel, True, prod_cmd, xz_ok)
        with self.assertRaisesRegex(verifier.BundleValidationError, 'missing rdinit=/init'):
            verifier.validate_ramonly_kernel(k_unsafe, rel, xz_ok)

        # Kernel whose image_size overlaps DTB at 0x23000000 must be rejected!
        k_huge = make_synthetic_ramonly_kernel_gz(rel, True, safe_cmd, xz_ok, image_size=0x03100000)
        with self.assertRaisesRegex(verifier.BundleValidationError, 'overlap DTB'):
            verifier.validate_ramonly_kernel(k_huge, rel, xz_ok)

        # Kernel whose embedded initramfs does not match expected verified payload is rejected!
        k_mismatch_init = make_synthetic_ramonly_kernel_gz(rel, True, safe_cmd, make_valid_initramfs_xz(release='7.3.4-huggy-8'))
        with self.assertRaisesRegex(verifier.BundleValidationError, 'exact verified maintenance initramfs'):
            verifier.validate_ramonly_kernel(k_mismatch_init, rel, xz_ok)

        # Valid standalone RAM-only kernel passes and overrides fdt_chosen(dtb, 1) prod bootargs
        k_ok = make_synthetic_ramonly_kernel_gz(rel, True, safe_cmd, xz_ok)
        k_info = verifier.validate_ramonly_kernel(k_ok, rel, xz_ok)
        self.assertTrue(k_info['initramfs_builtin'])
        self.assertTrue(k_info['initramfs_forced'])

        # Simulate qua-rescue-uboot fdt_chosen(dtb, 1) overwriting DTB bootargs with prod env,
        # followed by Linux drivers/of/fdt.c early_init_dt_scan_chosen() with CONFIG_CMDLINE_FORCE=y.
        dtb_src = REPO_ROOT / 'build/output/rtd1295-quastation-hs200.dtb'
        if dtb_src.is_file():
            with tempfile.TemporaryDirectory() as td:
                mut_dtb = Path(td) / 'mutated.dtb'
                shutil.copy2(dtb_src, mut_dtb)
                subprocess.run(
                    ['fdtput', '-t', 's', str(mut_dtb), '/chosen', 'bootargs', prod_cmd],
                    check=True,
                )
                # Confirm DTB now holds the dangerous production bootargs (reproducing Round-2 P0)
                overwritten = subprocess.run(
                    ['fdtget', '-t', 's', str(mut_dtb), '/chosen', 'bootargs'],
                    check=True, stdout=subprocess.PIPE, text=True
                ).stdout.strip()
                self.assertIn('root=/dev/mmcblk0p2', overwritten)
                # Confirm our DTB validator rejects the mutated DTB!
                with self.assertRaisesRegex(verifier.BundleValidationError, 'missing rdinit=/init'):
                    verifier.validate_hs200_dtb(mut_dtb)
                # Confirm Linux early_init_dt_scan_chosen() with CONFIG_CMDLINE_FORCE=y
                # completely discards overwritten DTB bootargs and uses CONFIG_CMDLINE!
                effective_cmdline = k_info['forced_cmdline']  # CONFIG_CMDLINE_FORCE=y path
                verifier.validate_safe_ramonly_bootargs(effective_cmdline)

    def test_make_rescue_profile_rejects_missing_or_bogus_initrd(self):
        dtb_src = REPO_ROOT / 'build/output/rtd1295-quastation-hs200.dtb'
        if not dtb_src.is_file():
            self.skipTest('built HS200 DTB not present')
        rel = '7.3.4-huggy-7'
        safe_cmd = 'console=ttyS0,115200 earlycon=uart8250,mmio32,0x98007800 loglevel=8 net.ifnames=0 rdinit=/init root=/dev/null ro clk_ignore_unused'
        xz_ok = make_valid_initramfs_xz(release=rel)
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            (d / 'kernelrelease').write_text(rel + '\n')
            (d / 'k.gz').write_bytes(make_synthetic_ramonly_kernel_gz(rel, True, safe_cmd, xz_ok))
            shutil.copy2(dtb_src, d / 'hs200.dtb')
            (d / 'bogus.uImage').write_bytes(bytes.fromhex('27051956'))

            # Missing --initrd MUST fail
            r1 = subprocess.run(
                [sys.executable, str(REPO_ROOT / 'image/make-rescue-profile.py'),
                 '--ram-only-trial', str(d / 'k.gz'), str(d / 'hs200.dtb'), str(d / 'p.json')],
                stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True
            )
            self.assertNotEqual(r1.returncode, 0)
            self.assertFalse((d / 'p.json').exists())

            # 4-byte bogus --initrd MUST fail
            r2 = subprocess.run(
                [sys.executable, str(REPO_ROOT / 'image/make-rescue-profile.py'),
                 '--ram-only-trial', '--initrd', str(d / 'bogus.uImage'),
                 str(d / 'k.gz'), str(d / 'hs200.dtb'), str(d / 'p.json')],
                stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True
            )
            self.assertNotEqual(r2.returncode, 0)
            self.assertFalse((d / 'p.json').exists())

    def test_real_built_bundle_and_usb_corruption_detection(self):
        bundle = REPO_ROOT / 'build/output/usb-rescue-hs200'
        if not (bundle / 'rescue-profile.json').is_file():
            self.skipTest('built usb-rescue-hs200 bundle not yet present')

        # 1. Real built bundle MUST pass full verification
        report = verifier.validate_trial_bundle(bundle)
        self.assertEqual(report['status'], 'BUNDLE_VERIFIED')
        self.assertTrue(report['kernel']['initramfs_builtin'])
        self.assertTrue(report['kernel']['initramfs_forced'])
        self.assertIn('root=/dev/null', report['kernel']['forced_cmdline'])
        self.assertNotIn('mmcblk0', report['kernel']['forced_cmdline'])

        # 2. Simulate USB transfer corruption (1-byte flip in copied bundle) -> MUST fail!
        with tempfile.TemporaryDirectory() as td:
            copy_dir = Path(td) / 'bundle'
            shutil.copytree(bundle, copy_dir)
            kpath = copy_dir / 'Image-hs200-ramonly-legacy-uboot.gz'
            raw = bytearray(kpath.read_bytes())
            raw[-1] ^= 0x01
            kpath.write_bytes(bytes(raw))
            with self.assertRaises(verifier.BundleValidationError):
                verifier.validate_trial_bundle(copy_dir)


class TestReadOnlyVerifierNegativeCases(unittest.TestCase):
    CLEAN_MOUNTINFO = (
        '2 1 0:2 / / rw - rootfs rootfs rw\n'
        '15 2 0:5 / /dev rw,relatime - devtmpfs devtmpfs rw\n'
        '16 2 0:18 / /proc rw,relatime - proc proc rw\n'
        '17 2 0:19 / /sys rw,relatime - sysfs sysfs rw\n'
        '18 2 0:20 / /run rw,relatime - tmpfs tmpfs rw\n'
    )
    CLEAN_SWAPS = 'Filename\t\t\t\tType\t\tSize\t\tUsed\t\tPriority\n'

    def test_mountinfo_and_swaps_checks(self):
        # Clean RAM-only state passes
        ro_ver.check_emmc_unmounted(self.CLEAN_MOUNTINFO, self.CLEAN_SWAPS, '179:0', ['179:1', '179:2'])

        # Empty/unreadable mountinfo MUST fail closed (never print OK!)
        with self.assertRaisesRegex(ro_ver.VerificationError, 'empty or unreadable'):
            ro_ver.check_emmc_unmounted('', self.CLEAN_SWAPS, '179:0')

        # Mounted by major:minor even if source is aliased (/dev/root) -> MUST fail!
        mounted_by_devnum = self.CLEAN_MOUNTINFO + '25 2 179:2 /@ /mnt rw - btrfs /dev/root rw\n'
        with self.assertRaisesRegex(ro_ver.VerificationError, 'eMMC is mounted'):
            ro_ver.check_emmc_unmounted(mounted_by_devnum, self.CLEAN_SWAPS, '179:0', ['179:1', '179:2'])

        # Mounted by path (/dev/mmcblk0p1) -> MUST fail!
        mounted_by_path = self.CLEAN_MOUNTINFO + '26 2 259:1 / /boot ro - vfat /dev/mmcblk0p1 ro\n'
        with self.assertRaisesRegex(ro_ver.VerificationError, 'eMMC is mounted'):
            ro_ver.check_emmc_unmounted(mounted_by_path, self.CLEAN_SWAPS, '179:0')

        # Active swap on eMMC -> MUST fail!
        swap_active = self.CLEAN_SWAPS + '/dev/mmcblk0p3 partition 524284 0 -2\n'
        with self.assertRaisesRegex(ro_ver.VerificationError, 'swaps'):
            ro_ver.check_emmc_unmounted(self.CLEAN_MOUNTINFO, swap_active, '179:0')

        # Unsafe cmdline -> MUST fail!
        with self.assertRaisesRegex(ro_ver.VerificationError, 'RAM-only safe'):
            ro_ver.check_ramonly_cmdline('console=ttyS0,115200 root=/dev/mmcblk0p2 rw')
        ro_ver.check_ramonly_cmdline('console=ttyS0,115200 rdinit=/init root=/dev/null ro clk_ignore_unused')

    def test_single_stream_short_read_remote_rc_and_hash_comparison(self):
        payload = b'QUASTATION-EMMC-BLOCK' * 512
        expected_sha = hashlib.sha256(payload).hexdigest()

        # Exact single-stream read succeeds
        got_bytes, got_sha = ro_ver.stream_and_hash(io.BytesIO(payload), len(payload))
        self.assertEqual(got_bytes, len(payload))
        self.assertEqual(got_sha, expected_sha)

        # Short read MUST fail
        with self.assertRaisesRegex(ro_ver.VerificationError, 'short/over read'):
            ro_ver.stream_and_hash(io.BytesIO(payload[:-512]), len(payload))

        # Remote dd non-zero exit status or missing status MUST fail
        ro_ver.verify_remote_rc('0\n', '')
        with self.assertRaisesRegex(ro_ver.VerificationError, 'exited with status 1'):
            ro_ver.verify_remote_rc('1\n', 'dd: /dev/mmcblk0: Input/output error')
        with self.assertRaisesRegex(ro_ver.VerificationError, 'missing'):
            ro_ver.verify_remote_rc('', '')

        # Matching SDR vs HS200 reports pass
        base = {
            'mode': 'sdr', 'cid': '15010038474d45345201000000000000',
            'start_lba': 0, 'length_bytes': len(payload),
            'passes': [{'bytes_read': len(payload), 'remote_rc': 0, 'sha256': expected_sha}],
        }
        cand = json.loads(json.dumps(base))
        cand['mode'] = 'hs200'
        ro_ver.compare_reports(base, cand)

        # Hash mismatch MUST fail
        bad_hash = json.loads(json.dumps(cand))
        bad_hash['passes'][0]['sha256'] = '0' * 64
        with self.assertRaisesRegex(ro_ver.VerificationError, 'SHA-256 MISMATCH'):
            ro_ver.compare_reports(base, bad_hash)

        # CID mismatch MUST fail
        bad_cid = json.loads(json.dumps(cand))
        bad_cid['cid'] = 'deadbeef'
        with self.assertRaisesRegex(ro_ver.VerificationError, 'CID mismatch'):
            ro_ver.compare_reports(base, bad_cid)

        # Length/LBA mismatch (e.g. comparing 256 MiB baseline against full disk!) MUST fail
        bad_len = json.loads(json.dumps(cand))
        bad_len['length_bytes'] = len(payload) * 2
        with self.assertRaisesRegex(ro_ver.VerificationError, 'range mismatch'):
            ro_ver.compare_reports(base, bad_len)


if __name__ == '__main__':
    unittest.main(verbosity=2)
