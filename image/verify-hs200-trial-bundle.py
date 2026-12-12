#!/usr/bin/env python3
"""Strict verifier for Qua Station HS200 RAM-only trial bundles and legacy uImage initramfs.

Validates:
  1. Legacy ARM64 RAMDisk uImage: 64-byte header magic, header CRC32, exact
     length == 64 + ih_size, data CRC32, OS=Linux(5), Arch=ARM64(22),
     Type=RAMDisk(3), Compression=None(0), slot capacity, XZ decompression,
     newc CPIO archive structure, executable /init, busybox, adbd, and
     matching /lib/modules/<kernelrelease>/modules.dep.
  2. Standalone RAM-only experimental kernel Image-hs200-ramonly-legacy-uboot.gz:
     gzip integrity, ARM64 Image magic/text_offset/image_size (< 48 MiB so it
     cannot overlap DTB at 0x23000000), embedded IKCONFIG proving
     CONFIG_CMDLINE_FORCE=y + safe rdinit=/init root=/dev/null ro (no
     mmcblk0/rw) + CONFIG_INITRAMFS_FORCE=y + non-empty CONFIG_INITRAMFS_SOURCE,
     matching Linux version string, and exact embedded initramfs XZ payload.
  3. Experimental HS200 DTB: FDT header, exact totalsize <= 15872 B slot,
     HS200 capability (no HS400), resets binding, and safe /chosen/bootargs.
  4. Bundle manifest (rescue-profile.json + SHA256SUMS) raw hashes & sizes.
"""
import argparse
import gzip
import hashlib
import json
import lzma
from pathlib import Path
import shlex
import stat
import struct
import subprocess
import sys
import zlib

UIMAGE_MAGIC = 0x27051956
IH_OS_LINUX = 5
IH_ARCH_ARM64 = 22
IH_TYPE_RAMDISK = 3
IH_COMP_NONE = 0

ARM64_TEXT_OFFSET_QUA = 0x20000000
ARM64_DTB_LOAD_ADDR = 0x23000000
MAX_RAMONLY_UNCOMPRESSED_IMAGE_SIZE = ARM64_DTB_LOAD_ADDR - ARM64_TEXT_OFFSET_QUA  # 48 MiB
MAX_RAMONLY_COMPRESSED_KERNEL_BYTES = 0x30000000 - 0x26000000  # 160 MiB


class BundleValidationError(ValueError):
    """Raised when any trial bundle security or integrity invariant fails."""


def validate_safe_ramonly_bootargs(bootargs: str, label: str = 'bootargs') -> None:
    if not bootargs or not bootargs.strip():
        raise BundleValidationError(f'{label}: empty bootargs')
    tokens = shlex.split(bootargs)
    if 'rdinit=/init' not in tokens:
        raise BundleValidationError(f'{label}: missing rdinit=/init')
    if 'root=/dev/null' not in tokens:
        raise BundleValidationError(f'{label}: missing root=/dev/null')
    if 'ro' not in tokens:
        raise BundleValidationError(f'{label}: missing ro token')
    for tok in tokens:
        if 'mmcblk0' in tok:
            raise BundleValidationError(f'{label}: forbidden eMMC root reference: {tok}')
        if tok == 'rw':
            raise BundleValidationError(f'{label}: forbidden rw token')


def parse_cpio_newc(raw: bytes) -> dict:
    """Parse an uncompressed SVR4 newc CPIO archive and return {path: (mode, size)}."""
    entries = {}
    pos = 0
    n = len(raw)
    saw_trailer = False

    while pos < n:
        if pos + 110 > n:
            raise BundleValidationError('cpio archive truncated in header')
        magic = raw[pos:pos + 6]
        if magic not in (b'070701', b'070702'):
            raise BundleValidationError(f'unexpected cpio magic {magic!r} at offset {pos}')
        try:
            mode = int(raw[pos + 14:pos + 22], 16)
            filesize = int(raw[pos + 54:pos + 62], 16)
            namesize = int(raw[pos + 94:pos + 102], 16)
        except ValueError as exc:
            raise BundleValidationError(f'invalid cpio hex field at offset {pos}') from exc

        name_start = pos + 110
        name_end = name_start + namesize
        if namesize == 0 or name_end > n:
            raise BundleValidationError('cpio archive truncated in filename')
        name = raw[name_start:name_end].rstrip(b'\x00').decode('utf-8', errors='replace')
        data_start = (name_end + 3) & ~3
        data_end = data_start + filesize
        if data_end > n:
            raise BundleValidationError(f'cpio archive truncated in file payload: {name}')
        pos = (data_end + 3) & ~3

        if name == 'TRAILER!!!':
            saw_trailer = True
            break

        norm = name.lstrip('./')
        entries[norm] = (mode, filesize)

    if not saw_trailer:
        raise BundleValidationError('cpio archive missing TRAILER!!!')
    return entries


def validate_initramfs_xz_payload(payload: bytes, expected_release: str | None = None) -> dict:
    if not payload.startswith(b'\xfd7zXZ\x00'):
        raise BundleValidationError('initramfs payload is not an XZ stream')
    try:
        cpio_raw = lzma.decompress(payload)
    except lzma.LZMAError as exc:
        raise BundleValidationError(f'initramfs XZ decompression failed: {exc}') from exc

    entries = parse_cpio_newc(cpio_raw)

    if 'init' not in entries:
        raise BundleValidationError('initramfs missing /init')
    init_mode, init_size = entries['init']
    if not stat.S_ISREG(init_mode):
        raise BundleValidationError(f'/init is not a regular file (mode={oct(init_mode)})')
    if (init_mode & 0o100) == 0:
        raise BundleValidationError(f'/init is not executable (mode={oct(init_mode)})')
    if init_size == 0:
        raise BundleValidationError('/init is empty')

    for req_bin in ('bin/busybox', 'usr/lib/android-sdk/platform-tools/adbd'):
        if req_bin not in entries:
            raise BundleValidationError(f'initramfs missing required binary /{req_bin}')
        bmode, bsize = entries[req_bin]
        if not stat.S_ISREG(bmode) or (bmode & 0o100) == 0 or bsize == 0:
            raise BundleValidationError(f'/{req_bin} is not a non-empty executable')

    mod_releases = sorted(
        p.split('/')[2]
        for p in entries
        if p.startswith('lib/modules/') and p.endswith('/modules.dep') and len(p.split('/')) == 4
    )
    if not mod_releases:
        raise BundleValidationError('initramfs missing /lib/modules/<release>/modules.dep')
    if expected_release is not None and expected_release not in mod_releases:
        raise BundleValidationError(
            f'initramfs module release mismatch: expected {expected_release}, found {mod_releases}'
        )

    return {
        'payload_bytes': len(payload),
        'payload_sha256': hashlib.sha256(payload).hexdigest(),
        'cpio_bytes': len(cpio_raw),
        'entries_count': len(entries),
        'init_mode': oct(init_mode),
        'init_bytes': init_size,
        'module_releases': mod_releases,
    }


def validate_legacy_ramdisk_uimage(
    data: bytes,
    expected_release: str | None = None,
    max_bytes: int | None = None,
) -> dict:
    if len(data) < 64:
        raise BundleValidationError(f'uImage too short ({len(data)} < 64 bytes)')
    if max_bytes is not None and len(data) > max_bytes:
        raise BundleValidationError(f'uImage exceeds slot capacity ({len(data)} > {max_bytes})')

    header = data[:64]
    magic, hcrc, _ts, size, _load, _ep, dcrc, os_id, arch_id, type_id, comp_id, raw_name = (
        struct.unpack('>7I4B32s', header)
    )
    if magic != UIMAGE_MAGIC:
        raise BundleValidationError(f'bad uImage magic 0x{magic:08x} (expected 0x{UIMAGE_MAGIC:08x})')

    zero_hcrc_hdr = header[:4] + b'\x00\x00\x00\x00' + header[8:]
    calc_hcrc = zlib.crc32(zero_hcrc_hdr) & 0xffffffff
    if calc_hcrc != hcrc:
        raise BundleValidationError(
            f'uImage header CRC mismatch: header=0x{hcrc:08x} calc=0x{calc_hcrc:08x}'
        )

    if size == 0 or len(data) != 64 + size:
        raise BundleValidationError(
            f'uImage length mismatch: file={len(data)} header_declared={64 + size}'
        )

    payload = data[64:]
    calc_dcrc = zlib.crc32(payload) & 0xffffffff
    if calc_dcrc != dcrc:
        raise BundleValidationError(
            f'uImage data CRC mismatch: header=0x{dcrc:08x} calc=0x{calc_dcrc:08x}'
        )

    if os_id != IH_OS_LINUX:
        raise BundleValidationError(f'unexpected uImage OS={os_id} (expected Linux={IH_OS_LINUX})')
    if arch_id != IH_ARCH_ARM64:
        raise BundleValidationError(
            f'unexpected uImage arch={arch_id} (expected ARM64={IH_ARCH_ARM64})'
        )
    if type_id != IH_TYPE_RAMDISK:
        raise BundleValidationError(
            f'unexpected uImage type={type_id} (expected RAMDisk={IH_TYPE_RAMDISK})'
        )
    if comp_id != IH_COMP_NONE:
        raise BundleValidationError(
            f'unexpected uImage comp={comp_id} (expected None={IH_COMP_NONE})'
        )

    inner = validate_initramfs_xz_payload(payload, expected_release=expected_release)
    inner.update({
        'uimage_bytes': len(data),
        'uimage_sha256': hashlib.sha256(data).hexdigest(),
        'uimage_crc32': f'{zlib.crc32(data) & 0xffffffff:08x}',
        'header_crc32': f'{hcrc:08x}',
        'data_crc32': f'{dcrc:08x}',
        'name': raw_name.split(b'\x00', 1)[0].decode('utf-8', errors='replace'),
    })
    return inner


def extract_ikconfig_from_image(image_bytes: bytes) -> dict:
    start = image_bytes.find(b'IKCFG_ST')
    if start < 0:
        raise BundleValidationError('kernel Image missing IKCFG_ST (CONFIG_IKCONFIG not built in)')
    end = image_bytes.find(b'IKCFG_ED', start + 8)
    if end < 0:
        raise BundleValidationError('kernel Image missing IKCFG_ED marker')
    gz_cfg = image_bytes[start + 8:end]
    try:
        cfg_text = gzip.decompress(gz_cfg).decode('utf-8', errors='replace')
    except OSError as exc:
        raise BundleValidationError(f'failed to decompress IKCONFIG from Image: {exc}') from exc

    cfg = {}
    for line in cfg_text.splitlines():
        if line.startswith('CONFIG_') and '=' in line:
            k, v = line.split('=', 1)
            cfg[k] = v
    return cfg


def validate_ramonly_kernel(
    gz_data: bytes,
    expected_release: str,
    expected_initramfs_payload: bytes | None = None,
    require_builtin_initramfs: bool = True,
) -> dict:
    if not gz_data:
        raise BundleValidationError('kernel image is empty')
    if len(gz_data) > MAX_RAMONLY_COMPRESSED_KERNEL_BYTES:
        raise BundleValidationError(
            f'compressed RAM-only kernel ({len(gz_data)} B) exceeds RAM window ({MAX_RAMONLY_COMPRESSED_KERNEL_BYTES} B)'
        )
    try:
        image = gzip.decompress(gz_data)
    except OSError as exc:
        raise BundleValidationError(f'kernel gzip decompression failed: {exc}') from exc

    if len(image) < 64 or image[56:60] != b'ARMd':
        raise BundleValidationError('decompressed kernel is not a valid ARM64 Image')
    text_offset = int.from_bytes(image[8:16], 'little')
    image_size = int.from_bytes(image[16:24], 'little')
    if text_offset != ARM64_TEXT_OFFSET_QUA:
        raise BundleValidationError(
            f'unexpected ARM64 text_offset 0x{text_offset:x} (expected 0x{ARM64_TEXT_OFFSET_QUA:x})'
        )
    if image_size == 0 or image_size >= MAX_RAMONLY_UNCOMPRESSED_IMAGE_SIZE:
        raise BundleValidationError(
            f'ARM64 image_size 0x{image_size:x} would overlap DTB at 0x{ARM64_DTB_LOAD_ADDR:x}'
        )

    ver_marker = f'Linux version {expected_release} '.encode('ascii')
    if ver_marker not in image:
        raise BundleValidationError(
            f'kernel Image does not contain expected release banner {ver_marker!r}'
        )

    cfg = extract_ikconfig_from_image(image)
    if cfg.get('CONFIG_CMDLINE_FORCE') != 'y':
        raise BundleValidationError(
            'RAM-only kernel missing CONFIG_CMDLINE_FORCE=y (vulnerable to U-Boot production env bootargs overwrite)'
        )
    raw_cmdline = cfg.get('CONFIG_CMDLINE', '')
    if not (raw_cmdline.startswith('"') and raw_cmdline.endswith('"')):
        raise BundleValidationError(f'invalid CONFIG_CMDLINE value: {raw_cmdline!r}')
    cmdline = raw_cmdline[1:-1]
    validate_safe_ramonly_bootargs(cmdline, label='CONFIG_CMDLINE')

    for req_opt in ('CONFIG_MMC_RTK_QUASTATION', 'CONFIG_DEBUG_FS',
                    'CONFIG_IKCONFIG', 'CONFIG_IKCONFIG_PROC', 'CONFIG_RD_XZ'):
        if cfg.get(req_opt) != 'y':
            raise BundleValidationError(f'RAM-only kernel missing {req_opt}=y')

    builtin_initramfs = False
    initramfs_forced = cfg.get('CONFIG_INITRAMFS_FORCE') == 'y'
    initramfs_src = cfg.get('CONFIG_INITRAMFS_SOURCE', '""').strip('"')
    if require_builtin_initramfs:
        if not initramfs_src:
            raise BundleValidationError('RAM-only kernel missing built-in CONFIG_INITRAMFS_SOURCE')
        if not initramfs_forced:
            raise BundleValidationError('RAM-only kernel missing CONFIG_INITRAMFS_FORCE=y')
        builtin_initramfs = True
        if expected_initramfs_payload is not None and expected_initramfs_payload not in image:
            raise BundleValidationError(
                'RAM-only kernel does not contain the exact verified maintenance initramfs XZ payload'
            )

    return {
        'compressed_bytes': len(gz_data),
        'compressed_sha256': hashlib.sha256(gz_data).hexdigest(),
        'compressed_crc32': f'{zlib.crc32(gz_data) & 0xffffffff:08x}',
        'image_bytes': len(image),
        'image_size_header': image_size,
        'text_offset': f'0x{text_offset:x}',
        'forced_cmdline': cmdline,
        'initramfs_builtin': builtin_initramfs,
        'initramfs_forced': initramfs_forced,
    }


def validate_hs200_dtb(dtb_path: Path, max_bytes: int = 15872) -> dict:
    data = dtb_path.read_bytes()
    if len(data) < 40:
        raise BundleValidationError(f'DTB too short ({len(data)} bytes)')
    magic, totalsize = struct.unpack('>2I', data[:8])
    if magic != 0xd00dfeed:
        raise BundleValidationError(f'invalid FDT magic 0x{magic:08x}')
    if totalsize != len(data):
        raise BundleValidationError(f'DTB totalsize mismatch: header={totalsize} file={len(data)}')
    if len(data) > max_bytes:
        raise BundleValidationError(f'DTB exceeds 31-sector boot slot ({len(data)} > {max_bytes})')

    def fdtget_opt(node: str, prop: str, fmt: str | None = None) -> str | None:
        cmd = ['fdtget']
        if fmt:
            cmd += ['-t', fmt]
        cmd += [str(dtb_path), node, prop]
        res = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        if res.returncode != 0:
            return None
        return res.stdout.strip()

    compat = fdtget_opt('/emmc@98012000', 'compatible', 's')
    if compat != 'kddi,quastation-rtkemmc':
        raise BundleValidationError(f'unexpected eMMC compatible: {compat!r}')
    max_freq = fdtget_opt('/emmc@98012000', 'max-frequency', 'u')
    if max_freq != '200000000':
        raise BundleValidationError(f'HS200 DTB max-frequency={max_freq!r} (expected 200000000)')
    if fdtget_opt('/emmc@98012000', 'mmc-hs200-1_8v') is None:
        raise BundleValidationError('HS200 DTB missing mmc-hs200-1_8v')
    if fdtget_opt('/emmc@98012000', 'mmc-hs400-1_8v') is not None:
        raise BundleValidationError('HS200 DTB must NOT advertise mmc-hs400-1_8v')
    if fdtget_opt('/emmc@98012000', 'resets') is None:
        raise BundleValidationError('HS200 DTB missing shared resets binding')

    dtb_bootargs = fdtget_opt('/chosen', 'bootargs', 's') or ''
    validate_safe_ramonly_bootargs(dtb_bootargs, label='DTB /chosen/bootargs')

    return {
        'bytes': len(data),
        'slot_capacity': max_bytes,
        'slot_headroom': max_bytes - len(data),
        'sha256': hashlib.sha256(data).hexdigest(),
        'crc32': f'{zlib.crc32(data) & 0xffffffff:08x}',
        'bootargs': dtb_bootargs,
    }


def validate_trial_bundle(bundle_dir: Path) -> dict:
    bundle_dir = bundle_dir.resolve()
    profile_path = bundle_dir / 'rescue-profile.json'
    release_path = bundle_dir / 'kernelrelease'
    sha_path = bundle_dir / 'SHA256SUMS'
    for req in (profile_path, release_path, sha_path):
        if not req.is_file():
            raise BundleValidationError(f'missing bundle metadata file: {req.name}')

    profile = json.loads(profile_path.read_text())
    expected_release = release_path.read_text().strip()
    if profile.get('kernelrelease') != expected_release:
        raise BundleValidationError('rescue-profile.json kernelrelease mismatch')
    if profile.get('ram_only_trial') is not True:
        raise BundleValidationError('rescue-profile.json does not declare ram_only_trial=true')
    if profile.get('writable_emmc_root_prohibited') is not True:
        raise BundleValidationError('rescue-profile.json missing writable_emmc_root_prohibited=true')

    validate_safe_ramonly_bootargs(profile['normal']['bootargs'], label='profile bootargs')

    kernel_name = profile.get('kernel_filename', 'Image-hs200-ramonly-legacy-uboot.gz')
    dtb_name = profile.get('dtb_filename', 'rtd1295-quastation-hs200.dtb')
    initrd_name = profile.get('initrd_filename', 'QuaStation-maintenance-initramfs.uImage')

    kernel_path = bundle_dir / kernel_name
    dtb_path = bundle_dir / dtb_name
    initrd_path = bundle_dir / initrd_name
    for p in (kernel_path, dtb_path, initrd_path):
        if not p.is_file():
            raise BundleValidationError(f'missing required bundle artifact: {p.name}')

    layout = profile['boot_slots']
    initrd_cap = layout['initrd']['sectors'] * 512
    dtb_cap = layout['dtb']['sectors'] * 512

    initrd_data = initrd_path.read_bytes()
    initrd_info = validate_legacy_ramdisk_uimage(
        initrd_data, expected_release=expected_release, max_bytes=initrd_cap
    )

    kernel_data = kernel_path.read_bytes()
    require_builtin = bool(profile.get('initramfs_builtin', True))
    kernel_info = validate_ramonly_kernel(
        kernel_data,
        expected_release=expected_release,
        expected_initramfs_payload=initrd_data[64:] if require_builtin else None,
        require_builtin_initramfs=require_builtin,
    )

    dtb_info = validate_hs200_dtb(dtb_path, max_bytes=dtb_cap)

    # Verify raw artifact digests recorded in profile['raw_artifacts']
    raw_artifacts = profile.get('raw_artifacts', {})
    for key, path, actual_data in (
        ('kernel', kernel_path, kernel_data),
        ('dtb', dtb_path, dtb_path.read_bytes()),
        ('initrd', initrd_path, initrd_data),
    ):
        rec = raw_artifacts.get(key)
        if not rec:
            raise BundleValidationError(f'rescue-profile.json missing raw_artifacts.{key}')
        if rec['bytes'] != len(actual_data):
            raise BundleValidationError(f'raw_artifacts.{key} size mismatch')
        if rec['sha256'] != hashlib.sha256(actual_data).hexdigest():
            raise BundleValidationError(f'raw_artifacts.{key} SHA-256 mismatch')
        if rec['crc32'] != f'{zlib.crc32(actual_data) & 0xffffffff:08x}':
            raise BundleValidationError(f'raw_artifacts.{key} CRC32 mismatch')

    # Verify SHA256SUMS covers all three raw artifacts and matches byte-for-byte
    sums = {}
    for line in sha_path.read_text().splitlines():
        line = line.strip()
        if not line:
            continue
        digest, fname = line.split(None, 1)
        sums[fname.lstrip('*')] = digest
    for fname in (kernel_name, dtb_name, initrd_name):
        if fname not in sums:
            raise BundleValidationError(f'SHA256SUMS missing {fname}')
        actual_sha = hashlib.sha256((bundle_dir / fname).read_bytes()).hexdigest()
        if sums[fname] != actual_sha:
            raise BundleValidationError(f'SHA256SUMS mismatch for {fname}')

    return {
        'status': 'BUNDLE_VERIFIED',
        'kernelrelease': expected_release,
        'nonce': profile['nonce'],
        'kernel': kernel_info,
        'dtb': dtb_info,
        'initrd': initrd_info,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('bundle_dir', type=Path, help='Path to usb-rescue-hs200 bundle directory')
    ap.add_argument('--json', action='store_true', help='Output JSON summary')
    args = ap.parse_args()
    try:
        report = validate_trial_bundle(args.bundle_dir)
    except BundleValidationError as exc:
        print(f'BUNDLE_VALIDATION_FAILED: {exc}', file=sys.stderr)
        return 1
    if args.json:
        print(json.dumps(report, indent=2))
    else:
        print(
            f"HS200_TRIAL_BUNDLE_VERIFIED release={report['kernelrelease']} "
            f"nonce={report['nonce']} "
            f"kernel={report['kernel']['compressed_bytes']}B(image_size={report['kernel']['image_size_header']}B) "
            f"dtb={report['dtb']['bytes']}B(headroom={report['dtb']['slot_headroom']}B) "
            f"initrd={report['initrd']['uimage_bytes']}B(entries={report['initrd']['entries_count']})"
        )
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
