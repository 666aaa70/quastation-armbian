#!/usr/bin/env python3
"""Host-side (macOS/Linux) read-only eMMC integrity verifier for QuaMaintenance ADB.

Uses ONLY primitives guaranteed in the bootstrap maintenance initramfs
(image/maintenance/build-rootfs.py --bootstrap):
  - /proc/self/mountinfo, /proc/swaps, /proc/cmdline
  - /sys/block/mmcblk0/{dev,size,device/cid,mmcblk0p*/dev}
  - /sys/kernel/debug/{mmc0/ios,98012000.emmc/status,mmc0/mmc0:*/ext_csd}
  - busybox sh, cat, dd, rm, mount, and /run tmpfs (NO findmnt, /tmp, blockdev, mmc, fio, bash)

Guarantees:
  - Fails closed if mountinfo/swaps/devnum cannot be read or if any eMMC
    device/partition (matched by major:minor OR path) is mounted or used as swap.
  - Computes exact byte count and SHA-256 from ONE single data stream per pass
    and checks BOTH transport exit code and remote dd exit status (/run/qua-ro.rc).
  - Enforces matching CID, start_lba, length_bytes, and SHA-256 when comparing
    HS200 passes against a frozen SDR baseline JSON.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shlex
import subprocess
import sys


class VerificationError(RuntimeError):
    """Raised on any mount, short-read, remote-error, or digest mismatch."""


def parse_devnum(text: str) -> tuple[int, int]:
    parts = text.strip().split(':')
    if len(parts) != 2:
        raise VerificationError(f'invalid major:minor devnum: {text!r}')
    return int(parts[0]), int(parts[1])


def check_emmc_unmounted(
    mountinfo_text: str,
    swaps_text: str,
    emmc_dev_text: str,
    part_dev_texts: list[str] | None = None,
) -> None:
    if not mountinfo_text or not mountinfo_text.strip():
        raise VerificationError('mountinfo is empty or unreadable (fail-closed)')
    if not swaps_text or not swaps_text.strip():
        raise VerificationError('/proc/swaps is empty or unreadable (fail-closed)')
    if not emmc_dev_text or not emmc_dev_text.strip():
        raise VerificationError('/sys/block/mmcblk0/dev is empty or unreadable (fail-closed)')

    emmc_major, emmc_minor = parse_devnum(emmc_dev_text)
    watched_devnums = {(emmc_major, emmc_minor)}
    for pdev in (part_dev_texts or []):
        if pdev.strip():
            watched_devnums.add(parse_devnum(pdev))

    for line in mountinfo_text.splitlines():
        line = line.strip()
        if not line:
            continue
        sep = line.find(' - ')
        if sep < 0:
            raise VerificationError(f'malformed mountinfo line: {line!r}')
        left = line[:sep].split()
        right = line[sep + 3:].split()
        if len(left) < 5 or len(right) < 2:
            raise VerificationError(f'malformed mountinfo fields: {line!r}')
        maj, minor = parse_devnum(left[2])
        mount_point = left[4]
        mount_source = right[1]
        if maj == emmc_major or (maj, minor) in watched_devnums or 'mmcblk0' in mount_source:
            raise VerificationError(
                f'REFUSED: eMMC is mounted ({mount_source} dev={maj}:{minor} on {mount_point})'
            )

    swap_lines = [ln.strip() for ln in swaps_text.splitlines() if ln.strip()]
    if not swap_lines or not swap_lines[0].startswith('Filename'):
        raise VerificationError(f'unexpected /proc/swaps header: {swap_lines[:1]!r}')
    for line in swap_lines[1:]:
        src = line.split()[0]
        if 'mmcblk0' in src:
            raise VerificationError(f'REFUSED: eMMC active in /proc/swaps: {line}')


def check_ramonly_cmdline(cmdline: str) -> None:
    if not cmdline or not cmdline.strip():
        raise VerificationError('/proc/cmdline is empty or unreadable')
    tokens = shlex.split(cmdline)
    if 'rdinit=/init' not in tokens or 'root=/dev/null' not in tokens or 'ro' not in tokens:
        raise VerificationError(f'kernel cmdline is not RAM-only safe: {cmdline!r}')
    for tok in tokens:
        if 'mmcblk0' in tok or tok == 'rw':
            raise VerificationError(f'kernel cmdline contains forbidden token {tok!r}: {cmdline!r}')


def stream_and_hash(stream, expected_bytes: int, chunk_size: int = 1024 * 1024) -> tuple[int, str]:
    """Consume ONE binary stream, simultaneously counting bytes and hashing SHA-256."""
    h = hashlib.sha256()
    total = 0
    while True:
        chunk = stream.read(chunk_size)
        if not chunk:
            break
        h.update(chunk)
        total += len(chunk)
    if total != expected_bytes:
        raise VerificationError(
            f'byte count mismatch (short/over read): got {total} bytes, expected {expected_bytes}'
        )
    return total, h.hexdigest()


def verify_remote_rc(rc_text: str, err_text: str = '') -> None:
    s = rc_text.strip()
    if not s:
        raise VerificationError(f'remote dd exit status missing (stderr={err_text.strip()!r})')
    try:
        rc = int(s)
    except ValueError as exc:
        raise VerificationError(f'non-integer remote dd exit status {s!r}') from exc
    if rc != 0:
        raise VerificationError(f'remote dd exited with status {rc} (stderr={err_text.strip()!r})')


def compare_reports(baseline: dict, candidate: dict) -> None:
    if baseline.get('cid') != candidate.get('cid'):
        raise VerificationError(
            f"CID mismatch: baseline={baseline.get('cid')!r} candidate={candidate.get('cid')!r}"
        )
    for field in ('start_lba', 'length_bytes'):
        if baseline.get(field) != candidate.get(field):
            raise VerificationError(
                f"range mismatch ({field}): baseline={baseline.get(field)} candidate={candidate.get(field)}"
            )
    base_passes = baseline.get('passes', [])
    cand_passes = candidate.get('passes', [])
    if not base_passes or not cand_passes:
        raise VerificationError('baseline or candidate report has zero passes')
    expected_sha = base_passes[0]['sha256']
    for idx, p in enumerate(base_passes, 1):
        if p['bytes_read'] != baseline['length_bytes'] or p['remote_rc'] != 0:
            raise VerificationError(f'baseline pass {idx} invalid: {p}')
        if p['sha256'] != expected_sha:
            raise VerificationError(f'baseline pass {idx} inconsistent with pass 1')
    for idx, p in enumerate(cand_passes, 1):
        if p['bytes_read'] != candidate['length_bytes'] or p['remote_rc'] != 0:
            raise VerificationError(f'candidate pass {idx} invalid: {p}')
        if p['sha256'] != expected_sha:
            raise VerificationError(
                f"SHA-256 MISMATCH on pass {idx}: got {p['sha256']}, baseline {expected_sha}"
            )


def adb_shell(serial: str, script: str) -> str:
    res = subprocess.run(
        ['adb', '-s', serial, 'shell', script],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    if res.returncode != 0:
        raise VerificationError(f'adb shell failed (rc={res.returncode}): {res.stderr.strip()}')
    return res.stdout


def collect_target_meta(serial: str, strict_ramonly: bool) -> dict:
    cmdline = adb_shell(serial, 'cat /proc/cmdline').strip()
    if strict_ramonly:
        check_ramonly_cmdline(cmdline)

    mountinfo = adb_shell(serial, 'cat /proc/self/mountinfo')
    swaps = adb_shell(serial, 'cat /proc/swaps')
    emmc_dev = adb_shell(serial, 'cat /sys/block/mmcblk0/dev').strip()
    part_devs_raw = adb_shell(
        serial,
        'for f in /sys/block/mmcblk0/mmcblk0p*/dev; do [ -r "$f" ] && cat "$f"; done',
    )
    check_emmc_unmounted(mountinfo, swaps, emmc_dev, part_devs_raw.splitlines())

    cid = adb_shell(serial, 'cat /sys/class/block/mmcblk0/device/cid').strip()
    if not cid:
        raise VerificationError('failed to read eMMC CID')
    sectors_txt = adb_shell(serial, 'cat /sys/block/mmcblk0/size').strip()
    disk_sectors = int(sectors_txt)
    if disk_sectors <= 0:
        raise VerificationError(f'invalid /sys/block/mmcblk0/size: {sectors_txt!r}')

    debug_info = adb_shell(
        serial,
        'mount -t debugfs none /sys/kernel/debug 2>/dev/null || true; '
        'echo "===IOS==="; cat /sys/kernel/debug/mmc0/ios 2>/dev/null || true; '
        'echo "===STATUS==="; cat /sys/kernel/debug/98012000.emmc/status 2>/dev/null || true',
    )

    return {
        'cmdline': cmdline,
        'cid': cid,
        'emmc_dev': emmc_dev,
        'disk_sectors': disk_sectors,
        'disk_bytes': disk_sectors * 512,
        'debug_snapshot': debug_info,
    }


def run_single_pass(serial: str, start_lba: int, length_bytes: int) -> dict:
    if length_bytes <= 0 or (length_bytes % 512) != 0:
        raise VerificationError('length_bytes must be a positive multiple of 512')

    # Use 64 KiB blocks when aligned for throughput while preserving exact LBA range.
    if (start_lba % 128) == 0 and (length_bytes % 65536) == 0:
        bs = 65536
        skip = start_lba // 128
        count = length_bytes // 65536
    else:
        bs = 512
        skip = start_lba
        count = length_bytes // 512

    remote_cmd = (
        f'rm -f /run/qua-ro.rc /run/qua-ro.err; '
        f'dd if=/dev/mmcblk0 bs={bs} skip={skip} count={count} 2>/run/qua-ro.err; '
        f'echo $? > /run/qua-ro.rc'
    )
    proc = subprocess.Popen(
        ['adb', '-s', serial, 'exec-out', remote_cmd],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )
    assert proc.stdout is not None
    try:
        bytes_read, digest = stream_and_hash(proc.stdout, length_bytes)
    finally:
        proc.stdout.close()
        stderr_data = proc.stderr.read().decode('utf-8', errors='replace') if proc.stderr else ''
        proc.wait()

    if proc.returncode != 0:
        raise VerificationError(f'adb exec-out failed (rc={proc.returncode}): {stderr_data.strip()}')

    rc_text = adb_shell(serial, 'cat /run/qua-ro.rc 2>/dev/null || true')
    err_text = adb_shell(serial, 'cat /run/qua-ro.err 2>/dev/null || true; rm -f /run/qua-ro.rc /run/qua-ro.err')
    verify_remote_rc(rc_text, err_text)

    return {
        'bytes_read': bytes_read,
        'remote_rc': 0,
        'sha256': digest,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--serial', default='QuaMaintenance', help='ADB device serial (default: QuaMaintenance)')
    ap.add_argument('--mode', required=True, choices=('sdr', 'hs200'), help='Label for this capture')
    ap.add_argument('--start-lba', type=int, default=0, help='Starting 512-byte LBA (default: 0)')
    ap.add_argument('--bytes', type=int, default=256 * 1024 * 1024,
                    help='Bytes to read (multiple of 512; ignored if --full-disk)')
    ap.add_argument('--full-disk', action='store_true', help='Read full disk from --start-lba to end')
    ap.add_argument('--passes', type=int, default=3, help='Number of consecutive read passes (default: 3)')
    ap.add_argument('--output', type=Path, required=True, help='Output JSON report path')
    ap.add_argument('--compare', type=Path, default=None,
                    help='Baseline JSON report to compare against (requires identical CID, LBA, length, SHA-256)')
    ap.add_argument('--allow-non-ramonly', action='store_true',
                    help='Skip strict /proc/cmdline root=/dev/null check (e.g. legacy SDR rescue)')
    args = ap.parse_args()

    try:
        meta = collect_target_meta(args.serial, strict_ramonly=not args.allow_non_ramonly)
        length_bytes = (meta['disk_bytes'] - args.start_lba * 512) if args.full_disk else args.bytes
        if args.start_lba < 0 or length_bytes <= 0 or args.start_lba * 512 + length_bytes > meta['disk_bytes']:
            raise VerificationError('requested LBA range lies outside eMMC capacity')

        passes = []
        for idx in range(1, args.passes + 1):
            p = run_single_pass(args.serial, args.start_lba, length_bytes)
            passes.append(p)
            print(f"[{args.mode}] pass {idx}/{args.passes}: bytes={p['bytes_read']} rc={p['remote_rc']} sha256={p['sha256']}")
            if p['sha256'] != passes[0]['sha256']:
                raise VerificationError(
                    f"internal repeatability mismatch on pass {idx}: {p['sha256']} != {passes[0]['sha256']}"
                )

        # Re-check mountinfo/swaps and driver error counters AFTER reading.
        after_meta = collect_target_meta(args.serial, strict_ramonly=not args.allow_non_ramonly)
        report = {
            'mode': args.mode,
            'cid': meta['cid'],
            'disk_bytes': meta['disk_bytes'],
            'start_lba': args.start_lba,
            'length_bytes': length_bytes,
            'cmdline': meta['cmdline'],
            'passes': passes,
            'debug_before': meta['debug_snapshot'],
            'debug_after': after_meta['debug_snapshot'],
        }
        args.output.write_text(json.dumps(report, indent=2) + '\n')

        if args.compare is not None:
            baseline = json.loads(args.compare.read_text())
            compare_reports(baseline, report)
            print(f"COMPARE_OK: {args.mode} matches {args.compare} (cid={meta['cid']} lba={args.start_lba} bytes={length_bytes} sha256={passes[0]['sha256']})")
    except VerificationError as exc:
        print(f'VERIFY_EMMC_RO_FAILED: {exc}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
