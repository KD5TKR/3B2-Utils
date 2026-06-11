#!/usr/bin/env python3
"""
3b2_floppy_repair.py  –  Repair AT&T 3B2 floppy disk images for Gotek/FlashFloppy

BACKGROUND
----------
3B2 software distribution floppies are DS/DD, 80 cylinder, 2 head, 9 sectors/track,
512 bytes/sector, 250 kbps MFM, with 3:1 physical sector interleave.

Images from the loomcom.com archive (and similar sources) have up to three problems:

  ISSUE 1 – Wrong size (728064 bytes instead of 737280)
    Images are 79 cylinders × 2 × 9 × 512 = 728064 bytes. Real disks have 80
    cylinders = 737280 bytes. The last (empty) cylinder is missing. FlashFloppy
    will auto-detect 79 cylinders; the 3B2 FDC expects 80 and may seek off the end.
    FIX: append 9216 zero bytes to pad to 737280.

  ISSUE 2 – No sector interleave in the image
    Images are logical dumps: sectors are stored 1,2,3,…,9 per track. Real disks
    use 3:1 physical interleave (rotation order: 1,4,7,2,5,8,3,6,9) because the
    WE32104 FDC needs ~2 sector-times to process each sector read. FlashFloppy
    presents sectors in file order with no rotational delay, so the 3B2 FDC
    either times out or generates read errors every time it expects an interleaved
    sector to appear.
    FIX A (preferred, non-destructive): generate an IMG.CFG sidecar file telling
           FlashFloppy to apply 3:1 interleave when serving this image.
    FIX B (bake-in): reorder the sector data within each track in the image itself
           so that physical rotation slot i holds the sector data that belongs there.

  ISSUE 3 – Boot-cylinder prefix
    Some images were captured starting from physical cylinder 0, which on 3B2 boot
    disks holds the WE32100 IPL (boot loader) code rather than the s5fs filesystem.
    The filesystem begins at cylinder 1. These images have a 1-cylinder prefix
    (HEADS × secs × BPS bytes) prepended before the normal layout, so the
    superblock magic appears at (prefix + SB_OFFSET + SB_MAGIC_OFF).
    FIX: strip the leading cylinder automatically before repair.

USAGE
-----
  # Repair a single image (pad + generate IMG.CFG):
  python3 3b2_floppy_repair.py image.img

  # Repair multiple images (glob works on Windows too):
  python3 3b2_floppy_repair.py *.img

  # Bake interleave into image instead of using IMG.CFG:
  python3 3b2_floppy_repair.py --bake-interleave image.img

  # Dry-run: report issues without modifying anything:
  python3 3b2_floppy_repair.py --dry-run *.img

  # Write repaired image to a different output file:
  python3 3b2_floppy_repair.py --output fixed.img image.img

FLAGS
-----
  --dry-run           Report issues only; do not write any files
  --bake-interleave   Reorder sectors in-image instead of generating IMG.CFG
  --no-pad            Skip padding to 80 cylinders
  --output FILE       Write repaired image here (single-file mode only)
  --verify            Print superblock fields after repair
"""

import sys
import os
import struct
import argparse
from pathlib import Path

# ── Disk geometry ─────────────────────────────────────────────────────────────
HEADS = 2
BPS   = 512

# Known 3B2 floppy geometries keyed by sectors-per-track.
#   canonical_cyls – what the 3B2 FDC expects (80)
#   interleave     – physical sector interleave used on real media
_GEOMETRIES = {
    9: dict(canonical_cyls=80, interleave=3),
    8: dict(canonical_cyls=80, interleave=3),
}

class Geometry:
    def __init__(self, secs: int):
        if secs not in _GEOMETRIES:
            raise ValueError(f'Unsupported sector count: {secs}')
        g = _GEOMETRIES[secs]
        self.secs           = secs
        self.canonical_cyls = g['canonical_cyls']
        self.interleave     = g['interleave']
        self.track_bytes    = secs * BPS
        self.img_size_full  = self.canonical_cyls * HEADS * self.track_bytes

    def __repr__(self):
        return (f'Geometry(secs={self.secs}, cyls={self.canonical_cyls}, '
                f'interleave={self.interleave})')

# Legacy names kept for the 9-SPT default path used in assertions / constants
SECS        = 9
TRACK_BYTES = SECS * BPS
IMG_SIZE_79 = 79 * HEADS * TRACK_BYTES   # 728064  (archived 9-SPT)
IMG_SIZE_80 = 80 * HEADS * TRACK_BYTES   # 737280  (canonical 9-SPT)

def detect_geometry(size: int):
    """Return the Geometry that best fits *size*, or None if unrecognised."""
    if size % BPS != 0:
        return None
    total_sectors = size // BPS
    for secs in sorted(_GEOMETRIES):
        if total_sectors % secs == 0:
            total_tracks = total_sectors // secs
            if total_tracks % HEADS == 0:
                cyls = total_tracks // HEADS
                if cyls >= 1:
                    return Geometry(secs)
    return None

# ── s5fs superblock layout (SVR3, big-endian WE32100) ─────────────────────────
#   +0x000  uint16 BE  s_isize
#   +0x002  uint16     (alignment pad)
#   +0x004  uint32 BE  s_fsize
#   +0x1F8  uint32 BE  s_magic  = 0xFD187E20
#   +0x1FC  uint32 BE  s_type   = 1 (512 B blocks) or 2 (1024 B blocks)
#   +0x1B6  char[]     volume name (null-terminated)
SB_OFFSET    = 512
SB_SIZE      = 512
S5FS_MAGIC   = 0xFD187E20
SB_MAGIC_OFF = 0x1F8
SB_TYPE_OFF  = 0x1FC
SB_ISIZE_OFF = 0x000
SB_FSIZE_OFF = 0x004
SB_NAME_OFF  = 0x1B6

# ── 3:1 interleave map ────────────────────────────────────────────────────────
# physical slot → logical sector index (0-based): [0, 3, 6, 1, 4, 7, 2, 5, 8]
def _build_interleave_map(secs, factor):
    result = [None] * secs
    for step in range(secs):
        slot = (step * factor) % secs
        while result[slot] is not None:
            slot = (slot + 1) % secs
        result[slot] = step
    return result

PHYS_TO_LOG = _build_interleave_map(SECS, 3)
assert PHYS_TO_LOG == [0, 3, 6, 1, 4, 7, 2, 5, 8], f"Bad interleave map: {PHYS_TO_LOG}"

def _interleave_map(secs: int, factor: int):
    return _build_interleave_map(secs, factor)


# ── Superblock ────────────────────────────────────────────────────────────────

class Superblock:
    def __init__(self, raw: bytes):
        self.magic  = struct.unpack_from('>I', raw, SB_MAGIC_OFF)[0]
        self.s_type = struct.unpack_from('>I', raw, SB_TYPE_OFF)[0]
        self.s_isize= struct.unpack_from('>H', raw, SB_ISIZE_OFF)[0]
        self.s_fsize= struct.unpack_from('>I', raw, SB_FSIZE_OFF)[0]
        tail = raw[SB_NAME_OFF:]
        nul  = tail.find(b'\x00')
        self.vol_name = tail[:nul].decode('ascii', 'replace') if nul >= 0 else ''

    @property
    def valid(self):
        return self.magic == S5FS_MAGIC

    @property
    def block_size(self):
        return {1: 512, 2: 1024}.get(self.s_type, 0)

    @property
    def fs_bytes(self):
        return self.s_fsize * self.block_size


def read_superblock(data: bytes):
    if len(data) < SB_OFFSET + SB_SIZE:
        return None
    return Superblock(data[SB_OFFSET : SB_OFFSET + SB_SIZE])


# ── Boot-cylinder prefix detection ────────────────────────────────────────────
#
# Some archived images were captured starting from physical cylinder 0, which
# on 3B2 boot disks holds the WE32100 IPL code rather than the s5fs filesystem.
# The filesystem begins at cylinder 1.  These images have a 1-cylinder prefix
# (HEADS × secs × BPS bytes) prepended before the normal boot-block/superblock
# layout, so the superblock magic appears at (prefix + SB_OFFSET + SB_MAGIC_OFF)
# instead of the expected (SB_OFFSET + SB_MAGIC_OFF).
#
# detect_boot_prefix() returns the byte count of the prefix to strip, or 0.

def detect_boot_prefix(data: bytes) -> int:
    """Return byte count of boot-cylinder prefix, or 0 if none detected."""
    for secs in sorted(_GEOMETRIES):
        cyl_bytes = HEADS * secs * BPS
        if len(data) <= cyl_bytes:
            continue
        probe_off = cyl_bytes + SB_OFFSET + SB_MAGIC_OFF
        if probe_off + 4 > len(data):
            continue
        magic = struct.unpack_from('>I', data, probe_off)[0]
        if magic == S5FS_MAGIC:
            return cyl_bytes
    return 0


# ── Pre-flight checks ─────────────────────────────────────────────────────────
#
# preflight() is the sole gatekeeper before any repair work is attempted.
# It returns a list of (severity, message) tuples where severity is
# 'FATAL' (must abort), 'WARN' (noted but repair proceeds), or
# 'INFO' (informational, e.g. auto-strip of boot-cylinder prefix).
#
# FATAL conditions:
#   - Path is not a regular file
#   - File is completely empty
#   - Size is not a whole number of 512-byte sectors
#   - Size is not a whole number of tracks for any recognised geometry
#   - No readable s5fs superblock (magic absent, and no boot-cylinder prefix)
#   - Image appears already interleaved (--bake-interleave only)
#   - Destination file already exists and is not a regular file
#   - No write permission on destination directory
#
# INFO conditions:
#   - Boot-cylinder prefix detected; will be stripped automatically
#
# WARN conditions:
#   - s_fsize in superblock does not match image size (partial fill)
#   - s_type is not 1 or 2 (unrecognised block size)
#   - Volume name contains non-ASCII or is empty
#   - IMG.CFG already exists in destination directory (will be overwritten)

def preflight(src: Path, dst: Path, bake: bool, dry_run: bool) -> list:
    issues = []  # list of (severity, message)

    # ── Source file checks ────────────────────────────────────────────────────

    if not src.is_file():
        issues.append(('FATAL', 'not a regular file (directory, device, or symlink to non-file)'))
        return issues

    size = src.stat().st_size

    if size == 0:
        issues.append(('FATAL', 'file is empty'))
        return issues

    if size % BPS != 0:
        issues.append(('FATAL', f'size {size} is not a multiple of {BPS} bytes – not a sector image'))
        return issues

    total_sectors = size // BPS
    geo = detect_geometry(size)
    if geo is None:
        issues.append(('FATAL',
            f'size {size} ({total_sectors} sectors) is not a whole number of '
            f'tracks for any recognised geometry – unrecognised geometry'))
        return issues

    total_tracks = total_sectors // geo.secs
    total_cyls   = total_tracks // HEADS

    # ── Already-interleaved detection (--bake-interleave only) ────────────────
    #
    # Must run BEFORE the magic check.  After baking, the superblock sector
    # (logical sector index 1 within track 0) has been moved to physical slot 3
    # because PHYS_TO_LOG[3] == 1.  That puts its data at byte offset 3*BPS
    # within the track, so the magic check at the logical position (1*BPS) will
    # fail with "magic absent" — masking the real diagnosis.
    if bake:
        with src.open('rb') as f:
            track0 = f.read(geo.track_bytes)

        phys_to_log     = _interleave_map(geo.secs, geo.interleave)
        interleaved_slot = phys_to_log.index(1)
        logical_off      = 1                 * BPS
        interleaved_off  = interleaved_slot  * BPS

        magic_logical     = struct.unpack_from('>I', track0, logical_off     + SB_MAGIC_OFF)[0]
        magic_interleaved = struct.unpack_from('>I', track0, interleaved_off + SB_MAGIC_OFF)[0]

        if magic_interleaved == S5FS_MAGIC and magic_logical != S5FS_MAGIC:
            issues.append(('FATAL',
                f'image appears to already have {geo.interleave}:1 interleave baked in '
                f'(s5fs magic found at physical slot {interleaved_slot} '
                f'[offset {interleaved_off:#x}], not at logical slot 1 '
                f'[offset {logical_off:#x}]) – aborting to avoid double-interleaving'))
            return issues

    # ── Superblock check ──────────────────────────────────────────────────────

    # Probe for a boot-cylinder prefix first so we read the superblock from
    # the right offset.  We only need the first two cylinders for the probe.
    _probe_len = 2 * HEADS * max(_GEOMETRIES) * BPS + SB_OFFSET + SB_SIZE + 4
    with src.open('rb') as _pf:
        _probe_data = _pf.read(_probe_len)
    _prefix_off = detect_boot_prefix(_probe_data)

    with src.open('rb') as f:
        f.seek(_prefix_off + SB_OFFSET)
        sb_raw = f.read(SB_SIZE)

    if len(sb_raw) < SB_SIZE:
        issues.append(('FATAL', 'could not read superblock (file truncated?)'))
        return issues

    sb = Superblock(sb_raw)

    if not sb.valid:
        if _prefix_off:
            # Prefix detected but magic still absent after skipping it — shouldn't
            # happen given detect_boot_prefix already verified it, but be safe.
            issues.append(('FATAL',
                f's5fs magic absent even after skipping {_prefix_off}-byte prefix '
                f'(got {sb.magic:#010x}) – not a 3B2 filesystem image'))
        else:
            issues.append(('FATAL',
                f's5fs magic absent at offset {SB_OFFSET:#x}+{SB_MAGIC_OFF:#x} '
                f'(got {sb.magic:#010x}, expected {S5FS_MAGIC:#010x}) – '
                f'not a 3B2 filesystem image'))
        return issues

    if _prefix_off:
        issues.append(('INFO',
            f'boot-cylinder prefix detected ({_prefix_off} bytes = 1 cylinder of IPL code); '
            f'will be stripped automatically'))

    if sb.block_size == 0:
        issues.append(('WARN',
            f's_type={sb.s_type} is not 1 (512 B) or 2 (1024 B) – unexpected filesystem variant'))

    effective_size = size - _prefix_off
    if sb.block_size > 0 and sb.fs_bytes not in (geo.img_size_full, effective_size, size):
        issues.append(('WARN',
            f's_fsize={sb.s_fsize} implies {sb.fs_bytes} bytes '
            f'but image payload is {effective_size} bytes – partially filled disk'))

    if not sb.vol_name or not sb.vol_name.isprintable():
        issues.append(('WARN', f'volume name is empty or non-printable: {sb.vol_name!r}'))

    # ── Destination checks ────────────────────────────────────────────────────

    if not dry_run:
        if dst.exists():
            if not dst.is_file():
                issues.append(('FATAL', f'destination {dst} exists and is not a regular file'))

        dst_dir = dst.parent
        if not os.access(dst_dir, os.W_OK):
            issues.append(('FATAL', f'no write permission on destination directory {dst_dir}'))

        if not bake:
            cfg_path = dst.parent / 'IMG.CFG'
            if cfg_path.exists():
                issues.append(('WARN', f'{cfg_path} already exists and will be overwritten'))

    return issues


# ── Repair operations ─────────────────────────────────────────────────────────

def pad_to_full(data: bytes, geo: Geometry) -> bytes:
    if len(data) >= geo.img_size_full:
        return data
    return data + bytes(geo.img_size_full - len(data))


def bake_interleave(data: bytes, geo: Geometry) -> bytes:
    phys_to_log = _interleave_map(geo.secs, geo.interleave)
    out = bytearray(len(data))
    for t in range(len(data) // geo.track_bytes):
        off  = t * geo.track_bytes
        secs = [data[off + i*BPS : off + (i+1)*BPS] for i in range(geo.secs)]
        out[off : off + geo.track_bytes] = b''.join(secs[phys_to_log[s]] for s in range(geo.secs))
    return bytes(out)


def make_imgcfg(geo: Geometry) -> str:
    size = geo.img_size_full
    return (
        f'# FlashFloppy IMG.CFG for AT&T 3B2 software distribution floppies\n'
        f'# Generated by 3b2_floppy_repair.py\n'
        f'# Place this file in the FF/ directory (or root) of the USB stick.\n'
        f'# Selector matches all {size}-byte ({geo.secs}-SPT) repaired images.\n'
        f'\n'
        f'[::{size}]\n'
        f'cyls       = {geo.canonical_cyls}\n'
        f'heads      = {HEADS}\n'
        f'secs       = {geo.secs}\n'
        f'bps        = {BPS}\n'
        f'interleave = {geo.interleave}\n'
        f'rate       = 250\n'
    )


# ── Per-image repair ──────────────────────────────────────────────────────────

def repair_image(src: Path, dst: Path, bake: bool, do_pad: bool,
                 dry_run: bool, verify: bool) -> bool:

    print(f'\n{"─"*60}')
    print(f'File: {src}')

    # ── Pre-flight ────────────────────────────────────────────────────────────
    checks = preflight(src, dst, bake, dry_run)

    fatals = [(s, m) for s, m in checks if s == 'FATAL']
    warns  = [(s, m) for s, m in checks if s == 'WARN']
    infos  = [(s, m) for s, m in checks if s == 'INFO']

    for _, msg in infos:
        print(f'  INFO:  {msg}')
    for _, msg in warns:
        print(f'  WARN:  {msg}')
    for _, msg in fatals:
        print(f'  FATAL: {msg}')

    if fatals:
        print('  Skipped.')
        return False

    # ── Report ────────────────────────────────────────────────────────────────
    raw_data = src.read_bytes()
    prefix   = detect_boot_prefix(raw_data)
    data_for_repair = raw_data[prefix:]   # strip boot cylinder if present

    with src.open('rb') as f:
        f.seek(prefix + SB_OFFSET)
        sb = Superblock(f.read(SB_SIZE))

    size = len(data_for_repair)
    geo  = detect_geometry(size)
    if geo is None:
        geo = detect_geometry(len(raw_data))   # fallback
    cyl_count = size // (HEADS * geo.track_bytes)

    if prefix:
        print(f'  Stripped: {prefix} bytes boot-cylinder prefix')
    print(f'  Size:     {size} bytes  ({cyl_count} cylinders × {geo.secs} secs/track)')
    print(f'  Magic:    {sb.magic:#010x}  ✓')
    print(f'  s_type:   {sb.s_type}  ({sb.block_size}-byte filesystem blocks)')
    print(f'  s_fsize:  {sb.s_fsize} blocks  ({sb.fs_bytes} bytes)')
    print(f'  vol_name: "{sb.vol_name}"')

    pending = []
    if prefix:
        pending.append(f'strip {prefix}-byte boot-cylinder prefix')
    if do_pad and size < geo.img_size_full:
        pending.append(f'pad {size} → {geo.img_size_full} bytes (+{geo.img_size_full - size} zero bytes)')
    if bake:
        pending.append(f'bake {geo.interleave}:1 sector interleave into image')
    else:
        pending.append('write IMG.CFG')

    if not pending:
        print('  Nothing to do.')
        return True

    print(f'  Actions:  {", ".join(pending)}')

    if dry_run:
        print('  [dry-run – no files written]')
        return True

    # ── Apply ─────────────────────────────────────────────────────────────────
    data = data_for_repair   # already stripped of boot-cylinder prefix if any

    if do_pad and len(data) < geo.img_size_full:
        data = pad_to_full(data, geo)

    if bake:
        data = bake_interleave(data, geo)

    dst.write_bytes(data)
    print(f'  Written:  {dst}  ({len(data)} bytes)')

    if not bake:
        cfg_path = dst.parent / 'IMG.CFG'
        cfg_path.write_text(make_imgcfg(geo))
        print(f'  IMG.CFG:  {cfg_path}')

    if verify:
        vsb = Superblock(data[SB_OFFSET : SB_OFFSET + SB_SIZE])
        status = '✓' if vsb.valid else '✗ INVALID'
        print(f'  Verify:   magic={vsb.magic:#010x} {status}  vol="{vsb.vol_name}"')

    return True


# ── Entry point ───────────────────────────────────────────────────────────────

def main():
    ap = argparse.ArgumentParser(
        description='Repair AT&T 3B2 floppy images for Gotek/FlashFloppy',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__,
    )
    ap.add_argument('images', nargs='+', metavar='IMAGE')
    ap.add_argument('--output', '-o', metavar='FILE',
                    help='Output path (single-file mode only)')
    ap.add_argument('--dry-run', '-n', action='store_true',
                    help='Report issues without writing anything')
    ap.add_argument('--bake-interleave', action='store_true',
                    help='Reorder sectors in-image; no IMG.CFG generated')
    ap.add_argument('--no-pad', action='store_true',
                    help='Skip padding to 80 cylinders')
    ap.add_argument('--verify', action='store_true',
                    help='Re-read superblock after writing and confirm magic')
    args = ap.parse_args()

    # Expand glob patterns – Windows shell does not expand them automatically.
    import glob as _glob
    expanded = []
    for img_str in args.images:
        matches = sorted(_glob.glob(img_str))
        expanded.extend(matches if matches else [img_str])
    args.images = expanded

    if args.output and len(args.images) != 1:
        ap.error('--output requires exactly one input file')

    ok = True
    for img_str in args.images:
        src = Path(img_str)
        dst = Path(args.output) if args.output else src
        success = repair_image(
            src=src, dst=dst,
            bake=args.bake_interleave,
            do_pad=not args.no_pad,
            dry_run=args.dry_run,
            verify=args.verify,
        )
        if not success:
            ok = False

    print()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
