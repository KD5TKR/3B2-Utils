#!/usr/bin/env python3
"""
scp_extract.py — Extract files from a Greaseweazle SCP flux image of an AT&T 3B2 floppy.

Supports two formats found on 3B2 floppies:
  1. S51K filesystem  (AT&T System V filesystem, 1 KB blocks, big-endian)
  2. cpio archive     (old-ASCII / POSIX.1 "odc" format, magic 070707)

The format is auto-detected from the disk image.  The S51K parser is tried first
(looks for 0xfd187e20 magic at LBA 1 offset 504); if that fails it falls back to
scanning for a cpio magic byte sequence anywhere in the image.

Disk geometry is detected automatically from the MFM IDAM records, so the same
tool works for any IBM-MFM floppy captured with Greaseweazle — not just 720 KB.

Usage:
    python3 scp_extract.py <image.scp> [-o <output_dir>] [-v] [--raw <out.img>]

Options:
    -o / --output   Directory to extract files into (default: ./extracted)
    -v / --verbose  Print every file as it is extracted
    --raw           Also write the decoded flat disk image to this path
    --list          List files only, do not extract
    --no-cpio       Skip cpio parsing; just dump the raw image (use with --raw)
    --format {auto,s51k,cpio}
                    Force a specific format (default: auto-detect)
"""

import argparse
import os
import stat
import struct
import sys
import time


# ===========================================================================
# SCP flux image decoder
# ===========================================================================

SCP_MAGIC   = b"SCP"
TRK_MAGIC   = b"TRK"
# MFM A1 sync word with missing clock bit
MFM_SYNC    = [0, 1, 0, 0, 0, 1, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1]


def crc_ccitt(data: bytes, init: int = 0xFFFF) -> int:
    """IBM MFM CRC-CCITT, polynomial 0x1021."""
    crc = init
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = (crc << 1) ^ 0x1021 if crc & 0x8000 else crc << 1
            crc &= 0xFFFF
    return crc


def _flux_to_bits(fluxes: list, bit_cell: float = 66.7) -> list:
    """
    Convert 25 ns flux transition intervals to an MFM bitstream.
    bit_cell = 66.7 ticks ≈ 1667 ns = one bit at 300 RPM on a 5.25" DD disk.
    """
    bits = []
    for f in fluxes:
        n = max(2, min(5, round(f / bit_cell)))
        bits.extend([0] * (n - 1))
        bits.append(1)
    return bits


def _mfm_bytes(bits: list, start: int, count: int) -> bytes:
    """Decode `count` MFM bytes from `bits` starting at bit `start`."""
    out = bytearray(count)
    for i in range(count):
        byte = 0
        base = start + i * 16
        for b in range(8):
            p = base + 1 + b * 2
            if p < len(bits):
                byte = (byte << 1) | bits[p]
        out[i] = byte
    return bytes(out)


def _decode_track(raw: bytes, track_offset: int) -> dict:
    """
    Decode one SCP track record.
    Returns dict mapping (cylinder, head, sector) → 512-byte data bytes.
    All revolutions are tried; first clean CRC wins per sector address.
    """
    trk = raw[track_offset:]
    if trk[:3] != TRK_MAGIC:
        return {}

    sectors: dict = {}

    for rev in range(3):
        base   = 4 + rev * 12
        length = struct.unpack_from("<I", trk, base + 4)[0]
        doff   = struct.unpack_from("<I", trk, base + 8)[0]
        if not length:
            continue

        ds     = track_offset + doff
        fluxes = [struct.unpack_from(">H", raw, ds + i * 2)[0] for i in range(length)]
        bits   = _flux_to_bits(fluxes)
        nb     = len(bits)

        syncs  = [i for i in range(nb - 16) if bits[i:i + 16] == MFM_SYNC]

        si = 0
        while si < len(syncs) - 2:
            if syncs[si+1] == syncs[si]+16 and syncs[si+2] == syncs[si]+32:
                mp   = syncs[si] + 48
                mark = _mfm_bytes(bits, mp, 1)[0]

                if mark == 0xFE:                    # ID Address Mark
                    idam = _mfm_bytes(bits, mp, 7)
                    C, H, R, N = idam[1], idam[2], idam[3], idam[4]
                    if (N == 2 and
                            crc_ccitt(bytes([0xA1, 0xA1, 0xA1]) + idam[:5])
                            == (idam[5] << 8 | idam[6])):
                        for sj in range(si + 3, min(si + 50, len(syncs) - 2)):
                            if syncs[sj+1] == syncs[sj]+16 and syncs[sj+2] == syncs[sj]+32:
                                dp  = syncs[sj] + 48
                                dam = _mfm_bytes(bits, dp, 1)[0]
                                if dam in (0xFB, 0xF8):
                                    sd  = _mfm_bytes(bits, dp + 16, 512)
                                    cr  = _mfm_bytes(bits, dp + 16 + 512 * 16, 2)
                                    if (crc_ccitt(bytes([0xA1, 0xA1, 0xA1, dam]) + sd)
                                            == (cr[0] << 8 | cr[1])):
                                        key = (C, H, R)
                                        if key not in sectors:
                                            sectors[key] = sd
                                break
                si += 3
            else:
                si += 1

    return sectors


def decode_scp(path: str, verbose: bool = False) -> tuple:
    """
    Decode all tracks from an SCP file.

    Returns (flat_image_bytes, stats_dict).
    The flat image is ordered by LBA = C*(H_max+1)*SPT + H*SPT + (R-R_min).
    """
    with open(path, "rb") as f:
        raw = f.read()

    if raw[:3] != SCP_MAGIC:
        raise ValueError(f"Not an SCP file: bad magic {raw[:3]!r}")

    num_scp_tracks = raw[7] - raw[6] + 1          # end_track - start_track + 1
    offsets        = [struct.unpack_from("<I", raw, 0x10 + i * 4)[0]
                      for i in range(num_scp_tracks)]

    print(f"Decoding {num_scp_tracks} SCP tracks ...", file=sys.stderr)

    all_sectors: dict = {}
    for t, off in enumerate(offsets):
        if off:
            all_sectors.update(_decode_track(raw, off))

    print(f"Decoded {len(all_sectors)} total sectors.", file=sys.stderr)

    if not all_sectors:
        raise RuntimeError("No sectors decoded — check the SCP file.")

    max_C  = max(k[0] for k in all_sectors)
    max_H  = max(k[1] for k in all_sectors)
    max_R  = max(k[2] for k in all_sectors)
    min_R  = min(k[2] for k in all_sectors)
    cyls   = max_C + 1
    heads  = max_H + 1
    spt    = max_R - min_R + 1

    total  = cyls * heads * spt
    img    = bytearray(total * 512)
    miss   = 0

    for C in range(cyls):
        for H in range(heads):
            for R in range(min_R, min_R + spt):
                lba  = C * heads * spt + H * spt + (R - min_R)
                data = all_sectors.get((C, H, R))
                if data:
                    img[lba * 512: lba * 512 + 512] = data
                else:
                    miss += 1

    print(f"Geometry: {cyls} cyls × {heads} heads × {spt} sectors × 512 B"
          f" = {len(img):,} bytes  ({miss} missing sectors)", file=sys.stderr)

    stats = {"cylinders": cyls, "heads": heads, "spt": spt,
             "sectors_decoded": len(all_sectors), "sectors_missing": miss}
    return bytes(img), stats


# ===========================================================================
# S51K filesystem parser
# ===========================================================================
#
# AT&T 3B2 "S51K" is the System V Release 2 filesystem (s5fs) with:
#   • Big-endian byte order (WE32100 is big-endian)
#   • 1 KB logical blocks  (s_type == 2; two 512-byte physical sectors per block)
#   • V7-style 3-byte inode block addresses (13 entries packed into i_addr[40])
#   • 16-byte directory entries: u16 inode + char[14] name
#   • Inode table starts at logical block 2
#
# Superblock (512 bytes at byte offset 512, i.e. LBA 1):
#   +0x000  u16  s_isize      inode table size in 1 KB blocks
#   +0x002  u32  s_fsize      filesystem size (may be 0 on floppies)
#   +0x006  u16  s_nfree      total free block count (used as s_tfree)
#   +0x008  u32  s_free[50]   free block cache  (entry [0] is chain/count header)
#   +0x0D2  u16  s_ninode     entries in inode free cache
#   +0x0D4  u16  s_inode[100] free inode cache
#   ...
#   +0x1F8  u32  (s_fill)
#   +0x1FC  u32  s_magic      0xfd187e20
#   +0x1F8+4 u32 s_type       2 = 1KB blocks
#
# Inode (64 bytes, big-endian):
#   +0   u16  i_mode
#   +2   i16  i_nlink
#   +4   u16  i_uid
#   +6   u16  i_gid
#   +8   u32  i_size
#   +12  u8[40] i_addr     13 × 3-byte block numbers (V7 style), packed
#   +52  u32  i_atime
#   +56  u32  i_mtime
#   +60  u32  i_ctime

S51K_MAGIC    = 0xfd187e20
S5_BLOCK_SIZE = 1024        # bytes per logical block
S5_INODE_SIZE = 64
S5_DIRENT_SIZE = 16
S5_ITABLE_BLOCK = 2         # inode table starts at logical block 2

IFMT  = 0o170000
IFDIR = 0o040000
IFREG = 0o100000
IFLNK = 0o120000


def _s51k_detect(img: bytes) -> bool:
    """Return True if the image has a valid S51K superblock."""
    if len(img) < 1024:
        return False
    magic = struct.unpack_from(">I", img, 512 + 504)[0]
    return magic == S51K_MAGIC


def _s51k_block(img: bytes, block_num: int) -> bytes:
    """Read one 1 KB logical block from the flat image."""
    off = block_num * S5_BLOCK_SIZE
    return img[off: off + S5_BLOCK_SIZE]


def _s51k_read_inode(img: bytes, inum: int, s_isize: int) -> bytes | None:
    """
    Read raw 64-byte inode for inode number `inum` (1-based).
    Inode table starts at logical block S5_ITABLE_BLOCK.
    With 1 KB blocks: 16 inodes per block.
    """
    if inum < 1:
        return None
    idx    = inum - 1
    blk    = S5_ITABLE_BLOCK + idx // 16
    offset = (idx % 16) * S5_INODE_SIZE
    if blk >= S5_ITABLE_BLOCK + s_isize:
        return None
    data   = _s51k_block(img, blk)
    return data[offset: offset + S5_INODE_SIZE]


def _s51k_block_addrs(inode_raw: bytes) -> list:
    """
    Extract 13 logical block numbers from the 40-byte i_addr field.
    Each address is 3 bytes big-endian (V7 style): indices 0-9 = direct,
    10 = single-indirect, 11 = double-indirect, 12 = triple-indirect.
    """
    field = inode_raw[12:52]
    return [(field[i*3] << 16 | field[i*3+1] << 8 | field[i*3+2])
            for i in range(13)]


def _s51k_indirect_blocks(img: bytes, block_num: int, depth: int) -> list:
    """Expand an indirect block recursively; depth=1 for single, 2 for double, etc."""
    if block_num == 0:
        return []
    blk_data = _s51k_block(img, block_num)
    result   = []
    # Indirect blocks store 3-byte addresses packed (same encoding as inodes)
    n = S5_BLOCK_SIZE // 3
    for i in range(n):
        bn = (blk_data[i*3] << 16 | blk_data[i*3+1] << 8 | blk_data[i*3+2])
        if bn == 0:
            break
        if depth == 1:
            result.append(bn)
        else:
            result.extend(_s51k_indirect_blocks(img, bn, depth - 1))
    return result


def _s51k_file_blocks(img: bytes, inode_raw: bytes, i_size: int) -> list:
    """Return the ordered list of logical block numbers that make up a file."""
    addrs  = _s51k_block_addrs(inode_raw)
    blocks = [b for b in addrs[:10] if b]          # 10 direct blocks

    if i_size > 10 * S5_BLOCK_SIZE and addrs[10]:  # single-indirect
        blocks.extend(_s51k_indirect_blocks(img, addrs[10], 1))

    if i_size > (10 + S5_BLOCK_SIZE // 3) * S5_BLOCK_SIZE and addrs[11]:
        blocks.extend(_s51k_indirect_blocks(img, addrs[11], 2))

    if addrs[12]:
        blocks.extend(_s51k_indirect_blocks(img, addrs[12], 3))

    return blocks


def _s51k_read_file_data(img: bytes, inode_raw: bytes) -> bytes:
    """Read the complete data of a regular file."""
    i_size  = struct.unpack_from(">I", inode_raw, 8)[0]
    blocks  = _s51k_file_blocks(img, inode_raw, i_size)
    data    = b"".join(_s51k_block(img, b) for b in blocks)
    return data[:i_size]


def _s51k_read_dir(img: bytes, inode_raw: bytes) -> list:
    """
    Parse a directory inode; return list of (inum, name) tuples
    (excluding '.' and '..').
    """
    data    = _s51k_read_file_data(img, inode_raw)
    entries = []
    for i in range(0, len(data), S5_DIRENT_SIZE):
        if i + S5_DIRENT_SIZE > len(data):
            break
        inum = struct.unpack_from(">H", data, i)[0]
        name = data[i+2: i+16].rstrip(b"\x00").decode("latin-1", errors="replace")
        if inum and name not in (".", ".."):
            entries.append((inum, name))
    return entries


def extract_s51k(img: bytes, output_dir: str | None,
                 list_only: bool = False, verbose: bool = False) -> list:
    """
    Walk the S51K filesystem starting from the root inode (inode 2).
    Extract files to output_dir (or just list them if list_only=True).
    Returns list of metadata dicts.
    """
    sb     = img[512: 1024]
    s_isize = struct.unpack_from(">H", sb, 0)[0]
    s_type  = struct.unpack_from(">I", sb, 508)[0]
    s_fname = sb[0x1B6: 0x1BC].rstrip(b"\x00").decode("latin-1", errors="replace")
    s_fpack = sb[0x1BC: 0x1C2].rstrip(b"\x00").decode("latin-1", errors="replace")

    print(f"S51K filesystem: block_size={S5_BLOCK_SIZE} B, "
          f"inode_table={s_isize} blocks, "
          f"label='{s_fname}', pack='{s_fpack}'", file=sys.stderr)

    extracted = []
    seen      = set()

    def walk(inum: int, path: str):
        if inum in seen:
            return
        seen.add(inum)

        raw = _s51k_read_inode(img, inum, s_isize)
        if raw is None:
            return

        i_mode  = struct.unpack_from(">H", raw, 0)[0]
        i_size  = struct.unpack_from(">I", raw, 8)[0]
        i_uid   = struct.unpack_from(">H", raw, 4)[0]
        i_gid   = struct.unpack_from(">H", raw, 6)[0]
        i_mtime = struct.unpack_from(">I", raw, 56)[0]
        ftype   = i_mode & IFMT
        is_dir  = ftype == IFDIR
        is_file = ftype == IFREG
        is_link = ftype == IFLNK

        type_str = "DIR " if is_dir else ("LINK" if is_link else "FILE")
        mtime_s  = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(i_mtime))

        if verbose or list_only:
            print(f"  {type_str}  {oct(i_mode):<10}  uid={i_uid:5d}  gid={i_gid:5d}"
                  f"  size={i_size:8d}  {mtime_s}  {path}")

        meta = {"inum": inum, "mode": i_mode, "uid": i_uid, "gid": i_gid,
                "size": i_size, "mtime": i_mtime, "path": path, "type": type_str}
        extracted.append(meta)

        if not list_only and output_dir:
            safe = path.lstrip("/")
            dest = os.path.join(output_dir, safe)

            if is_dir:
                os.makedirs(dest, exist_ok=True)
            elif is_file:
                os.makedirs(os.path.dirname(dest) or ".", exist_ok=True)
                file_data = _s51k_read_file_data(img, raw)
                with open(dest, "wb") as f:
                    f.write(file_data)
                try:
                    os.utime(dest, (i_mtime, i_mtime))
                except OSError:
                    pass

        if is_dir:
            entries = _s51k_read_dir(img, raw)
            for child_inum, name in entries:
                walk(child_inum, path.rstrip("/") + "/" + name)

    walk(2, "/")    # root inode is always #2 in Unix filesystems

    return extracted


# ===========================================================================
# cpio old-ASCII (070707) archive parser
# ===========================================================================

CPIO_MAGIC      = b"070707"
CPIO_TRAILER    = "TRAILER!!!"
CPIO_HDR_LEN    = 76


def _parse_cpio_header(data: bytes, offset: int) -> dict | None:
    if offset + CPIO_HDR_LEN > len(data):
        return None
    hdr = data[offset: offset + CPIO_HDR_LEN]
    if hdr[:6] != CPIO_MAGIC:
        return None
    try:
        dev      = int(hdr[6:12],  8)
        ino      = int(hdr[12:18], 8)
        mode     = int(hdr[18:24], 8)
        uid      = int(hdr[24:30], 8)
        gid      = int(hdr[30:36], 8)
        nlink    = int(hdr[36:42], 8)
        rdev     = int(hdr[42:48], 8)
        mtime    = int(hdr[48:59], 8)
        namesize = int(hdr[59:65], 8)
        filesize = int(hdr[65:76], 8)
    except ValueError:
        return None

    name_end  = offset + CPIO_HDR_LEN + namesize
    if name_end > len(data):
        return None
    name = data[offset + CPIO_HDR_LEN: name_end].rstrip(b"\x00").decode("latin-1", errors="replace")

    return {"dev": dev, "ino": ino, "mode": mode, "uid": uid, "gid": gid,
            "nlink": nlink, "rdev": rdev, "mtime": mtime,
            "namesize": namesize, "filesize": filesize, "name": name,
            "data_offset": name_end, "next_offset": name_end + filesize}


def extract_cpio(img: bytes, output_dir: str | None,
                 list_only: bool = False, verbose: bool = False) -> list:
    """Find and extract a cpio archive from the disk image."""
    start = img.find(CPIO_MAGIC)
    if start < 0:
        print("No cpio archive found in disk image.", file=sys.stderr)
        return []

    print(f"cpio archive at image offset 0x{start:08x} "
          f"(LBA {start // 512}, +{start % 512} bytes)", file=sys.stderr)

    extracted = []
    offset    = start

    while True:
        hdr = _parse_cpio_header(img, offset)
        if hdr is None:
            print(f"Warning: bad cpio header at 0x{offset:08x}", file=sys.stderr)
            break
        if hdr["name"] == CPIO_TRAILER:
            print("cpio TRAILER!! — archive complete.", file=sys.stderr)
            break

        ftype   = hdr["mode"] & 0o170000
        is_dir  = ftype == 0o040000
        is_file = ftype == 0o100000
        is_link = ftype == 0o120000
        size    = hdr["filesize"]
        mtime_s = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(hdr["mtime"]))
        label   = "DIR " if is_dir else ("LINK" if is_link else "FILE")

        if verbose or list_only:
            print(f"  {label}  {oct(hdr['mode']):<10}  uid={hdr['uid']:5d}  gid={hdr['gid']:5d}"
                  f"  size={size:8d}  {mtime_s}  {hdr['name']}")

        extracted.append(hdr.copy())

        if not list_only and output_dir:
            safe = hdr["name"].lstrip("/").replace("../", "")
            dest = os.path.join(output_dir, safe)

            if is_dir:
                os.makedirs(dest, exist_ok=True)
            elif is_file:
                os.makedirs(os.path.dirname(dest) or ".", exist_ok=True)
                with open(dest, "wb") as f:
                    f.write(img[hdr["data_offset"]: hdr["data_offset"] + size])
                try:
                    os.utime(dest, (hdr["mtime"], hdr["mtime"]))
                except OSError:
                    pass
            elif is_link and size > 0:
                target = img[hdr["data_offset"]: hdr["data_offset"] + size].rstrip(b"\x00").decode("latin-1")
                os.makedirs(os.path.dirname(dest) or ".", exist_ok=True)
                if os.path.lexists(dest):
                    os.remove(dest)
                try:
                    os.symlink(target, dest)
                except OSError:
                    pass

        offset = hdr["next_offset"]
        if offset >= len(img):
            print("Warning: ran past end of image inside cpio archive.", file=sys.stderr)
            break

    return extracted


# ===========================================================================
# CLI
# ===========================================================================

def main() -> int:
    ap = argparse.ArgumentParser(
        description="Extract files from a Greaseweazle SCP flux image of an AT&T 3B2 floppy."
    )
    ap.add_argument("scp_file",
                    help="Input .scp flux image")
    ap.add_argument("-o", "--output", default="extracted",
                    help="Output directory (default: ./extracted)")
    ap.add_argument("-v", "--verbose", action="store_true",
                    help="Verbose output")
    ap.add_argument("--raw", metavar="FILE",
                    help="Write decoded flat disk image to FILE")
    ap.add_argument("--list", action="store_true",
                    help="List archive contents without extracting")
    ap.add_argument("--no-cpio", action="store_true",
                    help="Skip cpio fallback (use with --raw to dump only)")
    ap.add_argument("--format", choices=["auto", "s51k", "cpio"], default="auto",
                    help="Force filesystem format (default: auto-detect)")
    args = ap.parse_args()

    if not os.path.isfile(args.scp_file):
        print(f"Error: {args.scp_file!r} not found", file=sys.stderr)
        return 1

    print(f"Reading: {args.scp_file}", file=sys.stderr)
    img, stats = decode_scp(args.scp_file, verbose=args.verbose)

    if args.raw:
        with open(args.raw, "wb") as f:
            f.write(img)
        print(f"Flat image written to: {args.raw}", file=sys.stderr)

    if args.no_cpio and args.format == "auto":
        return 0

    # --- Format detection ---
    fmt = args.format
    if fmt == "auto":
        fmt = "s51k" if _s51k_detect(img) else "cpio"
    print(f"Format: {fmt}", file=sys.stderr)

    # --- Extract ---
    out = None if args.list else args.output
    if fmt == "s51k":
        files = extract_s51k(img, out, list_only=args.list, verbose=args.verbose)
        file_count = sum(1 for f in files if (f["mode"] & IFMT) == IFREG)
        dir_count  = sum(1 for f in files if (f["mode"] & IFMT) == IFDIR)
        total_b    = sum(f["size"] for f in files if (f["mode"] & IFMT) == IFREG)
    else:
        files = extract_cpio(img, out, list_only=args.list, verbose=args.verbose)
        file_count = sum(1 for f in files if (f["mode"] & 0o170000) == 0o100000)
        dir_count  = sum(1 for f in files if (f["mode"] & 0o170000) == 0o040000)
        total_b    = sum(f["filesize"] for f in files if (f["mode"] & 0o170000) == 0o100000)

    if not files:
        print("No files found.", file=sys.stderr)
        return 1

    if args.list:
        print(f"\n{file_count} files, {dir_count} directories.")
    else:
        print(f"\nExtracted {file_count} files ({total_b:,} bytes)"
              f" and {dir_count} directories to: {args.output}")

    return 0


if __name__ == "__main__":
    sys.exit(main())
