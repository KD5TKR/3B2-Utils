#!/usr/bin/env python3
"""
mkfs_s51k.py — Create and populate AT&T 3B2 S51K floppy disk images.

Creates a 737,280-byte (1440-sector) flat disk image with:
  • A valid S51K filesystem (AT&T SVR3.2, big-endian, 1 KB blocks)
  • PDINFO at LBA 0 and VTOC at LBA 17 for simh /dev/dsk/c0d0s5 mounting
  • A correct chained free block list
  • An empty root directory owned by root

Optionally injects host files/directories into the image.

Usage:
    # Create a blank image:
    python3 mkfs_s51k.py blank.img

    # Create and inject files from a host directory tree:
    python3 mkfs_s51k.py --inject /path/to/files populated.img

    # Inject with custom label, uid/gid, and timestamp:
    python3 mkfs_s51k.py --inject ./myfiles --label MYFS --uid 100 --gid 1 out.img

Options:
    --inject DIR    Host directory tree to inject (default: none, blank image)
    --label NAME    Filesystem volume label, max 6 chars (default: 3B2FS)
    --pack  NAME    Pack name, max 6 chars (default: FLOPPY)
    --uid   UID     Default owner uid for injected files (default: 0)
    --gid   GID     Default owner gid for injected files (default: 3)
    --time  EPOCH   Filesystem timestamp, seconds since epoch (default: now)
    -v              Verbose output
"""

import argparse
import os
import struct
import sys
import time


# ---------------------------------------------------------------------------
# Disk / FS constants
# ---------------------------------------------------------------------------

SECTOR_SIZE   = 512
CYLS          = 80
HEADS         = 2
SPT           = 9
TOTAL_SECTORS = CYLS * HEADS * SPT          # 1440
DISK_SIZE     = TOTAL_SECTORS * SECTOR_SIZE  # 737,280 bytes

BLOCK_SIZE    = 1024                         # S51K uses 1 KB logical blocks
TOTAL_BLOCKS  = TOTAL_SECTORS // 2           # 720
SECTORS_PER_BLOCK = BLOCK_SIZE // SECTOR_SIZE  # 2

# Filesystem layout (in 1 KB blocks)
BOOT_BLOCK    = 0     # unused on floppy, holds PDINFO (via LBA 0 overlay)
SUPER_BLOCK   = 1     # superblock
INODE_START   = 2     # first inode table block
INODE_BLOCKS  = 14    # s_isize: 14 blocks × 16 inodes/block = 224 inodes
DATA_START    = INODE_START + INODE_BLOCKS   # block 16, first data block
ROOT_BLOCK    = DATA_START                   # block 16 holds the root directory

# Inode numbering
INO_BADBLK    = 1    # inode 1: bad-block file (required by S5)
INO_ROOT      = 2    # inode 2: root directory

INODE_SIZE    = 64   # bytes per inode
INODES_PER_BLOCK = BLOCK_SIZE // INODE_SIZE  # 16
MAX_INODES    = INODE_BLOCKS * INODES_PER_BLOCK  # 224

# Directory entry layout
DIRENT_SIZE   = 16   # 2-byte inode + 14-byte name

NICFREE       = 50   # free block cache slots in superblock

# Mode bits
IFMT          = 0o170000
IFDIR         = 0o040000
IFREG         = 0o100000

# Magic numbers
S51K_MAGIC    = 0xFD187E20
S51K_TYPE     = 2          # 1 KB blocks
PDINFO_MAGIC  = 0xCA5E600D
VTOC_MAGIC    = 0x600DDEEE

# VTOC LBA: last sector of cylinder 0
VTOC_LBA      = (HEADS * SPT) - 1   # 17


# ---------------------------------------------------------------------------
# Low-level image helpers
# ---------------------------------------------------------------------------

def block_offset(blknum: int) -> int:
    return blknum * BLOCK_SIZE

def write_block(img: bytearray, blknum: int, data: bytes) -> None:
    off = block_offset(blknum)
    img[off:off + BLOCK_SIZE] = data[:BLOCK_SIZE].ljust(BLOCK_SIZE, b'\x00')

def read_block(img: bytearray, blknum: int) -> bytearray:
    off = block_offset(blknum)
    return bytearray(img[off:off + BLOCK_SIZE])

def pu32(buf: bytearray, off: int, val: int) -> None:
    struct.pack_into('>I', buf, off, val & 0xFFFFFFFF)

def pu16(buf: bytearray, off: int, val: int) -> None:
    struct.pack_into('>H', buf, off, val & 0xFFFF)

def pu8(buf: bytearray, off: int, val: int) -> None:
    buf[off] = val & 0xFF

def pack_addr(blknum: int) -> bytes:
    """Pack a block number as a 3-byte big-endian value (V7/S51K style)."""
    return bytes([(blknum >> 16) & 0xFF,
                  (blknum >>  8) & 0xFF,
                   blknum        & 0xFF])


# ---------------------------------------------------------------------------
# Free block list builder
# ---------------------------------------------------------------------------

def build_free_list(img: bytearray, free_blocks: list[int]) -> tuple[int, int, list[int]]:
    """
    Write the chained free block list into the image.

    The free list is a stack of groups of NICFREE blocks.  The LAST group
    (highest-numbered blocks, popped first by the kernel) is kept in the
    superblock cache.  Each earlier group is stored in the FIRST block of
    that group, which is itself listed in the previous group.

    Specifically: for group[i] (i < last), the first block of that group
    (free_blocks[i*NICFREE]) is used as a chain block.  Its 1 KB payload is:

        u32  (cache_n << 16) | 0          — count of blocks in this node & no sub-chain
        u32  blk[0], blk[1], ... blk[cache_n-1]  — the actual free block numbers

    The chain pointer in the PREVIOUS group's header points to this block.

    Returns: (cache_n, chain_block, sb_cache_list)
      where sb_cache_list is the list for the superblock's s_free[1..cache_n].
    """
    if not free_blocks:
        return 0, 0, []

    # Chunk into groups of NICFREE.  We process groups[0] last (it ends up in SB cache).
    groups = []
    tmp = list(free_blocks)
    while tmp:
        groups.append(tmp[:NICFREE])
        tmp = tmp[NICFREE:]

    # Write chain blocks from group[0] to group[-2].
    # Each group[i] has its first block serve as the chain block that holds
    # the free-block list for group[i+1]..group[-1]... actually let's follow
    # the classic Unix convention exactly:
    #
    # The kernel free list is a linked list of "free list blocks".
    # The superblock cache IS the top of the stack.
    # s_free[0] = (count << 16) | chain_block
    # s_free[1..count] = free block numbers in this cache group
    #
    # When the kernel exhausts this cache, it reads 'chain_block' from disk,
    # which has the same format: u32 header + u32 block_numbers[count].
    #
    # The chain block is itself one of the free blocks (it's allocated from
    # the free pool to store the list, then freed when the group is consumed).
    #
    # Standard mkfs builds the list so that:
    #   - groups[-1] (last group, highest blocks) → superblock cache, chain=0
    #   - groups[-2] → chain block is groups[-2][0], listed in groups[-1]
    #   - groups[-3] → chain block is groups[-3][0], listed in groups[-2]
    #   - etc.
    #
    # This way popping happens from high to low block numbers (good for
    # sequential allocation during early filesystem population).

    # Reverse groups: last group in SB, earlier groups chained.
    chain_block = 0  # 0 = no more chain (end of list)

    for group in groups[:-1]:  # all except the last (which goes in SB)
        # group[0] is the chain block for this group's data.
        cb = group[0]
        data_blocks = group[1:]  # remaining blocks in this group

        # Write the chain block payload.
        payload = bytearray(BLOCK_SIZE)
        header = (len(data_blocks) << 16) | (chain_block & 0xFFFF)
        pu32(payload, 0, header)
        for i, bn in enumerate(data_blocks):
            pu32(payload, 4 + i * 4, bn)
        write_block(img, cb, bytes(payload))

        chain_block = cb  # next iteration's chain pointer points here

    # The last group goes into the superblock cache.
    sb_group = groups[-1]
    cache_n = len(sb_group)

    return cache_n, chain_block, sb_group


# ---------------------------------------------------------------------------
# Superblock writer
# ---------------------------------------------------------------------------

def write_superblock(img: bytearray, s_isize: int, s_fsize: int,
                     total_free: int, cache_n: int, chain_block: int,
                     sb_cache: list[int], free_inodes: list[int],
                     ts: int, label: str, pack: str,
                     interleave: int = 1) -> None:
    """
    Write the S51K superblock at block 1 (byte offset 512).

    Field layout (all big-endian):
      +0    u16  s_isize
      +2    u32  s_fsize
      +6    u16  s_nfree        (total free blocks, used as s_tfree by kernel)
      +8    u32  s_free[0]      = (cache_n << 16) | chain_block
      +12   u32  s_free[1..50]  (50 slots; first cache_n valid)
      +212  u16  s_ninode
      +214  u16  s_inode[0..99] (100 slots)
      +414  u8   s_flock
      +415  u8   s_ilock
      +416  u8   s_fmod
      +417  u8   s_ronly
      +418  u8[2] padding
      +420  u32  s_time
      +424  u16  s_dinfo[0]     = interleave
      +426  u16  s_dinfo[1]     = sectors per cylinder
      +428  u16  s_dinfo[2]     = 0
      +430  u16  s_dinfo[3]     = 0
      +432  u16  padding
      +434  u16  s_tfree        (also total free; kernel uses this for df output)
      +436  u16  s_tinode
      +438  char s_fname[6]
      +444  char s_fpack[6]
      +450  ..   s_fill (zeros)
      +504  u32  s_magic        = 0xFD187E20
      +508  u32  s_type         = 2 (1 KB blocks)
    """
    sb = bytearray(BLOCK_SIZE)  # 1024 bytes, we use the first 512

    pu16(sb,   0, s_isize)
    pu32(sb,   2, s_fsize)
    pu16(sb,   6, total_free)

    # s_free[0]: packed header
    pu32(sb,   8, (cache_n << 16) | (chain_block & 0xFFFF))
    # s_free[1..50]: cached free block numbers
    for i, bn in enumerate(sb_cache[:NICFREE]):
        pu32(sb, 12 + i * 4, bn)

    # s_ninode + free inode cache
    pu16(sb, 212, len(free_inodes))
    for i, ino in enumerate(free_inodes[:100]):
        pu16(sb, 214 + i * 2, ino)

    # Lock/mod flags (all 0 for a clean newly-written fs)
    pu8(sb, 414, 0)   # s_flock
    pu8(sb, 415, 0)   # s_ilock
    pu8(sb, 416, 0)   # s_fmod
    pu8(sb, 417, 0)   # s_ronly

    # s_time
    pu32(sb, 420, ts)

    # s_dinfo: interleave and sectors/cyl
    pu16(sb, 424, interleave)
    pu16(sb, 426, HEADS * SPT)   # sectors per cylinder = 18

    # s_tfree (duplicate of s_nfree for df)
    pu16(sb, 434, total_free)

    # s_tinode
    pu16(sb, 436, MAX_INODES - 1 - 1)  # all inodes except bad-blk and root = 222

    # Label fields
    fname = label.encode('ascii')[:6].ljust(6, b'\x00')
    fpack = pack.encode('ascii')[:6].ljust(6, b'\x00')
    sb[438:444] = fname
    sb[444:450] = fpack

    # Magic and type
    pu32(sb, 504, S51K_MAGIC)
    pu32(sb, 508, S51K_TYPE)

    # Write at byte offset 512 (LBA 1). The superblock is always at the fixed
    # physical offset of 512 bytes from the start of the device, regardless of
    # block size. It occupies one 512-byte sector. The second sector of block 1
    # (bytes 1024-2047) is unused padding.
    img[SECTOR_SIZE : SECTOR_SIZE + SECTOR_SIZE] = bytes(sb[:SECTOR_SIZE])


# ---------------------------------------------------------------------------
# Inode read / write
# ---------------------------------------------------------------------------

def inode_offset(inum: int) -> int:
    return block_offset(INODE_START) + (inum - 1) * INODE_SIZE


def write_inode(img: bytearray, inum: int, mode: int, nlink: int,
                uid: int, gid: int, size: int,
                block_addrs: list[int], ts: int) -> None:
    """
    Write a 64-byte inode.

    i_addr field: 13 × 3-byte block numbers packed into 40 bytes (V7 style).
      Indices 0-9  = direct blocks
      Index  10    = single-indirect block
      Index  11    = double-indirect block
      Index  12    = triple-indirect block
    """
    raw = bytearray(INODE_SIZE)
    pu16(raw,  0, mode)
    pu16(raw,  2, nlink)
    pu16(raw,  4, uid)
    pu16(raw,  6, gid)
    pu32(raw,  8, size)

    # Pack block addresses (3 bytes each, 13 addresses, 40 bytes total)
    for i, addr in enumerate(block_addrs[:13]):
        raw[12 + i*3 : 12 + i*3 + 3] = pack_addr(addr)

    # Timestamps (atime, mtime, ctime)
    pu32(raw, 52, ts)
    pu32(raw, 56, ts)
    pu32(raw, 60, ts)

    off = inode_offset(inum)
    img[off:off + INODE_SIZE] = raw


def read_inode_raw(img: bytearray, inum: int) -> bytearray:
    off = inode_offset(inum)
    return bytearray(img[off:off + INODE_SIZE])


def get_block_addrs(raw: bytearray) -> list[int]:
    field = raw[12:52]
    return [(field[i*3]<<16)|(field[i*3+1]<<8)|field[i*3+2]
            for i in range(13)]


# ---------------------------------------------------------------------------
# Block allocator
# ---------------------------------------------------------------------------

class BlockAllocator:
    """Simple sequential block allocator.  Tracks used blocks."""

    def __init__(self, first_free: int, total: int):
        self.next = first_free
        self.total = total
        self.used: set[int] = set(range(0, first_free))

    def alloc(self) -> int:
        if self.next >= self.total:
            raise RuntimeError("Disk full: no free blocks remaining")
        blk = self.next
        self.next += 1
        self.used.add(blk)
        return blk

    def free_blocks(self) -> list[int]:
        all_blocks = set(range(self.total))
        return sorted(all_blocks - self.used)


class InodeAllocator:
    """Simple sequential inode allocator."""

    def __init__(self):
        self.next = INO_ROOT + 1  # inodes 1 and 2 are pre-allocated

    def alloc(self) -> int:
        ino = self.next
        if ino > MAX_INODES:
            raise RuntimeError("Inode table full")
        self.next += 1
        return ino

    def free_inodes(self) -> list[int]:
        return list(range(self.next, MAX_INODES + 1))


# ---------------------------------------------------------------------------
# Directory operations
# ---------------------------------------------------------------------------

def make_dirent(inum: int, name: str) -> bytes:
    """Pack a single 16-byte directory entry."""
    name_b = name.encode('ascii', errors='replace')[:14].ljust(14, b'\x00')
    return struct.pack('>H', inum) + name_b


def write_dir_block(img: bytearray, blknum: int, entries: list[tuple[int, str]]) -> None:
    """Write a directory block containing the given (inum, name) entries."""
    data = bytearray(BLOCK_SIZE)
    for i, (inum, name) in enumerate(entries):
        off = i * DIRENT_SIZE
        if off + DIRENT_SIZE > BLOCK_SIZE:
            break
        data[off:off+DIRENT_SIZE] = make_dirent(inum, name)
    write_block(img, blknum, bytes(data))


def read_dir_entries(img: bytearray, blknum: int, size: int) -> list[tuple[int, str]]:
    """Read directory entries from a block."""
    data = read_block(img, blknum)
    entries = []
    for i in range(min(size, BLOCK_SIZE) // DIRENT_SIZE):
        off = i * DIRENT_SIZE
        inum = struct.unpack_from('>H', data, off)[0]
        name = data[off+2:off+16].rstrip(b'\x00').decode('ascii', errors='replace')
        if inum:
            entries.append((inum, name))
    return entries


def add_dirent(img: bytearray, dir_inum: int, new_inum: int, name: str) -> None:
    """
    Add a directory entry to an existing directory inode.
    Extends the directory if needed (single-block directories only for simplicity;
    for large directories we'd need multi-block support, but 63 entries/block
    is ample for floppy use).
    """
    dir_raw = read_inode_raw(img, dir_inum)
    dir_size = struct.unpack_from('>I', dir_raw, 8)[0]
    addrs = get_block_addrs(dir_raw)
    n_entries = dir_size // DIRENT_SIZE

    # Find which block and slot to write to
    blk_idx = n_entries // (BLOCK_SIZE // DIRENT_SIZE)
    slot_idx = n_entries  % (BLOCK_SIZE // DIRENT_SIZE)

    if blk_idx >= 10:
        raise RuntimeError(f"Directory inode {dir_inum} too large (no indirect support)")

    blk = addrs[blk_idx]
    if blk == 0:
        raise RuntimeError(f"Directory inode {dir_inum}: missing block at index {blk_idx}")

    blk_data = read_block(img, blk)
    off = slot_idx * DIRENT_SIZE
    blk_data[off:off+DIRENT_SIZE] = make_dirent(new_inum, name)
    write_block(img, blk, bytes(blk_data))

    # Update inode size
    new_size = dir_size + DIRENT_SIZE
    struct.pack_into('>I', dir_raw, 8, new_size)
    img[inode_offset(dir_inum):inode_offset(dir_inum)+INODE_SIZE] = dir_raw


# ---------------------------------------------------------------------------
# File injection
# ---------------------------------------------------------------------------

def write_file_data(img: bytearray, alloc: BlockAllocator,
                    data: bytes) -> tuple[list[int], int]:
    """
    Write file data into sequential blocks.
    Returns (block_addrs list of 13, actual_size).
    For files > 10 KB we use a single-indirect block.
    Double/triple indirect not implemented (max file = 10 + 341 = 351 KB,
    more than enough for a 720 KB floppy).
    """
    size = len(data)
    addrs = [0] * 13

    chunks = [data[i:i+BLOCK_SIZE] for i in range(0, size, BLOCK_SIZE)]
    if not chunks and size == 0:
        return addrs, 0

    if len(chunks) <= 10:
        for i, chunk in enumerate(chunks):
            blk = alloc.alloc()
            write_block(img, blk, chunk)
            addrs[i] = blk
    else:
        # Direct blocks 0-9
        for i in range(10):
            blk = alloc.alloc()
            write_block(img, blk, chunks[i])
            addrs[i] = blk
        # Single-indirect block
        indirect_blk = alloc.alloc()
        addrs[10] = indirect_blk
        indirect_data = bytearray(BLOCK_SIZE)
        remaining_chunks = chunks[10:]
        for i, chunk in enumerate(remaining_chunks):
            blk = alloc.alloc()
            write_block(img, blk, chunk)
            # Store 3-byte address in indirect block
            indirect_data[i*3:i*3+3] = pack_addr(blk)
        write_block(img, indirect_blk, bytes(indirect_data))

    return addrs, size


def inject_tree(img: bytearray, alloc: BlockAllocator, ino_alloc: InodeAllocator,
                host_path: str, parent_inum: int, ts: int,
                uid: int, gid: int, verbose: bool = False) -> None:
    """
    Recursively inject a host directory tree into the filesystem.
    """
    try:
        entries = sorted(os.listdir(host_path))
    except PermissionError as e:
        print(f"  Warning: {e}", file=sys.stderr)
        return

    for name in entries:
        if len(name) > 14:
            print(f"  Warning: name '{name}' truncated to 14 chars", file=sys.stderr)
            name14 = name[:14]
        else:
            name14 = name

        full = os.path.join(host_path, name)
        st   = os.lstat(full)

        if os.path.islink(full):
            # Symlinks: store as regular files containing the target path
            target  = os.readlink(full).encode('ascii', errors='replace')
            new_ino = ino_alloc.alloc()
            addrs, sz = write_file_data(img, alloc, target)
            write_inode(img, new_ino, IFLNK | 0o777, 1, uid, gid, sz, addrs, ts)
            add_dirent(img, parent_inum, new_ino, name14)
            if verbose:
                print(f"  LINK  {name14} -> {target.decode()}")

        elif os.path.isdir(full):
            new_ino  = ino_alloc.alloc()
            dir_blk  = alloc.alloc()
            mode     = IFDIR | 0o755

            write_dir_block(img, dir_blk, [
                (new_ino,    '.'),
                (parent_inum,'..'),
            ])
            write_inode(img, new_ino, mode, 2, uid, gid,
                        2 * DIRENT_SIZE, [dir_blk], ts)

            # Update parent nlink
            par_raw = read_inode_raw(img, parent_inum)
            old_nlink = struct.unpack_from('>H', par_raw, 2)[0]
            pu16(par_raw, 2, old_nlink + 1)
            img[inode_offset(parent_inum):inode_offset(parent_inum)+INODE_SIZE] = par_raw

            add_dirent(img, parent_inum, new_ino, name14)

            if verbose:
                print(f"  DIR   {name14}/")

            inject_tree(img, alloc, ino_alloc, full, new_ino, ts,
                        uid, gid, verbose)

        elif os.path.isfile(full):
            with open(full, 'rb') as f:
                file_data = f.read()

            max_file = (10 + BLOCK_SIZE // 3) * BLOCK_SIZE
            if len(file_data) > max_file:
                print(f"  Warning: '{name}' is {len(file_data)} bytes, "
                      f"truncated to {max_file}", file=sys.stderr)
                file_data = file_data[:max_file]

            new_ino = ino_alloc.alloc()
            # Preserve execute bit from host
            perms = 0o644 if not (st.st_mode & 0o111) else 0o755
            addrs, sz = write_file_data(img, alloc, file_data)
            write_inode(img, new_ino, IFREG | perms, 1, uid, gid, sz, addrs, ts)
            add_dirent(img, parent_inum, new_ino, name14)

            if verbose:
                print(f"  FILE  {name14}  ({sz} bytes)")


# ---------------------------------------------------------------------------
# PDINFO and VTOC (identical to make_3b2_disk.py, inlined here)
# ---------------------------------------------------------------------------

def build_pdinfo() -> bytes:
    pd = bytearray(SECTOR_SIZE)
    pu32(pd,  0, 0x00000001)
    pu32(pd,  4, PDINFO_MAGIC)
    pu32(pd,  8, 1)
    pu32(pd, 24, CYLS)
    pu32(pd, 28, HEADS)
    pu32(pd, 32, SPT)
    pu32(pd, 36, SECTOR_SIZE)
    pu32(pd, 40, 0)
    pu32(pd, 80, VTOC_LBA)
    pu32(pd, 84, 1)
    return bytes(pd)


def build_vtoc(label: str) -> bytes:
    vt = bytearray(SECTOR_SIZE)
    pu32(vt, 0, VTOC_MAGIC)
    pu32(vt, 4, 1)
    vt[8:16] = label.encode('ascii')[:8].ljust(8, b'\x00')
    pu16(vt, 16, SECTOR_SIZE)
    pu16(vt, 18, 16)

    def wpart(idx, tag, flag, start, size):
        off = 60 + idx * 12
        pu16(vt, off,     tag)
        pu16(vt, off + 2, flag)
        pu32(vt, off + 4, start)
        pu32(vt, off + 8, size)

    wpart(0, 5, 0x00, 0,          TOTAL_SECTORS)
    wpart(1, 1, 0x01, 0,          VTOC_LBA + 1)
    wpart(5, 4, 0x00, 0,          TOTAL_SECTORS)
    return bytes(vt)


# ---------------------------------------------------------------------------
# Main mkfs routine
# ---------------------------------------------------------------------------

def mkfs(output_path: str, inject_dir: str | None = None,
         label: str = '3B2FS', pack: str = 'FLOPPY',
         uid: int = 0, gid: int = 3,
         ts: int | None = None, verbose: bool = False) -> None:

    if ts is None:
        ts = int(time.time())

    print(f"Creating S51K image: {output_path}", file=sys.stderr)
    print(f"  Label='{label}' Pack='{pack}' Time={time.ctime(ts)}", file=sys.stderr)

    # --- Allocate image buffer ---
    img = bytearray(DISK_SIZE)

    # --- Allocators ---
    alloc     = BlockAllocator(first_free=DATA_START + 1, total=TOTAL_BLOCKS)
    ino_alloc = InodeAllocator()

    # --- Inode 1: bad-block inode (required, mode=IFREG, nlink=0, size=0) ---
    write_inode(img, INO_BADBLK, IFREG | 0o600, 0, 0, 0, 0, [0]*13, ts)

    # --- Root directory: inode 2, block 16 ---
    write_dir_block(img, ROOT_BLOCK, [
        (INO_ROOT, '.'),
        (INO_ROOT, '..'),
    ])
    write_inode(img, INO_ROOT, IFDIR | 0o755, 2, uid, gid,
                2 * DIRENT_SIZE, [ROOT_BLOCK], ts)

    # --- Inject host files if requested ---
    if inject_dir:
        print(f"Injecting from: {inject_dir}", file=sys.stderr)
        inject_tree(img, alloc, ino_alloc, inject_dir, INO_ROOT, ts,
                    uid, gid, verbose)

    # --- Build free block list ---
    free_blks = alloc.free_blocks()
    print(f"Free blocks: {len(free_blks)} of {TOTAL_BLOCKS}", file=sys.stderr)
    cache_n, chain_block, sb_cache = build_free_list(img, free_blks)

    # --- Build free inode list (cache up to 100) ---
    free_inodes = ino_alloc.free_inodes()
    print(f"Free inodes: {len(free_inodes)} of {MAX_INODES - 1}", file=sys.stderr)

    # --- Write superblock ---
    write_superblock(
        img,
        s_isize     = INODE_BLOCKS,
        s_fsize     = TOTAL_BLOCKS,
        total_free  = len(free_blks),
        cache_n     = cache_n,
        chain_block = chain_block,
        sb_cache    = sb_cache,
        free_inodes = free_inodes[:100],
        ts          = ts,
        label       = label,
        pack        = pack,
    )

    # --- Overlay PDINFO at LBA 0 and VTOC at LBA 17 ---
    img[0:SECTOR_SIZE]                     = build_pdinfo()
    img[VTOC_LBA*SECTOR_SIZE:(VTOC_LBA+1)*SECTOR_SIZE] = build_vtoc(label)

    # --- Write output ---
    with open(output_path, 'wb') as f:
        f.write(img)
    print(f"Written: {output_path} ({len(img):,} bytes)", file=sys.stderr)


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------

def main() -> int:
    ap = argparse.ArgumentParser(
        description='Create and optionally populate an AT&T 3B2 S51K floppy disk image.'
    )
    ap.add_argument('output',
                    help='Output flat disk image path')
    ap.add_argument('--inject', metavar='DIR',
                    help='Host directory tree to inject into the image')
    ap.add_argument('--label', default='3B2FS', metavar='NAME',
                    help='Filesystem volume label, max 6 chars (default: 3B2FS)')
    ap.add_argument('--pack', default='FLOPPY', metavar='NAME',
                    help='Pack name, max 6 chars (default: FLOPPY)')
    ap.add_argument('--uid', type=int, default=0,
                    help='Owner UID for injected files (default: 0)')
    ap.add_argument('--gid', type=int, default=3,
                    help='Owner GID for injected files (default: 3)')
    ap.add_argument('--time', type=int, default=None, metavar='EPOCH',
                    help='Filesystem timestamp (seconds since epoch, default: now)')
    ap.add_argument('-v', '--verbose', action='store_true',
                    help='Verbose output')
    args = ap.parse_args()

    if args.inject and not os.path.isdir(args.inject):
        print(f"Error: --inject path is not a directory: {args.inject!r}",
              file=sys.stderr)
        return 1

    mkfs(
        output_path = args.output,
        inject_dir  = args.inject,
        label       = args.label[:6],
        pack        = args.pack[:6],
        uid         = args.uid,
        gid         = args.gid,
        ts          = args.time,
        verbose     = args.verbose,
    )
    return 0


if __name__ == '__main__':
    sys.exit(main())
