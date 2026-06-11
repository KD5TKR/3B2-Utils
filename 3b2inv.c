/*
 * 3b2inv.c - AT&T 3B2 Hardware Inventory
 *
 * Inventories mainboard options, EBUS expansion cards,
 * and installed disk/tape drives.
 *
 * Compile: cc -O -o 3b2inv 3b2inv.c
 * Run as:  root (requires /dev/mem access)
 *
 * Tested on AT&T UNIX SVR3.2, 3B2/300, 3B2/400, 3B2/500, 3B2/600
 *
 * References:
 *   AT&T 3B2 Computer Hardware Reference Manual (307-701)
 *   AT&T WE32100 Microprocessor Information Manual
 *   AT&T UNIX System V/386 Device Driver Interface Reference
 */

#include <stdio.h>
#include <fcntl.h>
#include <errno.h>
#include <sys/types.h>
#include <sys/stat.h>

/*
 * unistd.h did not exist on SVR3.2; lseek/read/close/open
 * were implicitly int.  On modern POSIX systems include it to
 * silence warnings.  The SVR3.2 cc will simply not find it
 * and that is correct behavior.
 */
#if defined(__GLIBC__) || defined(__FreeBSD__) || defined(__APPLE__)
# include <unistd.h>
#endif

/*
 * /dev/mem physical address constants for the 3B2.
 *
 * The 3B2 memory map (WE32100, 32-bit physical):
 *   0x00000000 - 0x00FFFFFF  Main DRAM (up to 16MB)
 *   0x40000000 - 0x4007FFFF  ROM (512KB)
 *   0x7F000000 - 0x7FFFFFFF  On-board I/O (UART, timers, etc.)
 *   0x80000000 - 0xFFFFFFFF  EBUS expansion slot space
 *
 * The System Configuration Record (SCR) lives in the
 * battery-backed NVRAM on the mainboard, mapped at the
 * NVRAM base address.  On the 3B2/300 and /400, NVRAM is
 * a 2KB Mostek MK48T02 (Timekeeper) at 0x7F000800.
 * On the 3B2/500 and /600 it is at 0x7F004000.
 * We try both.
 */

#define NVRAM_BASE_SMALL    0x7F000800UL   /* 3B2/300, /400 */
#define NVRAM_BASE_LARGE    0x7F004000UL   /* 3B2/500, /600 */
#define NVRAM_SIZE          2048

/*
 * EBUS slot physical address layout.
 *
 * There are 16 expansion slots (0-15) on the backplane.
 * Each slot occupies 4MB of address space starting at:
 *   slot_base = 0x80000000 + (slot * 0x00400000)
 *
 * The card ID/type register is at offset 0 within the slot.
 * It is a 16-bit register; the high byte is the board type,
 * the low byte is the board subtype/revision.
 *
 * A slot reads 0xFFFF if empty (floating bus lines pulled high).
 */

#define EBUS_BASE           0x80000000UL
#define EBUS_SLOT_SIZE      0x00400000UL   /* 4MB per slot */
#define EBUS_NUM_SLOTS      16
#define EBUS_ID_OFFSET      0x0000         /* card type register */

/*
 * Known EBUS board type codes (high byte of ID register).
 * Source: AT&T 3B2 Hardware Reference, Appendix B.
 */
#define BID_EMPTY           0xFF

static struct board_type {
    unsigned char  type;
    char          *name;
    char          *description;
} board_types[] = {
    { 0x01, "MEMORY",  "Memory Expansion Board (2MB)" },
    { 0x02, "MEMORY",  "Memory Expansion Board (4MB)" },
    { 0x03, "MEMORY",  "Memory Expansion Board (8MB)" },
    { 0x08, "PORTS",   "8-Port Asynchronous Interface (PORTS)" },
    { 0x09, "PORTS",   "16-Port Asynchronous Interface" },
    { 0x0A, "PORTS",   "4-Port Synchronous Interface (SYNCH)" },
    { 0x0B, "ETHERNET","Ethernet Interface (ETHER)" },
    { 0x0C, "ENET",    "Ethernet/Ports Combo Board" },
    { 0x10, "DISK",    "SCSI/Disk Controller (SCSIDISK)" },
    { 0x11, "TAPE",    "Streaming Tape Controller" },
    { 0x12, "DISK",    "Integrated Disk Controller (IDC)" },
    { 0x14, "DISK",    "SMD Disk Controller" },
    { 0x18, "PROTO",   "Prototyping Board" },
    { 0x20, "IOP",     "I/O Processor Board" },
    { 0x21, "IOP",     "Enhanced I/O Processor Board" },
    { 0x30, "CPU",     "CPU/Memory Expansion (3B2/600 style)" },
    { 0x40, "TOKEN",   "Token Ring Interface" },
    { 0x50, "X25",     "X.25 Network Interface" },
    { 0x00, NULL,      NULL }   /* sentinel */
};

/*
 * SCR (System Configuration Record) layout in NVRAM.
 *
 * The SCR is written by the firmware (Boot ROM) and records
 * the hardware configuration discovered during POST.
 * Offsets are from the NVRAM base.
 *
 * This layout is from the 3B2 Field Service Manual.
 */
#define SCR_OFFSET          0x00   /* SCR starts at NVRAM base */
#define SCR_MAGIC_OFFSET    0x00   /* 2 bytes: must be 0xBABE for valid SCR */
#define SCR_FLAGS_OFFSET    0x02   /* 1 byte: option flags */
#define SCR_MEMSIZE_OFFSET  0x04   /* 2 bytes: memory in 256KB units */
#define SCR_CPUID_OFFSET    0x06   /* 1 byte: CPU board type */
#define SCR_MAUFLG_OFFSET   0x07   /* 1 byte: MAU (FPU) present flag */
#define SCR_FLTFLG_OFFSET   0x08   /* 1 byte: last fault code */
#define SCR_DRVMAP_OFFSET   0x0A   /* 2 bytes: installed drive bitmap */

#define SCR_MAGIC           0xBABE
#define SCR_MAU_PRESENT     0x01
#define SCR_CACHE_ENABLED   0x02
#define SCR_ECC_ENABLED     0x04

/*
 * Known devices to probe in /dev.
 * We check existence (stat) and accessibility (open O_RDONLY+O_NDELAY).
 */

static struct dev_entry {
    char  *path;        /* device node */
    char  *label;       /* human label */
    int    is_tape;     /* 1 = tape, 0 = disk */
} dev_table[] = {
    /* Hard disks - 3B2 internal (IDC controller, /dev/dsk) */
    { "/dev/dsk/0s0",    "HD0 slice 0 (IDC)",     0 },
    { "/dev/dsk/0s1",    "HD0 slice 1 (IDC)",     0 },
    { "/dev/dsk/1s0",    "HD1 slice 0 (IDC)",     0 },
    { "/dev/dsk/1s1",    "HD1 slice 1 (IDC)",     0 },
    /* Raw disk equivalents */
    { "/dev/rdsk/0s0",   "HD0 raw (IDC)",         0 },
    { "/dev/rdsk/1s0",   "HD1 raw (IDC)",         0 },
    /* SCSI disks */
    { "/dev/dsk/c0d0s0", "SCSI disk 0 (c0d0)",   0 },
    { "/dev/dsk/c0d1s0", "SCSI disk 1 (c0d1)",   0 },
    { "/dev/dsk/c0d2s0", "SCSI disk 2 (c0d2)",   0 },
    { "/dev/dsk/c0d3s0", "SCSI disk 3 (c0d3)",   0 },
    { "/dev/rdsk/c0d0s0","SCSI disk 0 raw",       0 },
    /* Floppy disk */
    { "/dev/dsk/f0",     "Floppy drive 0",        0 },
    { "/dev/dsk/f1",     "Floppy drive 1",        0 },
    { "/dev/rdsk/f0",    "Floppy drive 0 raw",    0 },
    /* Streaming tape (QIC, 3B2 internal or cartridge) */
    { "/dev/rmt/0",      "Tape drive 0 (rmt)",    1 },
    { "/dev/rmt/1",      "Tape drive 1 (rmt)",    1 },
    { "/dev/rmt/0n",     "Tape drive 0 (no-rwd)", 1 },
    { "/dev/rmt/0h",     "Tape drive 0 (high)",   1 },
    /* Cartridge tape (ctape - 3B2 internal QIC-24) */
    { "/dev/ctape/0",    "Cartridge tape 0",      1 },
    { "/dev/ctape/1",    "Cartridge tape 1",      1 },
    /* Some systems use /dev/mt */
    { "/dev/mt/0",       "Tape drive 0 (mt)",     1 },
    { "/dev/mt/0n",      "Tape drive 0 no-rwd",   1 },
    { NULL, NULL, 0 }   /* sentinel */
};

/* ------------------------------------------------------------------ */

static int  mem_fd = -1;

/*
 * read_phys - read 'len' bytes from physical address 'paddr'
 * into buffer 'buf' using /dev/mem + lseek.
 * Returns 0 on success, -1 on error.
 */
static int
read_phys(paddr, buf, len)
    unsigned long  paddr;
    char          *buf;
    int            len;
{
    if (mem_fd < 0)
        return -1;
    if (lseek(mem_fd, (long)paddr, 0) < 0)
        return -1;
    if (read(mem_fd, buf, len) != len)
        return -1;
    return 0;
}

/*
 * read_word16 - read a big-endian 16-bit value from physical memory.
 */
static unsigned int
read_word16(paddr)
    unsigned long paddr;
{
    unsigned char buf[2];
    if (read_phys(paddr, buf, 2) < 0)
        return 0xFFFF;
    return ((unsigned int)buf[0] << 8) | (unsigned int)buf[1];
}

/*
 * read_byte - read one byte from physical memory.
 */
static unsigned int
read_byte(paddr)
    unsigned long paddr;
{
    unsigned char buf[1];
    if (read_phys(paddr, buf, 1) < 0)
        return 0xFF;
    return (unsigned int)buf[0];
}

/* ------------------------------------------------------------------ */

static void
print_banner()
{
    printf("\n");
    printf("================================================\n");
    printf("  AT&T 3B2 Hardware Inventory\n");
    printf("  SVR3.2 / WE32100  --  3b2inv v1.0\n");
    printf("================================================\n\n");
}

/* ------------------------------------------------------------------ */
/*  SECTION 1: Mainboard / SCR                                         */
/* ------------------------------------------------------------------ */

static void
probe_mainboard()
{
    unsigned long nvram_base;
    unsigned int  magic, flags, cpuid, mau, memwords;
    unsigned int  memkb;
    char         *cpu_name;

    printf("=== Mainboard Configuration ===\n\n");

    /* Try small-system NVRAM address first, then large. */
    nvram_base = NVRAM_BASE_SMALL;
    magic = read_word16(nvram_base + SCR_MAGIC_OFFSET);

    if (magic != SCR_MAGIC) {
        nvram_base = NVRAM_BASE_LARGE;
        magic = read_word16(nvram_base + SCR_MAGIC_OFFSET);
    }

    if (magic == SCR_MAGIC) {
        printf("  SCR location : 0x%08lX (valid, magic=0x%04X)\n",
               nvram_base, magic);
    } else {
        printf("  SCR          : Not found or invalid (magic=0x%04X)\n",
               magic);
        printf("                 (Reading /dev/mem may require root)\n");
        printf("                 Mainboard details unavailable.\n\n");
        return;
    }

    /* CPU board ID */
    cpuid = read_byte(nvram_base + SCR_CPUID_OFFSET);
    switch (cpuid) {
    case 0x01:  cpu_name = "3B2/300 (WE32100 @ 8MHz)";    break;
    case 0x02:  cpu_name = "3B2/400 (WE32100 @ 10MHz)";   break;
    case 0x03:  cpu_name = "3B2/500 (WE32100 @ 18MHz)";   break;
    case 0x04:  cpu_name = "3B2/600 (WE32200 @ 24MHz)";   break;
    case 0x05:  cpu_name = "3B2/1000 (WE32200 @ 24MHz)";  break;
    default:    cpu_name = "Unknown";                       break;
    }
    printf("  CPU board    : 0x%02X  %s\n", cpuid, cpu_name);

    /* MAU (Math Acceleration Unit = WE32106) */
    mau = read_byte(nvram_base + SCR_MAUFLG_OFFSET);
    printf("  WE32106 MAU  : %s\n",
           (mau & SCR_MAU_PRESENT) ? "Installed" : "Not installed");

    /* Option flags */
    flags = read_byte(nvram_base + SCR_FLAGS_OFFSET);
    printf("  Cache        : %s\n",
           (flags & SCR_CACHE_ENABLED) ? "Enabled" : "Disabled/Not present");
    printf("  ECC memory   : %s\n",
           (flags & SCR_ECC_ENABLED)   ? "Enabled" : "Not enabled");

    /* Memory size: stored as number of 256KB blocks */
    memwords = read_word16(nvram_base + SCR_MEMSIZE_OFFSET);
    memkb = memwords * 256;
    if (memkb >= 1024)
        printf("  Memory       : %u MB (%u KB)\n", memkb / 1024, memkb);
    else
        printf("  Memory       : %u KB\n", memkb);

    /* Last fault code (useful for field service) */
    {
        unsigned int flt;
        flt = read_byte(nvram_base + SCR_FLTFLG_OFFSET);
        if (flt != 0x00 && flt != 0xFF)
            printf("  Last fault   : 0x%02X (see Field Service Manual)\n", flt);
    }

    printf("\n");
}

/* ------------------------------------------------------------------ */
/*  SECTION 2: EBUS expansion cards                                    */
/* ------------------------------------------------------------------ */

static char *
lookup_board(type_code)
    unsigned char type_code;
{
    int i;
    for (i = 0; board_types[i].name != NULL; i++)
        if (board_types[i].type == type_code)
            return board_types[i].description;
    return NULL;
}

static void
probe_ebus()
{
    int           slot;
    unsigned long slot_base;
    unsigned int  card_id;
    unsigned char btype, brev;
    char         *desc;
    int           found = 0;

    printf("=== EBUS Expansion Slots ===\n\n");
    printf("  Slot  Addr        Card ID   Description\n");
    printf("  ----  ----------  --------  ----------------------------\n");

    for (slot = 0; slot < EBUS_NUM_SLOTS; slot++) {
        slot_base = EBUS_BASE + ((unsigned long)slot * EBUS_SLOT_SIZE);
        card_id   = read_word16(slot_base + EBUS_ID_OFFSET);
        btype     = (unsigned char)((card_id >> 8) & 0xFF);
        brev      = (unsigned char)(card_id & 0xFF);

        if (btype == BID_EMPTY) {
            /* 0xFF in high byte: slot reads floating bus = empty */
            continue;
        }

        desc = lookup_board(btype);
        if (desc == NULL) {
            printf("  [%2d]  0x%08lX  %02X/%02X     Unknown board type 0x%02X rev 0x%02X\n",
                   slot, slot_base, btype, brev, btype, brev);
        } else {
            printf("  [%2d]  0x%08lX  %02X/%02X     %s\n",
                   slot, slot_base, btype, brev, desc);
        }
        found++;
    }

    if (found == 0)
        printf("  No expansion cards detected.\n");

    printf("\n");
}

/* ------------------------------------------------------------------ */
/*  SECTION 3: Disk and tape drives                                    */
/* ------------------------------------------------------------------ */

/*
 * check_device - stat the path; if it exists as a device node,
 * try to open it to see if it responds.
 * Returns:
 *   0  = node exists and opened OK (device present/responsive)
 *   1  = node exists but open failed (device node exists, no media/hw)
 *  -1  = node does not exist
 */
static int
check_device(path)
    char *path;
{
    struct stat st;
    int         fd;

    if (stat(path, &st) < 0)
        return -1;   /* no such node */

    /* Must be a character or block device */
    if (!S_ISBLK(st.st_mode) && !S_ISCHR(st.st_mode))
        return -1;

    fd = open(path, O_RDONLY | O_NDELAY);
    if (fd < 0)
        return 1;   /* node exists but not openable */
    close(fd);
    return 0;
}

static void
probe_drives()
{
    int   i, rc;
    int   disks_found = 0;
    int   tapes_found = 0;
    char *status;

    printf("=== Disk and Tape Drives ===\n\n");
    printf("  Disk drives:\n");

    for (i = 0; dev_table[i].path != NULL; i++) {
        if (dev_table[i].is_tape)
            continue;
        rc = check_device(dev_table[i].path);
        if (rc < 0)
            continue;   /* node absent, skip */

        if (rc == 0)
            status = "present, accessible";
        else
            status = "node exists (not accessible - no media?)";

        printf("    %-26s  %s\n", dev_table[i].path,
               dev_table[i].label);
        printf("    %-26s  Status: %s\n", "", status);
        disks_found++;
    }
    if (disks_found == 0)
        printf("    None found.\n");

    printf("\n  Tape drives:\n");

    for (i = 0; dev_table[i].path != NULL; i++) {
        if (!dev_table[i].is_tape)
            continue;
        rc = check_device(dev_table[i].path);
        if (rc < 0)
            continue;

        if (rc == 0)
            status = "present, accessible";
        else
            status = "node exists (not accessible - no tape?)";

        printf("    %-26s  %s\n", dev_table[i].path,
               dev_table[i].label);
        printf("    %-26s  Status: %s\n", "", status);
        tapes_found++;
    }
    if (tapes_found == 0)
        printf("    None found.\n");

    printf("\n");
}

/* ------------------------------------------------------------------ */
/*  SECTION 4: Additional /dev/mem probes - ROM version string         */
/* ------------------------------------------------------------------ */

/*
 * The 3B2 Boot ROM contains a version string at a fixed offset
 * near the start of ROM space.  On most models this is at
 * 0x40000010 (16 bytes past the reset vector region).
 * The string is NUL-terminated ASCII, up to 64 bytes.
 */
#define ROM_BASE        0x40000000UL
#define ROM_VERS_OFFSET 0x0010
#define ROM_VERS_LEN    64

static void
probe_rom_version()
{
    char  buf[ROM_VERS_LEN + 1];
    int   i;

    if (read_phys(ROM_BASE + ROM_VERS_OFFSET, buf, ROM_VERS_LEN) < 0)
        return;

    buf[ROM_VERS_LEN] = '\0';

    /* Validate: should be printable ASCII */
    for (i = 0; i < ROM_VERS_LEN && buf[i] != '\0'; i++) {
        if ((unsigned char)buf[i] < 0x20 || (unsigned char)buf[i] > 0x7E) {
            buf[i] = '\0';
            break;
        }
    }

    if (i > 3)
        printf("  Boot ROM     : \"%s\"\n", buf);
}

/* ------------------------------------------------------------------ */
/*  main                                                               */
/* ------------------------------------------------------------------ */

main()
{
    print_banner();

    /* Open /dev/mem once; all physical reads share this fd. */
    mem_fd = open("/dev/mem", O_RDONLY);
    if (mem_fd < 0) {
        fprintf(stderr,
            "WARNING: Cannot open /dev/mem (errno=%d).\n"
            "         Mainboard SCR and EBUS data will be unavailable.\n"
            "         Re-run as root for full inventory.\n\n",
            errno);
    }

    probe_mainboard();
    if (mem_fd >= 0)
        probe_rom_version();
    printf("\n");

    probe_ebus();
    probe_drives();

    if (mem_fd >= 0)
        close(mem_fd);

    return 0;
}
