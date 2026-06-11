/*
 * diskrescue.c  --  sector-level disk imager with fault tolerance
 *
 * Targets AT&T UNIX SVR2 / SVR3 on the 3B2 (WE32100, big-endian).
 * Written in strict K&R C; compiles with the stock SVR3 cc (PCC).
 *
 * Usage:
 *   diskrescue [-b blksz] [-r retries] [-p passes] [-n sectors]
 *              [-s start_lba] [-o outport] [-B baud]
 *              <src_rawdev> <imgfile|-> <logfile>
 *
 *   src_rawdev   e.g. /dev/rdsk/c0d0s0  (raw device, whole disk preferred)
 *   imgfile      destination flat image file, OR '-' to stream to a port
 *   logfile      sector status log (created on first run, resumed on restart)
 *
 *   -s start_lba  first sector to rescue (default 0); enables track/range
 *                 recovery.  LBA is relative to the device, not slice.
 *   -o outport    serial device to stream image data to when imgfile is '-'
 *                 e.g. /dev/tty/00  (PORTS[0]), /dev/tty/10 (EPORTS[0]),
 *                 /dev/contty.  If omitted with '-', data goes to fd 1.
 *   -B baud       baud rate for -o port: 300/1200/2400/4800/9600/19200
 *                 (default 9600).  Ignored when -o is not used.
 *
 * Log format (text, one line per sector):
 *   <absolute_lba> <status>
 *   status: '?' = not tried, '+' = good, '-' = bad (retries exhausted)
 *
 * Streaming mode notes:
 *   When imgfile is '-', sectors are written sequentially to the output
 *   port.  Bad or unreadable sectors are replaced with a zero-filled block
 *   so the stream length stays predictable.  The log still records which
 *   sectors failed.  On the receiving end use:
 *       kermit -ir                      (Kermit receive)
 *       rx disk.img                     (XMODEM receive, if sz/rz present)
 *       cat > disk.img                  (raw, no error correction)
 *   Raw cat is simplest but has no integrity check; Kermit is recommended.
 *
 * Build:
 *   cc -O -o diskrescue diskrescue.c
 *
 * Notes:
 *   - Run as root; raw devices require it.
 *   - Use the raw (character) device, not the block device.
 *   - lseek() returns long; sector count capped at ~2G sectors (>1TB, fine).
 *   - No pread/pwrite; we lseek+read/write.
 *   - SIGINT/SIGTERM/SIGHUP flush the log and exit cleanly.
 */

#include <sys/types.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <signal.h>
#include <stdio.h>
#include <errno.h>
#include <termio.h>      /* SVR2/SVR3 terminal I/O -- NOT termios */

/* ------------------------------------------------------------------ */
/* Tunables                                                             */
/* ------------------------------------------------------------------ */

#define DEFAULT_SECTOR_SIZE  512
#define DEFAULT_BLOCK_SECTS  64      /* sectors per fast-read block   */
#define DEFAULT_RETRIES      3       /* per-sector retry count        */
#define DEFAULT_PASSES       2       /* bad-sector retry passes       */
#define DEFAULT_BAUD         B9600

#define MAX_SECTOR_SIZE      4096
#define PROGRESS_INTERVAL    256     /* print progress every N sectors */

/* ------------------------------------------------------------------ */
/* Globals (kept minimal; needed for signal handler)                   */
/* ------------------------------------------------------------------ */

static int   g_logfd   = -1;
static int   g_quit    = 0;

/* Sector status values */
#define S_UNKNOWN  '?'
#define S_GOOD     '+'
#define S_BAD      '-'

/* ------------------------------------------------------------------ */
/* Utility: portable string-to-long (no strtol on older SVR2)          */
/* ------------------------------------------------------------------ */

static long
my_atol(s)
char *s;
{
    long v = 0;
    int neg = 0;
    if (*s == '-') { neg = 1; s++; }
    while (*s >= '0' && *s <= '9') { v = v * 10 + (*s - '0'); s++; }
    return neg ? -v : v;
}

/* ------------------------------------------------------------------ */
/* Signal handler                                                       */
/* ------------------------------------------------------------------ */

static void
sig_handler(sig)
int sig;
{
    g_quit = 1;
}

/* ------------------------------------------------------------------ */
/* Serial port setup                                                    */
/*                                                                      */
/* Opens <path> and configures it for raw 8-bit binary I/O at <baud>. */
/* Uses SVR2/3 termio (not POSIX termios).                             */
/* Returns fd on success, -1 on failure.                               */
/* ------------------------------------------------------------------ */

static int
open_serial(path, baud)
char *path;
int   baud;     /* B9600 etc. from termio.h */
{
    int          fd;
    struct termio tio;

    fd = open(path, 1);   /* O_WRONLY */
    if (fd < 0) {
        perror(path);
        return -1;
    }

    if (ioctl(fd, TCGETA, &tio) < 0) {
        fprintf(stderr, "diskrescue: TCGETA on %s failed\n", path);
        close(fd);
        return -1;
    }

    /*
     * Raw mode: no input processing, no output processing,
     * no flow control, 8 data bits, no parity, 1 stop bit.
     *
     * c_iflag: strip all input translation (we are writing only,
     *          but zero it for safety).
     * c_oflag: clear OPOST to disable all output processing
     *          (CR->LF translation, tab expansion, etc.).
     *          This is critical: without it, 0x0a bytes in the
     *          image data would be translated to 0x0d 0x0a.
     * c_cflag: set baud, 8-bit, no parity, 1 stop, enable receiver,
     *          ignore modem lines (CLOCAL) so we don't need DSR/DCD.
     * c_lflag: no echo, no signals, no canonical mode.
     */
    tio.c_iflag = 0;
    tio.c_oflag = 0;                          /* clear OPOST and all   */
    tio.c_cflag = (unsigned short)(baud | CS8 | CREAD | CLOCAL);
    tio.c_lflag = 0;
    tio.c_cc[VMIN]  = 1;
    tio.c_cc[VTIME] = 0;

    if (ioctl(fd, TCSETA, &tio) < 0) {
        fprintf(stderr, "diskrescue: TCSETA on %s failed\n", path);
        close(fd);
        return -1;
    }

    return fd;
}

/* ------------------------------------------------------------------ */
/* Baud rate string -> termio constant                                  */
/* ------------------------------------------------------------------ */

static int
parse_baud(s)
char *s;
{
    long v = my_atol(s);
    switch (v) {
        case 300:   return B300;
        case 1200:  return B1200;
        case 2400:  return B2400;
        case 4800:  return B4800;
        case 9600:  return B9600;
        case 19200: return B19200;
        default:
            fprintf(stderr,
                "diskrescue: unsupported baud rate %ld\n"
                "  supported: 300 1200 2400 4800 9600 19200\n", v);
            return -1;
    }
}

/* ------------------------------------------------------------------ */
/* Log file I/O                                                         */
/* ------------------------------------------------------------------ */

static void
write_log(logfd, map, start, nsectors)
int   logfd;
char *map;
long  start;      /* absolute LBA of map[0] */
long  nsectors;
{
    long i;

    lseek(logfd, 0L, 0);

    for (i = 0; i < nsectors; i++) {
        long lba = start + i;
        long tmp = lba;
        int  len = 0;
        char tmp2[20];
        int  k;

        if (tmp == 0) {
            tmp2[len++] = '0';
        } else {
            while (tmp > 0) {
                tmp2[len++] = '0' + (int)(tmp % 10);
                tmp /= 10;
            }
            for (k = 0; k < len / 2; k++) {
                char t = tmp2[k];
                tmp2[k] = tmp2[len-1-k];
                tmp2[len-1-k] = t;
            }
        }
        tmp2[len++] = ' ';
        tmp2[len++] = map[i];
        tmp2[len++] = '\n';
        write(logfd, tmp2, len);
    }
}

static long
read_log(logfd, map, start, nsectors)
int   logfd;
char *map;
long  start;
long  nsectors;
{
    char line[32];
    int  pos = 0;
    char c;
    long count = 0;

    lseek(logfd, 0L, 0);

    while (1) {
        int r = read(logfd, &c, 1);
        if (r <= 0) break;
        if (c == '\n' || pos == 31) {
            long lba;
            char status;
            char *p;

            line[pos] = '\0';
            pos = 0;
            if (line[0] == '\0') continue;

            p = line;
            lba = 0;
            while (*p >= '0' && *p <= '9') { lba = lba*10 + (*p-'0'); p++; }
            if (*p == ' ') p++;
            status = *p;

            if (lba >= start && lba < start + nsectors &&
                (status == S_GOOD || status == S_BAD || status == S_UNKNOWN)) {
                map[lba - start] = status;
                count++;
            }
        } else {
            line[pos++] = c;
        }
    }
    return count;
}

/* ------------------------------------------------------------------ */
/* malloc                                                               */
/* ------------------------------------------------------------------ */

extern char *malloc();

/* ------------------------------------------------------------------ */
/* Progress (always to stderr = console, never to data port)           */
/* ------------------------------------------------------------------ */

static void
show_progress(done, total, good, bad, streaming)
long done, total, good, bad;
int  streaming;
{
    long pct = (total > 0) ? (done * 100L / total) : 0;
    if (streaming) {
        /* No \r in streaming mode: console and data port may share a  */
        /* physical UART on some configs; use newline so output is      */
        /* visible in a log.  In practice stderr goes to /dev/console   */
        /* and is always separate from the data port.                   */
        fprintf(stderr,
            "  sectors: %ld/%ld (%ld%%)  good: %ld  bad: %ld\n",
            done, total, pct, good, bad);
    } else {
        fprintf(stderr,
            "\r  sectors: %ld/%ld (%ld%%)  good: %ld  bad: %ld   ",
            done, total, pct, good, bad);
    }
}

/* ------------------------------------------------------------------ */
/* Reliable write: retry on partial writes (serial ports, slow devs)   */
/* ------------------------------------------------------------------ */

static int
full_write(fd, buf, len)
int   fd;
char *buf;
int   len;
{
    int written = 0;
    while (written < len) {
        int r = write(fd, buf + written, len - written);
        if (r <= 0) return -1;
        written += r;
    }
    return written;
}

/* ------------------------------------------------------------------ */
/* Core rescue loop                                                     */
/* ------------------------------------------------------------------ */

static int
rescue(srcfd, imgfd, logfd,
       start, nsectors, sectsz, blksects, retries, passes, streaming)
int  srcfd, imgfd, logfd;
long start, nsectors;
int  sectsz, blksects, retries, passes, streaming;
{
    char *secmap;
    char *buf;
    char *zerobuf;   /* zero-filled sector for bad-sector padding in stream */
    long  i, pass;
    long  good = 0, bad = 0;
    int   buflen;

    buflen  = blksects * sectsz;

    secmap  = malloc((unsigned)nsectors);
    buf     = malloc((unsigned)buflen);
    zerobuf = malloc((unsigned)sectsz);

    if (!secmap || !buf || !zerobuf) {
        fprintf(stderr, "diskrescue: out of memory\n");
        return 1;
    }

    /* zero-fill the padding buffer */
    {
        int k;
        for (k = 0; k < sectsz; k++) zerobuf[k] = '\0';
    }

    /* initialise sector map */
    for (i = 0; i < nsectors; i++) secmap[i] = S_UNKNOWN;

    /* load existing log if present */
    {
        long found = read_log(logfd, secmap, start, nsectors);
        if (found > 0) {
            fprintf(stderr,
                "diskrescue: resumed log -- %ld sector entries loaded\n",
                found);
            for (i = 0; i < nsectors; i++) {
                if (secmap[i] == S_GOOD) good++;
                else if (secmap[i] == S_BAD)  bad++;
            }
            fprintf(stderr,
                "diskrescue: previously: good=%ld bad=%ld remaining=%ld\n",
                good, bad, nsectors - good - bad);
        }
    }

    /*
     * In streaming mode we cannot seek backwards in the output, so we
     * must write sectors in strict ascending order regardless of whether
     * they were previously rescued.  Bad sectors get zero padding.
     *
     * In file mode we can seek freely, so already-good sectors are
     * skipped entirely for speed.
     */

    for (pass = 0; pass <= passes && !g_quit; pass++) {
        long log_dirty = 0;

        if (pass == 0)
            fprintf(stderr, "\ndiskrescue: pass 0 -- forward block sweep\n");
        else
            fprintf(stderr,
                "\ndiskrescue: pass %ld -- single-sector retry\n", pass);

        i = 0;
        while (i < nsectors && !g_quit) {

            /* In file mode, skip sectors already settled on retry passes */
            if (!streaming && pass > 0 && secmap[i] == S_GOOD) {
                i++;
                continue;
            }
            /* In file mode pass 0, skip already-good sectors */
            if (!streaming && pass == 0 && secmap[i] == S_GOOD) {
                i++;
                continue;
            }

            if (pass == 0) {
                /* ---- Block read attempt ---- */
                long blkstart = i;
                long blkend   = i + blksects;
                long physoff;
                int  nbytes, nread;

                if (blkend > nsectors) blkend = nsectors;
                nbytes  = (int)((blkend - blkstart) * sectsz);
                physoff = (start + blkstart) * (long)sectsz;

                if (lseek(srcfd, physoff, 0) < 0) {
                    long j;
                    for (j = blkstart; j < blkend; j++) {
                        if (secmap[j] != S_GOOD) {
                            secmap[j] = S_BAD;
                            bad++;
                        }
                        if (streaming)
                            full_write(imgfd, zerobuf, sectsz);
                    }
                    i = blkend;
                    log_dirty = 1;
                    continue;
                }

                nread = read(srcfd, buf, nbytes);

                if (nread == nbytes) {
                    /* whole block good */
                    if (streaming) {
                        if (full_write(imgfd, buf, nbytes) < 0) {
                            fprintf(stderr,
                                "\ndiskrescue: write error on output port\n");
                            g_quit = 1;
                            break;
                        }
                    } else {
                        lseek(imgfd, physoff - (start * (long)sectsz), 0);
                        full_write(imgfd, buf, nbytes);
                    }
                    {
                        long j;
                        for (j = blkstart; j < blkend; j++) {
                            if (secmap[j] != S_GOOD) good++;
                            secmap[j] = S_GOOD;
                        }
                    }
                    log_dirty = 1;
                    i = blkend;

                } else {
                    /* block failed -- fall back sector by sector */
                    long j;
                    for (j = blkstart; j < blkend; j++) {
                        int   r2 = 0, attempt;
                        long  sphys = (start + j) * (long)sectsz;
                        long  simgoff = j * (long)sectsz;

                        if (!streaming && secmap[j] == S_GOOD) {
                            continue;
                        }

                        for (attempt = 0; attempt < retries; attempt++) {
                            if (lseek(srcfd, sphys, 0) < 0) continue;
                            r2 = read(srcfd, buf, sectsz);
                            if (r2 == sectsz) break;
                        }

                        if (r2 == sectsz) {
                            if (streaming) {
                                if (full_write(imgfd, buf, sectsz) < 0) {
                                    fprintf(stderr,
                                        "\ndiskrescue: write error\n");
                                    g_quit = 1;
                                    break;
                                }
                            } else {
                                lseek(imgfd, simgoff, 0);
                                full_write(imgfd, buf, sectsz);
                            }
                            secmap[j] = S_GOOD;
                            good++;
                        } else {
                            secmap[j] = S_BAD;
                            bad++;
                            if (streaming)
                                full_write(imgfd, zerobuf, sectsz);
                        }
                        log_dirty = 1;
                    }
                    if (g_quit) break;
                    i = blkend;
                }

            } else {
                /* ---- Single-sector retry pass ---- */
                int  r2 = 0, attempt;
                long sphys   = (start + i) * (long)sectsz;
                long simgoff = i * (long)sectsz;

                /*
                 * In streaming mode we have already written this sector
                 * (good or zeroed) in pass 0.  We cannot patch a stream,
                 * so retry passes are silently skipped in streaming mode.
                 * The log still records failures for your reference.
                 */
                if (streaming) {
                    i++;
                    continue;
                }

                if (secmap[i] != S_BAD && secmap[i] != S_UNKNOWN) {
                    i++;
                    continue;
                }

                for (attempt = 0; attempt < retries; attempt++) {
                    if (lseek(srcfd, sphys, 0) < 0) continue;
                    r2 = read(srcfd, buf, sectsz);
                    if (r2 == sectsz) break;
                }

                if (r2 == sectsz) {
                    lseek(imgfd, simgoff, 0);
                    full_write(imgfd, buf, sectsz);
                    if (secmap[i] == S_BAD) bad--;
                    secmap[i] = S_GOOD;
                    good++;
                } else {
                    secmap[i] = S_BAD;
                }
                log_dirty = 1;
                i++;
            }

            /* Periodic progress + log flush */
            if (log_dirty && (good + bad) % PROGRESS_INTERVAL == 0) {
                show_progress(good + bad, nsectors, good, bad, streaming);
                write_log(logfd, secmap, start, nsectors);
                log_dirty = 0;
            }
        } /* while i < nsectors */

        write_log(logfd, secmap, start, nsectors);
        show_progress(good + bad, nsectors, good, bad, streaming);
        fprintf(stderr, "\n  pass %ld complete: good=%ld bad=%ld\n",
                pass, good, bad);

        if (streaming) break;   /* can't re-do sectors in a stream */

        /* Check whether any sectors still need work */
        {
            long remaining = 0;
            for (i = 0; i < nsectors; i++)
                if (secmap[i] != S_GOOD) remaining++;
            if (remaining == 0) break;
        }
    }

    fprintf(stderr,
        "\ndiskrescue: done.  start=%ld sectors=%ld good=%ld bad=%ld\n",
        start, nsectors, good, bad);

    if (g_quit)
        fprintf(stderr,
            "diskrescue: interrupted -- log saved, resume with same command.\n");

    return (bad > 0) ? 2 : 0;
}

/* ------------------------------------------------------------------ */
/* main                                                                 */
/* ------------------------------------------------------------------ */

main(argc, argv)
int   argc;
char *argv[];
{
    char *srcpath  = 0;
    char *imgpath  = 0;
    char *logpath  = 0;
    char *outport  = 0;

    int   srcfd, imgfd, logfd;
    int   sectsz   = DEFAULT_SECTOR_SIZE;
    int   blksects = DEFAULT_BLOCK_SECTS;
    int   retries  = DEFAULT_RETRIES;
    int   passes   = DEFAULT_PASSES;
    int   baud     = DEFAULT_BAUD;
    int   streaming = 0;
    long  nsectors = 0L;
    long  start    = 0L;
    int   i, rc;
    struct stat st;

    /* ---- Argument parsing ---- */
    for (i = 1; i < argc; i++) {
        if (argv[i][0] == '-' && argv[i][1] != '\0') {
            char opt = argv[i][1];
            if (opt == 'b' && i+1 < argc) {
                sectsz   = (int)my_atol(argv[++i]);
            } else if (opt == 'r' && i+1 < argc) {
                retries  = (int)my_atol(argv[++i]);
            } else if (opt == 'p' && i+1 < argc) {
                passes   = (int)my_atol(argv[++i]);
            } else if (opt == 'n' && i+1 < argc) {
                nsectors = my_atol(argv[++i]);
            } else if (opt == 's' && i+1 < argc) {
                start    = my_atol(argv[++i]);
            } else if (opt == 'o' && i+1 < argc) {
                outport  = argv[++i];
            } else if (opt == 'B' && i+1 < argc) {
                baud = parse_baud(argv[++i]);
                if (baud < 0) exit(1);
            } else {
                fprintf(stderr,
                    "diskrescue: unknown option '%s'\n", argv[i]);
                goto usage;
            }
        } else if (!srcpath) srcpath = argv[i];
          else if (!imgpath) imgpath = argv[i];
          else if (!logpath) logpath = argv[i];
          else               goto usage;
    }

    if (!srcpath || !imgpath || !logpath) goto usage;

    /* ---- Validate sector size ---- */
    if (sectsz < 128 || sectsz > MAX_SECTOR_SIZE ||
        (sectsz & (sectsz-1)) != 0) {
        fprintf(stderr,
            "diskrescue: -b: sector size must be power of 2, 128..%d\n",
            MAX_SECTOR_SIZE);
        exit(1);
    }

    /* ---- Streaming mode? ---- */
    if (imgpath[0] == '-' && imgpath[1] == '\0')
        streaming = 1;

    /* ---- Open source device ---- */
    srcfd = open(srcpath, 0);    /* O_RDONLY */
    if (srcfd < 0) { perror(srcpath); exit(1); }

    /* ---- Determine sector count ---- */
    if (nsectors == 0L) {
        if (fstat(srcfd, &st) == 0 && st.st_size > 0)
            nsectors = st.st_size / (long)sectsz - start;
        if (nsectors <= 0L) {
            fprintf(stderr,
                "diskrescue: cannot determine device size.\n"
                "  Use -n <count> to specify sector count explicitly.\n"
                "  Example for a 72MB CDC drive (whole disk): -n 143239\n");
            exit(1);
        }
    }

    /* ---- Sanity check start ---- */
    if (start < 0L) {
        fprintf(stderr, "diskrescue: -s: start LBA must be >= 0\n");
        exit(1);
    }

    /* ---- Open / configure image output ---- */
    if (streaming) {
        if (outport) {
            imgfd = open_serial(outport, baud);
            if (imgfd < 0) exit(1);
            fprintf(stderr,
                "diskrescue: streaming to %s at %d baud\n",
                outport, (int)my_atol(
                    baud == B300  ? "300"   :
                    baud == B1200 ? "1200"  :
                    baud == B2400 ? "2400"  :
                    baud == B4800 ? "4800"  :
                    baud == B9600 ? "9600"  : "19200"));
        } else {
            imgfd = 1;    /* stdout */
            fprintf(stderr,
                "diskrescue: streaming to stdout (fd 1)\n");
        }
    } else {
        imgfd = open(imgpath, 1);   /* O_WRONLY */
        if (imgfd < 0) imgfd = creat(imgpath, 0600);
        if (imgfd < 0) { perror(imgpath); exit(1); }
    }

    /* ---- Open / create log file ---- */
    {
        int lfd = open(logpath, 2);   /* O_RDWR */
        if (lfd < 0) {
            lfd = creat(logpath, 0600);
            if (lfd < 0) { perror(logpath); exit(1); }
            close(lfd);
            lfd = open(logpath, 2);
            if (lfd < 0) { perror(logpath); exit(1); }
        }
        logfd = lfd;
    }

    /* ---- Banner ---- */
    fprintf(stderr,
        "diskrescue: source=%s  image=%s  log=%s\n"
        "  sector_size=%d  block=%d sects  retries=%d  passes=%d\n"
        "  start_lba=%ld  count=%ld  (~%ld KB)%s\n",
        srcpath,
        streaming ? (outport ? outport : "(stdout)") : imgpath,
        logpath,
        sectsz, blksects, retries, passes,
        start, nsectors, nsectors * (long)sectsz / 1024L,
        streaming ? "  [STREAMING]" : "");

    /* ---- Signal handlers ---- */
    g_logfd = logfd;
    signal(SIGINT,  sig_handler);
    signal(SIGTERM, sig_handler);
    signal(SIGHUP,  sig_handler);

    rc = rescue(srcfd, imgfd, logfd,
                start, nsectors,
                sectsz, blksects, retries, passes, streaming);

    close(srcfd);
    if (streaming && outport) close(imgfd);
    else if (!streaming)      close(imgfd);
    close(logfd);
    exit(rc);

usage:
    fprintf(stderr,
"Usage: diskrescue [options] <rawdev> <imgfile|-> <logfile>\n"
"\n"
"Options:\n"
"  -b sectsz    sector size in bytes, power of 2 (default %d)\n"
"  -r retries   per-sector retry count (default %d)\n"
"  -p passes    extra bad-sector retry passes in file mode (default %d)\n"
"  -n count     sector count to rescue (auto-detected if omitted)\n"
"  -s start     starting LBA on source device (default 0)\n"
"  -o port      serial device for streaming output when imgfile is '-'\n"
"               e.g. /dev/tty/00  /dev/tty/10  /dev/contty\n"
"  -B baud      baud rate for -o port (default 9600)\n"
"               supported: 300 1200 2400 4800 9600 19200\n"
"\n"
"imgfile:\n"
"  path         write flat image to this file\n"
"  -            stream raw image data; use -o to select the port,\n"
"               or omit -o to write to stdout\n"
"\n"
"3B2 serial device reference:\n"
"  /dev/tty/00 .. /dev/tty/03   PORTS board connectors 0-3\n"
"  /dev/tty/10 .. /dev/tty/17   EPORTS board connectors 0-7\n"
"  /dev/contty                  console (same as /dev/console)\n"
"\n"
"Examples:\n"
"  # Rescue whole disk to file:\n"
"  diskrescue -n 143239 /dev/rdsk/c0d1s0 disk1.img disk1.log\n"
"\n"
"  # Stream whole disk via PORTS connector 0 at 19200 baud:\n"
"  diskrescue -n 143239 -o /dev/tty/00 -B 19200 \\\n"
"             /dev/rdsk/c0d1s0 - disk1.log\n"
"\n"
"  # Rescue usr slice only (use prtvtoc to find start+count):\n"
"  diskrescue -s 16065 -n 40320 /dev/rdsk/c0d1s0 usr.img usr.log\n"
"\n"
"  # Rescue 9 sectors starting at physical track 150 (4-head drive):\n"
"  diskrescue -s 5400 -n 9 /dev/rdsk/c0d1s0 trk150.img trk150.log\n"
"\n"
"Exit: 0=all good  1=fatal error  2=done with unrecoverable sectors\n",
        DEFAULT_SECTOR_SIZE, DEFAULT_RETRIES, DEFAULT_PASSES);
    exit(1);
}
