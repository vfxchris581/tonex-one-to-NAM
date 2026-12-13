/* TONEX ONE+ flash WRITER — runs from OCRAM after an NXP SDP RAM boot.
 *
 * Writes one window (<= 128 KB, 4 KB aligned) of flash from a buffer the host
 * uploaded to RAM, sector by sector, only where the flash differs.
 *
 * Safety rules (also enforced by the repo's tests and simulator):
 *  - LUT holds only: JEDEC ID 0x9F, fast read 0x0B, status reads 0x05/0x35/0x15,
 *    write enable 0x06, 4 KB sector erase 0x20, page program 0x02.
 *    No chip erase (0xC7/0x60), block erase (0x52/0xD8) or status/config
 *    register write (0x01/0x31/0x11) exists in this program.
 *  - Nothing is erased or programmed unless the host wrote ARM_MAGIC; without
 *    it the writer only compares and reports what it would write (dry run).
 *  - Before any write: the uploaded data must match the host's CRC32, the flash
 *    must answer with the expected JEDEC ID (twice), and no write protection
 *    may be active (SR1 BP/TB/SEC, SR2 CMP, SR3 WPS all zero) - the writer
 *    never changes protection.
 *  - Erase/program addresses come only from the requested window; sector 0
 *    (boot header) is written last.
 *  - Every sector: compare -> erase -> blank check -> program (skipping blank
 *    64-byte chunks) -> read back and compare; one retry, then stop.
 *  - Finally the whole window is read twice and must equal the data.
 */
#define PROBE_AS_LIBRARY
#include <stdint.h>
void probe_main(void);   /* defined below; called by probe.c's entry code */
#include "probe.c"

#define OP_WRITE 0x08u
#define FS_IPTXFCR (FS + 0xBCu)
#define FS_TFDR    (FS + 0x180u)
#define INTR_TXWE  (1u << 6)
#define TXFCR_VAL  (1u | (7u << 2))   /* clear TX FIFO, watermark 64 bytes */

enum { W_JEDEC, W_READ, W_SR1, W_SR2, W_SR3, W_WREN, W_SE, W_PP, W_NSEQ };

static const uint32_t k_wlut[W_NSEQ][4] = {
    [W_JEDEC] = { PAIR(INS(OP_CMD, 0x9F), INS(OP_READ, 4)), 0, 0, 0 },
    [W_READ]  = { PAIR(INS(OP_CMD, 0x0B), INS(OP_RADDR, 0x18)), PAIR(INS(OP_DUMMY, 8), INS(OP_READ, 4)), 0, 0 },
    [W_SR1]   = { PAIR(INS(OP_CMD, 0x05), INS(OP_READ, 4)), 0, 0, 0 },
    [W_SR2]   = { PAIR(INS(OP_CMD, 0x35), INS(OP_READ, 4)), 0, 0, 0 },
    [W_SR3]   = { PAIR(INS(OP_CMD, 0x15), INS(OP_READ, 4)), 0, 0, 0 },
    [W_WREN]  = { PAIR(INS(OP_CMD, 0x06), INS(OP_STOP, 0)), 0, 0, 0 },
    [W_SE]    = { PAIR(INS(OP_CMD, 0x20), INS(OP_RADDR, 0x18)), 0, 0, 0 },
    [W_PP]    = { PAIR(INS(OP_CMD, 0x02), INS(OP_RADDR, 0x18)), PAIR(INS(OP_WRITE, 4), INS(OP_STOP, 0)), 0, 0 },
};
static const uint8_t k_wallowed[] = { 0x9F, 0x0B, 0x05, 0x35, 0x15, 0x06, 0x20, 0x02 };

int writer_lut_ok(void)
{
    for (unsigned s = 0; s < W_NSEQ; s++)
        for (unsigned w = 0; w < 4; w++)
            for (unsigned h = 0; h < 2; h++) {
                uint32_t ins = (k_wlut[s][w] >> (16 * h)) & 0xFFFFu, op = ins >> 10, x = ins & 0xFFu;
                if (op != OP_STOP && op != OP_CMD && op != OP_RADDR && op != OP_READ &&
                    op != OP_DUMMY && op != OP_WRITE)
                    return 0;
                if (op == OP_CMD) {
                    int ok = 0;
                    for (unsigned i = 0; i < sizeof k_wallowed; i++)
                        ok |= (x == k_wallowed[i]);
                    if (!ok)
                        return 0;
                }
            }
    return 1;
}

/* ---- writer mailbox ------------------------------------------------------ */
#define WMAGIC        0x52575854u   /* "TXWR" */
#define ARM_MAGIC     0x21455257u   /* "WRE!" - host must write this to allow writes */
#define P_DATA_CRC    0x0F0Cu
#define P_ARM         0x0F10u
#define P_JEDEC       0x0F14u
#define W_IDENT       0x28u
#define W_WRITTEN     0x2Cu
#define W_WOULD       0x30u
#define W_ERASES      0x34u
#define W_PROGRAMS    0x38u
#define W_FAIL_ADDR   0x3Cu
#define W_ARMED       0x40u
#define W_SR_AFTER    0x48u
#define W_MAX_POLLS   0x4Cu
#define W_RETRIES     0x50u
enum { ST_ERR_DATACRC = 14, ST_ERR_PROTECTED = 15, ST_ERR_WEL = 16, ST_ERR_WIP = 17,
       ST_ERR_ERASEV = 18, ST_ERR_PROGV = 19, ST_ERR_FINALV = 20, ST_ERR_WLUT = 21 };
#define SECTOR 0x1000u

static uint8_t g_sec[SECTOR];
static uint32_t g_polls_max;

static int wlut_load(void)
{
    int e = wait_idle();
    if (e)
        return e;
    uint32_t m = rd32(FS_MCR0);
    mb_w(MB_MCR0_ROM, m);
    if (m & (0x40u | 0x80u)) {
        wr32(FS_MCR0, m | 2u);
        wr32(FS_MCR0, (m | 2u) & ~(0x40u | 0x80u));
        wr32(FS_MCR0, m & ~(2u | 0x40u | 0x80u));
        if ((e = wait_idle()))
            return e;
    }
    wr32(FS_LUTKEY, 0x5AF05AF0u);
    wr32(FS_LUTCR, 2u);
    for (unsigned s = 0; s < 16; s++)
        for (unsigned w = 0; w < 4; w++)
            wr32(FS_LUT + 16u * s + 4u * w, s < W_NSEQ ? k_wlut[s][w] : 0u);
    wr32(FS_LUTKEY, 0x5AF05AF0u);
    wr32(FS_LUTCR, 1u);
    for (unsigned s = 0; s < 16; s++)
        for (unsigned w = 0; w < 4; w++)
            if (rd32(FS_LUT + 16u * s + 4u * w) != (s < W_NSEQ ? k_wlut[s][w] : 0u))
                return ST_ERR_LUTREAD;
    return 0;
}

static int ip_wait_done(void)
{
    for (uint32_t t = 0; t < TIMEOUT; t++) {
        uint32_t st = rd32(FS_INTR);
        if (st & (INTR_ERR | INTR_GE | INTR_SEQTO)) {
            g_last_intr = st;
            return ST_ERR_CMD;
        }
        if (st & INTR_DONE)
            return 0;
    }
    return ST_ERR_TIMEOUT;
}

static int ip_cmd(unsigned seq, uint32_t addr)          /* no data phase */
{
    int e = wait_idle();
    if (e)
        return e;
    wr32(FS_INTR, INTR_DONE | INTR_GE | INTR_ERR | INTR_SEQTO);
    wr32(FS_IPCR0, addr);
    wr32(FS_IPCR1, (uint32_t)seq << 16);
    wr32(FS_IPCMD, 1u);
    e = ip_wait_done();
    wr32(FS_INTR, INTR_DONE);
    return e;
}

static int ip_write64(uint32_t addr, const uint8_t *src)
{
    int e = wait_idle();
    if (e)
        return e;
    wr32(FS_IPTXFCR, TXFCR_VAL);
    /* Clear only DONE/error flags. Writing 1 to IPTXWE is not a "clear": it PUSHES
     * the TX FIFO to the flash engine (NXP's driver only writes it after loading
     * data). Writing it here sent stale FIFO data as the page (bug found on the
     * pedal, 2026-12-12: sector verify failed after programming). */
    wr32(FS_INTR, INTR_DONE | INTR_GE | INTR_ERR | INTR_SEQTO);
    wr32(FS_IPCR0, addr);
    wr32(FS_IPCR1, ((uint32_t)W_PP << 16) | 64u);
    wr32(FS_IPCMD, 1u);
    uint32_t t;
    for (t = 0; t < TIMEOUT && !(rd32(FS_INTR) & INTR_TXWE); t++)
        ;
    if (t == TIMEOUT)
        return ST_ERR_FIFO;
    for (uint32_t i = 0; i < 64; i += 4)
        wr32(FS_TFDR + i, (uint32_t)src[i] | ((uint32_t)src[i + 1] << 8) |
                          ((uint32_t)src[i + 2] << 16) | ((uint32_t)src[i + 3] << 24));
    wr32(FS_INTR, INTR_TXWE);                              /* push the loaded chunk */
    e = ip_wait_done();
    wr32(FS_INTR, INTR_DONE);
    return e;
}

static int read_sr(unsigned seq, uint8_t *v)
{
    return ip_read(seq, 0, v, 1);
}

static int wait_wip(void)
{
    uint8_t s = 1;
    for (uint32_t n = 0; n < 4000000u; n++) {
        int e = read_sr(W_SR1, &s);
        if (e)
            return e;
        if (!(s & 1u)) {
            if (n > g_polls_max)
                g_polls_max = n;
            return 0;
        }
    }
    return ST_ERR_WIP;
}

static int write_enable(void)
{
    uint8_t s = 0;
    int e = ip_cmd(W_WREN, 0);
    if (!e)
        e = read_sr(W_SR1, &s);
    if (e)
        return e;
    return (s & 2u) ? 0 : ST_ERR_WEL;
}

static int same(const uint8_t *a, const uint8_t *b, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++)
        if (a[i] != b[i])
            return 0;
    return 1;
}

static int blank(const uint8_t *a, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++)
        if (a[i] != 0xFFu)
            return 0;
    return 1;
}

static int do_sector(uint32_t addr, const uint8_t *want, int armed)
{
    int e;
    if ((e = read_range(W_READ, addr, g_sec, SECTOR)))
        return e;
    if (same(g_sec, want, SECTOR)) {
        mb_w(W_IDENT, mb_r(W_IDENT) + 1);
        return 0;
    }
    mb_w(W_WOULD, mb_r(W_WOULD) + 1);
    if (!armed)
        return 0;
    for (int attempt = 0; attempt < 2; attempt++) {
        if (attempt)
            mb_w(W_RETRIES, mb_r(W_RETRIES) + 1);
        if ((e = write_enable()) || (e = ip_cmd(W_SE, addr)) || (e = wait_wip()))
            return e;
        mb_w(W_ERASES, mb_r(W_ERASES) + 1);
        if ((e = read_range(W_READ, addr, g_sec, SECTOR)))
            return e;
        if (!blank(g_sec, SECTOR)) {
            mb_w(W_FAIL_ADDR, addr);
            if (attempt)
                return ST_ERR_ERASEV;
            continue;
        }
        for (uint32_t o = 0; o < SECTOR; o += 64) {
            if (blank(want + o, 64))
                continue;
            if ((e = write_enable()) || (e = ip_write64(addr + o, want + o)) || (e = wait_wip()))
                return e;
            mb_w(W_PROGRAMS, mb_r(W_PROGRAMS) + 1);
        }
        if ((e = read_range(W_READ, addr, g_sec, SECTOR)))
            return e;
        if (same(g_sec, want, SECTOR)) {
            mb_w(W_WRITTEN, mb_r(W_WRITTEN) + 1);
            return 0;
        }
        mb_w(W_FAIL_ADDR, addr);
    }
    return ST_ERR_PROGV;
}

static int wrun(void)
{
    uint8_t b[4], sr[3];
    int e;
    if (!writer_lut_ok())
        return ST_ERR_WLUT;
    uint32_t start = mb_r(MBOX_START), len = mb_r(MBOX_LEN);
    mb_w(MB_DATA_START, start);
    mb_w(MB_DATA_LEN, len);
    if (len == 0 || len > DATA_MAX || (len % SECTOR) || (start % SECTOR) || start >= FLASH_LIMIT ||
        len > FLASH_LIMIT - start)
        return ST_ERR_PARAM;
    const uint8_t *data = mbox() + MB_DATA;
    if (crc32_update(0, data, len) != mb_r(P_DATA_CRC))
        return ST_ERR_DATACRC;
    int armed = mb_r(P_ARM) == ARM_MAGIC;
    mb_w(W_ARMED, (uint32_t)armed);

    mb_w(MB_STAGE, 1);
    uint32_t g4 = rd32(CCM_CCGR4);
    if (!((g4 >> 2) & 3u))
        wr32(CCM_CCGR4, g4 | (3u << 2));
    if ((e = rom_flexspi_init()) || (e = wlut_load()))
        return e;

    mb_w(MB_STAGE, 2);
    for (int i = 0; i < 2; i++) {
        if ((e = ip_read(W_JEDEC, 0, b, 3)))
            return e;
        uint32_t j = b[0] | (b[1] << 8) | (b[2] << 16);
        mb_w(i ? MB_JEDEC2 : MB_JEDEC, j);
        if (j != mb_r(P_JEDEC))
            return ST_ERR_JEDEC;
    }
    mb_w(MB_STAGE, 3);
    if ((e = read_sr(W_SR1, &sr[0])) || (e = read_sr(W_SR2, &sr[1])) || (e = read_sr(W_SR3, &sr[2])))
        return e;
    mb_w(MB_SR, sr[0] | (sr[1] << 8) | (sr[2] << 16));
    if ((sr[0] & 0x7Cu) || (sr[1] & 0x40u) || (sr[2] & 0x04u))
        return ST_ERR_PROTECTED;                 /* never unlocked by this program */

    mb_w(MB_STAGE, 5);
    uint32_t n = len / SECTOR;
    for (uint32_t i = 0; i < n; i++) {
        /* sector 0 of the flash (boot header) last */
        uint32_t k = (start == 0) ? (i + 1) % n : i;
        if ((e = do_sector(start + k * SECTOR, data + k * SECTOR, armed)))
            return e;
    }
    mb_w(W_MAX_POLLS, g_polls_max);
    read_sr(W_SR1, &sr[0]);
    mb_w(W_SR_AFTER, sr[0]);

    /* final: the whole window, twice */
    uint32_t c1 = 0, c2 = 0;
    for (int pass = 0; pass < 2; pass++)
        for (uint32_t o = 0; o < len; o += SECTOR) {
            if ((e = read_range(W_READ, start + o, g_sec, SECTOR)))
                return e;
            if (pass)
                c2 = crc32_update(c2, g_sec, SECTOR);
            else
                c1 = crc32_update(c1, g_sec, SECTOR);
        }
    mb_w(MB_DATA_CRC1, c1);
    mb_w(MB_DATA_CRC2, c2);
    if (c1 != c2)
        return ST_ERR_MISMATCH;
    if (armed && c1 != mb_r(P_DATA_CRC))
        return ST_ERR_FINALV;
    mb_w(MB_STAGE, 6);
    return ST_OK;
}

void probe_main(void)                                     /* entry from probe.c */
{
    uint8_t *m = mbox();
    uint32_t nonce = mb_r(MBOX_NONCE);
    for (uint32_t i = 0; i < 0x100u; i++)
        m[i] = 0;
    mb_w(MB_MAGIC, WMAGIC);
    mb_w(MB_VERSION, 1);
    mb_w(MB_NONCE, nonce);
    mb_w(MB_STATUS, ST_RUNNING);
    int st = wrun();
    mb_w(MB_STATUS, (uint32_t)st);
    mb_w(MB_LAST_INTR, g_last_intr);
    mb_w(MB_HDR_CRC, crc32_update(0, m, MB_HDR_CRC));
}
