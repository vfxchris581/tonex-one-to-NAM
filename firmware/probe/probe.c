/* TONEX ONE / ONE+ flash identification probe — runs from OCRAM after an NXP
 * SDP RAM boot. READ-ONLY with respect to flash:
 *
 *  - The FlexSPI LUT holds only read sequences (JEDEC ID 0x9F, SFDP 0x5A,
 *    fast read 0x0B, status 0x05/0x35/0x15). The table is checked at run time
 *    before it is loaded and read back after it is locked. No write-enable,
 *    program, erase or status-write opcode exists anywhere in this program.
 *  - The TX FIFO is never written; no AHB access to flash is made.
 *  - Only the FlexSPI clock, the IOMUXC clock gate, the seven FlexSPI A pins
 *    the boot ROM itself boots from, and the FlexSPI controller are touched.
 *
 * Results go to a mailbox in OCRAM; then the chip is handed back to the ROM's
 * USB serial downloader so the host can read them.
 */
#include <stdint.h>
#include "hw.h"

/* ---- addresses ---------------------------------------------------------- */
#define CCM_CSCMR1          0x400FC01Cu
#define CCM_CCGR4           0x400FC078u
#define CCM_CCGR6           0x400FC080u
#define MUX_SD_B1(n)        (0x401F81D4u + 4u * (n))
#define PAD_SD_B1(n)        (0x401F83C4u + 4u * (n))
#define FS                  0x402A8000u
#define FS_MCR0             (FS + 0x00u)
#define FS_INTR             (FS + 0x14u)
#define FS_LUTKEY           (FS + 0x18u)
#define FS_LUTCR            (FS + 0x1Cu)
#define FS_FLSHA1CR0        (FS + 0x60u)
#define FS_FLSHA2CR0        (FS + 0x64u)
#define FS_FLSHB1CR0        (FS + 0x68u)
#define FS_FLSHB2CR0        (FS + 0x6Cu)
#define FS_IPCR0            (FS + 0xA0u)
#define FS_IPCR1            (FS + 0xA4u)
#define FS_IPCMD            (FS + 0xB0u)
#define FS_IPRXFCR          (FS + 0xB8u)
#define FS_DLLACR           (FS + 0xC0u)
#define FS_STS0             (FS + 0xE0u)
#define FS_IPRXFSTS         (FS + 0xF0u)
#define FS_RFDR             (FS + 0x100u)
#define FS_LUT              (FS + 0x200u)

#define INTR_DONE  (1u << 0)
#define INTR_GE    (1u << 1)
#define INTR_ERR   (1u << 3)
#define INTR_RXWA  (1u << 5)
#define INTR_SEQTO (1u << 11)
#define RXFCR_VAL  (1u | (7u << 2))   /* clear RX FIFO, watermark 64 bytes */
#define TIMEOUT    2000000u

/* ---- LUT: read sequences only ------------------------------------------- */
#define OP_STOP   0x00u
#define OP_CMD    0x01u
#define OP_RADDR  0x02u
#define OP_READ   0x09u
#define OP_DUMMY  0x0Cu
#define INS(op, x)   (((uint32_t)(op) << 10) | (uint32_t)(x))   /* 1 pad */
#define PAIR(a, b)   ((uint32_t)(a) | ((uint32_t)(b) << 16))

enum { SEQ_JEDEC, SEQ_SFDP, SEQ_READ, SEQ_SR1, SEQ_SR2, SEQ_SR3, NSEQ };

static const uint32_t k_lut[NSEQ][4] = {
    [SEQ_JEDEC] = { PAIR(INS(OP_CMD, 0x9F), INS(OP_READ, 4)), 0, 0, 0 },
    [SEQ_SFDP]  = { PAIR(INS(OP_CMD, 0x5A), INS(OP_RADDR, 0x18)), PAIR(INS(OP_DUMMY, 8), INS(OP_READ, 4)), 0, 0 },
    [SEQ_READ]  = { PAIR(INS(OP_CMD, 0x0B), INS(OP_RADDR, 0x18)), PAIR(INS(OP_DUMMY, 8), INS(OP_READ, 4)), 0, 0 },
    [SEQ_SR1]   = { PAIR(INS(OP_CMD, 0x05), INS(OP_READ, 4)), 0, 0, 0 },
    [SEQ_SR2]   = { PAIR(INS(OP_CMD, 0x35), INS(OP_READ, 4)), 0, 0, 0 },
    [SEQ_SR3]   = { PAIR(INS(OP_CMD, 0x15), INS(OP_READ, 4)), 0, 0, 0 },
};
static const uint8_t k_allowed_flash_ops[] = { 0x9F, 0x5A, 0x0B, 0x05, 0x35, 0x15 };

int lut_is_read_only(void)
{
    for (unsigned s = 0; s < NSEQ; s++)
        for (unsigned w = 0; w < 4; w++)
            for (unsigned h = 0; h < 2; h++) {
                uint32_t ins = (k_lut[s][w] >> (16 * h)) & 0xFFFFu;
                uint32_t op = ins >> 10, x = ins & 0xFFu;
                if (op != OP_STOP && op != OP_CMD && op != OP_RADDR && op != OP_READ && op != OP_DUMMY)
                    return 0;
                if (op == OP_CMD) {
                    int ok = 0;
                    for (unsigned i = 0; i < sizeof k_allowed_flash_ops; i++)
                        ok |= (x == k_allowed_flash_ops[i]);
                    if (!ok)
                        return 0;
                }
            }
    return 1;
}

/* ---- mailbox layout (little-endian words) ------------------------------- */
#define MB_MAGIC      0x00u   /* 'TXPR' */
#define MB_VERSION    0x04u
#define MB_NONCE      0x08u
#define MB_STATUS     0x0Cu
#define MB_STAGE      0x10u
#define MB_JEDEC      0x14u
#define MB_SR         0x18u
#define MB_HEAD_CRC1  0x1Cu
#define MB_HEAD_CRC2  0x20u
#define MB_HEAD_LEN   0x24u
#define MB_SFDP_CRC1  0x28u
#define MB_SFDP_CRC2  0x2Cu
#define MB_PIN_MUX    0x30u   /* 7 words */
#define MB_PIN_PAD    0x4Cu   /* 7 words */
#define MB_CCGR4      0x68u
#define MB_CCGR6      0x6Cu
#define MB_CSCMR1     0x70u
#define MB_LAST_INTR  0x74u
#define MB_JEDEC2     0x78u
#define MB_HDR_CRC    0x7Cu   /* CRC32 of bytes 0x00..0x7B */
#define MB_SFDP       0x100u  /* 256 bytes */
#define MB_HEAD       0x200u  /* HEAD_LEN bytes */
#define HEAD_LEN      0x4000u

#define MAGIC 0x52505854u     /* "TXPR" */

enum {
    ST_RUNNING = 1, ST_OK = 0, ST_ERR_LUT = 2, ST_ERR_RESET = 3, ST_ERR_IDLE = 4,
    ST_ERR_CMD = 5, ST_ERR_TIMEOUT = 6, ST_ERR_JEDEC = 7, ST_ERR_LUTREAD = 8, ST_ERR_FIFO = 9
};

static void mb_w(uint32_t off, uint32_t v)
{
    uint8_t *m = mbox() + off;
    m[0] = (uint8_t)v; m[1] = (uint8_t)(v >> 8); m[2] = (uint8_t)(v >> 16); m[3] = (uint8_t)(v >> 24);
}

static uint32_t mb_r(uint32_t off)
{
    const uint8_t *m = mbox() + off;
    return (uint32_t)m[0] | ((uint32_t)m[1] << 8) | ((uint32_t)m[2] << 16) | ((uint32_t)m[3] << 24);
}

static uint32_t crc32_update(uint32_t crc, const uint8_t *p, uint32_t n)
{
    crc = ~crc;
    while (n--) {
        crc ^= *p++;
        for (int k = 0; k < 8; k++)
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    return ~crc;
}

/* ---- FlexSPI ------------------------------------------------------------ */
static uint32_t g_last_intr;

static int wait_idle(void)
{
    for (uint32_t t = 0; t < TIMEOUT; t++)
        if ((rd32(FS_STS0) & 3u) == 3u)
            return 0;
    return ST_ERR_IDLE;
}

static int ip_read(unsigned seq, uint32_t addr, uint8_t *dst, uint32_t size)
{
    int e = wait_idle();
    if (e)
        return e;
    wr32(FS_IPRXFCR, RXFCR_VAL);
    wr32(FS_INTR, INTR_DONE | INTR_GE | INTR_ERR | INTR_RXWA | INTR_SEQTO);
    wr32(FS_IPCR0, addr);
    wr32(FS_IPCR1, ((uint32_t)seq << 16) | size);
    wr32(FS_IPCMD, 1u);
    uint32_t t;
    for (t = 0; t < TIMEOUT; t++) {
        uint32_t st = rd32(FS_INTR);
        if (st & (INTR_ERR | INTR_GE | INTR_SEQTO)) {
            g_last_intr = st;
            return ST_ERR_CMD;
        }
        if (st & INTR_DONE)
            break;
    }
    if (t == TIMEOUT)
        return ST_ERR_TIMEOUT;
    for (t = 0; t < TIMEOUT; t++)                       /* FILL is in 8-byte units */
        if ((rd32(FS_IPRXFSTS) & 0xFFu) * 8u >= size)
            break;
    if (t == TIMEOUT)
        return ST_ERR_FIFO;
    for (uint32_t i = 0; i < size; i += 4) {
        uint32_t w = rd32(FS_RFDR + i);
        for (uint32_t b = 0; b < 4 && i + b < size; b++)
            dst[i + b] = (uint8_t)(w >> (8 * b));
    }
    wr32(FS_IPRXFCR, RXFCR_VAL);
    wr32(FS_INTR, INTR_DONE | INTR_RXWA);
    return 0;
}

static int read_range(unsigned seq, uint32_t addr, uint8_t *dst, uint32_t n)
{
    for (uint32_t done = 0; done < n; done += 64) {
        uint32_t k = (n - done) < 64 ? (n - done) : 64;
        int e = ip_read(seq, addr + done, dst + done, k);
        if (e)
            return e;
    }
    return 0;
}

static int flexspi_setup(void)
{
    /* FlexSPI root clock = pll3_sw_clk / 8 (USB PLL is running in SDP mode). */
    uint32_t g6 = rd32(CCM_CCGR6);
    wr32(CCM_CCGR6, g6 & ~(3u << 10));
    uint32_t c = rd32(CCM_CSCMR1);
    c = (c & ~((7u << 23) | (3u << 29))) | (7u << 23) | (1u << 29);
    wr32(CCM_CSCMR1, c);
    wr32(CCM_CCGR6, g6 | (3u << 10));
    uint32_t g4 = rd32(CCM_CCGR4);
    if (!((g4 >> 2) & 3u))
        wr32(CCM_CCGR4, g4 | (3u << 2));

    /* FlexSPI A on GPIO_SD_B1_05..11 (ALT1): DQS(SION), SS0, SCLK, DATA0..3. */
    for (uint32_t n = 5; n <= 11; n++) {
        mb_w(MB_PIN_MUX + 4u * (n - 5), rd32(MUX_SD_B1(n)));
        mb_w(MB_PIN_PAD + 4u * (n - 5), rd32(PAD_SD_B1(n)));
    }
    for (uint32_t n = 5; n <= 11; n++) {
        int pullup = (n == 6 || n == 10 || n == 11);      /* CS, /WP, /HOLD stay high */
        wr32(MUX_SD_B1(n), n == 5 ? 0x11u : 0x01u);
        wr32(PAD_SD_B1(n), pullup ? 0xB0F1u : 0x10F1u);
    }

    uint32_t m = rd32(FS_MCR0);
    if (m & 2u)
        wr32(FS_MCR0, m & ~2u);
    wr32(FS_MCR0, rd32(FS_MCR0) | 1u);
    uint32_t t;
    for (t = 0; t < TIMEOUT && (rd32(FS_MCR0) & 1u); t++)
        ;
    if (t == TIMEOUT)
        return ST_ERR_RESET;
    m = rd32(FS_MCR0);
    wr32(FS_MCR0, m | 2u);
    m = ((m | 2u) & ~(0x30u | 0x40u | 0x80u)) | (1u << 4);  /* RXCLKSRC = DQS loopback */
    wr32(FS_MCR0, m);
    wr32(FS_FLSHA1CR0, 0x10000u);                            /* 64 MB window, in KB */
    wr32(FS_FLSHA2CR0, 0);
    wr32(FS_FLSHB1CR0, 0);
    wr32(FS_FLSHB2CR0, 0);
    wr32(FS_DLLACR, 0x100u);
    wr32(FS_MCR0, m & ~2u);
    int e = wait_idle();
    if (e)
        return e;

    wr32(FS_LUTKEY, 0x5AF05AF0u);
    wr32(FS_LUTCR, 2u);
    for (unsigned s = 0; s < NSEQ; s++)
        for (unsigned w = 0; w < 4; w++)
            wr32(FS_LUT + 16u * s + 4u * w, k_lut[s][w]);
    wr32(FS_LUTKEY, 0x5AF05AF0u);
    wr32(FS_LUTCR, 1u);
    for (unsigned s = 0; s < NSEQ; s++)
        for (unsigned w = 0; w < 4; w++)
            if (rd32(FS_LUT + 16u * s + 4u * w) != k_lut[s][w])
                return ST_ERR_LUTREAD;
    return 0;
}

static int run(void)
{
    uint8_t b[4];
    int e;
    mb_w(MB_CCGR4, rd32(CCM_CCGR4));
    mb_w(MB_CCGR6, rd32(CCM_CCGR6));
    mb_w(MB_CSCMR1, rd32(CCM_CSCMR1));
    if (!lut_is_read_only())
        return ST_ERR_LUT;
    mb_w(MB_STAGE, 1);
    if ((e = flexspi_setup()))
        return e;

    mb_w(MB_STAGE, 2);
    if ((e = ip_read(SEQ_JEDEC, 0, b, 3)))
        return e;
    mb_w(MB_JEDEC, b[0] | (b[1] << 8) | (b[2] << 16));
    if ((e = ip_read(SEQ_JEDEC, 0, b, 3)))
        return e;
    mb_w(MB_JEDEC2, b[0] | (b[1] << 8) | (b[2] << 16));
    uint32_t j = mb_r(MB_JEDEC);
    if (j != mb_r(MB_JEDEC2) || j == 0 || j == 0xFFFFFFu)
        return ST_ERR_JEDEC;                     /* no flash answering: stop here */

    mb_w(MB_STAGE, 3);
    uint32_t sr = 0;
    for (unsigned i = 0; i < 3; i++) {
        if ((e = ip_read(SEQ_SR1 + i, 0, b, 1)))
            return e;
        sr |= (uint32_t)b[0] << (8 * i);
    }
    mb_w(MB_SR, sr);

    mb_w(MB_STAGE, 4);
    uint8_t *sf = mbox() + MB_SFDP, tmp[64];
    if ((e = read_range(SEQ_SFDP, 0, sf, 256)))
        return e;
    mb_w(MB_SFDP_CRC1, crc32_update(0, sf, 256));
    uint32_t crc2 = 0;
    for (uint32_t o = 0; o < 256; o += 64) {
        if ((e = ip_read(SEQ_SFDP, o, tmp, 64)))
            return e;
        crc2 = crc32_update(crc2, tmp, 64);
    }
    mb_w(MB_SFDP_CRC2, crc2);

    mb_w(MB_STAGE, 5);
    uint8_t *hd = mbox() + MB_HEAD;
    mb_w(MB_HEAD_LEN, HEAD_LEN);
    if ((e = read_range(SEQ_READ, 0, hd, HEAD_LEN)))
        return e;
    mb_w(MB_HEAD_CRC1, crc32_update(0, hd, HEAD_LEN));
    crc2 = 0;
    for (uint32_t o = 0; o < HEAD_LEN; o += 64) {   /* second, independent pass */
        if ((e = ip_read(SEQ_READ, o, tmp, 64)))
            return e;
        crc2 = crc32_update(crc2, tmp, 64);
    }
    mb_w(MB_HEAD_CRC2, crc2);
    mb_w(MB_STAGE, 6);
    return ST_OK;
}

void probe_main(void)
{
    uint8_t *m = mbox();
    uint32_t nonce = mb_r(MBOX_NONCE);
    for (uint32_t i = 0; i < 0x100u; i++)
        m[i] = 0;
    mb_w(MB_MAGIC, MAGIC);
    mb_w(MB_VERSION, 1);
    mb_w(MB_NONCE, nonce);
    mb_w(MB_STATUS, ST_RUNNING);
    int st = run();
    mb_w(MB_STATUS, (uint32_t)st);
    mb_w(MB_LAST_INTR, g_last_intr);
    mb_w(MB_HDR_CRC, crc32_update(0, m, MB_HDR_CRC));
}

/* ---- target-only: entry, cache clean, return to the ROM ------------------ */
#ifndef HOST_SIM
extern uint32_t __bss_start, __bss_end;

static void dcache_clean_all(void)
{
    if (!(rd32(0xE000ED14u) & (1u << 16)))        /* SCB->CCR.DC: D-cache off */
        return;
    wr32(0xE000ED84u, 0);                         /* CSSELR: L1 data cache */
    __asm__ volatile("dsb" ::: "memory");
    uint32_t ccsidr = rd32(0xE000ED80u);
    uint32_t sets = (ccsidr >> 13) & 0x7FFFu;
    do {
        uint32_t ways = (ccsidr >> 3) & 0x3FFu;
        do {
            wr32(0xE000EF6Cu, ((sets & 0x1FFu) << 5) | ((ways & 3u) << 30));  /* DCCSW */
        } while (ways--);
    } while (sets--);
    __asm__ volatile("dsb\nisb" ::: "memory");
}

static void back_to_rom_serial_downloader(void)
{
    wr32(0x402E0140u, rd32(0x402E0140u) & ~1u);   /* USB1_USBCMD.RS = 0: detach */
    for (volatile uint32_t i = 0; i < 40000000u; i++)
        ;
    for (uint32_t i = 0; i < 8u; i++) {
        wr32(0xE000E180u + 4u * i, 0xFFFFFFFFu);  /* NVIC_ICER */
        wr32(0xE000E280u + 4u * i, 0xFFFFFFFFu);  /* NVIC_ICPR */
    }
    wr32(0xE000E010u, 0);                         /* SysTick off */
    wr32(0xE000ED08u, 0x00200000u);               /* VTOR -> ROM vectors */
    __asm__ volatile("dsb\nisb" ::: "memory");
    /* ROM bootloader tree @0x0020001C: {version, copyright, runBootloader, ...} */
    const uint32_t *tree = *(const uint32_t *const *)0x0020001Cu;
    static uint32_t arg;
    if (tree && tree[2]) {
        arg = 0xEB110000u;                        /* tag 0xEB, serial downloader, USB */
        ((void (*)(void *))tree[2])(&arg);
    }
    wr32(0xE000ED0Cu, 0x05FA0004u);               /* fallback: system reset */
    for (;;)
        ;
}

void probe_entry_c(void)
{
    for (uint32_t *p = &__bss_start; p < &__bss_end; p++)
        *p = 0;
    probe_main();
    dcache_clean_all();
    back_to_rom_serial_downloader();
}

__attribute__((naked, noreturn, section(".text.entry")))
void probe_entry(void)
{
    __asm__ volatile(
        "cpsid i            \n"
        "ldr r0, =0x2023FF00\n"   /* stack in OCRAM2, above image, below mailbox */
        "msr msp, r0        \n"
        "bl probe_entry_c   \n"
        "b .                \n");
}

/* gcc may emit these for struct/array init */
void *memset(void *d, int c, unsigned n) { uint8_t *p = d; while (n--) *p++ = (uint8_t)c; return d; }
void *memcpy(void *d, const void *s, unsigned n) { uint8_t *p = d; const uint8_t *q = s; while (n--) *p++ = *q++; return d; }
#endif
