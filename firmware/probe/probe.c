/* TONEX ONE / ONE+ flash identification probe — runs from OCRAM after an NXP
 * SDP RAM boot. READ-ONLY with respect to flash:
 *
 *  - The FlexSPI LUT holds only read sequences (JEDEC ID 0x9F, SFDP 0x5A,
 *    fast read 0x0B, status 0x05/0x35/0x15). The table is checked at run time
 *    before it is loaded and read back after it is locked. No write-enable,
 *    program, erase or status-write opcode exists anywhere in this program.
 *  - The TX FIFO is never written; no AHB access to flash is made.
 *  - FlexSPI pins, clock and controller are set up by the boot ROM's own
 *    flexspi_nor get_config/init (the routine it runs at every power-up; it
 *    picks the pin group from the eFuses). Its quad-mode setting is left at
 *    "not configured", so it writes nothing to the flash. Then all 16 LUT
 *    slots are overwritten with the read-only table / empty and verified.
 *    The probe itself writes only the IOMUXC clock gate and FlexSPI registers.
 *
 * Results go to a mailbox in OCRAM; then the chip is handed back to the ROM's
 * USB serial downloader so the host can read them.
 */
#include <stdint.h>
#include "hw.h"

/* ---- NXP RT106x ROM API (tree pointer at 0x0020001C) --------------------
 * Layout as used on real RT106x ROMs by OpenRig (MIT). Only get_config, init,
 * and the version fields are used here; program/erase are never called. */
typedef struct { uint32_t words[128]; } rom_nor_cfg_t;          /* flexspi_nor_config_t, 512 B */
typedef struct { uint32_t option0, option1; } rom_nor_opt_t;
typedef struct {
    uint32_t version;
    int32_t (*init)(uint32_t inst, rom_nor_cfg_t *cfg);
    void *program, *erase_all, *erase, *read, *clear_cache, *xfer, *update_lut;
    int32_t (*get_config)(uint32_t inst, rom_nor_cfg_t *cfg, rom_nor_opt_t *opt);
} rom_nor_api_t;
typedef struct {
    uint32_t version;
    const char *copyright;
    void (*runBootloader)(void *arg);
    const uint32_t *reserved0;
    const rom_nor_api_t *flexspiNorDriver;
} rom_tree_t;

#ifdef HOST_SIM
const void *sim_rom_tree(void);
#define ROM_TREE() ((const rom_tree_t *)sim_rom_tree())
#define ROM_FN_OK(p) ((p) != 0)
#else
#define ROM_TREE() (*(const rom_tree_t *const *)0x0020001Cu)
/* ROM occupies 0x0020_0000..0x0021_FFFF; Thumb code addresses are odd. */
#define ROM_FN_OK(p) ((uint32_t)(p) >= 0x00200000u && (uint32_t)(p) < 0x00220000u && ((uint32_t)(p) & 1u))
#endif

/* ---- addresses ---------------------------------------------------------- */
#define CCM_CSCMR1          0x400FC01Cu
#define CCM_CCGR4           0x400FC078u
#define CCM_CCGR6           0x400FC080u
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

#ifndef PROBE_AS_LIBRARY   /* writer.c reuses this file with its own LUT and main */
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

#endif

/* ---- mailbox layout (little-endian words) ------------------------------- */
#define MB_MAGIC      0x00u   /* 'TXPR' */
#define MB_VERSION    0x04u
#define MB_NONCE      0x08u
#define MB_STATUS     0x0Cu
#define MB_STAGE      0x10u
#define MB_JEDEC      0x14u
#define MB_SR         0x18u
#define MB_DATA_CRC1  0x1Cu
#define MB_DATA_CRC2  0x20u
#define MB_DATA_LEN   0x24u
#define MB_SFDP_CRC1  0x28u
#define MB_SFDP_CRC2  0x2Cu
#define MB_PIN_MUX    0x30u   /* 7 words */
#define MB_PIN_PAD    0x4Cu   /* 7 words */
#define MB_CCGR4      0x68u
#define MB_CCGR6      0x6Cu
#define MB_CSCMR1     0x70u
#define MB_LAST_INTR  0x74u
#define MB_JEDEC2     0x78u
#define MB_ROM_VER    0x80u
#define MB_DRV_VER    0x84u
#define MB_OPTION     0x88u
#define MB_RC_GETCFG  0x8Cu
#define MB_RC_INIT    0x90u
#define MB_MCR0_ROM   0x94u   /* MCR0 as the ROM left it */
#define MB_CFG_RSCS   0x98u   /* config: readSampleClkSrc */
#define MB_CFG_A1SIZE 0x9Cu   /* config: sflashA1Size */
#define MB_CFG_FREQ   0xA0u   /* config: serialClkFreq */
#define MB_DATA_START 0xA4u
#define MB_MISMATCH   0xA8u   /* 64-byte chunks that differed between the two flash passes */
#define MB_HDR_CRC    0xFCu   /* CRC32 of bytes 0x00..0xFB */
#define MB_MUX_BEFORE 0x0200u /* IOMUXC SW_MUX_CTL 0x401F8014..0x401F8200, 124 words */
#define MB_MUX_AFTER  0x0400u
#define MUX_FIRST     0x401F8014u
#define MUX_COUNT     124u
#define MB_SFDP       0x100u  /* 256 bytes */
#define MB_DATA       0x1000u /* the flash window */
#define DATA_MAX      0x20000u
#define FLASH_LIMIT   0x1000000u

#define MAGIC 0x52505854u     /* "TXPR" */

enum {
    ST_RUNNING = 1, ST_OK = 0, ST_ERR_LUT = 2, ST_ERR_RESET = 3, ST_ERR_IDLE = 4,
    ST_ERR_CMD = 5, ST_ERR_TIMEOUT = 6, ST_ERR_JEDEC = 7, ST_ERR_LUTREAD = 8, ST_ERR_FIFO = 9,
    ST_ERR_ROMAPI = 10, ST_ERR_ROMINIT = 11, ST_ERR_PARAM = 12, ST_ERR_MISMATCH = 13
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

static rom_nor_cfg_t g_cfg;

/* Let the boot ROM configure FlexSPI exactly as it does at power-up: it picks
 * the pin group (primary/secondary) and flash settings from the eFuses.
 * Quad-mode setting 0 in option0 = "not configured": the ROM writes no flash
 * status register. Afterwards the whole LUT is replaced by read-only sequences. */
static int rom_flexspi_init(void)
{
    const rom_tree_t *tree = ROM_TREE();
    if (!tree || !tree->flexspiNorDriver)
        return ST_ERR_ROMAPI;
    const rom_nor_api_t *api = tree->flexspiNorDriver;
    mb_w(MB_ROM_VER, tree->version);
    mb_w(MB_DRV_VER, api->version);
    if (!ROM_FN_OK(api->get_config) || !ROM_FN_OK(api->init))
        return ST_ERR_ROMAPI;
    static const uint32_t opts[2] = { 0xC0000001u, 0xC0000000u };  /* SFDP probe, 30 MHz; default */
    for (unsigned i = 0; i < 2; i++) {
        for (unsigned k = 0; k < 128; k++)
            g_cfg.words[k] = 0;
        rom_nor_opt_t opt = { opts[i], 0 };
        int32_t rc = api->get_config(0, &g_cfg, &opt);
        mb_w(MB_OPTION, opts[i]);
        mb_w(MB_RC_GETCFG, (uint32_t)rc);
        if (rc != 0)
            continue;
        rc = api->init(0, &g_cfg);
        mb_w(MB_RC_INIT, (uint32_t)rc);
        if (rc == 0) {
            mb_w(MB_CFG_RSCS, g_cfg.words[3] & 0xFFu);          /* byte 0x0C */
            mb_w(MB_CFG_A1SIZE, g_cfg.words[20]);               /* byte 0x50 */
            mb_w(MB_CFG_FREQ, (g_cfg.words[17] >> 16) & 0xFFu); /* byte 0x46 */
            return 0;
        }
    }
    return ST_ERR_ROMINIT;
}

#ifndef PROBE_AS_LIBRARY
static int lut_replace_all(void)
{
    int e = wait_idle();
    if (e)
        return e;
    /* IP RX FIFO must be read through RFDR, not the AHB window. */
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
    for (unsigned s2 = 0; s2 < 16; s2++)
        for (unsigned w = 0; w < 4; w++)
            wr32(FS_LUT + 16u * s2 + 4u * w, s2 < NSEQ ? k_lut[s2][w] : 0u);
    wr32(FS_LUTKEY, 0x5AF05AF0u);
    wr32(FS_LUTCR, 1u);
    for (unsigned s2 = 0; s2 < 16; s2++)          /* every slot: ours, or empty */
        for (unsigned w = 0; w < 4; w++)
            if (rd32(FS_LUT + 16u * s2 + 4u * w) != (s2 < NSEQ ? k_lut[s2][w] : 0u))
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
    uint32_t g4 = rd32(CCM_CCGR4);                  /* IOMUXC clock, for the snapshot */
    if (!((g4 >> 2) & 3u))
        wr32(CCM_CCGR4, g4 | (3u << 2));
    for (uint32_t i = 0; i < MUX_COUNT; i++)
        mb_w(MB_MUX_BEFORE + 4u * i, rd32(MUX_FIRST + 4u * i));
    if ((e = rom_flexspi_init()))
        return e;
    for (uint32_t i = 0; i < MUX_COUNT; i++)
        mb_w(MB_MUX_AFTER + 4u * i, rd32(MUX_FIRST + 4u * i));
    if ((e = lut_replace_all()))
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
    uint32_t start = mb_r(MBOX_START), len = mb_r(MBOX_LEN);
    mb_w(MB_DATA_START, start);
    mb_w(MB_DATA_LEN, len);
    if (len == 0 || len > DATA_MAX || (len & 63u) || (start & 63u) || start >= FLASH_LIMIT ||
        len > FLASH_LIMIT - start)
        return ST_ERR_PARAM;
    uint8_t *d = mbox() + MB_DATA;
    if ((e = read_range(SEQ_READ, start, d, len)))
        return e;
    mb_w(MB_DATA_CRC1, crc32_update(0, d, len));
    crc2 = 0;
    uint32_t mism = 0;
    for (uint32_t o = 0; o < len; o += 64) {         /* second, independent flash pass */
        if ((e = ip_read(SEQ_READ, start + o, tmp, 64)))
            return e;
        crc2 = crc32_update(crc2, tmp, 64);
        for (unsigned k = 0; k < 64; k++)
            if (tmp[k] != d[o + k]) {
                mism++;
                break;
            }
    }
    mb_w(MB_DATA_CRC2, crc2);
    mb_w(MB_MISMATCH, mism);
    if (mism)
        return ST_ERR_MISMATCH;
    mb_w(MB_STAGE, 6);
    return ST_OK;
}

void probe_main(void)
{
    uint8_t *m = mbox();
    uint32_t nonce = mb_r(MBOX_NONCE);
    for (uint32_t i = 0; i < 0x100u; i++)
        m[i] = 0;
    for (uint32_t i = MB_MUX_BEFORE; i < MB_MUX_AFTER + 4u * MUX_COUNT; i++)
        m[i] = 0;   /* params at 0x0F00 are left as the host wrote them */
    mb_w(MB_MAGIC, MAGIC);
    mb_w(MB_VERSION, 3);
    mb_w(MB_NONCE, nonce);
    mb_w(MB_STATUS, ST_RUNNING);
    int st = run();
    mb_w(MB_STATUS, (uint32_t)st);
    mb_w(MB_LAST_INTR, g_last_intr);
    mb_w(MB_HDR_CRC, crc32_update(0, m, MB_HDR_CRC));
}

#endif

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
