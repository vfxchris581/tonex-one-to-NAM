/* Host simulator for probe.c: RT106x registers touched by the probe, a FlexSPI
 * IP-command model and a W25Q128JV. Aborts if the probe writes to any address
 * outside the allow-list or makes the flash see anything but a read command.
 * Usage: probe_sim <mailbox-out.bin> [nonce] */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "hw.h"

void probe_main(void);
int lut_is_read_only(void);

#define FS 0x402A8000u
static uint32_t regs_a[0x1000], regs_v[0x1000];
static int nregs;
static uint8_t g_mbox[MBOX_SIZE];
static uint8_t flash[16u << 20], sfdp[256];
static uint8_t fifo[128];
static uint32_t lutcr_locked;
static unsigned long n_writes;

static uint32_t *slot(uint32_t a)
{
    for (int i = 0; i < nregs; i++)
        if (regs_a[i] == a)
            return &regs_v[i];
    regs_a[nregs] = a;
    regs_v[nregs] = 0;
    return &regs_v[nregs++];
}

static void die(const char *m, uint32_t a)
{
    fprintf(stderr, "SIM FAIL: %s 0x%08x\n", m, a);
    exit(3);
}

/* What the PROBE may write (the simulated ROM routine below is not ours and
 * writes through raw_set): the IOMUXC clock gate and the FlexSPI controller. */
static int allowed(uint32_t a)
{
    if (a == 0x400FC078u) return 1;
    if (a >= FS + 0x180u && a < FS + 0x200u) return 0;   /* TX FIFO */
    return a >= FS && a < FS + 0x400u;
}

static void check_gates(uint32_t a)
{
    if (a >= 0x401F8000u && a < 0x401FC000u && !((*slot(0x400FC078u) >> 2) & 3)) die("IOMUXC access while unclocked", a);
    if (a >= FS && a < FS + 0x400u && !((*slot(0x400FC080u) >> 10) & 3)) die("FlexSPI access while unclocked", a);
}

uint8_t *mbox(void) { return g_mbox; }

uint32_t rd32(uint32_t a)
{
    check_gates(a);
    if (a >= FS + 0x100u && a < FS + 0x180u) {
        uint32_t o = a - (FS + 0x100u), w;
        memcpy(&w, fifo + o, 4);
        return w;
    }
    return *slot(a);
}

static void run_ip(void)
{
    if (!lutcr_locked) die("IP command with LUT unlocked", 0);
    uint32_t ipcr1 = *slot(FS + 0xA4u), addr = *slot(FS + 0xA0u);
    uint32_t seq = (ipcr1 >> 16) & 0xF, size = ipcr1 & 0xFFFF;
    uint32_t w0 = *slot(FS + 0x200u + 16 * seq);
    if (((w0 >> 10) & 0x3F) != 1) die("sequence does not start with CMD_SDR", w0);
    if (*slot(FS + 0x00u) & 0xC0u) die("IP read with ARDFEN/ATDFEN still set", *slot(FS));
    uint8_t op = w0 & 0xFF;
    memset(fifo, 0, sizeof fifo);
    if (size > 64) die("IP read larger than 64 bytes", size);
    switch (op) {
    case 0x9F: fifo[0] = 0xEF; fifo[1] = 0x40; fifo[2] = 0x18; break;
    case 0x5A: memcpy(fifo, sfdp + addr, size); break;
    case 0x0B: if (addr + size > sizeof flash) die("read past end of flash", addr); memcpy(fifo, flash + addr, size); break;
    case 0x05: fifo[0] = 0x00; break;
    case 0x35: fifo[0] = 0x02; break;
    case 0x15: fifo[0] = 0x60; break;
    default: die("flash received non-read opcode", op);
    }
    *slot(FS + 0xF0u) = (size + 7) / 8;              /* IPRXFSTS.FILL */
    *slot(FS + 0x14u) |= 1u | (1u << 5);
}

void wr32(uint32_t a, uint32_t v)
{
    check_gates(a);
    if (!allowed(a)) die("write outside allow-list", a);
    n_writes++;
    uint32_t o = a - FS;
    if (a >= FS && o == 0x00u) v &= ~1u;                       /* SWRESET self-clears */
    if (a >= FS && o == 0x14u) { *slot(a) &= ~v; return; }     /* INTR w1c */
    if (a >= FS && o == 0x1Cu) lutcr_locked = v & 1u;
    if (a >= FS && o == 0xB8u && (v & 1u)) { memset(fifo, 0, sizeof fifo); *slot(FS + 0xF0u) = 0; v &= ~1u; }
    *slot(a) = v;
    if (a >= FS && o == 0xB0u && (v & 1u)) run_ip();
}

static void put32(uint8_t *p, uint32_t v) { memcpy(p, &v, 4); }

/* ---- simulated boot-ROM flexspi_nor driver ------------------------------
 * Behaves like a real one in the ways that matter for safety: it routes the
 * SECONDARY pin group, leaves ARDFEN/ATDFEN set and loads write/erase
 * sequences into the LUT. The probe must cope with all three. */
typedef struct { uint32_t words[128]; } cfg_t;
typedef struct { uint32_t option0, option1; } opt_t;
static void raw_set(uint32_t a, uint32_t v) { *slot(a) = v; }
static uint32_t ins(uint32_t op, uint32_t x) { return (op << 10) | x; }

static int32_t sim_get_config(uint32_t inst, cfg_t *cfg, opt_t *opt)
{
    if (inst != 0 || (opt->option0 >> 28) != 0xC) return 1;
    if ((opt->option0 >> 8) & 0xF) die("get_config asked to configure quad mode (would write SR)", opt->option0);
    cfg->words[0] = 0x42464346u;                    /* "FCFB" */
    cfg->words[3] = 1u;                             /* readSampleClkSrc = DQS loopback */
    cfg->words[17] = 1u << 16;                      /* serialClkFreq = 30 MHz */
    cfg->words[20] = 16u << 20;                     /* sflashA1Size */
    return 0;
}

static int32_t sim_init(uint32_t inst, cfg_t *cfg)
{
    if (inst != 0 || cfg->words[0] != 0x42464346u) return 1;
    raw_set(0x400FC080u, *slot(0x400FC080u) | (3u << 10));      /* FlexSPI clock on */
    for (uint32_t n = 0; n < 6; n++) raw_set(0x401F81BCu + 4 * n, 0x01u);  /* "secondary" group */
    raw_set(FS + 0x00u, 0xFFFF80C0u | (1u << 4));               /* enabled, ARDFEN+ATDFEN set */
    raw_set(FS + 0xE0u, 3u);
    /* ROM-style LUT: read, write-enable, erase, program - the probe must remove these */
    raw_set(FS + 0x200u + 16 * 0, ins(1, 0xEB) | (ins(2, 0x18) << 16));
    raw_set(FS + 0x200u + 16 * 3, ins(1, 0x06));
    raw_set(FS + 0x200u + 16 * 5, ins(1, 0x20) | (ins(2, 0x18) << 16));
    raw_set(FS + 0x200u + 16 * 9, ins(1, 0x02) | (ins(2, 0x18) << 16));
    raw_set(FS + 0x200u + 16 * 11, ins(1, 0x60));
    lutcr_locked = 1;
    return 0;
}

static struct { uint32_t version; int32_t (*init)(uint32_t, cfg_t *); void *p[7];
                int32_t (*get_config)(uint32_t, cfg_t *, opt_t *); } g_api =
    { 0x00010000u, sim_init, {0}, sim_get_config };
static struct { uint32_t version; const char *c; void *run; const uint32_t *r; const void *drv; } g_tree =
    { 0x4B010400u, "sim", 0, 0, &g_api };
const void *sim_rom_tree(void) { return &g_tree; }

int main(int argc, char **argv)
{
    if (argc < 2) return 2;
    *slot(0x400FC078u) = 0xFFFFFFF3u;   /* IOMUXC gated, like the ONE+ ROM */
    *slot(0x400FC080u) = 0xFFFFF3FFu;   /* FlexSPI gated */
    *slot(0x400FC01Cu) = 0x04900000u;
    { uint32_t x = 2463534242u; for (uint32_t i = 0; i < sizeof flash; i += 4) { x ^= x << 13; x ^= x >> 17; x ^= x << 5; memcpy(flash + i, &x, 4); } }
    memset(flash, 0xFF, 0x2000);
    memcpy(flash, "FCFB", 4);
    put32(flash + 0x50, 16u << 20);
    uint32_t ivt[11] = {0x412000D1u, 0x60002401u, 0, 0, 0x60001020u, 0x60001000u, 0, 0, 0x60000000u, 0x100000u, 0};
    for (int i = 0; i < 11; i++) put32(flash + 0x1000 + 4 * i, ivt[i]);
    put32(flash + 0x2000, 0x20280000u);
    put32(flash + 0x2004, 0x60002401u);
    srand(1);
    static const uint16_t thumb[] = {0x4770, 0xB510, 0xBD10, 0x2000, 0x6800, 0x4B02};
    for (int i = 0x2008; i < 0x4000; i += 2) { uint16_t t = thumb[rand() % 6]; memcpy(flash + i, &t, 2); }
    memset(sfdp, 0xFF, sizeof sfdp);
    memcpy(sfdp, "SFDP\x06\x01\x00\xff", 8);
    uint8_t ph[8] = {0x00, 0x06, 0x01, 0x10, 0x80, 0x00, 0x00, 0xFF};
    memcpy(sfdp + 8, ph, 8);
    put32(sfdp + 0x84, 0x07FFFFFFu);

    if (!lut_is_read_only()) { fprintf(stderr, "LUT not read-only\n"); return 4; }
    put32(g_mbox + MBOX_NONCE, argc > 2 ? (uint32_t)strtoul(argv[2], 0, 0) : 0x12345678u);
    put32(g_mbox + MBOX_START, argc > 3 ? (uint32_t)strtoul(argv[3], 0, 0) : 0);
    put32(g_mbox + MBOX_LEN, argc > 4 ? (uint32_t)strtoul(argv[4], 0, 0) : 0x4000u);
    if (getenv("SIM_FLASH_OUT")) { FILE *g = fopen(getenv("SIM_FLASH_OUT"), "wb"); fwrite(flash, 1, sizeof flash, g); fclose(g); }
    probe_main();
    for (uint32_t i = 0; i < 64; i++) {             /* whole LUT must now be read-only */
        uint32_t w = *slot(FS + 0x200u + 4 * i);
        for (int h = 0; h < 2; h++) {
            uint32_t in = (w >> (16 * h)) & 0xFFFF, op = in >> 10, x = in & 0xFF;
            if (op == 1 && x != 0x9F && x != 0x5A && x != 0x0B && x != 0x05 && x != 0x35 && x != 0x15)
                die("LUT still holds non-read command after probe", x);
        }
    }
    FILE *f = fopen(argv[1], "wb");
    fwrite(g_mbox, 1, sizeof g_mbox, f);
    fclose(f);
    if (getenv("SIM_VERBOSE")) fprintf(stderr, "sim: %lu register writes, all inside allow-list\n", n_writes);
    return 0;
}
