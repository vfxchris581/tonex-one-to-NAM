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
static uint8_t flash[64 * 1024], sfdp[256];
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

static int allowed(uint32_t a)
{
    if (a == 0x400FC01Cu || a == 0x400FC078u || a == 0x400FC080u) return 1;
    for (uint32_t n = 5; n <= 11; n++)
        if (a == 0x401F81D4u + 4 * n || a == 0x401F83C4u + 4 * n) return 1;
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
    uint8_t op = w0 & 0xFF;
    memset(fifo, 0, sizeof fifo);
    if (size > 64) die("IP read larger than 64 bytes", size);
    switch (op) {
    case 0x9F: fifo[0] = 0xEF; fifo[1] = 0x40; fifo[2] = 0x18; break;
    case 0x5A: memcpy(fifo, sfdp + addr, size); break;
    case 0x0B: memcpy(fifo, flash + addr, size); break;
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

int main(int argc, char **argv)
{
    if (argc < 2) return 2;
    *slot(0x400FC078u) = 0xFFFFFFF3u;   /* IOMUXC gated, like the ONE+ ROM */
    *slot(0x400FC080u) = 0xFFFFF3FFu;   /* FlexSPI gated */
    *slot(0x400FC01Cu) = 0x04900000u;
    *slot(FS + 0x00u) = 0xFFFF80C2u;
    *slot(FS + 0xE0u) = 3u;
    memset(flash, 0xFF, sizeof flash);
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
    probe_main();
    FILE *f = fopen(argv[1], "wb");
    fwrite(g_mbox, 1, sizeof g_mbox, f);
    fclose(f);
    fprintf(stderr, "sim: %lu register writes, all inside allow-list\n", n_writes);
    return 0;
}
