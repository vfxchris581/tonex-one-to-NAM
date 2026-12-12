#!/usr/bin/env python3
"""
TONEX ONE / ONE+ flash identification probe (Phase 0, READ-ONLY flash access).

Runs on your computer. Nothing of ours runs on the pedal: the script drives the
i.MX RT106x FlexSPI controller register-by-register through the chip's mask-ROM
serial downloader (SDP read-register / write-register), the same connection
used by rom_probe.py.

Safety design
  * The FlexSPI command table (LUT) is built only from READ opcodes:
      0x9F JEDEC ID, 0x5A SFDP, 0x0B fast read, 0x05/0x35/0x15 status reads.
    The script refuses to run if any other opcode appears. With no write-enable
    (0x06), program (0x02) or erase (0x20/0x52/0xD8/0xC7) in the table, the
    controller has no way to change the flash.
  * Register writes are only allowed to an explicit allow-list: the FlexSPI
    clock gate/mux, the 7 FlexSPI pin mux/pad registers (the pins the boot ROM
    itself uses to boot from this flash), and the FlexSPI controller. Any other
    write aborts. Every write is logged in the report.
  * The TX data FIFO is never written.
  * Everything is read twice and compared.
  * Unplugging the pedal undoes every register change.

Usage (pedal in recovery mode, 1fc9:0135):
    ~/nxp-tools/bin/python flash_id_probe.py
Outputs:
    ~/tonex-flash-probe.json   report (safe to share)
    ~/tonex-flash-head.bin     first 16 KB of flash (IK's code - keep private)
Test without hardware:
    python3 flash_id_probe.py --simulate
"""
import json
import math
import os
import sys
import time

# ----------------------------------------------------------------- addresses
SRC_SBMR2 = 0x400F801C
CCM_CSCMR1 = 0x400FC01C
CCM_CCGR4 = 0x400FC078   # CG1 [3:2] = IOMUXC clock gate
CCM_CCGR6 = 0x400FC080   # CG5 [11:10] = FlexSPI clock gate
CCM_ANALOG_PLL_USB1 = 0x400D8010
IOMUXC_MUX_SD_B1 = 0x401F81D4   # + 4*n
IOMUXC_PAD_SD_B1 = 0x401F83C4   # + 4*n
FLEXSPI = 0x402A8000
MCR0, MCR2, AHBCR = 0x00, 0x08, 0x0C
INTR, LUTKEY, LUTCR = 0x14, 0x18, 0x1C
FLSHA1CR0, FLSHA2CR0, FLSHB1CR0, FLSHB2CR0 = 0x60, 0x64, 0x68, 0x6C
IPCR0, IPCR1, IPCMD, IPRXFCR = 0xA0, 0xA4, 0xB0, 0xB8
DLLACR, STS0, IPRXFSTS = 0xC0, 0xE0, 0xF0
RFDR, TFDR, LUT = 0x100, 0x180, 0x200

INTR_DONE, INTR_GE, INTR_ERR, INTR_RXWA, INTR_SEQTO = 1 << 0, 1 << 1, 1 << 3, 1 << 5, 1 << 11

# FlexSPI A pins (GPIO_SD_B1_05..11, ALT1): DQS, SS0_B, SCLK, DATA0..3.
FLEXSPI_PINS = {5: "DQS", 6: "SS0_B", 7: "SCLK", 8: "DATA0", 9: "DATA1", 10: "DATA2", 11: "DATA3"}
PAD_DEFAULT = 0x10F1   # keeper, speed 200 MHz, DSE R0/6, fast slew (NXP EVK value)
PAD_PULLUP = 0xB0F1    # same + 100k pull-up: CS, /WP (DATA2), /HOLD (DATA3) stay high

# ----------------------------------------------------------------- LUT (read-only)
CMD_SDR, RADDR_SDR, DUMMY_SDR, READ_SDR, STOP = 0x01, 0x02, 0x0C, 0x09, 0x00
ALLOWED_FLASH_OPCODES = {0x9F, 0x5A, 0x0B, 0x05, 0x35, 0x15}
SEQ_JEDEC, SEQ_SFDP, SEQ_READ, SEQ_SR1, SEQ_SR2, SEQ_SR3 = 0, 1, 2, 3, 4, 5


def ins(op, operand, pads=0):
    return (op << 10) | (pads << 8) | operand


def seq_words(instrs):
    instrs = list(instrs) + [ins(STOP, 0)] * (8 - len(instrs))
    return [instrs[i] | (instrs[i + 1] << 16) for i in range(0, 8, 2)]


LUT_SEQS = {
    SEQ_JEDEC: [ins(CMD_SDR, 0x9F), ins(READ_SDR, 0x04)],
    SEQ_SFDP: [ins(CMD_SDR, 0x5A), ins(RADDR_SDR, 0x18), ins(DUMMY_SDR, 8), ins(READ_SDR, 0x04)],
    SEQ_READ: [ins(CMD_SDR, 0x0B), ins(RADDR_SDR, 0x18), ins(DUMMY_SDR, 8), ins(READ_SDR, 0x04)],
    SEQ_SR1: [ins(CMD_SDR, 0x05), ins(READ_SDR, 0x04)],
    SEQ_SR2: [ins(CMD_SDR, 0x35), ins(READ_SDR, 0x04)],
    SEQ_SR3: [ins(CMD_SDR, 0x15), ins(READ_SDR, 0x04)],
}


def verify_lut_read_only():
    allowed_ops = {CMD_SDR, RADDR_SDR, DUMMY_SDR, READ_SDR, STOP}
    for seq, instrs in LUT_SEQS.items():
        for i in instrs:
            op, operand = i >> 10, i & 0xFF
            if op not in allowed_ops:
                raise SystemExit("SAFETY: LUT seq %d uses FlexSPI opcode 0x%02x" % (seq, op))
            if op == CMD_SDR and operand not in ALLOWED_FLASH_OPCODES:
                raise SystemExit("SAFETY: LUT seq %d sends flash command 0x%02x" % (seq, operand))


# ----------------------------------------------------------------- write allow-list
def write_allowed(addr):
    if addr in (CCM_CSCMR1, CCM_CCGR4, CCM_CCGR6):
        return True
    for n in FLEXSPI_PINS:
        if addr in (IOMUXC_MUX_SD_B1 + 4 * n, IOMUXC_PAD_SD_B1 + 4 * n):
            return True
    if FLEXSPI + TFDR <= addr < FLEXSPI + TFDR + 0x80:
        return False  # never write TX data
    return FLEXSPI <= addr < FLEXSPI + 0x400


# ----------------------------------------------------------------- device backends
class SdpDev:
    def __init__(self):
        try:
            from spsdk.sdp.sdp import SDP
            from spsdk.sdp.interfaces.usb import SdpUSBInterface
        except Exception as e:  # pragma: no cover
            raise SystemExit("Cannot import spsdk (%s). Run with ~/nxp-tools/bin/python" % e)
        self._SDP, self._If = SDP, SdpUSBInterface
        self.open()

    def open(self):
        # 10 s like the sdphost command line (the library default is only 2 s).
        devs = self._If.scan(device_id="0x1fc9:0x0135", timeout=10000)
        if not devs:
            raise SystemExit("Pedal not found in recovery mode. Replug with the footswitch held.")
        self.sdp = self._SDP(devs[0], cmd_exception=True)
        self.sdp.open()

    def reopen(self):
        try:
            self.sdp.close()
        except Exception:
            pass
        time.sleep(1.0)
        self.open()

    def rbytes(self, addr, n):
        try:
            d = self.sdp.read_safe(addr, n)
        except Exception as e:
            raise IOError("read 0x%08x: %s" % (addr, e))
        if d is None or len(d) < n:
            raise IOError("read 0x%08x failed" % addr)
        return bytes(d[:n])

    def w32(self, addr, val):
        try:
            ok = self.sdp.write_safe(addr, val)
        except Exception as e:
            raise IOError("write 0x%08x: %s" % (addr, e))
        if not ok:
            raise IOError("write 0x%08x failed" % addr)

    def close(self):
        self.sdp.close()


class SimDev:
    """Register-level model of the bits of an RT106x this script touches,
    with a W25Q128JV attached. Used for --simulate testing only."""

    def __init__(self):
        self.r = {SRC_SBMR2: 0x01000001, CCM_ANALOG_PLL_USB1: 0x80003040,
                  CCM_CSCMR1: 0x04900000, CCM_CCGR6: 0xFFFFF3FF, CCM_CCGR4: 0xFFFFFFF3,
                  FLEXSPI + MCR0: 0xFFFF80C2, FLEXSPI + DLLACR: 0x100, FLEXSPI + STS0: 0x3}
        flash = bytearray(b"\xff" * (64 << 10))
        flash[0:4] = b"FCFB"
        flash[0x50:0x54] = (16 << 20).to_bytes(4, "little")
        # IVT: header, entry, reserved1, dcd, boot_data, self, csf, reserved2; then boot data
        ivt = [0x412000D1, 0x60002401, 0, 0, 0x60001020, 0x60001000, 0, 0,
               0x60000000, 0x00100000, 0]
        for i, w in enumerate(ivt):
            flash[0x1000 + 4 * i:0x1004 + 4 * i] = w.to_bytes(4, "little")
        flash[0x2000:0x2004] = (0x20280000).to_bytes(4, "little")
        flash[0x2004:0x2008] = (0x60002401).to_bytes(4, "little")
        import random
        rnd = random.Random(1)
        for i in range(0x2008, 0x4000, 2):  # code-like: thumb-ish, low entropy
            flash[i:i + 2] = rnd.choice([0x4770, 0xB510, 0xBD10, 0x2000, 0x6800, 0x4B02]).to_bytes(2, "little")
        self.flash = flash
        sfdp = bytearray(b"\xff" * 0x100)
        sfdp[0:8] = b"SFDP\x06\x01\x00\xff"
        sfdp[8:16] = bytes([0x00, 0x06, 0x01, 0x10, 0x80, 0x00, 0x00, 0xFF])
        sfdp[0x84:0x88] = (0x07FFFFFF).to_bytes(4, "little")
        self.sfdp = sfdp
        self.fifo = b""
        self.writes = 0

    def _gate_check(self, addr):
        if 0x401F8000 <= addr < 0x401FC000 and not (self.r[CCM_CCGR4] >> 2) & 3:
            raise IOError("SDP: Connection issue -> Timeout Error (IOMUXC unclocked)")
        if FLEXSPI <= addr < FLEXSPI + 0x400 and not (self.r[CCM_CCGR6] >> 10) & 3:
            raise IOError("SDP: Connection issue -> Timeout Error (FlexSPI unclocked)")

    def rbytes(self, addr, n):
        self._gate_check(addr)
        out = b""
        for a in range(addr, addr + n, 4):
            if FLEXSPI + RFDR <= a < FLEXSPI + RFDR + 0x80:
                off = a - (FLEXSPI + RFDR)
                w = self.fifo[off:off + 4].ljust(4, b"\0")
            else:
                w = self.r.get(a, 0).to_bytes(4, "little")
            out += w
        return out[:n]

    def w32(self, addr, val):
        self._gate_check(addr)
        self.writes += 1
        o = addr - FLEXSPI
        if o == MCR0:
            val &= ~1  # SWRESET self-clears
        if o == INTR:
            self.r[addr] = self.r.get(addr, 0) & ~val
            return
        if o == IPRXFCR and val & 1:
            self.fifo = b""
            val &= ~1
        self.r[addr] = val
        if o == IPCMD and val & 1:
            self._run()

    def _run(self):
        assert self.r.get(FLEXSPI + LUTCR, 0) & 1, "LUT must be locked before use"
        ipcr1 = self.r[FLEXSPI + IPCR1]
        seq, size, addr = (ipcr1 >> 16) & 0xF, ipcr1 & 0xFFFF, self.r[FLEXSPI + IPCR0]
        w0 = self.r.get(FLEXSPI + LUT + 16 * seq, 0)
        op = w0 & 0xFF
        assert (w0 >> 10) & 0x3F == CMD_SDR
        if op == 0x9F:
            data = b"\xEF\x40\x18"
        elif op == 0x5A:
            data = bytes(self.sfdp[addr:addr + size])
        elif op == 0x0B:
            data = bytes(self.flash[addr:addr + size])
        elif op in (0x05, 0x35, 0x15):
            data = {0x05: b"\x00", 0x35: b"\x02", 0x15: b"\x60"}[op]
        else:
            raise AssertionError("simulated flash got non-read opcode 0x%02x" % op)
        self.fifo = (data * (1 + size // max(1, len(data))))[:max(size, 8)].ljust(8, b"\0")
        self.r[FLEXSPI + INTR] = self.r.get(FLEXSPI + INTR, 0) | INTR_DONE | INTR_RXWA

    def close(self):
        pass


# ----------------------------------------------------------------- probe
class Probe:
    def __init__(self, dev):
        self.dev = dev
        self.log = []
        self.io_writes = 0  # routine per-read writes (counted, not logged)

    def r32(self, a):
        return int.from_bytes(self.dev.rbytes(a, 4), "little")

    def w32(self, a, v, why, log=True):
        if not write_allowed(a):
            raise SystemExit("SAFETY: refusing write to 0x%08x (%s)" % (a, why))
        if not log:
            self.dev.w32(a, v & 0xFFFFFFFF)
            self.io_writes += 1
            return
        old = self.r32(a)
        self.dev.w32(a, v & 0xFFFFFFFF)
        self.log.append({"addr": "0x%08x" % a, "old": "0x%08x" % old, "new": "0x%08x" % (v & 0xFFFFFFFF), "why": why})

    def fs(self, off):
        return self.r32(FLEXSPI + off)

    def fsw(self, off, v, why, log=True):
        self.w32(FLEXSPI + off, v, why, log)

    # -- setup -------------------------------------------------------------
    def preflight(self):
        try:
            sbmr2 = self.r32(SRC_SBMR2)
        except IOError as e:
            if not hasattr(self.dev, "reopen"):
                raise
            print("    first read failed (%s); reconnecting once ..." % e)
            self.dev.reopen()
            sbmr2 = self.r32(SRC_SBMR2)
        if (sbmr2 >> 24) & 3 != 1:
            raise SystemExit("Chip is not in serial-downloader mode (SBMR2=0x%08x)." % sbmr2)
        pll = self.r32(CCM_ANALOG_PLL_USB1)
        g4, g6 = self.r32(CCM_CCGR4), self.r32(CCM_CCGR6)
        info = {"sbmr2": "0x%08x" % sbmr2, "pll_usb1": "0x%08x" % pll,
                "pll_usb1_locked": bool(pll >> 31), "pll_usb1_bypass": bool((pll >> 16) & 1),
                "ccgr4": "0x%08x" % g4, "iomuxc_clock_on": bool((g4 >> 2) & 3),
                "ccgr6": "0x%08x" % g6, "flexspi_clock_on": bool((g6 >> 10) & 3)}
        src_mhz = 24.0 if info["pll_usb1_bypass"] or not info["pll_usb1_locked"] else 480.0
        info["flexspi_root_mhz_est"] = src_mhz / 8
        return info

    def setup(self):
        verify_lut_read_only()
        # Clock: gate off, root = pll3_sw_clk / 8 (<= 60 MHz), gate on.
        g = self.r32(CCM_CCGR6)
        self.w32(CCM_CCGR6, g & ~(3 << 10), "FlexSPI clock gate off")
        c = self.r32(CCM_CSCMR1)
        c = (c & ~((7 << 23) | (3 << 29))) | (7 << 23) | (1 << 29)
        self.w32(CCM_CSCMR1, c, "FlexSPI root = pll3_sw_clk / 8")
        self.w32(CCM_CCGR6, g | (3 << 10), "FlexSPI clock gate on")
        # IOMUXC must be clocked before its registers are touched (an unclocked
        # access hangs the boot ROM's USB link until the pedal is replugged).
        g4 = self.r32(CCM_CCGR4)
        if not (g4 >> 2) & 3:
            self.w32(CCM_CCGR4, g4 | (3 << 2), "IOMUXC clock gate on")
        self.pins_before = {}
        for n, name in FLEXSPI_PINS.items():
            self.pins_before[name] = {"mux": "0x%08x" % self.r32(IOMUXC_MUX_SD_B1 + 4 * n),
                                      "pad": "0x%08x" % self.r32(IOMUXC_PAD_SD_B1 + 4 * n)}
        # Pins: the ROM's own FlexSPI boot pins.
        for n, name in FLEXSPI_PINS.items():
            mux = 0x11 if name == "DQS" else 0x01   # ALT1, SION on DQS for loopback
            pad = PAD_PULLUP if name in ("SS0_B", "DATA2", "DATA3") else PAD_DEFAULT
            self.w32(IOMUXC_MUX_SD_B1 + 4 * n, mux, "pin %s -> FlexSPI A" % name)
            self.w32(IOMUXC_PAD_SD_B1 + 4 * n, pad, "pad %s" % name)
        # Controller: enable, soft reset, configure.
        m = self.fs(MCR0)
        if m & 2:
            self.fsw(MCR0, m & ~2, "MCR0 enable module")
        self.fsw(MCR0, self.fs(MCR0) | 1, "MCR0 software reset")
        for _ in range(100):
            if not self.fs(MCR0) & 1:
                break
        else:
            raise SystemExit("FlexSPI software reset did not complete")
        m = self.fs(MCR0)
        self.fsw(MCR0, m | 2, "MCR0 disable for config")
        m = (m | 2) & ~(0x30 | 0x40 | 0x80)
        m |= 1 << 4                      # RXCLKSRC = loopback from DQS pad
        self.fsw(MCR0, m, "MCR0 RXCLKSRC=DQS loopback, RX/TX FIFOs via IP registers")
        self.fsw(FLSHA1CR0, 0x10000, "flash A1 size window 64 MB (in KB)")
        for off, nm in ((FLSHA2CR0, "A2"), (FLSHB1CR0, "B1"), (FLSHB2CR0, "B2")):
            self.fsw(off, 0, "flash %s unused" % nm)
        self.fsw(DLLACR, 0x100, "DLL override (low-speed)")
        self.fsw(MCR0, m & ~2, "MCR0 enable module")
        self.wait_idle()
        # LUT: unlock, write read-only sequences, lock.
        self.fsw(LUTKEY, 0x5AF05AF0, "LUT key")
        self.fsw(LUTCR, 2, "LUT unlock")
        for seq, instrs in LUT_SEQS.items():
            for i, w in enumerate(seq_words(instrs)):
                self.fsw(LUT + 16 * seq + 4 * i, w, "LUT seq %d word %d" % (seq, i))
        self.fsw(LUTKEY, 0x5AF05AF0, "LUT key")
        self.fsw(LUTCR, 1, "LUT lock")
        # Read back the LUT and prove it is what we wrote.
        for seq, instrs in LUT_SEQS.items():
            for i, w in enumerate(seq_words(instrs)):
                got = self.fs(LUT + 16 * seq + 4 * i)
                if got != w:
                    raise SystemExit("LUT readback mismatch seq %d word %d: 0x%08x" % (seq, i, got))

    def wait_idle(self):
        for _ in range(200):
            if self.fs(STS0) & 3 == 3:
                return
        raise SystemExit("FlexSPI did not become idle")

    # -- IP read -----------------------------------------------------------
    def ip_read(self, seq, addr, size):
        assert seq in LUT_SEQS and 0 < size <= 64
        self.wait_idle()
        self.fsw(IPRXFCR, 1 | (7 << 2), "clear RX FIFO, watermark 64 B", False)
        self.fsw(INTR, INTR_DONE | INTR_GE | INTR_ERR | INTR_RXWA | INTR_SEQTO, "clear flags", False)
        self.fsw(IPCR0, addr, "address", False)
        self.fsw(IPCR1, (seq << 16) | size, "seq %d, %d bytes" % (seq, size), False)
        self.fsw(IPCMD, 1, "start", False)
        for _ in range(200):
            st = self.fs(INTR)
            if st & (INTR_ERR | INTR_GE | INTR_SEQTO):
                raise IOError("FlexSPI error INTR=0x%08x" % st)
            if st & INTR_DONE:
                break
        else:
            raise IOError("FlexSPI command timeout")
        data = self.dev.rbytes(FLEXSPI + RFDR, max(4, (size + 3) & ~3))[:size]
        self.fsw(IPRXFCR, 1 | (7 << 2), "clear RX FIFO", False)
        self.fsw(INTR, INTR_DONE | INTR_RXWA, "clear flags", False)
        return data

    def read_range(self, seq, addr, n):
        out = b""
        while len(out) < n:
            k = min(64, n - len(out))
            out += self.ip_read(seq, addr + len(out), k)
        return out

    def read_twice(self, seq, addr, n):
        a = self.read_range(seq, addr, n)
        b = self.read_range(seq, addr, n)
        return a, a == b


# ----------------------------------------------------------------- analysis
JEDEC_MFR = {0xEF: "Winbond", 0xC8: "GigaDevice", 0xC2: "Macronix", 0x9D: "ISSI",
             0x20: "Micron/XMC", 0x1F: "Adesto/Renesas", 0x85: "Puya", 0x68: "Boya",
             0x0B: "XTX", 0x5E: "Zbit", 0xA1: "Fudan", 0x1C: "EON"}


def entropy(b):
    if not b:
        return 0.0
    counts = [0] * 256
    for x in b:
        counts[x] += 1
    return -sum(c / len(b) * math.log2(c / len(b)) for c in counts if c)


def u32(b, o):
    return int.from_bytes(b[o:o + 4], "little")


def analyse(jedec, sfdp, srs, head):
    rep = {}
    mfr, typ, cap = jedec[0], jedec[1], jedec[2]
    rep["jedec_id"] = "%02X %02X %02X" % (mfr, typ, cap)
    rep["manufacturer"] = JEDEC_MFR.get(mfr, "unknown (0x%02X)" % mfr)
    rep["jedec_valid"] = jedec not in (b"\x00\x00\x00", b"\xff\xff\xff")
    if 0x10 <= cap <= 0x22:
        rep["size_from_jedec_bytes"] = 1 << cap
    if sfdp[:4] == b"SFDP":
        ptp = int.from_bytes(sfdp[12:15], "little")
        rep["sfdp"] = {"rev": "%d.%d" % (sfdp[5], sfdp[4]), "basic_table_ptr": hex(ptp)}
        if ptp + 8 <= len(sfdp):
            d2 = u32(sfdp, ptp + 4)
            bits = (1 << (d2 & 0x7FFFFFFF)) if d2 >> 31 else d2 + 1
            rep["size_from_sfdp_bytes"] = bits // 8
    else:
        rep["sfdp"] = "not present"
    rep["status_regs"] = {"SR1": "0x%02x" % srs[0], "SR2": "0x%02x" % srs[1], "SR3": "0x%02x" % srs[2],
                          "block_protect_bits_SR1": (srs[0] >> 2) & 0x1F,
                          "quad_enable_SR2_bit1": (srs[1] >> 1) & 1}
    fw = {"fcb_tag_FCFB": head[0:4] == b"FCFB"}
    if fw["fcb_tag_FCFB"]:
        fw["fcb_sflashA1Size_bytes"] = u32(head, 0x50)
    ivt = head[0x1000:0x1020]
    fw["ivt_present"] = ivt[0] == 0xD1 and ivt[1:3] == b"\x00\x20"
    if fw["ivt_present"]:
        entry, dcd, bd, self_, csf = (u32(ivt, 4), u32(ivt, 12), u32(ivt, 16), u32(ivt, 20), u32(ivt, 24))
        fw.update({"ivt_version": hex(ivt[3]), "entry": hex(entry), "dcd": hex(dcd), "boot_data": hex(bd),
                   "self": hex(self_), "csf": hex(csf), "hab_signed": csf != 0})
        base = self_ - 0x1000
        if base <= bd < base + len(head) - 12:
            o = bd - base
            fw["image_start"], fw["image_length"] = hex(u32(head, o)), u32(head, o + 4)
            fw["plugin"] = u32(head, o + 8)
        vt = head[0x2000:0x2008]
        sp, rst = u32(vt, 0), u32(vt, 4)
        fw["vector_table_0x2000"] = {"initial_sp": hex(sp), "reset": hex(rst)}
        ram = 0x20000000 <= sp <= 0x20300000 or 0x80000000 <= sp < 0x90000000
        fw["vector_table_plausible_plaintext"] = bool(ram and rst & 1 and base <= rst < base + (64 << 20))
    fw["entropy_bits_per_byte_0x2000_0x4000"] = round(entropy(head[0x2000:0x4000]), 3)
    fw["looks_encrypted"] = fw["entropy_bits_per_byte_0x2000_0x4000"] > 7.8
    rep["firmware_header"] = fw
    return rep


# ----------------------------------------------------------------- main
def main():
    sim = "--simulate" in sys.argv
    print("TONEX flash ID probe - read-only flash commands only%s\n" % (" (SIMULATION)" if sim else ""))
    verify_lut_read_only()
    dev = SimDev() if sim else SdpDev()
    p = Probe(dev)
    report = {"tool": "tonex-one-to-nam tools/flash_id_probe.py", "simulated": sim,
              "time": time.strftime("%Y-%m-%dT%H:%M:%S%z")}
    try:
        print("1/5 Checking the chip is in recovery mode ...")
        report["preflight"] = p.preflight()
        print("2/5 Setting up the flash controller (read commands only) ...")
        p.setup()
        report["preflight"]["pins_before"] = p.pins_before
        print("3/5 Reading flash ID, SFDP and status registers (twice) ...")
        j1, j2 = p.ip_read(SEQ_JEDEC, 0, 3), p.ip_read(SEQ_JEDEC, 0, 3)
        if j1 != j2 or j1 in (b"\x00\x00\x00", b"\xff\xff\xff"):
            report["error"] = "No valid flash ID (%s / %s). Stopping; nothing more was read." % (j1.hex(), j2.hex())
            print(report["error"])
            return finish(report, p, None, 1)
        sfdp, ok_sfdp = p.read_twice(SEQ_SFDP, 0, 256)
        srs = [p.ip_read(s, 0, 1)[0] for s in (SEQ_SR1, SEQ_SR2, SEQ_SR3)]
        srs2 = [p.ip_read(s, 0, 1)[0] for s in (SEQ_SR1, SEQ_SR2, SEQ_SR3)]
        print("4/5 Reading the first 16 KB of flash (twice) ...")
        head, ok_head = p.read_twice(SEQ_READ, 0, 16 << 10)
        print("5/5 Analysing ...")
        report["checks"] = {"jedec_twice_equal": j1 == j2, "sfdp_twice_equal": ok_sfdp,
                            "status_twice_equal": srs == srs2, "head_twice_equal": ok_head}
        report["flash"] = analyse(j1, sfdp, srs, head)
        return finish(report, p, head, 0 if all(report["checks"].values()) else 1)
    except (IOError, OSError) as e:
        report["error"] = str(e)
        print("ERROR:", e)
        print("The chip stopped answering. Nothing was written to flash. Unplug the pedal to reset it.")
        return finish(report, p, None, 1)
    finally:
        dev.close()


def finish(report, p, head, code):
    report["register_writes"] = p.log
    report["routine_read_command_writes"] = p.io_writes
    report["flash_writes"] = 0
    home = os.path.expanduser("~")
    jpath = os.path.join(home, "tonex-flash-probe.json")
    with open(jpath, "w") as f:
        json.dump(report, f, indent=2)
    if head:
        with open(os.path.join(home, "tonex-flash-head.bin"), "wb") as f:
            f.write(head)
    fl = report.get("flash", {})
    print("")
    if fl:
        fw = fl["firmware_header"]
        print("Flash chip     : %s  (JEDEC %s)" % (fl["manufacturer"], fl["jedec_id"]))
        print("Size (JEDEC)   : %s bytes" % fl.get("size_from_jedec_bytes", "?"))
        print("Size (SFDP)    : %s bytes" % fl.get("size_from_sfdp_bytes", "?"))
        print("Status regs    : %s" % fl["status_regs"])
        print("Boot header    : FCB=%s  IVT=%s  signed=%s" % (fw["fcb_tag_FCFB"], fw["ivt_present"], fw.get("hab_signed")))
        print("Image          : start=%s length=%s" % (fw.get("image_start"), fw.get("image_length")))
        print("Vector table   : %s plaintext=%s" % (fw.get("vector_table_0x2000"), fw.get("vector_table_plausible_plaintext")))
        print("Code entropy   : %s bits/byte (encrypted looks like ~8.0)" % fw["entropy_bits_per_byte_0x2000_0x4000"])
        print("Double reads   : %s" % report["checks"])
    print("\nRegister writes: %d setup + %d per-read (all FlexSPI clock/pins/controller). Flash writes: 0." % (len(p.log), p.io_writes))
    print("Saved: %s" % jpath)
    if head:
        print("Saved: %s (IK's code - keep it private)" % os.path.join(home, "tonex-flash-head.bin"))
    print("Unplug the pedal and replug normally when done.")
    return code


if __name__ == "__main__":
    sys.exit(main())
