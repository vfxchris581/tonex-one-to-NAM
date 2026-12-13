#!/usr/bin/env python3
"""
TONEX ONE+ flash tool (Phase 0/1) - identify, back up, verify and restore the
pedal's 16 MB QSPI flash. identify/backup/verify are READ-ONLY.

How it works: a small probe (firmware/probe, embedded below, 2 KB) is loaded
into the pedal's on-chip RAM through the NXP boot ROM's USB serial
downloader. It reads one flash window (up to 128 KB) twice, compares the two
passes, leaves the data plus CRC32s in RAM and hands the chip back to the
ROM, from where this tool collects it. The probe's FlexSPI command table holds
only read commands (checked on the chip and in this repo's tests).

Put the pedal in recovery mode first: unplug it, hold the footswitch, plug in
USB, release after 2 s. Then:

    ~/nxp-tools/bin/python tonex_flash.py identify
    ~/nxp-tools/bin/python tonex_flash.py backup          # ~10-20 min, resumable
    ~/nxp-tools/bin/python tonex_flash.py verify          # re-reads flash, compares with the backup
    ~/nxp-tools/bin/python tonex_flash.py restore --dry-run   # what a restore would write; writes nothing
    ~/nxp-tools/bin/python tonex_flash.py write-test      # write + restore one blank 4 KB sector
    ~/nxp-tools/bin/python tonex_flash.py restore         # write the verified backup back

WRITING (restore, write-test) uses a separate writer program (firmware/probe/
writer.c) that only has: read, status read, write-enable, 4 KB sector erase and
page program - no chip erase, block erase or protection changes. It does
nothing unless armed by this tool, writes only sectors that differ, verifies
every sector, and writes the boot header (sector 0) last. Restore only accepts
a backup of THIS pedal that has passed 'verify'.

Backups go to ~/tonex-backups/. Each .bin has a .json next to it with the
SHA-256, per-window CRC32s, flash ID and this pedal's unique chip ID (a later
restore will refuse a backup from a different pedal). The .bin contains IK's
firmware: keep it private, keep a second copy somewhere safe.
"""
import argparse
import base64
import hashlib
import json
import math
import os
import struct
import sys
import time
import zlib

TOOL_VERSION = "1.2"
BASE = 0x20220000
MBOX = 0x20240000
P_NONCE, P_START, P_LEN = 0x0F00, 0x0F04, 0x0F08
DATA_OFF, WINDOW = 0x1000, 0x20000
SRC_SBMR2 = 0x400F801C
OCOTP_CFG0, OCOTP_CFG1 = 0x401F4410, 0x401F4420
HAB_OPEN = 0x56787856
MAGIC, MB_VERSION = 0x52505854, 3
WMAGIC, ARM_MAGIC = 0x52575854, 0x21455257
P_DATA_CRC, P_ARM, P_JEDEC = 0x0F0C, 0x0F10, 0x0F14
SECTOR = 0x1000
FLASH_LIMIT = 16 << 20
STATUS = {0: "OK", 1: "still running (did not finish)", 2: "LUT safety check failed",
          3: "FlexSPI reset timeout", 4: "FlexSPI idle timeout", 5: "FlexSPI command error",
          6: "FlexSPI command timeout", 7: "no valid flash ID", 8: "LUT readback mismatch",
          9: "RX FIFO timeout", 10: "ROM flexspi_nor API not found / implausible",
          11: "ROM flexspi_nor get_config/init failed", 12: "bad window parameters",
          13: "the two flash passes differed", 14: "uploaded data failed its CRC (nothing written)",
          15: "flash write protection is active (nothing written)", 16: "write-enable not accepted",
          17: "flash stayed busy (timeout)", 18: "sector did not erase cleanly",
          19: "sector did not verify after programming", 20: "window did not verify at the end",
          21: "writer LUT safety check failed"}
STAGES = {0: "start", 1: "controller setup", 2: "flash ID", 3: "status registers",
          4: "SFDP", 5: "data window", 6: "done"}


class ProbeError(Exception):
    pass


class WriterError(Exception):
    """The writer ran and reported a problem. Flash in that window may be partly written."""


class StopError(Exception):
    """Unrecoverable for this run: tell the user and stop."""


# --------------------------------------------------------------------- ROM link
class Rom:
    """NXP SDP over USB via spsdk."""

    def __init__(self):
        try:
            from spsdk.sdp.sdp import SDP
            from spsdk.sdp.interfaces.usb import SdpUSBInterface
        except Exception as e:
            raise StopError("Cannot import spsdk (%s). Run with ~/nxp-tools/bin/python" % e)
        self.SDP, self.If, self.sdp = SDP, SdpUSBInterface, None

    def open(self):
        devs = self.If.scan(device_id="0x1fc9:0x0135", timeout=10000)
        if not devs:
            return False
        self.sdp = self.SDP(devs[0], cmd_exception=True)
        self.sdp.open()
        return True

    def close(self):
        try:
            if self.sdp:
                self.sdp.close()
        except Exception:
            pass
        self.sdp = None

    def read(self, addr, n):
        out = b""
        while len(out) < n:
            k = min(1024, n - len(out))
            d = self.sdp.read_safe(addr + len(out), k)
            if d is None or len(d) < k:
                raise IOError("read 0x%08x failed" % (addr + len(out)))
            out += bytes(d[:k])
        return out

    def write_file(self, addr, data):
        if not self.sdp.write_file(addr, data):
            raise IOError("write_file 0x%08x failed" % addr)

    def hab(self):
        self.sdp.read_status()
        return self.sdp.hab_status

    def jump(self, addr):
        try:
            self.sdp.jump_and_run(addr)
        except Exception:
            pass  # the ROM may not answer once the probe runs


def u32(b, o):
    return struct.unpack_from("<I", b, o)[0]


# --------------------------------------------------------------------- probe session
class Session:
    post_jump_delay = 2.5
    return_timeout = 40.0
    poll_interval = 0.7

    def __init__(self, rom, log=print):
        self.rom, self.log = rom, log
        self.img = base64.b64decode(PROBE_IMAGE_B64)
        if hashlib.sha256(self.img).hexdigest() != PROBE_IMAGE_SHA256:
            raise StopError("Embedded probe image is corrupt (SHA-256 mismatch). Re-download this file.")
        self.wimg = base64.b64decode(WRITER_IMAGE_B64)
        if hashlib.sha256(self.wimg).hexdigest() != WRITER_IMAGE_SHA256:
            raise StopError("Embedded writer image is corrupt (SHA-256 mismatch). Re-download this file.")
        self.chip_uid = None

    def connect(self):
        if not self.rom.open():
            raise StopError("Pedal not found in recovery mode. Unplug it, hold the footswitch, plug in, release.")
        sbmr2 = u32(self.rom.read(SRC_SBMR2, 4), 0)
        hab = self.rom.hab()
        if (sbmr2 >> 24) & 3 != 1 or hab != HAB_OPEN:
            raise StopError("Not in serial-downloader mode with HAB open (SBMR2=0x%08x, HAB=0x%08x)." % (sbmr2, hab or 0))
        uid = self.rom.read(OCOTP_CFG0, 4) + self.rom.read(OCOTP_CFG1, 4)
        self.chip_uid = uid[::-1].hex().upper()
        return {"sbmr2": hex(sbmr2), "hab": hex(hab), "chip_uid": self.chip_uid}

    def _reconnect(self):
        deadline = time.time() + self.return_timeout
        while time.time() < deadline:
            try:
                if self.rom.open():
                    return True
            except Exception:
                self.rom.close()
            time.sleep(self.poll_interval)
        return False

    def run_window(self, start, length, fetch_data=True):
        """Run the probe once. Returns (header bytes, data or None). Raises ProbeError."""
        nonce = struct.unpack("<I", os.urandom(4))[0] | 1
        rom = self.rom
        try:
            rom.write_file(MBOX, bytes(0x100))
            rom.write_file(MBOX + P_NONCE, struct.pack("<III", nonce, start, length))
            if rom.read(MBOX + P_NONCE, 12) != struct.pack("<III", nonce, start, length):
                raise ProbeError("parameter read-back mismatch")
            rom.write_file(BASE, self.img)
            if rom.read(BASE, len(self.img)) != self.img:
                raise ProbeError("probe upload did not read back identically")
        except (IOError, OSError) as e:
            raise ProbeError("upload: %s" % e)
        rom.jump(BASE)
        rom.close()
        time.sleep(self.post_jump_delay)
        if not self._reconnect():
            raise StopError("The pedal did not come back within %d s. Nothing was written to flash. "
                            "Unplug it, put it back in recovery mode and run the same command again "
                            "(a backup resumes where it stopped)." % self.return_timeout)
        try:
            hdr = rom.read(MBOX, 0x100)
        except (IOError, OSError) as e:
            raise ProbeError("reading results: %s" % e)
        if u32(hdr, 0) != MAGIC or u32(hdr, 8) != nonce or u32(hdr, 4) != MB_VERSION:
            raise ProbeError("no fresh results in RAM (magic/nonce/version)")
        if u32(hdr, 0xFC) != zlib.crc32(hdr[:0xFC]) & 0xFFFFFFFF:
            raise ProbeError("result header CRC mismatch")
        st = u32(hdr, 0x0C)
        if st != 0:
            raise ProbeError("probe: %s (stage %s)" % (STATUS.get(st, st), STAGES.get(u32(hdr, 0x10), "?")))
        if u32(hdr, 0xA4) != start or u32(hdr, 0x24) != length:
            raise ProbeError("probe read a different window than requested")
        if u32(hdr, 0x1C) != u32(hdr, 0x20) or u32(hdr, 0xA8) != 0:
            raise ProbeError("the two flash passes differed")
        data = None
        if fetch_data:
            try:
                data = rom.read(MBOX + DATA_OFF, length)
            except (IOError, OSError) as e:
                raise ProbeError("reading data: %s" % e)
            if zlib.crc32(data) & 0xFFFFFFFF != u32(hdr, 0x1C):
                raise ProbeError("data CRC mismatch after USB transfer")
        return hdr, data

    def run_window_retry(self, start, length, fetch_data=True, tries=3):
        last = None
        for i in range(tries):
            try:
                return self.run_window(start, length, fetch_data)
            except ProbeError as e:
                last = e
                self.log("    window 0x%06x: %s - retrying (%d/%d)" % (start, e, i + 1, tries))
        raise StopError("Window 0x%06x failed %d times (%s). Nothing was written to flash." % (start, tries, last))


def _session_run_writer(self, start, data, armed, jedec):
    """Upload the writer + data, run it once. Returns a result dict.
    Raises ProbeError if the writer never ran (safe to retry), WriterError if it ran and failed."""
    nonce = struct.unpack("<I", os.urandom(4))[0] | 1
    rom, crc = self.rom, zlib.crc32(data) & 0xFFFFFFFF
    params = struct.pack("<IIIIII", nonce, start, len(data), crc, ARM_MAGIC if armed else 0, jedec)
    try:
        rom.write_file(MBOX, bytes(0x100))
        rom.write_file(MBOX + P_NONCE, params)
        if rom.read(MBOX + P_NONCE, len(params)) != params:
            raise ProbeError("parameter read-back mismatch")
        rom.write_file(MBOX + DATA_OFF, data)
        rom.write_file(BASE, self.wimg)
        if rom.read(BASE, len(self.wimg)) != self.wimg:
            raise ProbeError("writer upload did not read back identically")
    except (IOError, OSError) as e:
        raise ProbeError("upload: %s" % e)
    rom.jump(BASE)
    rom.close()
    time.sleep(self.post_jump_delay)
    if not self._reconnect():
        raise StopError("The pedal did not come back within %d s while WRITING window 0x%06x. "
                        "Put it back in recovery mode and run 'restore' with your verified backup - "
                        "the boot ROM recovery cannot be erased, so this is recoverable." % (self.return_timeout, start))
    try:
        hdr = rom.read(MBOX, 0x100)
    except (IOError, OSError) as e:
        raise WriterError("could not read the writer's report (%s); run 'verify'/'restore'" % e)
    if u32(hdr, 0) != WMAGIC or u32(hdr, 8) != nonce or u32(hdr, 4) != 1 or \
            u32(hdr, 0xFC) != zlib.crc32(hdr[:0xFC]) & 0xFFFFFFFF:
        raise WriterError("no valid writer report in RAM; run 'verify'/'restore'")
    r = {"status": u32(hdr, 0x0C), "stage": u32(hdr, 0x10), "identical": u32(hdr, 0x28),
         "written": u32(hdr, 0x2C), "would_write": u32(hdr, 0x30), "erases": u32(hdr, 0x34),
         "programs": u32(hdr, 0x38), "fail_addr": u32(hdr, 0x3C), "armed": u32(hdr, 0x40),
         "retries": u32(hdr, 0x50), "crc1": u32(hdr, 0x1C), "crc2": u32(hdr, 0x20), "sr": hex(u32(hdr, 0x18)),
         "sr1_after": hex(u32(hdr, 0x48)), "last_intr": hex(u32(hdr, 0x74)), "mcr0": hex(u32(hdr, 0x94))}
    if r["armed"] != (1 if armed else 0):
        raise WriterError("writer armed state does not match the request")
    if r["status"] != 0:
        msg = STATUS.get(r["status"], "code %d" % r["status"])
        if r["status"] in (7, 12, 14, 15, 21) or r["stage"] < 5:
            raise ProbeError("writer refused before writing: %s" % msg)
        raise WriterError("%s (window 0x%06x, sector 0x%06x; writer report %s)" % (msg, start, r["fail_addr"], r))
    if armed and r["crc1"] != crc:
        raise WriterError("window 0x%06x does not match after writing" % start)
    return r


Session.run_writer = _session_run_writer


def jedec_int(text):
    b = bytes.fromhex(text.replace(" ", ""))
    return b[0] | (b[1] << 8) | (b[2] << 16)


def jedec_of(hdr):
    j = u32(hdr, 0x14)
    return "%02X %02X %02X" % (j & 0xFF, (j >> 8) & 0xFF, (j >> 16) & 0xFF)


def fmt_time(s):
    s = int(s)
    return "%d:%02d" % (s // 60, s % 60)


# --------------------------------------------------------------------- analysis
JEDEC_MFR = {0xEF: "Winbond", 0xC8: "GigaDevice", 0xC2: "Macronix", 0x9D: "ISSI",
             0x20: "Micron/XMC", 0x1F: "Adesto/Renesas", 0x85: "Puya", 0x68: "Boya",
             0x0B: "XTX", 0x5E: "Zbit", 0xA1: "Fudan", 0x1C: "EON"}


def entropy(b):
    if not b:
        return 0.0
    c = [0] * 256
    for x in b:
        c[x] += 1
    return -sum(v / len(b) * math.log2(v / len(b)) for v in c if v)


def u32(b, o):
    return struct.unpack_from("<I", b, o)[0]


def analyse(jedec, sr, sfdp, head):
    rep = {"jedec_id": "%02X %02X %02X" % tuple(jedec),
           "manufacturer": JEDEC_MFR.get(jedec[0], "unknown (0x%02X)" % jedec[0])}
    if 0x10 <= jedec[2] <= 0x22:
        rep["size_from_jedec_bytes"] = 1 << jedec[2]
    if sfdp[:4] == b"SFDP":
        ptp = int.from_bytes(sfdp[12:15], "little")
        rep["sfdp"] = {"rev": "%d.%d" % (sfdp[5], sfdp[4]), "basic_table_ptr": hex(ptp)}
        if ptp + 8 <= len(sfdp):
            d2 = u32(sfdp, ptp + 4)
            bits = (1 << (d2 & 0x7FFFFFFF)) if d2 >> 31 else d2 + 1
            rep["size_from_sfdp_bytes"] = bits // 8
    else:
        rep["sfdp"] = "not present"
    rep["status_regs"] = {"SR1": "0x%02x" % sr[0], "SR2": "0x%02x" % sr[1], "SR3": "0x%02x" % sr[2],
                          "block_protect_bits": (sr[0] >> 2) & 0x1F, "quad_enable": (sr[1] >> 1) & 1}
    fw = {"fcb_tag_FCFB": head[0:4] == b"FCFB"}
    if fw["fcb_tag_FCFB"]:
        fw["fcb_sflashA1Size_bytes"] = u32(head, 0x50)
    ivt = head[0x1000:0x1020]
    fw["ivt_present"] = ivt[0] == 0xD1 and ivt[1:3] == b"\x00\x20"
    if fw["ivt_present"]:
        entry, dcd, bd, self_, csf = u32(ivt, 4), u32(ivt, 12), u32(ivt, 16), u32(ivt, 20), u32(ivt, 24)
        fw.update({"ivt_version": hex(ivt[3]), "entry": hex(entry), "dcd": hex(dcd), "boot_data": hex(bd),
                   "self": hex(self_), "csf": hex(csf), "hab_signed": csf != 0})
        base = self_ - 0x1000
        if base <= bd < base + len(head) - 12:
            o = bd - base
            fw["image_start"], fw["image_length"], fw["plugin"] = hex(u32(head, o)), u32(head, o + 4), u32(head, o + 8)
        sp, rst = u32(head, 0x2000), u32(head, 0x2004)
        fw["vector_table_0x2000"] = {"initial_sp": hex(sp), "reset": hex(rst)}
        ram = 0x20000000 <= sp <= 0x20300000 or 0x80000000 <= sp < 0x90000000
        fw["vector_table_plausible_plaintext"] = bool(ram and rst & 1 and base <= rst < base + (64 << 20))
    fw["entropy_bits_per_byte_0x2000_0x4000"] = round(entropy(head[0x2000:0x4000]), 3)
    fw["looks_encrypted"] = fw["entropy_bits_per_byte_0x2000_0x4000"] > 7.8
    rep["firmware_header"] = fw
    return rep


def mux_names():
    names = ["GPIO_EMC_%02d" % i for i in range(42)]
    for grp in ("AD_B0", "AD_B1", "B0", "B1"):
        names += ["GPIO_%s_%02d" % (grp, i) for i in range(16)]
    names += ["GPIO_SD_B0_%02d" % i for i in range(6)] + ["GPIO_SD_B1_%02d" % i for i in range(12)]
    return names  # SW_MUX_CTL order from 0x401F8014




# --------------------------------------------------------------------- commands
def cmd_identify(sess, home):
    log = sess.log
    log("Connecting ...")
    info = sess.connect()
    log("Reading flash ID, SFDP and the first 16 KB (twice, on the pedal) ...")
    hdr, head = sess.run_window_retry(0, 0x4000)
    meta = sess.rom.read(MBOX, 0x600)
    jedec = [u32(hdr, 0x14) & 0xFF, (u32(hdr, 0x14) >> 8) & 0xFF, (u32(hdr, 0x14) >> 16) & 0xFF]
    sr = [u32(hdr, 0x18) & 0xFF, (u32(hdr, 0x18) >> 8) & 0xFF, (u32(hdr, 0x18) >> 16) & 0xFF]
    rep = analyse(jedec, sr, meta[0x100:0x200], head)
    names = mux_names()
    pins = sorted(names[i] for i in range(124) if u32(meta, 0x200 + 4 * i) != u32(meta, 0x400 + 4 * i))
    fw = rep["firmware_header"]
    log("")
    log("Flash chip   : %s (JEDEC %s), %s bytes" % (rep["manufacturer"], rep["jedec_id"], rep.get("size_from_jedec_bytes")))
    log("Flash pins   : %s" % ", ".join(pins))
    log("Boot header  : FCB=%s IVT=%s signed=%s, plaintext=%s" % (
        fw["fcb_tag_FCFB"], fw["ivt_present"], fw.get("hab_signed"), fw.get("vector_table_plausible_plaintext")))
    out = {"tool": "tonex_flash.py identify " + TOOL_VERSION, "time": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
           "flash": rep, "pins": pins, "rom_option0": hex(u32(hdr, 0x88)), "flash_writes": 0}
    with open(os.path.join(home, "tonex-flash-probe.json"), "w") as f:
        json.dump(out, f, indent=2)
    log("Saved ~/tonex-flash-probe.json. Flash writes: 0.")
    return 0


def _save_json(path, obj):
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(obj, f, indent=2)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)


def cmd_backup(sess, outdir):
    log = sess.log
    log("Connecting ...")
    info = sess.connect()
    uid = info["chip_uid"]
    os.makedirs(outdir, exist_ok=True)
    stem = os.path.join(outdir, "tonex-one-plus-%s" % uid)
    part, prog_path = stem + ".partial", stem + ".progress.json"
    prog = None
    if os.path.exists(prog_path) and os.path.exists(part):
        prog = json.load(open(prog_path))
        if prog.get("chip_uid") != uid or prog.get("window") != WINDOW:
            raise StopError("A partial backup in %s belongs to a different pedal or format; move it away first." % outdir)
        log("Resuming the backup: %d of %d windows already done." % (len(prog["done"]), prog["size"] // WINDOW))
    if prog is None:
        log("Reading window 1 to identify the flash ...")
        hdr, data = sess.run_window_retry(0, WINDOW)
        jedec = jedec_of(hdr)
        cap = (u32(hdr, 0x14) >> 16) & 0xFF
        size = 1 << cap if 0x10 <= cap <= 0x22 else 0
        if size != FLASH_LIMIT:
            raise StopError("Flash reports %s bytes (JEDEC %s); this tool handles 16 MB only." % (size, jedec))
        with open(part, "wb") as f:
            f.truncate(size)
            f.seek(0)
            f.write(data)
            f.flush()
            os.fsync(f.fileno())
        prog = {"chip_uid": uid, "jedec": jedec, "size": size, "window": WINDOW,
                "probe_sha256": PROBE_IMAGE_SHA256, "started": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
                "done": {"0x000000": "%08x" % u32(hdr, 0x1C)}}
        _save_json(prog_path, prog)
    size, n = prog["size"], prog["size"] // WINDOW
    t0, did = time.time(), 0
    with open(part, "r+b") as f:
        for i in range(n):
            start = i * WINDOW
            key = "0x%06x" % start
            if key in prog["done"]:
                continue
            hdr, data = sess.run_window_retry(start, WINDOW)
            if jedec_of(hdr) != prog["jedec"]:
                raise StopError("Flash ID changed during the backup (%s vs %s)." % (jedec_of(hdr), prog["jedec"]))
            f.seek(start)
            f.write(data)
            f.flush()
            os.fsync(f.fileno())
            prog["done"][key] = "%08x" % u32(hdr, 0x1C)
            _save_json(prog_path, prog)
            did += 1
            left = n - len(prog["done"])
            eta = (time.time() - t0) / did * left
            log("  [%3d/%d] %s ok, crc %s, about %s left" % (len(prog["done"]), n, key, prog["done"][key], fmt_time(eta)))
    log("All windows read. Checking the file against every window CRC ...")
    blob = open(part, "rb").read()
    for key, crc in prog["done"].items():
        s = int(key, 16)
        if "%08x" % (zlib.crc32(blob[s:s + WINDOW]) & 0xFFFFFFFF) != crc:
            raise StopError("File window %s does not match its CRC. Delete %s and run backup again." % (key, part))
    if len(prog["done"]) != n or len(blob) != size:
        raise StopError("Backup incomplete.")
    sha = hashlib.sha256(blob).hexdigest()
    final = "%s-%s.bin" % (stem, time.strftime("%Y%m%d-%H%M%S"))
    meta = {"tool": "tonex_flash.py backup " + TOOL_VERSION, "device": "TONEX ONE+", "chip_uid": uid,
            "jedec": prog["jedec"], "size": size, "sha256": sha, "window": WINDOW,
            "window_crc32": prog["done"], "probe_sha256": prog["probe_sha256"],
            "started": prog["started"], "finished": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
            "verified": [], "flash_writes": 0}
    os.replace(part, final)
    _save_json(final[:-4] + ".json", meta)
    os.remove(prog_path)
    log("")
    log("BACKUP COMPLETE")
    log("  file   : %s" % final)
    log("  size   : %d bytes" % size)
    log("  sha256 : %s" % sha)
    log("Next: run 'verify' to re-read the whole flash and compare. Keep a second copy of the .bin and .json.")
    return 0


def latest_backup(outdir, uid):
    cands = []
    for fn in os.listdir(outdir) if os.path.isdir(outdir) else []:
        if fn.endswith(".json") and fn.startswith("tonex-one-plus-") and not fn.endswith(".progress.json"):
            try:
                m = json.load(open(os.path.join(outdir, fn)))
            except Exception:
                continue
            if m.get("chip_uid") == uid and os.path.exists(os.path.join(outdir, fn[:-5] + ".bin")):
                cands.append(os.path.join(outdir, fn[:-5] + ".bin"))
    return sorted(cands)[-1] if cands else None


def cmd_verify(sess, outdir, path=None):
    log = sess.log
    log("Connecting ...")
    uid = sess.connect()["chip_uid"]
    path = path or latest_backup(outdir, uid)
    if not path:
        raise StopError("No backup for this pedal (chip %s) found in %s." % (uid, outdir))
    meta = json.load(open(path[:-4] + ".json"))
    if meta["chip_uid"] != uid:
        raise StopError("That backup is from a different pedal (chip %s); this pedal is %s." % (meta["chip_uid"], uid))
    blob = open(path, "rb").read()
    if hashlib.sha256(blob).hexdigest() != meta["sha256"]:
        raise StopError("The backup file does not match its recorded SHA-256 - it has been changed or damaged.")
    log("Verifying %s against the pedal (fresh reads, twice each on the pedal) ..." % os.path.basename(path))
    n, bad, t0 = meta["size"] // meta["window"], [], time.time()
    for i in range(n):
        s = i * meta["window"]
        hdr, _ = sess.run_window_retry(s, meta["window"], fetch_data=False)
        dev = u32(hdr, 0x1C)
        ok = dev == zlib.crc32(blob[s:s + meta["window"]]) & 0xFFFFFFFF
        if not ok:
            bad.append("0x%06x" % s)
        eta = (time.time() - t0) / (i + 1) * (n - i - 1)
        log("  [%3d/%d] 0x%06x %s, about %s left" % (i + 1, n, s, "match" if ok else "MISMATCH", fmt_time(eta)))
    meta.setdefault("verified", []).append({"time": time.strftime("%Y-%m-%dT%H:%M:%S%z"), "mismatched_windows": bad})
    _save_json(path[:-4] + ".json", meta)
    log("")
    if bad:
        log("VERIFY FAILED: %d window(s) differ: %s" % (len(bad), ", ".join(bad)))
        return 1
    log("VERIFIED: every byte of the pedal's flash matches %s (sha256 %s)." % (os.path.basename(path), meta["sha256"]))
    return 0


def load_verified_backup(outdir, uid, path=None):
    path = path or latest_backup(outdir, uid)
    if not path:
        raise StopError("No backup for this pedal (chip %s) in %s." % (uid, outdir))
    meta = json.load(open(path[:-4] + ".json"))
    if not str(meta.get("tool", "")).startswith("tonex_flash.py backup"):
        raise StopError("%s was not made by this tool." % path)
    if meta.get("chip_uid") != uid:
        raise StopError("That backup is from a different pedal (chip %s); this pedal is %s." % (meta.get("chip_uid"), uid))
    blob = open(path, "rb").read()
    if hashlib.sha256(blob).hexdigest() != meta["sha256"] or len(blob) != meta["size"]:
        raise StopError("The backup file does not match its recorded SHA-256 - it has been changed or damaged.")
    ver = meta.get("verified") or []
    if not ver or ver[-1].get("mismatched_windows"):
        raise StopError("This backup has not passed 'verify' yet. Run verify first.")
    return path, meta, blob


def scan_differences(sess, meta, blob, only=None):
    w, diff = meta["window"], []
    starts = sorted(only) if only else [i * w for i in range(meta["size"] // w)]
    n = len(starts)
    t0 = time.time()
    for i, s in enumerate(starts):
        hdr, _ = sess.run_window_retry(s, w, fetch_data=False)
        if u32(hdr, 0x1C) != zlib.crc32(blob[s:s + w]) & 0xFFFFFFFF:
            diff.append(s)
        if (i + 1) % 8 == 0 or i + 1 == n:
            sess.log("  compared %3d/%d windows, %d differ, about %s left" % (
                i + 1, n, len(diff), fmt_time((time.time() - t0) / (i + 1) * (n - i - 1))))
    return diff


def boot_last(windows):
    return sorted(w for w in windows if w != 0) + ([0] if 0 in windows else [])


def parse_windows(items, meta):
    out = set()
    for it in items or []:
        a = int(it, 0)
        if a < 0 or a >= meta["size"]:
            raise StopError("Window address %s is outside the flash." % it)
        out.add(a - a % meta["window"])
    return out


def cmd_restore(sess, outdir, path, dry_run, yes, ask, windows=None):
    log = sess.log
    log("Connecting ...")
    uid = sess.connect()["chip_uid"]
    path, meta, blob = load_verified_backup(outdir, uid, path)
    jed = jedec_int(meta["jedec"])
    log("Backup: %s (sha256 %s..., verified %s)" % (os.path.basename(path), meta["sha256"][:16], meta["verified"][-1]["time"]))
    only = parse_windows(windows, meta)
    if only:
        log("Limited to window(s): %s" % ", ".join("0x%06x" % a for a in sorted(only)))
    log("Comparing the pedal's flash with the backup (read-only) ...")
    diff = scan_differences(sess, meta, blob, only)
    w = meta["window"]
    if dry_run:
        targets = boot_last(set(diff) | (set(only) if only else {0}))
        log("DRY RUN: running the writer UNARMED on %d window(s) - it compares and reports only." % len(targets))
        total = 0
        for s in targets:
            r = sess.run_writer(s, blob[s:s + w], False, jed)
            total += r["would_write"]
            log("  window 0x%06x: %d sectors identical, %d would be written, 0 written" % (s, r["identical"], r["would_write"]))
        log("")
        log("DRY RUN COMPLETE: a restore would write %d sector(s) in %d window(s). Nothing was written." % (total, len(diff)))
        return 0
    if not diff:
        log("The pedal's flash already matches the backup exactly. Nothing to write.")
        return 0
    order = boot_last(diff)
    log("")
    log("%d window(s) differ: %s" % (len(order), ", ".join("0x%06x" % s for s in order)))
    log("Only differing 4 KB sectors inside them will be erased and rewritten; the boot header goes last.")
    if not yes and ask("Type RESTORE to write the backup to the pedal: ").strip() != "RESTORE":
        log("Cancelled. Nothing was written.")
        return 1
    for s in order:
        try:
            r = sess.run_writer(s, blob[s:s + w], True, jed)
        except ProbeError as e:
            raise StopError("Window 0x%06x: %s. Run restore again." % (s, e))
        except WriterError as e:
            raise StopError("WRITE PROBLEM: %s. The boot ROM recovery is intact: keep the pedal in recovery "
                            "mode and run 'restore' again." % e)
        log("  window 0x%06x restored: %d sector(s) rewritten, %d already identical" % (s, r["written"], r["identical"]))
    log("Checking %s against the backup ..." % ("those windows" if only else "the whole flash"))
    left = scan_differences(sess, meta, blob, only)
    if left:
        raise StopError("After restore %d window(s) still differ: %s. Run restore again." % (
            len(left), ", ".join("0x%06x" % s for s in left)))
    log("")
    if only:
        log("RESTORE COMPLETE AND VERIFIED for window(s) %s. Run 'verify' for a whole-flash check." % (
            ", ".join("0x%06x" % a for a in sorted(only))))
    else:
        log("RESTORE COMPLETE AND VERIFIED: the flash matches %s exactly." % os.path.basename(path))
    return 0


def analyse_sector(got, want, before):
    """Explain how a written sector differs from what was intended."""
    n = len(got)
    rep = {"bytes_equal_to_pattern": sum(a == b for a, b in zip(got, want)),
           "bytes_ff": got.count(0xFF), "bytes_00": got.count(0), "bytes_equal_to_backup": sum(a == b for a, b in zip(got, before)),
           "first_32_got": got[:32].hex(), "first_32_wanted": want[:32].hex()}
    for k in (1, 2, -1):   # pattern shifted by whole 64-byte chunks?
        sh = sum(got[i] == want[i - 64 * k] for i in range(max(0, 64 * k), min(n, n + 64 * k)))
        rep["match_if_shifted_%+d_chunks" % k] = sh
    chunks_ok = sum(got[i:i + 64] == want[i:i + 64] for i in range(0, n, 64))
    rep["64b_chunks_correct"] = "%d/%d" % (chunks_ok, n // 64)
    return rep


def diagnose_sector(sess, win, sec, want, before):
    _, data = sess.run_window_retry(win, meta_window(), fetch_data=True)
    got = data[sec - win:sec - win + SECTOR]
    rep = analyse_sector(got, want, before)
    path = os.path.join(os.path.expanduser("~"), "tonex-writetest-sector.bin")
    with open(path, "wb") as f:
        f.write(got)
    sess.log("  Diagnosis of sector 0x%06x (saved to %s):" % (sec, path))
    for k, v in rep.items():
        sess.log("    %-28s %s" % (k, v))
    return rep


def meta_window():
    return WINDOW


def cmd_dump(sess, outdir, addr_text, length_text):
    log = sess.log
    uid = sess.connect()["chip_uid"]
    addr, length = int(addr_text, 0), int(length_text or "0x1000", 0)
    if addr < 0 or length <= 0 or addr + length > FLASH_LIMIT:
        raise StopError("Range outside the 16 MB flash.")
    out = b""
    a = addr - addr % WINDOW
    while a < addr + length:
        _, d = sess.run_window_retry(a, WINDOW)
        out += d
        a += WINDOW
    off = addr - (addr - addr % WINDOW)
    data = out[off:off + length]
    path = os.path.join(os.path.expanduser("~"), "tonex-dump-%06x-%x.bin" % (addr, length))
    with open(path, "wb") as f:
        f.write(data)
    log("Read 0x%06x..0x%06x (%d bytes, read twice on the pedal). Saved %s" % (addr, addr + length, length, path))
    log("  0xFF bytes: %d, 0x00 bytes: %d, first 32: %s" % (data.count(0xFF), data.count(0), data[:32].hex()))
    b = latest_backup(outdir, uid)
    if b:
        ref = open(b, "rb").read()[addr:addr + length]
        diff = [i for i in range(length) if data[i] != ref[i]]
        log("  vs backup: %d byte(s) differ%s" % (len(diff), (", first at 0x%06x" % (addr + diff[0])) if diff else ""))
    return 0


def cmd_write_test(sess, outdir, yes, ask):
    log = sess.log
    log("Connecting ...")
    uid = sess.connect()["chip_uid"]
    path, meta, blob = load_verified_backup(outdir, uid)
    jed, w = jedec_int(meta["jedec"]), meta["window"]
    sec = next((a for a in range(meta["size"] - SECTOR, -1, -SECTOR)
                if blob[a:a + SECTOR] == b"\xff" * SECTOR), None)
    if sec is None:
        raise StopError("No blank 4 KB sector found in the backup; write test skipped.")
    win = sec - sec % w
    orig = blob[win:win + w]
    log("Test sector: 0x%06x (blank in the backup), inside window 0x%06x." % (sec, win))
    hdr, _ = sess.run_window_retry(win, w, fetch_data=False)
    if u32(hdr, 0x1C) != zlib.crc32(orig) & 0xFFFFFFFF:
        raise StopError("That window already differs from the backup. Run 'restore' first.")
    try:
        r0 = sess.run_writer(win, orig, False, jed)
    except (ProbeError, WriterError) as e:
        raise StopError("Writer dry run failed: %s. Nothing was written." % e)
    if (r0["would_write"], r0["identical"], r0["erases"], r0["programs"]) != (0, w // SECTOR, 0, 0):
        raise StopError("Writer dry run reported something unexpected (%s). Nothing was written." % r0)
    log("  0/4 writer dry run on the pedal (unarmed): %d sectors compared, 0 to write, nothing written" % r0["identical"])
    log("This erases and programs ONE blank 4 KB sector, checks it, then erases it back to blank.")
    if not yes and ask("Type WRITE-TEST to continue: ").strip() != "WRITE-TEST":
        log("Cancelled. Nothing was written.")
        return 1
    seed = os.urandom(8)
    pattern = b"".join(hashlib.sha256(seed + bytes([i])).digest() for i in range(SECTOR // 32))
    mod = bytearray(orig)
    mod[sec - win:sec - win + SECTOR] = pattern
    mod = bytes(mod)
    try:
        r1 = sess.run_writer(win, mod, True, jed)
        if (r1["written"], r1["identical"]) != (1, w // SECTOR - 1):
            raise StopError("Unexpected write count: %s" % r1)
        log("  1/4 pattern written: 1 sector erased + programmed, read back OK")
        hdr, _ = sess.run_window_retry(win, w, fetch_data=False)
        if u32(hdr, 0x1C) != zlib.crc32(mod) & 0xFFFFFFFF:
            raise WriterError("independent read does not show the pattern")
        log("  2/4 independent read confirms the pattern")
        r2 = sess.run_writer(win, orig, True, jed)
        if (r2["written"], r2["identical"]) != (1, w // SECTOR - 1):
            raise StopError("Unexpected restore count: %s" % r2)
        log("  3/4 sector restored to blank, read back OK")
        hdr, _ = sess.run_window_retry(win, w, fetch_data=False)
        if u32(hdr, 0x1C) != zlib.crc32(orig) & 0xFFFFFFFF:
            raise WriterError("independent read after restore does not match the backup")
        log("  4/4 independent read matches the backup again")
    except (ProbeError, WriterError) as e:
        log("Write test stopped: %s" % e)
        try:
            diagnose_sector(sess, win, sec, pattern, orig[sec - win:sec - win + SECTOR])
        except Exception as d:
            log("  (could not read the sector for diagnosis: %s)" % d)
        raise StopError("Fix it with: tonex_flash.py restore --window 0x%06x" % win)
    log("")
    log("WRITE TEST PASSED: erase, program, read-back and restore all work on this pedal.")
    return 0


def main(argv=None, rom=None, log=print, ask=input):
    ap = argparse.ArgumentParser(description="TONEX ONE+ flash identify / backup / verify (read-only)")
    ap.add_argument("command", nargs="?", default="identify",
                    choices=["identify", "backup", "verify", "restore", "write-test", "dump"])
    ap.add_argument("file", nargs="?", help="backup .bin (default: newest for this pedal); for dump: start address")
    ap.add_argument("length", nargs="?", help="dump: length in bytes (default 0x1000)")
    ap.add_argument("--window", action="append", help="restore: only this 128 KB window (repeatable), e.g. 0xfe0000")
    ap.add_argument("--dry-run", action="store_true", help="restore: compare and report only, write nothing")
    ap.add_argument("--yes", action="store_true", help="skip the typed confirmation")
    ap.add_argument("--dir", default=os.path.join(os.path.expanduser("~"), "tonex-backups"))
    a = ap.parse_args(argv)
    log("TONEX ONE+ flash tool %s (probe %s..., writer %s...)" % (TOOL_VERSION, PROBE_IMAGE_SHA256[:12], WRITER_IMAGE_SHA256[:12]))
    try:
        sess = Session(rom or Rom(), log)
        if a.command == "identify":
            return cmd_identify(sess, os.path.expanduser("~"))
        if a.command == "backup":
            return cmd_backup(sess, a.dir)
        if a.command == "verify":
            return cmd_verify(sess, a.dir, a.file)
        if a.command == "restore":
            return cmd_restore(sess, a.dir, a.file, a.dry_run, a.yes, ask, a.window)
        if a.command == "dump":
            if not a.file:
                raise StopError("dump needs an address, e.g. dump 0xfff000 0x1000")
            return cmd_dump(sess, a.dir, a.file, a.length)
        return cmd_write_test(sess, a.dir, a.yes, ask)
    except StopError as e:
        log("STOP: %s" % e)
        return 1
    except KeyboardInterrupt:
        log("\nStopped. Nothing was written to flash; run the same command again to resume.")
        return 130
    finally:
        try:
            (rom or sess.rom).close()
        except Exception:
            pass


# --- BEGIN GENERATED by firmware/probe/build.py (do not edit) ---
PROBE_IMAGE_SHA256 = "9adb822330bc3c47d19d65e04ce9c84f70216567dc83bc84ebb730df25052b5a"
PROBE_IMAGE_B64 = """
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
0vhAMSPwAQPC+EAxACMoSgGTAZuTQkDTT/DgI0/w/zLD+IAhw/iAIsP4hCHD+IQiw/iIIcP4iCLD
+Iwhw/iMIsP4kCHD+JAiw/iUIcP4lCLD+Jghw/iYIsP4nCHD+JwiACIaYU/0ABLD+Agtv/NPj7/z
b4/TaTuxm2grsQ1IDkoA9QFwAmCYR0/w4CMLSsP4DC3+50P4BBuI5wGbATMBk7fnAL9ICCIgUAoi
IAAALkAAWmICSAgiIAAAEesEAPoFnwQEJAAAAAAAAAAAAAAAAFoEGAgIMAQkAAAAAAAAAAALBBgI
CDAEJAAAAAAAAAAABQQEJAAAAAAAAAAAAAAAADUEBCQAAAAAAAAAAAAAAAAVBAQkAAAAAAAAAAAA
AAAAAQAAwAAAAMAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA
AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA
AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA
AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA
"""
WRITER_IMAGE_SHA256 = "95bd122669a40f325957b57778eaaf6201c3487674a1ae5d7b7d865ed08887f1"
WRITER_IMAGE_B64 = """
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
"""
# --- END GENERATED ---

if __name__ == "__main__":
    sys.exit(main())
