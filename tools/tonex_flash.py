#!/usr/bin/env python3
"""
TONEX ONE+ flash tool (Phase 0/1) - identify, back up and verify the pedal's
16 MB QSPI flash. READ-ONLY: nothing in this tool can write to the flash.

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

TOOL_VERSION = "1.0"
BASE = 0x20220000
MBOX = 0x20240000
P_NONCE, P_START, P_LEN = 0x0F00, 0x0F04, 0x0F08
DATA_OFF, WINDOW = 0x1000, 0x20000
SRC_SBMR2 = 0x400F801C
OCOTP_CFG0, OCOTP_CFG1 = 0x401F4410, 0x401F4420
HAB_OPEN = 0x56787856
MAGIC, MB_VERSION = 0x52505854, 3
FLASH_LIMIT = 16 << 20
STATUS = {0: "OK", 1: "still running (did not finish)", 2: "LUT safety check failed",
          3: "FlexSPI reset timeout", 4: "FlexSPI idle timeout", 5: "FlexSPI command error",
          6: "FlexSPI command timeout", 7: "no valid flash ID", 8: "LUT readback mismatch",
          9: "RX FIFO timeout", 10: "ROM flexspi_nor API not found / implausible",
          11: "ROM flexspi_nor get_config/init failed", 12: "bad window parameters",
          13: "the two flash passes differed"}
STAGES = {0: "start", 1: "controller setup", 2: "flash ID", 3: "status registers",
          4: "SFDP", 5: "data window", 6: "done"}


class ProbeError(Exception):
    pass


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


def main(argv=None, rom=None, log=print):
    ap = argparse.ArgumentParser(description="TONEX ONE+ flash identify / backup / verify (read-only)")
    ap.add_argument("command", nargs="?", default="identify", choices=["identify", "backup", "verify"])
    ap.add_argument("file", nargs="?", help="backup .bin to verify (default: newest for this pedal)")
    ap.add_argument("--dir", default=os.path.join(os.path.expanduser("~"), "tonex-backups"))
    a = ap.parse_args(argv)
    log("TONEX ONE+ flash tool %s - read-only (probe sha256 %s...)" % (TOOL_VERSION, PROBE_IMAGE_SHA256[:12]))
    try:
        sess = Session(rom or Rom(), log)
        if a.command == "identify":
            return cmd_identify(sess, os.path.expanduser("~"))
        if a.command == "backup":
            return cmd_backup(sess, a.dir)
        return cmd_verify(sess, a.dir, a.file)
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
0QAgQEEAIiAAAAAAAAAAACAAIiAAACIgAAAAAAAAAAAAACIgAAkAAAAAAAAAAAAAAAAAAAAAAAAA
AAAAAAAAAHK2A0iA8wiIAPA8+/7nAAAA/yMgAPEAUAD1EBABYHBHAPEAUAD1EBAAaHBHMLXAQwpE
CU2RQgHRwEMwvRH4ATtYQAgjQPMABAE7BOoFBITqUAD30e7nAL8gg7jtBksHSdH44CAC8AMCAyoD
0AE799EEIHBHACBwR4CEHgAAgCpA+LUFRg9GFkYcRv/35//YuSdLHSJE6gVF3/iYwMP4uCBA9isC
WmEBIsP4oHBA9goHw/ikUAVGw/iwIFppEuoHAQPQHUsFIBpg+L3SBwTUATVlRfLRBiD35wtGFU0V
SdX48CDSsrTrwg8E2QEzi0L20Qkg6ecAIxFNpxmcQlP4BcAL2ZkZACIs+gL+GCoB+AHrA9C5QgLx
CAL10QQznELs2ANLHSLD+LggISJaYcznAL8AgCpAgIQeAEgIIiAAgSpA8LUeSQAkDkYAIi3gECUn
+gXwwPOFIwIrBdkJKx/QDCsd0AAg8L0BKxnRwLKfKBi/WigMvwEjACMLKAi/Q/ABAwUoCL9D8AED
NSgIv0PwAQMruaDxFQNYQlhBACji0AAt1NABMgQqA9BW+AR7ACXO5wE0EDEGLMbRASDT5+AHIiAt
6fBPT/RwYJWw//cp/1JKA0ZSSQAgAvgBC4pC+9FQSgAgUEkC+AELikL70U5JACD/9xD/AyEEIExM
//cL/xlGCCD/9wf/ASEMIP/3A/+hb2gg//f//tT4gBBsIP/3+v7haXAg//f2/v/3iv8AKADwDIIB
IRAg//ft/qNvE/AMDwLRQ/AMA6NnOUs6SjpPGWiYGAQz//fe/rtC+NFP9AAT22mruQokNUshRgwg
/CL/99H+GWh0IP/3zf4nSQAg//fV/gFG/CAVsL3o8E//98K+HGkALObQGWiAIP/3u/4haIQg//e3
/mNqo/UAErL1AD/Y0tsH1tVjaKP1ABKy9QA/0NIT8AEDAZPM0AAmG03f+HCAsUYF8QQKGkoAIwEz
QvgEm4Ar+tFY+AS7BKpRRmNqACDN6QS5mEcCRllGiCD/94n+EUaMIP/3hf7qsQAuAPCGgQskp+cA
vwAAJCAAASQgAAIkIPAFJCBUWFBSAMAPQBSAH0DsgeC/BIIfQEgIIiBACCIgTAgiIFFGY2gQRphH
AUaQIP/3Xv4AKdfRKXyYIP/3WP6+S2ltnCC+Sv/3Uv6V+EoQoCD/903+GWiYGAQz//dI/rtC+NH/
92j+BEYAKH/0aa+0S5QgGWj/9zv+EfDAD0DwPoGwS7BKsU6aYQIisEnaYQAiEwEVRgEyA/EQBAUt
lL+YWQAgWFAEM6NC99EQKvDRpEsAJaRKpU6aYQEi2mErASxGATUD8RAABSxfWJS/mlkAIpdCQPAp
gQQzg0L00RAt7dECIShG//cD/gAhAyMDqghG//cz/gRGACh/9CKvnfgOMBQgnfgNIBsEnfgMEEPq
AiMDqhlDAyP/9+r9IUYgRv/3HP4ERgAof/QLr534DjB4IJ34DSAbBJ34DBBD6gIjGUP/99X9FCD/
99j9A0Z4IP/31P2DQkDw6oAAKwDw54Bv8H9Ck0IA8OKAKEYmRiVGAyH/9739ASMDqgAh6Bz/9+39
BEYAKH/03K7qAJ34DDABNZNAAy1G6gMG7NExRhggJUZsTv/3pP0EIRAg//eg/UAjqhkpRgEg//fQ
/QRGACh/9L+uQDW19YB/8dEqRmFJJUYmRv/3mP0BRigg//eI/UAjBKoxRgEg//e4/QRGACh/9Keu
QDYoRkAiBKn/94T9tvWAfwVG69EBRiwg//dw/QUhECD/92z9QPYEcP/3bv0HRkD2CHD/92n9BkY5
RqQgcx7/9139MUYkIP/3Wf2z9QA/dtJH6gYFFfA/BXHRt/GAf27Sx/GAc55CatioRt/4+KBAIwjr
CgIH6wgBAiD/93X9BEYAKH/0ZK4I8UAIRkXv2DVJMkahRqBG3/jQsP/3O/0BRhwg//cr/UAjBKoH
6wgBAiD/91r9BEYAKH/0Sa5AIgSpKEb/9yf9BKoFRgjrCgMI6wsBEvgBC5P4AMCERSXQCfEBCQjx
QAhGRd3YKUYgIP/3Bf1JRqgg//cB/RG7BiEQIP/3/Pwj5gGeWuZB8AICIfDCARpgQfACAhpgGWD/
9xL9BEYAKD/0s64R5gEzmULQ0dfnAiQL5ggkCeYHJAfmDCQF5g0kA+YAvxSAH0Dsg+C/AIAqQPBa
8FrgByIgAIIqQAABJCAAECQgQBAkIHO1P0sAIT9Kk0Jx0//3lv1P8OAi0vgUPdsDHtUAI8L4hD2/
80+P0viAPUP24HTD88kAw/NOM1sBA+oEBgFGRuqBdQE5wvhsX/nSIDsT8SAP8tG/80+Pv/NvjytK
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
# --- END GENERATED ---

if __name__ == "__main__":
    sys.exit(main())
