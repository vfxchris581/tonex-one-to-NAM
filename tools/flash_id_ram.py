#!/usr/bin/env python3
"""
TONEX ONE / ONE+ flash identification (Phase 0, READ-ONLY flash access).

Loads a small probe program (firmware/probe, embedded below) into the pedal's
on-chip RAM through the NXP boot ROM's USB serial downloader, runs it, and
reads its results back. Nothing is written to flash; unplugging the pedal
clears everything.

The probe only reads the flash: its FlexSPI command table contains JEDEC ID,
SFDP, fast-read and status-read commands and nothing else (checked on the chip
before use and in this repo's tests). See firmware/probe/probe.c.

Before running anything on the pedal this tool checks:
  - the chip is in serial-downloader mode with HAB open,
  - RAM written over USB can be read back (so results can be collected),
  - the probe image matches its SHA-256 and reads back bit-exact after upload.

Usage (pedal in recovery mode: hold the footswitch while plugging in USB):
    ~/nxp-tools/bin/python flash_id_ram.py
Outputs:
    ~/tonex-flash-probe.json   report (safe to share)
    ~/tonex-flash-head.bin     first 16 KB of flash (IK's code - keep private)
"""
import base64
import hashlib
import json
import math
import os
import struct
import sys
import time
import zlib

BASE = 0x20220000
MBOX = 0x20240000
MBOX_NONCE = 0x7F00
SRC_SBMR2 = 0x400F801C
HAB_OPEN = 0x56787856
MAGIC = 0x52505854
STATUS = {0: "OK", 1: "still running (did not finish)", 2: "LUT safety check failed",
          3: "FlexSPI reset timeout", 4: "FlexSPI idle timeout", 5: "FlexSPI command error",
          6: "FlexSPI command timeout", 7: "no valid flash ID (stopped before reading data)",
          8: "LUT readback mismatch", 9: "RX FIFO timeout"}
STAGES = {0: "start", 1: "controller setup", 2: "flash ID", 3: "status registers",
          4: "SFDP", 5: "firmware header", 6: "done"}


# --------------------------------------------------------------------- SDP
class Rom:
    def __init__(self):
        try:
            from spsdk.sdp.sdp import SDP
            from spsdk.sdp.interfaces.usb import SdpUSBInterface
        except Exception as e:
            sys.exit("Cannot import spsdk (%s). Run with ~/nxp-tools/bin/python" % e)
        self.SDP, self.If, self.sdp = SDP, SdpUSBInterface, None

    def find(self):
        return self.If.scan(device_id="0x1fc9:0x0135", timeout=10000)

    def open(self):
        devs = self.find()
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

    def r32(self, addr):
        return struct.unpack("<I", self.read(addr, 4))[0]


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


def parse_mailbox(m, nonce):
    """Validate a mailbox dump (bytes from MBOX). Returns (ok, info, sfdp, head)."""
    info = {"magic_ok": u32(m, 0) == MAGIC, "version": u32(m, 4),
            "nonce_ok": u32(m, 8) == nonce, "header_crc_ok": u32(m, 0x7C) == zlib.crc32(m[:0x7C]) & 0xFFFFFFFF,
            "status": STATUS.get(u32(m, 0x0C), "code %d" % u32(m, 0x0C)),
            "stage": STAGES.get(u32(m, 0x10), str(u32(m, 0x10))),
            "ccgr4_before": hex(u32(m, 0x68)), "ccgr6_before": hex(u32(m, 0x6C)),
            "cscmr1_before": hex(u32(m, 0x70)), "last_intr": hex(u32(m, 0x74)),
            "pins_before": {n: {"mux": hex(u32(m, 0x30 + 4 * i)), "pad": hex(u32(m, 0x4C + 4 * i))}
                            for i, n in enumerate(["DQS", "SS0_B", "SCLK", "DATA0", "DATA1", "DATA2", "DATA3"])}}
    if not (info["magic_ok"] and info["nonce_ok"] and info["header_crc_ok"]):
        return False, info, None, None
    hl = u32(m, 0x24)
    sfdp, head = m[0x100:0x200], m[0x200:0x200 + hl]
    info["checks"] = {
        "jedec_twice_equal": u32(m, 0x14) == u32(m, 0x78),
        "sfdp_device_passes_equal": u32(m, 0x28) == u32(m, 0x2C),
        "sfdp_crc_matches_transfer": u32(m, 0x28) == zlib.crc32(sfdp) & 0xFFFFFFFF,
        "head_device_passes_equal": u32(m, 0x1C) == u32(m, 0x20),
        "head_crc_matches_transfer": u32(m, 0x1C) == zlib.crc32(head) & 0xFFFFFFFF,
    } if info["status"] == "OK" else {}
    j = u32(m, 0x14)
    info["jedec"] = [j & 0xFF, (j >> 8) & 0xFF, (j >> 16) & 0xFF]
    s = u32(m, 0x18)
    info["sr"] = [s & 0xFF, (s >> 8) & 0xFF, (s >> 16) & 0xFF]
    return info["status"] == "OK", info, sfdp, head


# --------------------------------------------------------------------- main
def main():
    img = base64.b64decode(PROBE_IMAGE_B64)
    if hashlib.sha256(img).hexdigest() != PROBE_IMAGE_SHA256:
        sys.exit("Embedded probe image is corrupt (SHA-256 mismatch). Re-download this file.")
    print("TONEX flash identification - RAM probe, read-only flash access")
    print("probe image %d bytes, sha256 %s...\n" % (len(img), PROBE_IMAGE_SHA256[:16]))
    rom = Rom()
    report = {"tool": "tonex-one-to-nam tools/flash_id_ram.py", "probe_sha256": PROBE_IMAGE_SHA256,
              "time": time.strftime("%Y-%m-%dT%H:%M:%S%z"), "flash_writes": 0}
    home = os.path.expanduser("~")

    def save(code):
        with open(os.path.join(home, "tonex-flash-probe.json"), "w") as f:
            json.dump(report, f, indent=2)
        print("\nSaved: %s" % os.path.join(home, "tonex-flash-probe.json"))
        print("Flash writes: 0. Unplug the pedal and replug normally when done.")
        return code

    print("1/6 Connecting to the boot ROM ...")
    if not rom.open():
        sys.exit("Pedal not found in recovery mode. Unplug, hold the footswitch, plug in, release.")
    try:
        sbmr2 = rom.r32(SRC_SBMR2)
        rom.sdp.read_status()           # ERROR_STATUS; the HAB mode word arrives with it
        hab = rom.sdp.hab_status        # 0x56787856 = HAB open (same as sdphost error-status)
    except Exception as e:
        report["error"] = "cannot talk to the ROM: %s" % e
        print("ERROR:", report["error"], "- unplug and try again.")
        return save(1)
    report["sbmr2"], report["hab_status"] = hex(sbmr2), hex(hab or 0)
    if (sbmr2 >> 24) & 3 != 1 or hab != HAB_OPEN:
        report["error"] = "not in serial downloader with HAB open (SBMR2=0x%08x, HAB=0x%08x)" % (sbmr2, hab or 0)
        print("STOP:", report["error"])
        return save(1)

    print("2/6 Checking results can be read back from RAM ...")
    nonce = struct.unpack("<I", os.urandom(4))[0] | 1
    try:
        rom.sdp.write_file(MBOX, bytes(0x200))
        rom.sdp.write_file(MBOX + MBOX_NONCE, struct.pack("<I", nonce))
        if rom.r32(MBOX + MBOX_NONCE) != nonce or rom.read(MBOX, 0x200) != bytes(0x200):
            raise IOError("RAM read-back mismatch")
    except Exception as e:
        report["error"] = "RAM read-back over USB not possible (%s). Probe NOT run." % e
        print("STOP:", report["error"])
        return save(1)

    print("3/6 Uploading the probe to RAM and verifying it ...")
    try:
        rom.sdp.write_file(BASE, img)
        if rom.read(BASE, len(img)) != img:
            raise IOError("uploaded image does not read back identically")
    except Exception as e:
        report["error"] = "upload failed (%s). Probe NOT run." % e
        print("STOP:", report["error"])
        return save(1)

    print("4/6 Running the probe (the pedal disconnects and reconnects) ...")
    try:
        rom.sdp.jump_and_run(BASE)
    except Exception:
        pass  # the ROM may not answer once our code is running
    rom.close()
    time.sleep(3.0)

    print("5/6 Waiting for the boot ROM to come back ...")
    m = None
    deadline = time.time() + 40
    while time.time() < deadline and m is None:
        try:
            if rom.open():
                hdr = rom.read(MBOX, 0x80)
                if u32(hdr, 0) == MAGIC and u32(hdr, 8) == nonce:
                    m = rom.read(MBOX, 0x200 + u32(hdr, 0x24))
                    m2 = rom.read(MBOX, len(m))
                    report["mailbox_read_twice_equal"] = m == m2
                else:
                    rom.close()
        except Exception:
            rom.close()
        if m is None:
            time.sleep(1.0)
    rom.close()
    if m is None:
        report["error"] = ("The probe did not report back within 40 s. Nothing was written to flash. "
                           "Unplug the pedal; it will start normally.")
        print("ERROR:", report["error"])
        return save(1)

    print("6/6 Checking and analysing the results ...")
    ok, info, sfdp, head = parse_mailbox(m, nonce)
    report["probe"] = {k: v for k, v in info.items() if k not in ("jedec", "sr")}
    if not ok:
        print("Probe status: %s (stage: %s)" % (info["status"], info["stage"]))
        return save(1)
    report["flash"] = analyse(info["jedec"], info["sr"], sfdp, head)
    with open(os.path.join(home, "tonex-flash-head.bin"), "wb") as f:
        f.write(head)
    fl, fw = report["flash"], report["flash"]["firmware_header"]
    print("")
    print("Flash chip     : %s  (JEDEC %s)" % (fl["manufacturer"], fl["jedec_id"]))
    print("Size           : JEDEC %s / SFDP %s bytes" % (fl.get("size_from_jedec_bytes", "?"), fl.get("size_from_sfdp_bytes", "?")))
    print("Status regs    : %s" % fl["status_regs"])
    print("Boot header    : FCB=%s  IVT=%s  signed=%s" % (fw["fcb_tag_FCFB"], fw["ivt_present"], fw.get("hab_signed")))
    print("Image          : start=%s length=%s" % (fw.get("image_start"), fw.get("image_length")))
    print("Vector table   : %s plaintext=%s" % (fw.get("vector_table_0x2000"), fw.get("vector_table_plausible_plaintext")))
    print("Code entropy   : %s bits/byte (encrypted ~8.0)" % fw["entropy_bits_per_byte_0x2000_0x4000"])
    print("Checks         : %s, mailbox read twice equal=%s" % (info["checks"], report["mailbox_read_twice_equal"]))
    print("Saved          : %s (IK's code - keep it private)" % os.path.join(home, "tonex-flash-head.bin"))
    good = all(info["checks"].values()) and report["mailbox_read_twice_equal"]
    return save(0 if good else 1)


# --- BEGIN GENERATED by firmware/probe/build.py (do not edit) ---
PROBE_IMAGE_SHA256 = "c59ed75dae4c6568452757d7305321331f9e5af1b8acee827ff6bf34f044cab2"
PROBE_IMAGE_B64 = """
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
"""
# --- END GENERATED ---

if __name__ == "__main__":
    sys.exit(main())
