#!/usr/bin/env python3
"""
TONEX ONE / ONE+ boot-ROM probe (Phase 0, READ-ONLY).

Put the pedal in NXP recovery mode first (hold the stomp switch while
plugging in USB; it shows up as 1fc9:0135 "SE Blank RT Family"), then run:

    ~/nxp-tools/bin/python rom_probe.py

What it does
  - Talks only to the chip's mask-ROM serial downloader via NXP's `sdphost`.
  - Uses ONLY the SDP "read-register" command. It never writes a register,
    never loads code, never touches flash.
  - Reads every register twice and flags any mismatch.
  - Skips the fuse areas that can hold keys (SRK hash, OTPMK, SW_GP2, ...).

What it reports
  - Boot mode and boot device configuration (SRC_SBMR1/2)
  - Silicon revision (USB_ANALOG_DIGPROG)
  - FlexRAM bank configuration (IOMUXC_GPR16/17)
  - Non-secret fuse shadows (LOCK, CFG0-6, MEM0-4, ANA0-2)
and saves everything to ~/tonex-rom-probe.json.

Register addresses are for the i.MX RT1060 family (RT1061/1062/1064).
"""
import json
import os
import shutil
import subprocess
import sys
import tempfile
import time

VIDPID = "0x1fc9:0x0135"

# (name, address) - read-only, side-effect-free registers.
REGISTERS = [
    ("USB_ANALOG_DIGPROG", 0x400D8260),
    ("SRC_SBMR1", 0x400F8004),
    ("SRC_SRSR", 0x400F8008),
    ("SRC_SBMR2", 0x400F801C),
    # IOMUXC_GPR16/17 removed: the TONEX ONE+ boot ROM refuses SDP reads there.
]
# OCOTP fuse shadow registers, 0x10 apart. Deliberately stops at ANA2 (0x4F0):
# everything above can contain keys or key hashes and is not needed.
OCOTP_BASE = 0x401F4000
OCOTP_SHADOWS = [
    ("LOCK", 0x400), ("CFG0", 0x410), ("CFG1", 0x420), ("CFG2", 0x430),
    ("CFG3", 0x440), ("CFG4_BOOT_CFG0", 0x450), ("CFG5_BOOT_CFG1", 0x460),
    ("CFG6_BOOT_CFG2", 0x470), ("MEM0", 0x480), ("MEM1", 0x490),
    ("MEM2", 0x4A0), ("MEM3", 0x4B0), ("MEM4", 0x4C0),
    ("ANA0", 0x4D0), ("ANA1", 0x4E0), ("ANA2", 0x4F0),
]
for n, off in OCOTP_SHADOWS:
    REGISTERS.append(("OCOTP_" + n, OCOTP_BASE + off))


def find_sdphost():
    here = os.path.dirname(os.path.abspath(sys.executable))
    for cand in (os.path.join(here, "sdphost"), os.path.join(here, "sdphost.exe")):
        if os.path.exists(cand):
            return cand
    return shutil.which("sdphost")


def read32(sdphost, addr, tmpdir):
    out = os.path.join(tmpdir, "r_%08x.bin" % addr)
    if os.path.exists(out):
        os.remove(out)
    cmd = [sdphost, "-u", VIDPID, "read-register", hex(addr), "32", "4", "-o", out]
    p = subprocess.run(cmd, capture_output=True, text=True, timeout=30)
    if p.returncode != 0 or not os.path.exists(out):
        lines = [l for l in (p.stderr + "\n" + p.stdout).strip().splitlines()
                 if l.strip() and not l.startswith("See debug log")]
        return None, lines[0] if lines else "sdphost failed"
    data = open(out, "rb").read()
    if len(data) < 4:
        return None, "short read (%d bytes)" % len(data)
    return int.from_bytes(data[:4], "little"), None


def decode(values):
    d = {}
    sbmr2 = values.get("SRC_SBMR2")
    if sbmr2 is not None:
        bmod = (sbmr2 >> 24) & 3
        d["boot_mode"] = {0: "boot from fuses", 1: "serial downloader",
                          2: "internal boot", 3: "reserved"}[bmod]
        d["sec_config"] = sbmr2 & 3
    sbmr1 = values.get("SRC_SBMR1")
    if sbmr1 is not None:
        cfg1 = sbmr1 & 0xFF
        d["boot_cfg1"] = "0x%02x" % cfg1
        d["boot_device_bits_7_4"] = "0b{:04b}".format(cfg1 >> 4)
        d["boot_device_hint"] = ("FlexSPI serial NOR (tentative, check RM)"
                                 if (cfg1 >> 4) == 0 else "not FlexSPI NOR - check RM table")
    gpr16, gpr17 = values.get("IOMUXC_GPR16"), values.get("IOMUXC_GPR17")
    if gpr16 is not None and gpr17 is not None:
        src = "GPR17" if (gpr16 >> 2) & 1 else "fuses (GPR17 not selected)"
        counts = {"unused": 0, "OCRAM": 0, "DTCM": 0, "ITCM": 0}
        names = ["unused", "OCRAM", "DTCM", "ITCM"]
        for b in range(16):
            counts[names[(gpr17 >> (2 * b)) & 3]] += 1
        d["flexram"] = {"config_source": src,
                        "banks_32KB_from_GPR17": counts}
    dig = values.get("USB_ANALOG_DIGPROG")
    if dig is not None:
        d["digprog"] = "0x%08x" % dig
    return d


def main():
    sdphost = find_sdphost()
    if not sdphost:
        print("Cannot find sdphost. Run this with ~/nxp-tools/bin/python")
        return 2
    print("TONEX ROM probe (read-only). Using", sdphost)
    print("Pedal must be in recovery mode (1fc9:0135).\n")

    values, errors, mismatches = {}, {}, []
    with tempfile.TemporaryDirectory() as tmp:
        for name, addr in REGISTERS:
            a, err = read32(sdphost, addr, tmp)
            if err:
                errors[name] = err
                print("  %-22s 0x%08x  ERROR: %s" % (name, addr, err))
                if "not found" in err.lower() or "no device" in err.lower():
                    print("\nPedal not found in recovery mode. Replug with the footswitch held.")
                    return 1
                continue
            time.sleep(0.02)
            b, err2 = read32(sdphost, addr, tmp)
            ok = err2 is None and a == b
            if not ok:
                mismatches.append(name)
            values[name] = a
            print("  %-22s 0x%08x = 0x%08x%s" % (name, addr, a, "" if ok else "  (MISMATCH)"))

    report = {
        "tool": "tonex-one-to-nam tools/rom_probe.py",
        "time": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "device": VIDPID,
        "registers": {k: "0x%08x" % v for k, v in values.items()},
        "errors": errors,
        "mismatches": mismatches,
        "decoded": decode(values),
    }
    path = os.path.expanduser("~/tonex-rom-probe.json")
    with open(path, "w") as f:
        json.dump(report, f, indent=2)

    print("\nDecoded:")
    for k, v in report["decoded"].items():
        print("  %s: %s" % (k, v))
    print("\nRead errors: %d   Mismatches: %d" % (len(errors), len(mismatches)))
    print("Saved:", path)
    print("Nothing was written to the pedal.")
    return 0 if not mismatches else 1


if __name__ == "__main__":
    sys.exit(main())
