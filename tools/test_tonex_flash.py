"""End-to-end tests for tools/tonex_flash.py with the real probe C code running
in the host simulator. Run: python3 tools/test_tonex_flash.py
Needs gcc (simulator) and arm-none-eabi-gcc (pedal image)."""
import base64
import hashlib
import json
import os
import re
import struct
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
PROBE = os.path.join(ROOT, "firmware", "probe")
sys.path.insert(0, HERE)
import tonex_flash as t  # noqa: E402

TMP = tempfile.mkdtemp()
SIM = os.path.join(TMP, "probe_sim")
WSIM = os.path.join(TMP, "writer_sim")
FLASH = os.path.join(TMP, "flash.bin")          # reference: the "stock" flash
READ_OPS = {0x9F, 0x5A, 0x0B, 0x05, 0x35, 0x15}
WRITER_OPS = {0x9F, 0x0B, 0x05, 0x35, 0x15, 0x06, 0x20, 0x02}
FORBIDDEN = {0xC7, 0x60, 0xD8, 0x52, 0x01, 0x31, 0x11, 0x99, 0x66, 0xB9, 0x38}


def build_sim():
    cc = ["gcc", "-O2", "-Wall", "-Wextra", "-Werror", "-DHOST_SIM"]
    subprocess.check_call(cc + ["-o", SIM, os.path.join(PROBE, "probe.c"), os.path.join(PROBE, "sim.c")])
    subprocess.check_call(cc + ["-DSIM_WRITER", "-o", WSIM, os.path.join(PROBE, "writer.c"), os.path.join(PROBE, "sim.c")])
    subprocess.check_call([SIM, os.path.join(TMP, "x"), "1", "0", "0x40"], env=dict(os.environ, SIM_FLASH_FILE=FLASH))


def new_flash():
    path = tempfile.mktemp(dir=TMP)
    open(path, "wb").write(open(FLASH, "rb").read())
    return path


class FakeRom:
    """Stands in for the NXP ROM over USB. 'jump' runs the real probe or writer C code
    in the simulator against a persistent simulated flash file."""
    OCRAM = 0x20200000

    def __init__(self, flash, uid=(0x6d6095d3, 0x411241d7), die_after_jumps=None, corrupt_reads=0, sabotage=None):
        self.ram = bytearray(0x80000)
        self.flash, self.uid, self.jumps, self.die_after = flash, uid, 0, die_after_jumps
        self.corrupt_reads, self.opened = corrupt_reads, False
        self.erase_log = flash + ".erases"
        self.sabotage = sabotage          # (addr, len): garble flash here after the first writer run

    def open(self):
        if self.die_after is not None and self.jumps > self.die_after:
            return False
        self.opened = True
        return True

    def close(self):
        self.opened = False

    def read(self, addr, n):
        assert self.opened
        regs = {t.SRC_SBMR2: 0x01000000, t.OCOTP_CFG0: self.uid[0], t.OCOTP_CFG1: self.uid[1]}
        if addr in regs:
            return struct.pack("<I", regs[addr])
        o = addr - self.OCRAM
        out = bytes(self.ram[o:o + n])
        if self.corrupt_reads and n > 0x1000:
            self.corrupt_reads -= 1
            out = out[:100] + bytes([out[100] ^ 0x40]) + out[101:]
        return out

    def write_file(self, addr, data):
        assert self.opened
        o = addr - self.OCRAM
        self.ram[o:o + len(data)] = data

    def hab(self):
        return t.HAB_OPEN

    def jump(self, addr):
        assert addr == t.BASE
        code = bytes(self.ram[t.BASE - self.OCRAM:t.BASE - self.OCRAM + 0x2000])
        pimg, wimg = base64.b64decode(t.PROBE_IMAGE_B64), base64.b64decode(t.WRITER_IMAGE_B64)
        if code[:len(wimg)] == wimg:
            exe = WSIM
        elif code[:len(pimg)] == pimg:
            exe = SIM
        else:
            raise AssertionError("unknown image uploaded")
        self.jumps += 1
        mo = t.MBOX - self.OCRAM
        mbin, mout = os.path.join(TMP, "mbin"), os.path.join(TMP, "mout")
        open(mbin, "wb").write(self.ram[mo:mo + 0x21000])
        env = dict(os.environ, SIM_MBOX_IN=mbin, SIM_FLASH_FILE=self.flash, SIM_ERASE_LOG=self.erase_log)
        subprocess.check_call([exe, mout], env=env)
        mb = open(mout, "rb").read()
        self.ram[mo:mo + len(mb)] = mb
        armed = struct.unpack_from("<I", self.ram, mo + t.P_ARM)[0] == t.ARM_MAGIC
        if exe == WSIM and armed and self.sabotage:
            a, n = self.sabotage
            f = bytearray(open(self.flash, "rb").read())
            for i in range(a, a + n):
                f[i] = 0x00
            open(self.flash, "wb").write(f)
            self.sabotage = None

    def erases(self):
        return open(self.erase_log).read().split() if os.path.exists(self.erase_log) else []


def fast_session_defaults():
    t.Session.post_jump_delay = 0
    t.Session.return_timeout = 0.05
    t.Session.poll_interval = 0.01


def run(argv, rom, answer="no"):
    logs = []
    rc = t.main(argv, rom=rom, log=logs.append, ask=lambda _p: answer)
    return rc, "\n".join(logs)


def test_embedded_image_matches_fresh_build_and_ivt():
    subprocess.check_call([sys.executable, os.path.join(PROBE, "build.py")], stdout=subprocess.DEVNULL)
    import importlib
    importlib.reload(t)
    fast_session_defaults()
    img = base64.b64decode(t.PROBE_IMAGE_B64)
    assert hashlib.sha256(img).hexdigest() == t.PROBE_IMAGE_SHA256
    assert img == open(os.path.join(PROBE, "build", "probe_ivt.bin"), "rb").read()
    hdr, entry, _, dcd, bd, self_, csf, _ = struct.unpack_from("<8I", img, 0)
    assert (hdr, entry, dcd, bd, self_, csf) == (0x402000D1, t.BASE + 0x41, 0, t.BASE + 0x20, t.BASE, 0)
    assert struct.unpack_from("<3I", img, 0x20) == (t.BASE, len(img), 0)


def lut_commands(name, sym, b64, ops_ok):
    elf = os.path.join(PROBE, "build", name + ".elf")
    syms = subprocess.check_output(["arm-none-eabi-nm", "-S", elf], text=True)
    mt = re.search(r"^([0-9a-f]+) ([0-9a-f]+) [rRtT] %s$" % sym, syms, re.M)
    addr, size = int(mt.group(1), 16), int(mt.group(2), 16)
    img = base64.b64decode(b64)
    cmds = []
    for w in struct.unpack_from("<%dI" % (size // 4), img, addr - t.BASE):
        for ins in (w & 0xFFFF, w >> 16):
            op = ins >> 10
            assert op in ops_ok, hex(ins)
            if op == 0x01:
                cmds.append(ins & 0xFF)
    return cmds


def test_pedal_image_lut_is_read_only():
    cmds = lut_commands("probe", "k_lut", t.PROBE_IMAGE_B64, (0x00, 0x01, 0x02, 0x09, 0x0C))
    assert cmds and set(cmds) <= READ_OPS


def test_writer_image_lut_allow_list():
    cmds = lut_commands("writer", "k_wlut", t.WRITER_IMAGE_B64, (0x00, 0x01, 0x02, 0x08, 0x09, 0x0C))
    assert set(cmds) == WRITER_OPS and not set(cmds) & FORBIDDEN, cmds
    pimg = base64.b64decode(t.PROBE_IMAGE_B64)
    assert hashlib.sha256(pimg).hexdigest() == "9adb822330bc3c47d19d65e04ce9c84f70216567dc83bc84ebb730df25052b5a", \
        "the hardware-tested read-only probe image changed"


def test_probe_rejects_window_past_end():
    out = os.path.join(TMP, "m.bin")
    subprocess.check_call([SIM, out, "5", hex(0xFF0000), hex(0x20000)])
    m = open(out, "rb").read()
    assert t.u32(m, 0x0C) == 12


def test_identify():
    home = tempfile.mkdtemp()
    old = os.environ.get("HOME")
    os.environ["HOME"] = home
    try:
        rc, log = run(["identify"], FakeRom(new_flash()))
    finally:
        os.environ["HOME"] = old
    assert rc == 0, log
    assert "Winbond" in log and "GPIO_SD_B0_00" in log and "signed=False" in log, log


def make_verified_backup(flash):
    d = tempfile.mkdtemp()
    rc, log = run(["backup", "--dir", d], FakeRom(flash, die_after_jumps=40))
    assert rc == 1 and "did not come back" in log, log
    assert any(f.endswith(".partial") for f in os.listdir(d))
    rc, log = run(["backup", "--dir", d], FakeRom(flash, corrupt_reads=1))
    assert rc == 0 and "Resuming the backup: 40 of 128" in log and "retrying" in log and "BACKUP COMPLETE" in log, log
    bins = [f for f in os.listdir(d) if f.endswith(".bin")]
    assert len(bins) == 1 and not any(f.endswith((".partial", ".progress.json")) for f in os.listdir(d))
    path = os.path.join(d, bins[0])
    rc, log = run(["verify", "--dir", d], FakeRom(flash))
    assert rc == 0 and "VERIFIED" in log, log
    return d, path


def test_backup_interrupt_resume_verify_and_tamper():
    flash = new_flash()
    d, path = make_verified_backup(flash)
    ref = open(FLASH, "rb").read()
    assert open(path, "rb").read() == ref
    meta = json.load(open(path[:-4] + ".json"))
    assert meta["sha256"] == hashlib.sha256(ref).hexdigest() and meta["chip_uid"] == "411241D76D6095D3"
    rc, log = run(["verify", path, "--dir", d], FakeRom(flash, uid=(1, 2)))
    assert rc == 1 and "different pedal" in log, log
    blob = bytearray(open(path, "rb").read())
    blob[0x123456] ^= 1
    open(path, "wb").write(blob)
    rc, log = run(["verify", "--dir", d], FakeRom(flash))
    assert rc == 1 and "changed or damaged" in log, log


def test_restore_dry_run_writes_nothing():
    flash = new_flash()
    d, path = make_verified_backup(flash)
    rom = FakeRom(flash)
    rc, log = run(["restore", "--dry-run", "--dir", d], rom)
    assert rc == 0 and "would write 0 sector(s)" in log and "Nothing was written" in log, log
    assert rom.erases() == [] and open(flash, "rb").read() == open(FLASH, "rb").read()
    rc, log = run(["restore", "--dir", d], FakeRom(flash))
    assert rc == 0 and "already matches the backup" in log, log


def test_write_test_round_trip():
    flash = new_flash()
    d, _ = make_verified_backup(flash)
    rom = FakeRom(flash)
    rc, log = run(["write-test", "--dir", d], rom, answer="nope")
    assert rc == 1 and "Cancelled" in log and "0/4 writer dry run" in log and rom.erases() == [], log
    rc, log = run(["write-test", "--dir", d], rom, answer="WRITE-TEST")
    assert rc == 0 and "WRITE TEST PASSED" in log, log
    e = rom.erases()
    assert len(e) == 2 and e[0] == e[1] == "0xfff000", e      # the last sector, erased twice, nothing else
    assert open(flash, "rb").read() == open(FLASH, "rb").read()


def test_restore_after_damage_boot_header_last():
    flash = new_flash()
    d, path = make_verified_backup(flash)
    f = bytearray(open(flash, "rb").read())
    for a in (0x10, 0x1003, 0x5000, 0x400123, 0xABCDEF, 0xFFF000):   # "other firmware" changes
        f[a] ^= 0x5A
    open(flash, "wb").write(f)
    rom = FakeRom(flash)
    rc, log = run(["restore", "--dry-run", "--dir", d], rom)
    assert rc == 0 and "would write 6 sector(s) in 4 window(s)" in log and rom.erases() == [], log
    rc, log = run(["restore", "--dir", d], rom, answer="no")
    assert rc == 1 and "Cancelled" in log and rom.erases() == []
    rc, log = run(["restore", "--dir", d], rom, answer="RESTORE")
    assert rc == 0 and "RESTORE COMPLETE AND VERIFIED" in log, log
    assert open(flash, "rb").read() == open(FLASH, "rb").read()
    e = rom.erases()
    assert sorted(e) == sorted(["0x000000", "0x001000", "0x005000", "0x400000", "0xabc000", "0xfff000"]), e
    assert e[-1] == "0x000000", "boot header sector must be written last: %s" % e


def test_restore_refuses_unverified_or_foreign_backup():
    flash = new_flash()
    d, path = make_verified_backup(flash)
    rc, log = run(["restore", "--dir", d], FakeRom(flash, uid=(7, 8)), answer="RESTORE")
    assert rc == 1 and "No backup for this pedal" in log, log
    rc, log = run(["restore", path, "--dir", d], FakeRom(flash, uid=(7, 8)), answer="RESTORE")
    assert rc == 1 and "different pedal" in log, log
    meta = json.load(open(path[:-4] + ".json"))
    meta["verified"] = []
    json.dump(meta, open(path[:-4] + ".json", "w"))
    rom = FakeRom(flash)
    rc, log = run(["restore", "--dir", d], rom, answer="RESTORE")
    assert rc == 1 and "not passed 'verify'" in log and rom.erases() == [], log


def test_write_test_failure_is_diagnosed_and_window_restore_fixes_it():
    flash = new_flash()
    d, _ = make_verified_backup(flash)
    rom = FakeRom(flash, sabotage=(0xFFF000, 0x1000))
    rc, log = run(["write-test", "--dir", d], rom, answer="WRITE-TEST")
    assert rc == 1 and "Diagnosis of sector 0xfff000" in log and "bytes_00" in log and "restore --window 0xfe0000" in log, log
    assert open(flash, "rb").read() != open(FLASH, "rb").read()
    rom = FakeRom(flash)
    os.remove(rom.erase_log)
    rc, log = run(["restore", "--window", "0xfe0000", "--dir", d], rom, answer="RESTORE")
    assert rc == 0 and "RESTORE COMPLETE AND VERIFIED for window(s) 0xfe0000" in log, log
    assert "compared   1/1" in log, log
    assert open(flash, "rb").read() == open(FLASH, "rb").read()
    assert rom.erases() == ["0xfff000"], rom.erases()


def test_dump_compares_with_backup():
    flash = new_flash()
    d, _ = make_verified_backup(flash)
    home = tempfile.mkdtemp()
    old = os.environ["HOME"]
    os.environ["HOME"] = home
    try:
        rc, log = run(["dump", "0x1000", "0x20", "--dir", d], FakeRom(flash))
    finally:
        os.environ["HOME"] = old
    assert rc == 0 and "vs backup: 0 byte(s) differ" in log, log
    assert open(os.path.join(home, "tonex-dump-001000-20.bin"), "rb").read() == open(FLASH, "rb").read()[0x1000:0x1020]


if __name__ == "__main__":
    build_sim()
    fast_session_defaults()
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("PASS", name)
