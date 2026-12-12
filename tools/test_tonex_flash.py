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
FLASH = os.path.join(TMP, "flash.bin")
READ_OPS = {0x9F, 0x5A, 0x0B, 0x05, 0x35, 0x15}


def build_sim():
    subprocess.check_call(["gcc", "-O2", "-Wall", "-Wextra", "-Werror", "-DHOST_SIM", "-o", SIM,
                           os.path.join(PROBE, "probe.c"), os.path.join(PROBE, "sim.c")])
    env = dict(os.environ, SIM_FLASH_OUT=FLASH)
    subprocess.check_call([SIM, os.path.join(TMP, "x"), "1", "0", "0x40"], env=env)


class FakeRom:
    """Stands in for the NXP ROM over USB. 'jump' runs the real probe in the simulator."""
    OCRAM = 0x20200000

    def __init__(self, uid=(0x6d6095d3, 0x411241d7), die_after_jumps=None, corrupt_reads=0):
        self.ram = bytearray(0x80000)
        self.uid, self.jumps, self.die_after = uid, 0, die_after_jumps
        self.corrupt_reads, self.opened = corrupt_reads, False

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
        img = base64.b64decode(t.PROBE_IMAGE_B64)
        assert bytes(self.ram[t.BASE - self.OCRAM:][:len(img)]) == img, "probe not uploaded"
        self.jumps += 1
        nonce, start, length = struct.unpack_from("<III", self.ram, t.MBOX - self.OCRAM + t.P_NONCE)
        out = os.path.join(TMP, "mbox.bin")
        subprocess.check_call([SIM, out, hex(nonce), hex(start), hex(length)])
        mb = open(out, "rb").read()
        o = t.MBOX - self.OCRAM
        self.ram[o:o + len(mb)] = mb


def fast_session_defaults():
    t.Session.post_jump_delay = 0
    t.Session.return_timeout = 0.05
    t.Session.poll_interval = 0.01


def run(argv, rom):
    logs = []
    rc = t.main(argv, rom=rom, log=logs.append)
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


def test_pedal_image_lut_is_read_only():
    elf = os.path.join(PROBE, "build", "probe.elf")
    syms = subprocess.check_output(["arm-none-eabi-nm", "-S", elf], text=True)
    mt = re.search(r"^([0-9a-f]+) ([0-9a-f]+) [rRtT] k_lut$", syms, re.M)
    addr, size = int(mt.group(1), 16), int(mt.group(2), 16)
    img = base64.b64decode(t.PROBE_IMAGE_B64)
    cmds = []
    for w in struct.unpack_from("<%dI" % (size // 4), img, addr - t.BASE):
        for ins in (w & 0xFFFF, w >> 16):
            op = ins >> 10
            assert op in (0x00, 0x01, 0x02, 0x09, 0x0C), hex(ins)
            if op == 0x01:
                cmds.append(ins & 0xFF)
    assert cmds and set(cmds) <= READ_OPS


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
        rc, log = run(["identify"], FakeRom())
    finally:
        os.environ["HOME"] = old
    assert rc == 0, log
    assert "Winbond" in log and "GPIO_SD_B0_00" in log and "signed=False" in log, log


def test_backup_interrupt_resume_verify_and_tamper():
    d = tempfile.mkdtemp()
    rc, log = run(["backup", "--dir", d], FakeRom(die_after_jumps=40))
    assert rc == 1 and "did not come back" in log, log
    assert any(f.endswith(".partial") for f in os.listdir(d)) and any(f.endswith(".progress.json") for f in os.listdir(d))
    rc, log = run(["backup", "--dir", d], FakeRom(corrupt_reads=1))
    assert rc == 0 and "Resuming the backup: 40 of 128" in log and "retrying" in log and "BACKUP COMPLETE" in log, log
    bins = [f for f in os.listdir(d) if f.endswith(".bin")]
    assert len(bins) == 1 and not any(f.endswith((".partial", ".progress.json")) for f in os.listdir(d))
    path = os.path.join(d, bins[0])
    flash = open(FLASH, "rb").read()
    assert open(path, "rb").read() == flash, "backup differs from simulated flash"
    meta = json.load(open(path[:-4] + ".json"))
    assert meta["sha256"] == hashlib.sha256(flash).hexdigest() and meta["size"] == 16 << 20
    assert meta["chip_uid"] == "411241D76D6095D3" and len(meta["window_crc32"]) == 128

    rc, log = run(["verify", "--dir", d], FakeRom())
    assert rc == 0 and "VERIFIED" in log, log
    assert len(json.load(open(path[:-4] + ".json"))["verified"]) == 1

    rc, log = run(["verify", path, "--dir", d], FakeRom(uid=(1, 2)))
    assert rc == 1 and "different pedal" in log, log

    blob = bytearray(open(path, "rb").read())
    blob[0x123456] ^= 1
    open(path, "wb").write(blob)
    rc, log = run(["verify", "--dir", d], FakeRom())
    assert rc == 1 and "changed or damaged" in log, log


if __name__ == "__main__":
    build_sim()
    fast_session_defaults()
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("PASS", name)
