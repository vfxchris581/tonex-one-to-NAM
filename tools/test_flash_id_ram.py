"""Tests for the RAM flash probe. Run: python3 tools/test_flash_id_ram.py
Needs gcc (host simulator) and arm-none-eabi-gcc (pedal image)."""
import base64, hashlib, os, re, struct, subprocess, sys, tempfile, zlib

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
PROBE = os.path.join(ROOT, "firmware", "probe")
sys.path.insert(0, HERE)
import flash_id_ram as t  # noqa: E402

READ_OPS = {0x9F, 0x5A, 0x0B, 0x05, 0x35, 0x15}


def sim_mailbox(nonce):
    with tempfile.TemporaryDirectory() as d:
        exe, out = os.path.join(d, "sim"), os.path.join(d, "mbox.bin")
        subprocess.check_call(["gcc", "-O2", "-Wall", "-Wextra", "-Werror", "-DHOST_SIM", "-o", exe,
                               os.path.join(PROBE, "probe.c"), os.path.join(PROBE, "sim.c")])
        subprocess.check_call([exe, out, hex(nonce)])
        return open(out, "rb").read()


def test_probe_in_simulator_end_to_end():
    m = sim_mailbox(0xA5A5F00D)
    ok, info, sfdp, head = t.parse_mailbox(m, 0xA5A5F00D)
    assert ok and info["stage"] == "done" and all(info["checks"].values()), info
    assert info["version"] == 2 and info["rom_option0"] == "0xc0000001" and info["rom_init_rc"] == 0
    assert set(info["pins_routed_by_rom_init"]) == {"GPIO_SD_B0_%02d" % i for i in range(6)}, info["pins_routed_by_rom_init"]
    rep = t.analyse(info["jedec"], info["sr"], sfdp, head)
    assert rep["jedec_id"] == "EF 40 18" and rep["size_from_jedec_bytes"] == rep["size_from_sfdp_bytes"] == 16 << 20
    fw = rep["firmware_header"]
    assert fw["fcb_tag_FCFB"] and fw["ivt_present"] and fw["hab_signed"] is False
    assert fw["image_start"] == "0x60000000" and fw["image_length"] == 0x100000
    assert fw["vector_table_plausible_plaintext"] and not fw["looks_encrypted"]


def test_mailbox_rejects_wrong_nonce_and_tampering():
    m = sim_mailbox(0x11111111)
    assert not t.parse_mailbox(m, 0x22222222)[0]
    bad = bytearray(m); bad[0x90] ^= 1
    assert not t.parse_mailbox(bytes(bad), 0x11111111)[0]
    bad = bytearray(m); bad[0x300] ^= 1
    ok, info, _, _ = t.parse_mailbox(bytes(bad), 0x11111111)
    assert not info["checks"]["head_crc_matches_transfer"]


def test_embedded_image_matches_fresh_build_and_ivt():
    subprocess.check_call([sys.executable, os.path.join(PROBE, "build.py")], stdout=subprocess.DEVNULL)
    import importlib; importlib.reload(t)
    img = base64.b64decode(t.PROBE_IMAGE_B64)
    assert hashlib.sha256(img).hexdigest() == t.PROBE_IMAGE_SHA256
    assert img == open(os.path.join(PROBE, "build", "probe_ivt.bin"), "rb").read()
    hdr, entry, _, dcd, bd, self_, csf, _ = struct.unpack_from("<8I", img, 0)
    assert hdr == 0x402000D1 and entry == t.BASE + 0x41 and dcd == 0 and csf == 0
    assert self_ == t.BASE and bd == t.BASE + 0x20
    start, length, plugin = struct.unpack_from("<3I", img, 0x20)
    assert start == t.BASE and length == len(img) and plugin == 0


def test_pedal_image_lut_is_read_only():
    elf = os.path.join(PROBE, "build", "probe.elf")
    syms = subprocess.check_output(["arm-none-eabi-nm", "-S", elf], text=True)
    mt = re.search(r"^([0-9a-f]+) ([0-9a-f]+) [rRtT] k_lut$", syms, re.M)
    addr, size = int(mt.group(1), 16), int(mt.group(2), 16)
    img = base64.b64decode(t.PROBE_IMAGE_B64)
    words = struct.unpack_from("<%dI" % (size // 4), img, addr - t.BASE)
    cmds = []
    for w in words:
        for ins in (w & 0xFFFF, w >> 16):
            op, x = ins >> 10, ins & 0xFF
            assert op in (0x00, 0x01, 0x02, 0x09, 0x0C), hex(ins)
            if op == 0x01:
                cmds.append(x)
    assert cmds and set(cmds) <= READ_OPS, cmds


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn(); print("PASS", name)
