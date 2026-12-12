"""Safety tests for flash_id_probe.py. Run: python3 tools/test_flash_id_probe.py"""
import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import flash_id_probe as f  # noqa: E402

WRITE_OPCODES = [0x06, 0x02, 0x32, 0x20, 0x52, 0xD8, 0xC7, 0x60, 0x01, 0x31, 0x11, 0x99, 0x66, 0xB7]


def test_lut_has_only_read_commands():
    f.verify_lut_read_only()
    for seq, instrs in f.LUT_SEQS.items():
        cmds = [i & 0xFF for i in instrs if i >> 10 == f.CMD_SDR]
        assert cmds and all(c in f.ALLOWED_FLASH_OPCODES for c in cmds), seq
    assert not set(WRITE_OPCODES) & f.ALLOWED_FLASH_OPCODES


def test_lut_guard_rejects_write_opcodes():
    for op in WRITE_OPCODES:
        saved = dict(f.LUT_SEQS)
        f.LUT_SEQS[9] = [f.ins(f.CMD_SDR, op)]
        try:
            f.verify_lut_read_only()
            raise AssertionError("opcode 0x%02x not rejected" % op)
        except SystemExit:
            pass
        finally:
            f.LUT_SEQS.clear()
            f.LUT_SEQS.update(saved)


def test_write_allow_list():
    assert f.write_allowed(f.CCM_CCGR6) and f.write_allowed(f.FLEXSPI + f.LUT)
    for bad in (0x400F8000, 0x401F4000, 0x400D8010, 0x20200000, 0x60000000,
                f.FLEXSPI + f.TFDR, f.FLEXSPI + 0x400, f.IOMUXC_MUX_SD_B1 + 4 * 4,
                f.IOMUXC_MUX_SD_B1 + 4 * 12, 0x401F84A4, f.CCM_CSCMR1 + 4):
        assert not f.write_allowed(bad), hex(bad)


def test_full_run_in_simulator():
    with tempfile.TemporaryDirectory() as home:
        os.environ["HOME"] = home
        sys.argv = ["flash_id_probe.py", "--simulate"]
        assert f.main() == 0
        import json
        rep = json.load(open(os.path.join(home, "tonex-flash-probe.json")))
        fl = rep["flash"]
        assert fl["jedec_id"] == "EF 40 18" and fl["manufacturer"] == "Winbond"
        assert fl["size_from_jedec_bytes"] == fl["size_from_sfdp_bytes"] == 16 << 20
        fw = fl["firmware_header"]
        assert fw["fcb_tag_FCFB"] and fw["ivt_present"] and fw["hab_signed"] is False
        assert fw["image_start"] == "0x60000000" and fw["image_length"] == 0x100000
        assert fw["vector_table_plausible_plaintext"] and not fw["looks_encrypted"]
        assert all(rep["checks"].values())
        assert rep["flash_writes"] == 0
        assert rep["preflight"]["iomuxc_clock_on"] is False
        assert any(w["why"] == "IOMUXC clock gate on" for w in rep["register_writes"])
        assert set(rep["preflight"]["pins_before"]) == set(f.FLEXSPI_PINS.values())
        assert all(f.write_allowed(int(w["addr"], 16)) for w in rep["register_writes"])
        assert os.path.getsize(os.path.join(home, "tonex-flash-head.bin")) == 16 << 10


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("PASS", name)
