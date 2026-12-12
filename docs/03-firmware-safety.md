# 03 — Firmware safety rules

These are hard rules for every tool and firmware build in this repo.

1. **Identify before acting.** Read USB VID/PID, product string, serial and
   firmware version. Match against `hardware/*.json`. Unknown device → stop.
   ONE+ → stop (not yet supported, see docs/01).
2. **Try in RAM first.** Boot custom firmware into RAM via SDP. Nothing is
   written to flash. A power cycle returns to stock.
3. **Full flash backup, read twice.** Read all 16 MB of QSPI flash two times,
   compare SHA-256 of both reads. Mismatch → no install.
4. **Store the backup safely.** Save `.bin` + `.sha256` + device serial +
   stock firmware version; ask the user to keep a copy elsewhere.
5. **Prove recovery before install.** Confirm the device re-enters SDP
   (`1fc9:0135`) with the footswitch held, and that the RAM loader can read
   flash back. If either fails → no install.
6. **Only signed, verified images.** Install only release images whose SHA-256
   matches the release manifest. No local/unknown builds without an explicit
   developer switch.
7. **Never touch eFuses / secure-boot config.** No code path writes OTP.
8. **Write, then read back and verify** every sector.
9. **Restore = write the user's own backup** with the same verify loop.
   We never distribute IK firmware.
10. **Audio safety.** Output muted until the DSP is running and levels are
    sane; soft limiter on output; no full-scale bursts at boot.
11. **Honest UI.** The app reports "verified" only after a check actually ran
    and passed. No fake progress, no assumed success.

Legal note: modifying a device you own is generally allowed, but it voids the
IK warranty and IK's EULA may restrict it. This project is not affiliated with
IK Multimedia. Users must accept a clear risk notice before any flash write.
