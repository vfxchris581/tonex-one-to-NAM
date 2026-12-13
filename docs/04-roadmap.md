# 04 — Roadmap with safety gates

Each phase ends with a gate. The next phase does not start until the gate passes.

| Phase | Work | Gate |
|---|---|---|
| **0a** Hardware research (ONE) | docs/01, hardware/tonex-one.json | Done from public sources. Confirm on a real unit: USB descriptors, SDP entry. |
| **0b** Hardware research (ONE+) | USB IDs, ROM probe, RAM flash probe | **Passed 2026-12-12**: RT106x, HAB open, mask-ROM SDP, W25Q128JV on secondary FlexSPI pins. Audio codec / controls / Bluetooth still to identify. |
| **1** NAM DSP feasibility | prototype/nam-feasibility | All A2-Lite captures PASS vs reference on host; M7 cycle count < 40 % on RT1061. |
| **2** Desktop app core (macOS + Windows) | Library, desktop NAM engine for audition, audio I/O, TONE3000 OAuth browser, `.namb` packaging, A2-Lite compatibility check + conversion (distillation) with ESR report | Audition matches reference; TONE3000 API terms accepted, API key issued. |
| **3** Device layer (stock protocol) | Detect ONE / ONE+, read presets, no flash writes | Works on both pedals in stock mode. |
| **4** RAM-boot firmware (ONE only) | SDP loader, minimal firmware in RAM: codec, NAM A2-Lite, gate, cab IR, USB-MIDI | Plays NAM from RAM; power cycle returns to stock. |
| **5** Backup / verify / restore | Double-read SHA-256 backup, recovery check, restore path | Backup + independent verify **passed on the owner's ONE+ (2026-12-12)**. Restore + write-test **passed on the pedal (2026-12-12)**. |
| **6** Install + effects | Persistent install; noise gate, OD, distortion, boost, compressor, graphic + parametric EQ, chorus, phaser, flanger, delay, reverb, tremolo | CPU < 85 % worst case; no audio dropouts in 8-hour soak. |
| **7** Packaging | Signed/notarized macOS DMG, signed Windows installer, GitHub Actions release with SHA-256 manifest | Clean-machine install tests on macOS + Windows. |
| **8** ONE+ firmware | Only if Phase 0b found a safe recovery path | Same gates as 4–6 on ONE+ hardware. |

Needed from the project owner:
- A TONEX ONE test unit you are willing to risk (and ideally a second one).
- A TONEX ONE+ for Phase 0b (no flashing).
- A TONE3000 developer account / API key.
- Apple Developer ID (notarized DMG) and a Windows code-signing certificate.
