# 01 — Hardware research: TONEX ONE and TONEX ONE+

Status: **TONEX ONE: identified from public open-source firmware source. Not yet confirmed on our own unit.**
**TONEX ONE+: processor family and recovery mode confirmed on the owner's unit (2026-12-12). Secure boot (HAB) confirmed open. Exact chip, flash, RAM, codec and Bluetooth chip still unknown. No flash writes until known.**

Every fact below has a source and a confidence level. "Verified" means confirmed
on a real pedal by this project. Nothing is verified yet.

## TONEX ONE

| Item | Finding | Source | Confidence |
|---|---|---|---|
| MCU | NXP **i.MX RT1061**, Arm Cortex-M7, run at **600 MHz** | OpenRig firmware (`board.h`, README) | High — firmware that boots on the pedal targets it |
| On-chip RAM | FlexRAM split by OpenRig as **128 KB ITCM + 384 KB DTCM**, plus OCRAM (OpenRig uses OCRAM2 for code and a 224 KB preset/capture/IR pool) | OpenRig `link_fw.ld` | High |
| External RAM | **SDRAM on SEMC CS0**, OpenRig maps a 16 MB window | OpenRig `sdram.c` | Medium — chip size not stated, only the window |
| Flash | **Winbond W25Q128JV-IM, 16 MB QSPI NOR** (JEDEC EF7018) on FlexSPI | OpenRig `qspi_ro.c/.h` | High |
| Audio codec | **AKM AK4619VN**, I²C control (LPI2C2), I²S on SAI1, 12.288 MHz MCLK from Audio PLL4 | OpenRig `codec.h` | High |
| Audio format (custom FW) | 48 kHz, 24-bit, stereo, 48-frame blocks | OpenRig `codec.h` | High |
| Audio format (stock FW) | USB audio 2×2, 24-bit/44.1 kHz | IK spec sheet (ONE+ page; ONE assumed same) | Medium |
| Controls | Bass/Mid/Treble/Volume pots, stomp switch, ALT button, 4 RGB LEDs | OpenRig `board.h` | High |
| Bootloader / recovery | **NXP mask-ROM Serial Download Protocol (SDP)**, USB HID VID:PID `1fc9:0135`, entered by **holding the stomp switch while plugging in USB** | OpenRig README + pedal guide | High — mask ROM cannot be erased by flashing |
| Secure boot | The chip has **one-time-programmable secure-boot fuses**. A future stock IK update could in principle burn them and lock out custom firmware | OpenRig developer, forum | Medium |
| Stock USB protocol | Vendor-specific; partially documented by community projects (TonexOneController, OpenRig) | GitHub | Medium |

### Why recovery is realistic on the TONEX ONE

The i.MX RT boot ROM lives in silicon. Whatever is written to the QSPI flash,
holding the stomp switch at power-up drops the chip into SDP over USB, where a
host can load a small program into RAM and run it. That RAM program can read
or rewrite the whole flash. This is what makes the backup → verify → install →
restore flow safe enough to attempt — **as long as the secure-boot fuses stay
untouched**. Our firmware and tools must never write eFuses.

### Stock firmware is encrypted / not reusable

Captures in IK's format and IK's model engine are not open. Custom firmware
cannot play TONEX tone models; it plays NAM. Restoring the stock firmware
(from the user's own backup) is the only way back to TONEX models.

## TONEX ONE+

| Item | Finding | Source | Confidence |
|---|---|---|---|
| Added hardware vs ONE | Bluetooth (editing + audio streaming), TRS MIDI in/out | IK product page, manual | High |
| MCU / DSP | **NXP i.MX RT106x family** (exact part unknown) | Owner's unit: recovery mode enumerates as NXP `1fc9:0135` "SE Blank RT Family" | High |
| Stock USB identity | IK Multimedia `1963:00eb`, bcdDevice 0x0103, USB 2.0 HS | Owner's unit | High |
| Bluetooth chip | **Unknown** | — | — |
| Flash / RAM | **Unknown** | — | — |
| Bootloader / recovery | **NXP mask-ROM SDP**, `1fc9:0135`, entered by holding the stomp switch at USB plug-in — **same as TONEX ONE** | Owner's unit | High (verified) |
| Boot device | **FlexSPI serial NOR (QSPI flash)**, encrypted-XIP boot option not selected (BOOT_CFG1 = 0x02) | Owner's unit, `tools/rom_probe.py` | High |
| Silicon ID | USB_ANALOG_DIGPROG = `0x006c0001` (RT10xx family; exact part TBD) | Owner's unit, `tools/rom_probe.py` | Medium |
| Flash | **Winbond W25Q128JV (JEDEC EF 70 18), 16 MB**, no block protection, QE set; on the **secondary FlexSPI pin group GPIO_AD_B1_09..15** (eFuse-selected) | Owner's unit, `tools/flash_id_ram.py` RAM probe (read-only) | High (verified) |
| Stock firmware | XIP from QSPI, FCB + IVT present, **unsigned, not encrypted** (plausible vector table, entropy 3.5 bits/byte) | Owner's unit, RAM probe | High (verified) |
| Secure boot (HAB) | **Open / disabled** (SDP error-status `0x56787856`) — unsigned firmware can run | Owner's unit, NXP `spsdk sdphost error-status` (read-only) | High (verified) |
| Custom firmware exists | **No** — OpenRig targets the ONE only | OpenRig repo | High |

The ONE+ may reuse the RT1061 with a Bluetooth companion chip, but that is a
guess. Until a teardown photo and the USB descriptors confirm the MCU and a
mask-ROM recovery path, the ONE+ configuration is **read-only**: the desktop app
can manage presets through the stock protocol, and the firmware tab is disabled.

### Research needed for ONE+ (Phase 0b)

1. `lsusb -v` / USB Prober / USBView dump of the ONE+ in normal mode and with
   the footswitch held at plug-in. A `1fc9:0135` device in the second case would
   strongly suggest the same RT10xx boot ROM.
2. Board photos (top/bottom) with chip markings legible.
3. Identify the Bluetooth module and whether it has its own firmware/flash.
4. Confirm the MIDI path (UART on the MCU, or via the BT chip).

## Prior art (reuse rather than reinvent)

- **OpenRig for ToneX One** (MIT): bare-metal RT1061 firmware running NAM
  A2-Lite, Rust desktop editor (Windows, macOS, Android), TONE3000 browser,
  RAM-boot → verified backup → install → restore flow.
  https://github.com/askitcommv-bit/openrig-tonex-one
- **TONE3000 embedded** (MIT): C NAM A2 engines incl. Cortex-M7 assembly,
  `.namb` reader, reference model. https://github.com/tone-3000/embedded
- **TonexOneController** (ESP32-S3 controller speaking the stock USB protocol).
  https://github.com/Builty/TonexOneController

## ONE pin map (from OpenRig, not yet verified on any pedal)

Taken from OpenRig's `board.c`, `codec.c` and `qspi_ro.c` (MIT). Recorded here as wiring facts only; no firmware code copied into this repo.

- **Codec AK4619VN:** I²C address 0x10, bit-banged on GPIO_SD_B1_11 (SCL) and GPIO_SD_B1_10 (SDA); power-down on GPIO_B1_04.
- **Audio clocks and data:** 12.288 MHz MCLK on GPIO_B0_13; SAI1 clocks on GPIO_B0_14/B0_15; receive on GPIO_B1_00; transmit on GPIO_B1_01.
- **Footswitch:** GPIO_B1_08 (GPIO2_IO24), active-low. **ALT button:** GPIO_SD_B1_04 (GPIO3_IO04), active-low.
- **Knobs (ADC1):** Bass GPIO_AD_B1_05, Mid GPIO_AD_B1_04, Treble GPIO_AD_B0_14, Volume GPIO_AD_B0_15.
- **LEDs:** 12 RGB channels driven as GPIO outputs.

### Conflict: flash pins

OpenRig says the flash chip shares SD_B1_10 and SD_B1_11 with the codec's I²C lines. On the ONE+ the stock flash answered on the secondary pin group GPIO_AD_B1_09..15, and backup, verify and write-test all passed on that wiring. The ONE and ONE+ may route flash differently, or one of the two readings is wrong. This must be resolved before any flash work on the ONE.

### Status for the ONE+

The ONE+ audio codec, its I²C address and its knob, footswitch and LED pins are still unknown. The ONE map above should not be used for the ONE+ until checked against the ONE+'s own firmware or board.
