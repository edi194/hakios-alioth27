# The CS35L41 speakers on alioth

The speaker half of alioth's audio, on branch `speaker-savant` from `80f1b890`. The microphone
half (WCD938x, SoundWire, AFE capture) is another agent's work on `audio-research`; this document
does not repeat it. The full phone picture is `Documentation/alioth-audio.md` on that branch.

## Status (2026-12-19)

- alioth's two speaker amplifiers are Cirrus CS35L41 (rev B2), at I2C addresses 0x40 (left /
  "RCV", frame slot 0) and 0x41 (right / "SPK", slot 1), sharing reset GPIO114, with interrupts
  GPIO113 and GPIO112.
- The 27.2 tree has no CS35L41 driver: `drivers/board/speaker.c` is the Awinic AW88261 one.
- The 16.5 port for the same phone has a working driver: I2C, OTP trims, HALO protection
  firmware, WMDR tuning, DSP boot, health and volume. It is the reference for the port.
- On this branch: `include/board/cs35l41.h` (the chip's constants and the volume encoding) and
  `workbench/cs35l41_test.c` (1637 checks of the encoding, 0 failed).
- On the phone, probe payloads of `speaker-savant` (each 110 s):
  - **probe6**: no panic; PM8150 SMPS4 (`smpa4`) voted at 1800 mV through RPMh: "RPMh said done".
    The amplifiers still NACK their address (0x40 to 0x43), with external pull-ups working and
    the interrupt lines high once pulled up.
  - **probe7**: all four bit-bang combinations NACK too: the two lines each way round (SDA
    GPIO119/SCL GPIO120 and the reverse), each at 100 kHz and 25 kHz. So it is not the lines'
    order or the bit-bang's speed.
  - **probe8**: the real I2C engine of QUP SE3 instead of the bit-bang: its GCC clocks voted on,
    the rate generator at the crystal, GPIO119/120 to function qup3, GENI I2C at 100 kHz
    (`board/geni_i2c.h`), then the chip IDs and the strap addresses through it.

## Hardware

```
ADSP -- TERT MI2S RX (AFE port 0x1004, clock 0x104)
         BCLK GPIO133 (mux 1), WS GPIO135 (mux 1), SD1 GPIO137 (mux 3)
              |
        +-----+-----+
        | CS35L41   | 0x41 right / "SPK"
        | CS35L41   | 0x40 left / "RCV"
        +-----+-----+
              | I2C SE3: SDA GPIO119, SCL GPIO120
              | reset GPIO114, IRQ 113 (@40) and 112 (@41)
```

The register protocol is 32-bit big-endian address then data. Register 0 reads
`0x00035a40` (chip ID), register 4 reads `0xb2` (rev B2). Digital volume is `0x6000`, an
11-bit attenuation field in eighths of a dB, 0 dB at code 2048, at most 816 (-102 dB).

The amplifiers' supplies are PM8150 S4A (1.8 V, VA) and VPH_PWR (VP), always-on rails of the
phone; PM8150B GPIO5 (`vdd_boost_vreg`) is the haptics' boost, not theirs (mainline alioth's
CS35L41 uses no GPIO for power). After a reset the chip NACKs for about 100 ms while its OTP
boots: the probe keeps asking for 300 ms, then waits for bit 1 of `0x1001c` (OTP boot done), as
Linux's `cs35l41` driver and the 16.5 port do, before it reads the chip ID.

## What the driver needs

1. **A board schema.** `speaker-cs35l41 { }`: `sda`, `scl`, `reset`, `addresses` (slot 0
   first), `interrupts`, plus the sound pins already used by the MI2S profile. A feature bit
   `HAKIOS_HAS_SPEAKER_CS35L41` (the next free one) and `tools/boards.py`'s schema entries.
2. **A driver, `drivers/board/cs35l41.c`.** Take `i2c_gpio.h` and `tlmm.h`;
   the reset pin is GPIO32-like in a non-west tile, so use `tlmm_pin_offset()`, never
   `0x1000 * pin`. The 16.5 code's I2C has a careful timing mode (line change read back, full
   low time before START, data high before clock); the current `i2c_gpio.h` is simpler, so
   verify it or port that timing.
3. **The firmware path.** `/fw/cs35l41-dsp1-spk-prot-revb2.wmfw` plus the per-channel
   `...-revb2.bin` (0x41) and `...-RCV-revb2.bin` (0x40). The per-unit calibration
   `cs35l41_cal.bin` / `cs35l41_cal_right.bin` comes from Android's persist; without it the
   reference uses 8392 ohm. Never commit any of it.
4. **The kernel API.** Either the existing `hakios_speaker_*` functions with a second
   implementation, or a family-neutral `hakios_amp_*` that `sound.c` calls. `sound.c`
   already has the MI2S profile (port 0x1004) from the audio branch; the amplifier is the
   missing half.

## Order

1. Probe only: reset pulse, chip ID and revision at 0x40/0x41, nothing else. Boot arg
   `cs35l41_probe=1`; the host model answers the IDs and fails one of them.
2. OTP trims and board limits, read back.
3. HALO firmware and WMDR coefficients loaded, every chunk read back (the 16.5 code does this).
4. DSP boot and mailbox, heartbeat and protection error word.
5. Start/stop and digital volume; the MI2S clock must run first.
6. `sound=3` (a capped tone) and `sound=4` (Darwin through `/dev/hakios-audio`), then the
   call route and the guard decision.

## Testing

Host: `workbench/run.sh` (the new `cs35l41_test` is in its list), plus a register model for the
driver as it grows: an I2C device that keeps its 32-bit registers, a TLMM that keeps pin writes,
and a firmware blob made of a valid WMFW header and one memory record.

Phone (the main agent only): first the probe payload, then firmware, then a quiet tone. Each run
70-110 s, stop and reboot at once. Success at the probe: both chips answer `0x00035a40` /
`0xb2`; at the tone: the protection error word stays 0 and the tone is audible at -40 dB.

## Risks

- The reset/power sequence: the CS35L41 nodes in alioth's tree name no supplies, so the rails
  are whatever the boot chain left. Read-only probes first.
- The I2C timing the 16.5 port documents (misframed reads on the old timing).
- The calibration files are not in the handoff firmware.
- The protection firmware and coefficients are Cirrus's, not ours: private, never committed.
- The MI2S half must be integrated from `audio-research` before the amplifier can be heard.

## probe28: the protection firmware (2026-12-20)

`cs35l41_fw=1` (with `cs35l41=1 sound=2`) ports the 16.5 driver's HALO path from
`xiongnemo/hakios-alioth` (`devices/redmi-k40/overlays/xnu/files/bsd/dev/hakios.speaker.c`):

- the HALO v3 `cs35l41-dsp1-spk-prot-revb2.wmfw` and the per-channel WMDR
  `cs35l41-dsp1-spk-prot-revb2.bin` / `...-RCV-revb2.bin` are read from `/fw` of the root
  (`root26-darwin.apfs` already carries them: no image change);
- every memory region and coefficient record is validated against the DSP windows, written
  in 60-byte bursts with readback, then the HALO core's bank geometry, restricted registers
  and boot are set;
- the HALO heartbeat, CSPL state and protection error word are read; for the K11A firmware
  (version `0xd00`) the amplifier power is expected to read `0x3321`;
- the protected output is started (analog mute, DAC from the protection DSP, `GLOBAL_EN`,
  mailbox 2, -20 dB, unmuted), and the IRQ1 status words are cleared (W1C) with every mask
  cleared before the tone.

After the tone it reads `PWR_CTRL1/2`, `OUT_MUTE`, `VOL`, `AMP_GAIN_CTRL` (`0x6c04`),
`DAC_SRC`, `PCM1`/`PCM2`, `ASP_CTRL`, `FS_MON0`, `SP_FORMAT`/`RX_WL`/`RX_SLOT`, the IRQ1
status/raw/mask words, the HALO heartbeat and the CSPL error. The ASP is 16-bit RX at
48 kHz, the RX slot as the 16.5 port has it (`0x40`: `0x100`, `0x41`: `0x1`). If the firmware
path fails, the amplifiers are reset and the simple start of probe24-27 runs, so the tone
and its diagnostics still happen.

Built on 2026-12-20 through the build queue, not tested on the phone yet:
`run27-speaker-savant-probe28.bin` sha256 `2087b427643f656200737b15591ed6ebcf6fa1d6dbda8dba4a6b004ba141e7d2`
(kernel `aeda709a28d6ac04c17d0aa469e071ff8813ee88c03f166da63692d29a3d399f`); the command line is
`adsp=1 sound=2 sound_secs=10 cs35l41=1 cs35l41_fw=1`.
