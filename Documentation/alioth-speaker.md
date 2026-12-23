# The CS35L41 speakers on alioth

The speaker half of alioth's audio, on branch `speaker-savant` from `80f1b890`. The microphone
half (WCD938x, SoundWire, AFE capture) is another agent's work on `audio-research`; this document
does not repeat it. The full phone picture is `Documentation/alioth-audio.md` on that branch.

## Status (2026-12-20, final for this branch)

- alioth's two speaker amplifiers are Cirrus CS35L41 (rev B2), at I2C addresses `0x40` (left /
  "RCV") and `0x41` (right / "SPK"), sharing reset GPIO114, with interrupts GPIO113 and
  GPIO112; the bus is bit-banged on GPIO119 (SDA) and GPIO120 (SCL).
- The HALO v3 protection firmware and the WMDR tuning are loaded from `/fw` of the root
  (`root26-darwin.apfs`), the protection DSP is booted, and the protected output plays:
  **the speakers work**. Probe28 (0 dB) was confirmed by ear, and probe30's ramp
  -40 dB -> -20 dB was confirmed by the user as audible and good.
- The sound path is `board/sound.c`: MI2S port `0x1004` (tertiary MI2S RX), bit clock
  `0x104` at 1.536 MHz, 16-bit stereo at 48 kHz, GPIO133/135/137. The CS35L41 set-up is called
  once (firmware) and the output is started and stopped for each playback through
  `hakios_cs35l41_*()`.
- The per-unit calibration `cs35l41_cal*.bin` is not in the image (it lives on Android's
  persist partition): the fallback `R=8392` is used, `CAL_R_SELECTED` is not set by the
  firmware, and the default ceiling stays -30 dB unless `sound_below` is explicit.
- Darwin path: the first `sound=4` run (2026-12-22) reached level 4 and loaded the firmware,
  but no frames reached the kernel sink and the CS35L41 output was never started (see the
  `sound=4` section). A follow-up payload forces the HAL device and adds a raw write; it is
  built, not tested yet. The OTP trims of the 16.5 port are not ported; suspend/resume is an
  API without a sleep hook in this kernel.
- The branch's code is in `drivers/board/cs35l41.c`, `drivers/board/sound.c` and
  `include/board/audio.h`; the final HEAD is the commit that carries this document.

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
11-bit signed field at bits 13:3 in eighths of a dB: 0 is 0 dB, negative values attenuate,
`0x4cf` is mute, and the largest attenuation that is a level is 816 (-102 dB).

The amplifiers' supplies are PM8150 S4A (1.8 V, VA) and VPH_PWR (VP), always-on rails of the
phone; PM8150B GPIO5 (`vdd_boost_vreg`) is the haptics' boost, not theirs (mainline alioth's
CS35L41 uses no GPIO for power). After a reset the chip NACKs for about 100 ms while its OTP
boots: the probe keeps asking for 300 ms, then waits for bit 1 of `0x1001c` (OTP boot done), as
Linux's `cs35l41` driver and the 16.5 port do, before it reads the chip ID.

## What the driver needed (history, before probe28)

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

## Order as planned (history)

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
`0xb2`; at the tone: the protection error word stays 0 and the tone is audible. Probe28
(0 dB) and probe30 (the -40 -> -20 dB ramp) were confirmed by ear; probe29 was built but not
tested separately.

## What remains

- **Per-unit calibration:** `cs35l41_cal.bin` / `cs35l41_cal_right.bin` are not in the image
  (only on Android's persist). The fallback `R=8392` is not per-unit, and on probe30
  `CAL_R_SELECTED` read 0: the default ceiling is -30 dB unless `sound_below` is explicit.
  Put a 4-byte little-endian value (2000..30000) in `/fw` or `/fw/cs35l41` and the driver uses it.
- **OTP trims:** the 16.5 port's OTP trim tables are not ported; the chip runs untrimmed.
- **Darwin / AVAudioPlayer:** no test. The DSU has only haptic WAVs and the repo has no
  `AVAudioPlayer` harness; the kernel path (`sound=3`) is what was tested.
- **suspend/resume:** implemented in the driver, but this kernel has no sleep hook to call it.
- The protection firmware and coefficients are Cirrus's, not ours: private, never committed.
  Their WMDR metadata (K11A tuning) says `amplifier_gain 18.5`, `CS35L41B`, `platform halo`,
  `sample_rate 48000`; `0x41` is `K11A_P2_Btm_default_1218` and `0x40`
  `K11A_P2_Top_default_1218`, so they must not be swapped.

## probe28: the protection firmware, and the first sound (2026-12-20)

Probe28 is the first one that made sound: the user heard a loud 1 kHz tone. The recipe is in
`drivers/board/cs35l41.c` (probe: `cs35l41_fw=1`; the sound's path: `hakios_cs35l41_prepare()`,
called once by `board/sound.c` when the amplifiers are to play, guarded by a static bit).

1. **Pins, rails, reset.** The amplifier I2C is bit-banged on GPIO119 (SDA) and GPIO120 (SCL),
   both as plain GPIOs (function 0); the shared reset is GPIO114 and must be an output:
   `GPIO_CFG(114) = CFG_DRIVE_MA(8) | CFG_OUTPUT` (low 10 ms, then high 100 ms, then 400 ms before
   the first byte). The speaker enables GPIO26/127 are driven high. PM8150 SMPS4 (`smpa4`) is
   asked for 1800 mV through RPMh. The amplifiers answer at 0x40 (left/RCV) and 0x41 (right/SPK).
2. **Chip check.** `0x1001c` bit 1 (OTP/core ready) is waited for; register 0 reads
   `0x00035a40` (CS35L41), register 4 `0xb2` (rev B2).
3. **HALO and WMDR.** `/fw/cs35l41-dsp1-spk-prot-revb2.wmfw` (WMFW, HALO v3) and
   `/fw/cs35l41-dsp1-spk-prot-revb2.bin` (0x41) / `...-RCV-revb2.bin` (0x40) are read from the
   root APFS (`root26-darwin.apfs` already has them). Every memory record is validated against
   the DSP windows (XM `0x02800000`, YM `0x03400000`, ...), written in 60-byte bursts and read
   back; the WMDR coefficient records are validated twice and then written the same way.
4. **DSP boot.** `SP_FORMAT 0x10180200` (16-bit RX, I2S), `SP_RX_WL 0x10`,
   `SP_FRAME_RX_SLOT 0x100` for 0x40 and `0x1` for 0x41 (RX1/RX2 slots; mainline and the 16.5
   port agree: left = RX1 0/RX2 1, right = RX1 1/RX2 0), `GLOBAL_CLK_CTRL` = 3 (48 kHz),
   `DSP1_RX1_SRC = DSP1_RX2_SRC = 8`, `SP_ENABLES |= 0x10000`, and the PLL sequence ending at
   `PLL_CLK_CTRL = 0x10370` (refclk `0x1b` = 1.536 MHz from SCLK, PLL on; the simple path writes
   `0x370`). The core's geometry is read (XM 4096/2048, YM 2048/2048), its banks and restricted
   registers set, and `0x02bc1000 = 1` boots it.
5. **Firmware seen.** `HALO firmware 0x400a4 version 0xd00, 1 algorithms`; after boot
   `global power 0, amplifier power 0x3321` and the K11A protection firmware runs
   (`CSPL state 0, error 0`, heartbeat 7166 on 0x40 and 7162 on 0x41).
6. **Calibration.** The 16.5 port writes the speaker resistance into the CSPL XM. No per-unit
   calibration file exists in the 16.5 tree, the DSU or the Android firmware pull (`/fw`,
   `/vendor/firmware`): the driver uses `R = 8392` (`protection calibration R=8392 (fallback)`).
   The real value is per-unit on Android's persist partition.
7. **Protected output.** Analog mute on, `0x6000 = 0x2004`, `DAC_PCM1_SRC = 0x32` (the DAC
   from the protection DSP), `AMP_GAIN_CTRL (0x6c04) = 18 << 5`, `0x201c |= 0x100010`,
   status cleared, the OTP key sequence, `GLOBAL_EN = 1`, then mailbox 2. The digital volume is
   set with `0x6000` (mask `0xbfff`, HPF on): probe28 was 0 dB, probe29 -20 dB.
   `PWR_CTRL2 = 0x3321`, `AMP_GAIN 0x253`, `OUT_MUTE 0`, `DAC_SRC 0x32`, `PCM1/PCM2 8`,
   `ASP_CTRL 0x10000`.
8. **The DSP port.** The tone goes through ADSP/ADM/ASM to AFE port `0x1004` (tertiary MI2S
   RX, playback), bit clock `0x104` at 1.536 MHz, I2S stereo 16-bit, 48 kHz, GPIO133 BCLK,
   GPIO135 WS, GPIO137 SD1. No TDM slot mask: two 16-bit slots a frame (FL, FR).
9. **After the tone.** IRQ1 status/raw/mask, `PWR_CTRL1/2`, `OUT_MUTE`, `VOL`, `AMP_GAIN`,
   `DAC_SRC`, `PCM1/2`, `ASP_CTRL`, `FS_MON0` (`0x20016`), `SP_FORMAT/RX_WL/RX_SLOT`,
   heartbeat/CSPL. Probe28's unmasked raw words were `0x41406000 0x0a000000 0x2000000f
   0x2000002`: PUP_DONE and OTP_BOOT_DONE set, none of AMP_SHORT/BST_SHORT/BST_OVP/
   BST_DCM_UVP/TEMP_WARN/TEMP_ERR. The other bits are unnamed in Linux's header, not errors.

Payload (built through the queue, 2026-12-20):
`run27-speaker-savant-probe28.bin` sha256 `2087b427643f656200737b15591ed6ebcf6fa1d6dbda8dba4a6b004ba141e7d2`
(kernel `aeda709a28d6ac04c17d0aa469e071ff8813ee88c03f166da63692d29a3d399f`);
cmdline `adsp=1 sound=2 sound_secs=10 cs35l41=1 cs35l41_fw=1`.

## probe29: the sound's own path (2026-12-20)

The same protected path, moved out of the probe: `sound=3` with `cs35l41=1` calls
`hakios_cs35l41_prepare()` once (guard: "already loaded"), then `hakios_cs35l41_volume()`.
The tone is 2 s of 1 kHz and then a 2 s sweep 200 Hz to 8 kHz (`sound_sweep=2000`,
`sound_below=160` = -20 dB). The Awinic `speaker.c` is still chosen on boards that have it;
on alioth the CS35L41 functions are used for prepare/start/volume/health/stop/monitor.

Built through the queue, not tested on the phone yet:
`run27-speaker-savant-probe29.bin` sha256 `1952128a97080c27cb6cf49a5599de08c903e0eaae7c48bc1ecd2487fea9e8fa`
(kernel `4bee9f4a6a7ac605a15546c573b94479b95059ff4a73bfbb27a76a88e5a44c74`); cmdline
`adsp=1 sound=3 sound_secs=4 sound_sweep=2000 sound_below=160 cs35l41=1`.

## probe30: the calibration checked, the output started and stopped, IRQ1 as the chip masks it (2026-12-20)

- **Calibration:** `cs35l41_cal.bin` / `cs35l41_cal_right.bin` are looked for in `fw/` and
  `fw/cs35l41/` (4 bytes little-endian, 2000..30000 mOhm). There is no such file in the root,
  the 16.5 tree, the DSU image or the Android firmware pull: the fallback `R=8392` is used.
  After the write the driver reads `CAL_R`, `CAL_STATUS`, `CAL_CHECKSUM`, `CAL_R_SELECTED`
  and `CAL_SET_STATUS`, and accepts the calibration only if `CAL_R_SELECTED == R` and
  `CAL_CHECKSUM == R + 1`.
- **IRQ1:** the masks are no longer cleared. The real error bits are
  `STATUS1 & 0x800281c0` (AMP_SHORT, TEMP_ERR/WARN, BST_SHORT, BST_DCM_UVP, BST_OVP),
  `STATUS3` bit 31 (OTP_BOOT_ERR) and the CSPL error word; the named bits are logged, the
  other bits are status that the default masks cover.
- **Start/stop:** loading the HALO/WMDR firmware and booting the DSP is separate from the
  output. `hakios_cs35l41_start()` raises `GLOBAL_EN`, sends mailbox 2 and unmutes at -40 dB;
  `hakios_cs35l41_stop()` mutes, sends mailbox 1 and clears `GLOBAL_EN`; the firmware stays
  loaded. `hakios_cs35l41_quiesce()` mutes and clears `GLOBAL_EN` at once, without a mailbox
  wait, for a panic.
- **Volume:** 6 dB steps from -40 dB; the hard range is -60 dB to -12 dB. Without an explicit
  `sound_below` the target is -12 dB when the calibration was accepted and -30 dB otherwise.
- **Suspend/resume:** `hakios_cs35l41_suspend()/resume()` are there (resume checks chip ID and
  OTP, and forgets the loaded firmware if they do not answer); this kernel has no sleep hook to
  call them yet.

The volume codes of the range: -12 dB `0x3d04`, -20 dB `0x3b04`, -30 dB `0x3884`, -40 dB
`0x3604`, -60 dB `0x3104` (11-bit signed field at bits 13:3; 0 is 0 dB, `0x4cf` is mute).

Tested on the phone (110 s; log
`C:\Users\misia\AppData\Local\Temp\opencode\audio-test\logdump-speaker-probe30.bin`): the user
heard the ramp from -40 dB to -20 dB and judged it good. The log has: masks
`0xffffffff 0xffffffff 0xffff87ff 0xfeffffff`; calibration fallback `R=8392`,
`CAL_R 0x20c8 CAL_STATUS 0x1 CAL_CHECKSUM 0x20c9 CAL_R_SELECTED 0 CAL_SET_STATUS 0: NOT accepted`;
`the protected output started (... -40 dB, unmuted)` and `the digital volume of both:
-20.000 dB (0x3b04)`; the tone from 19:46:55.7 to 19:46:59.8 UTC; after it `HALO heartbeat 6497 /
6493`, `CSPL state 0`, `protection error 0`, `PUP_DONE 1 OTP_BOOT_DONE 1 PLL_LOCK 1`,
`faults STATUS1 & 0x800281c0 = 0`, `OTP_BOOT_ERR 0`, `VOL 0x3b04`, `PWR_CTRL2 0x3321`,
`AMP_GAIN 0x253`; then `outputs muted, mailbox 1, GLOBAL_EN off`.

Payload: `run27-speaker-savant-probe30.bin` sha256
`2648024ceaef74202565160e087619d7563c6844f8e6c6319d0a43f62f879439`
(kernel `b7f3983dc2ae12ca122249fb1da0a5a0c89641286c4cd1a75e4be1c7cadb6c6d`); root/ramdisk
`/home/build/work/ios27/root26-darwin.apfs`; cmdline
`adsp=1 sound=3 sound_secs=4 sound_sweep=2000 sound_below=160 cs35l41=1`.

## sound=4: Darwin's playback through sound_test (2026-12-22)

The `sound=4` payload has the small image built with `RC_JOBS=rc.jobs.speakers` and `sound_test`
in `/hakios/bin` (built by `root26-darwin.sh` from `components/audio/sound_test.c`). The job
plays a 1000/440 Hz tone, system sounds and a fanfare with gaps, so the watcher starts and stops
the amplifiers between them, exercising the full Darwin path: mediaserverd -> HakiosAudio.driver
-> `/dev/hakios-audio` -> the guard and feeder -> MI2S `0x1004` -> CS35L41.

Cmdline: `... adsp=1 sound=4 sound_below=160 cs35l41=1`. What to read: `sound: level 4`, the
CS35L41 prepare/start/stop lines, `sound_test: ... AudioQueueStart: 0`,
`sound: Darwin plays: the amplifiers are started`, and any `THE AMPLIFIERS DID NOT START`,
`protection DSP error`, `did not answer`; `sound_test: route:` says where Darwin thinks the
sound goes.

The first sound=4 payload (`run27-speaker-sound4-20261222.bin`, sha256 `0fea6440...`) reached level 4
and loaded the protection firmware (both K11A DSPs running, amplifier power `0x3321`, CSPL error 0),
but **no sound reached the kernel sink**: there is no `sound: Darwin plays: the amplifiers are
started`, no `the protected output started` and no volume line. `sound_test` handed 144000 frames
to Darwin's audio stack, while `route` said `0 outputs` and the output context `0 devices`.

The route was asked before the audio session was activated, so 0 is not proof by itself. What is
certain is that the 3 s tone ran before `hakios_audio_set_sink()` and the watcher started (the
firmware load blocks the sound thread), and the later system sounds did not start the amplifiers
either. The follow-up payload (`run27-speaker-sound4-20261222b.bin`) waits 40 s after `route`,
writes `raw 2` straight to `/dev/hakios-audio`, plays `tone 3` and asks `route` again;
`sound_test` now activates an `AVAudioSession` playback session and pins its AudioQueue to the HAL
device UID `"Speaker"`. If `raw` starts the amplifiers but `tone` does not, the kernel/speaker
path is good and what remains is Darwin's route to the HAL.

Built through the queue on 2026-12-22 (not tested yet):
`run27-speaker-sound4-20261222b.bin` sha256
`4e85a957ede4dd0522a9287150bb99952f593190bc6aa3a4d5772f7532d26290` (60,030,104 B);
root `/home/build/work/ios27-speaker30/root26-darwin.apfs` sha256
`bc7e9038c262760d92af698a6a92e9d9af5860884197b7c542bb0d5c5c69f21b` (39,383,040 B);
kernel probe30 `b7f3983dc2ae12ca122249fb1da0a5a0c89641286c4cd1a75e4be1c7cadb6c6d`.
