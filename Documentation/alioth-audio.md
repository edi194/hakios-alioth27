# Audio on alioth (Redmi K40 / POCO F3)

Darwin 27.2 (iOS 27.2, 24B119) on alioth, SM8250-AC (Snapdragon 870). This document is the
research result on branch `audio-research`: what the hardware is, what the tree already has,
what is missing, and the order in which the missing parts can be built and tested.

## Implementation status on this branch (2026-12-19)

| Milestone | State |
| --- | --- |
| M1 ADSP | **Works on the phone** (2026-12-18): `adsp=1` brought the DSP up and linked it -- our GLINK host queue made (16384 bytes), the descriptor and both queues found, 8 APR services, node 5, 5408 ms after the kernel began. The firmware is in the system image's `/fw`. |
| M2 capture | **Works on the phone** (2026-12-19): real samples through the DSP. The working configuration is the one of `xiongnemo/hakios-alioth`'s `patch-mic-alioth.py` -- ADC1 into TX SMIC MUX0 input 1 (ADC0), decimator 0 (`TX DEC0 MUX` SWR_MIC), `TX0_TX_PATH_SEC7` 0x0a, `ADC1 Volume` 20, ADC1 in NORMAL mode, the codec's DP1 on the SoundWire master's port 2 (`qcom,tx-port-mapping <2 3 4 5>`), port timing sample interval field 1, offset1 1, offset2 0, lane 0 -- with `mic=3 mic_dec=0 mic_afe_ch=0 mic_input=1 mic_master_port=2 mic_adc_vol=20 mic_adc_mode=3`. The 10 s run: 500 reads, 0 errors, rms 45..164, peaks 219..3567 (-57.5 to -46.3 dBFS); 485 non-zero periods. Earlier: `mic=1` read the LPASS blocks, `mic=2` reset the codec (GPIO32) and enumerated the TX device `0xd01170223`. |
| M3 MI2S playback | `sound-port`, per-pin mux functions, the MI2S AFE path and a MI2S host scenario committed. No amplifiers yet. |
| M4 CS35L41 | not started; the 16.5 reference and the port order are in section 7. |
| M5/M6 Darwin and calls | depend on M4. |

## 0. Short version

- Darwin's audio server runs on the port and loads `HakiosAudio.driver`: the handoff logs have
  `hakios: audio: the speaker is with the HAL (/dev/hakios-audio: open)` and one 9.30 s sound
  played with `0 frames not taken by /dev/hakios-audio`.
- There is no kernel sink behind `/dev/hakios-audio` on alioth yet, so those frames are accepted
  and dropped. No log in the handoff has a `sound:`, `speaker:`, `adsp:` or `mic:` line: audio
  below the HAL has never been tried on this phone in this port.
- The kernel already has a complete audio stack for another phone: the audio DSP
  (`drivers/board/adsp.c`), a TDM playback path with Awinic AW88261 amplifiers
  (`sound.c`, `speaker.c`), a WCD938x capture path (`mic.c`), the `/dev/hakios-audio` queue
  (`audio.c`), speaker protection (`guard.c`) and the Darwin HAL plug-in
  (`components/audio/`).
- alioth is not that phone. Its two speaker amplifiers are **Cirrus CS35L41** (not AW88261),
  its playback path to them is **tertiary MI2S** (AFE port 0x1004, not the primary TDM port
  0x9000), and the codec is a **WCD938x** on SoundWire. The current `speaker.c` cannot drive
  it.
- The earlier alioth 16.5 port ran this exact hardware (ADSP + CS35L41 + WCD938x
  microphone, and call audio). Its device-layer source is the main reference for a port; it is
  not part of this repository.

## 1. The hardware

```
                    SM8250-AC (Snapdragon 870), LPASS
  +-------------------------------------------------------------------------------+
  |  Hexagon ADSP (PAS id 1), reserved memory 0x8bb00000 + 0x2500000 (37 MB)       |
  |    APR services: AFE 4, ASM 7, ADM 8, MVM 9                                    |
  |    AFE TERT MI2S RX, port 0x1004          TX SoundWire master @0x03230000       |
  |    TX macro @0x03220000                    VA macro @0x03370000                 |
  |    LPI pin controller @0x033c0000 (slew @0x0355a000)                            |
  +---------+-------------------------------------------+-------------------------+
            | MI2S                                      | SoundWire
            | BCLK GPIO133, WS GPIO135, SD1 GPIO137      | CLK LPI0, DATA1 LPI1, DATA2 LPI2
            |                                           |
   +--------+---------+                       +---------+----------+
   | CS35L41 @41      |  right / "SPK"        | WCD938x codec       |
   | CS35L41 @40      |  left / "RCV"         | reset GPIO32        |
   | I2C SE3          |                       | analog mics/headset |
   | SDA119/SCL120    |                       +---------------------+
   | reset GPIO114    |
   | IRQ 112 / 113    |
   +------------------+
```

### 1.1 Fixed wiring (from the phone's own Android device tree)

The values come from the phone's Android DTBs (`/home/build/work/ref/alioth-dtb.img`,
decoded with `dtc`) and, where marked, from the alioth 16.5 port that ran the same hardware.

| Item | alioth | Where it comes from |
| --- | --- | --- |
| Audio DSP reserved memory | `0x8bb00000`, `0x2500000` bytes (37 MB) | `pil_adsp_region@8bb00000` |
| Audio DSP PAS id | 1 | `lpass@17300000: qcom,pas-id = 1` |
| Apps SMMU audio stream | ID `0x1801`, mask `0xf`; IOVA pool `0x10000000` + `0x10000000` | `qcom,msm-audio-ion: iommus <&apps_smmu 0x1801 0>, qcom,smmu-sid-mask <0 0xf>` |
| ADSP firmware | `adsp.mdt` + `adsp.b00`..`adsp.b18`, 21 MB | Android `/vendor/firmware_mnt/image` |
| Codec | WCD938x ("Forte"), split RX/TX codec | `qcom,wcd938x-codec`, `wcd938x-slave` |
| Codec reset | GPIO 32 | `wcd938x_reset_active`: gpio32, func2, 16 mA |
| TX SoundWire master | `0x03230000` | `tx_swr_master: swrm-io-base` |
| TX SoundWire hardware-control register | `0x032a90a8` (low 12 bits 0xa8) | same-SoC template; **not** in alioth's DTB, to verify |
| TX SoundWire LPI pins | LPI GPIO0 clock, GPIO1 data1, GPIO2 data2 | `tx_swr_clk_active`, `tx_swr_data1_active`, `tx_swr_data2_active` |
| LPI pin controller / slew | `0x033c0000` / `0x0355a000` | `lpi_pinctrl@33c0000` |
| TX macro / VA macro | `0x03220000` / `0x03370000` | `tx-macro@3220000`, `va-macro@3370000` |
| LPASS TX clocks | `tx_core_clk` id `0x30c`, `tx_npl_clk` id `0x30d`, both 19.2 MHz | `audio-ext-clk` nodes |
| LPASS VA clocks | `va_core_clk` id `0x309`, `va_npl_clk` id `0x30a`, both 19.2 MHz | `audio-ext-clk` nodes |
| Codec supplies | PM8150 S4 (1.8 V) for vdd-rxtx/vddio/vdd-buck; PM8150A BOB for mic bias | `cdc-vdd-*-supply`; the driver does not touch them |
| Speaker amplifiers | 2 x Cirrus CS35L41, rev B2 | `cirrus,cs35l41` at `i2c@98c000` |
| Amplifier I2C | QUPv3 SE3 `i2c@98c000`, SDA GPIO119, SCL GPIO120, function qup3 | `qupv3_se3_i2c_active`; first pin is SDA, as on the haptic's bus |
| Amplifier addresses | `0x40` = left/"RCV" = slot 0; `0x41` = right/"SPK" = slot 1 | `reg`, `sound-name-prefix`, `cirrus,right-channel-amp`; mixer slots from 16.5 |
| Amplifier reset | GPIO 114, shared by both | `reset-gpios = <&tlmm 0x72 0>` |
| Amplifier interrupts | `0x41` -> GPIO112, `0x40` -> GPIO113 | `interrupts` and the two pinctrl groups |
| Playback port | TERT MI2S RX, AFE port `0x1004`, clock id `0x104` | 16.5 port (`Q6AFE_LPASS_CLK_ID_TER_MI2S_IBIT`) |
| Playback pins | GPIO133 BCLK (mux 1), GPIO135 WS (mux 1), GPIO137 SD1 (mux 3), 8 mA | `tert_mi2s_*` in the DTB; mux numbers from 16.5 |
| Playback format | 48 kHz, stereo, 16-bit, bit clock 1.536 MHz, I2S with internal WS; the DSP drives BCLK/WS, the amplifiers are slaves | 16.5 |

### 1.2 The amplifiers

- Chip: CS35L41, revision B2. Register `0x0` reads the chip ID `0x00035a40`; register `0x4`
  reads `0xb2`.
- I2C protocol: a 32-bit big-endian register address is written, then 32-bit big-endian data
  (read or write). Block transfers of DSP memory are byte streams of at most 60 bytes at a time.
  The bus is bit-banged on GPIO119/120; the pins are taken from their `qup3` function and given
  back afterwards, as `speaker.c` already does for the AW88261 bus.
- The two chips share the reset line. The reference driver pulses it low for 2 ms, releases it,
  waits 10 ms, then reads the IDs.
- Each chip runs a Cirrus HALO protection DSP from signed vendor firmware. The host loads the
  `.wmfw` program and a `.bin` coefficient set, applies OTP trims, and then starts the DSP;
  the DSP itself brings up the amplifier, boost, ADCs and speaker protection.
- Digital volume is register `0x6000`: an 11-bit signed attenuation in 1/8 dB, centred at
  0 dB in code 2048. The encoding used by the reference is
  `((2048 - attenuation) & 0x7ff) << 3 | 4`, with attenuation at most 816 (-102 dB).
- The protection DSP's state is polled through its error word and `IRQ1_STATUS1` (`0x10010`);
  the mailbox is `0x13020`, acknowledged in `IRQ1_STATUS2` (`0x10014`, bit 21).

### 1.3 What the Android tree says that differs from the current port

- The primary TDM pins on alioth are GPIO138 (clock), 141 (sync), 139 (data in) and
  140 (data out), not the 97/100/98/99 the current `sound.c` defaults to. The TDM group
  (`0x9100`, port `0x9000`) exists, but alioth's playback to the speakers does not use it.
- The playback path to the CS35L41 is the tertiary MI2S, so the existing TDM profile is the
  wrong interface for alioth even before the amplifier is considered.
- The three MI2S pins use three different mux functions (1, 1 and 3). The current
  `speaker.sound_function` is one number for all four pins, so the board schema needs a
  function per pin.
- `wsa-macro@3240000` is `status = "disabled"` and `qcom,wsa-max-devs = <0>`: there are no
  WSA881x speakers on alioth. The CS35L41s are the speakers.

## 2. What the 27.2 tree already has

| Area | Files | State |
| --- | --- | --- |
| Audio DSP bring-up, GLINK, QRTR, APR, battery details | `drivers/board/adsp.c` | Implemented for the SM8250-class DSP; board data and firmware are what alioth lacks |
| `/dev/hakios-audio` queue, recording, volume ioctl | `drivers/board/audio.c`, `include/board/audio.h` | Works; sink optional |
| Playback to Darwin, TDM path, Awinic AW88261 | `drivers/board/sound.c`, `speaker.c`, `guard.c` | Implemented for the AW88261 phone; not for alioth's CS35L41/MI2S |
| WCD938x capture through the DSP | `drivers/board/mic.c` | Implemented; alioth's `lpass { }` data is missing |
| Darwin HAL plug-in | `components/audio/audio_plugin.c`, `audio_plugin.plist` | Works (loaded in the logs) |
| Userland tests | `components/audio/sound_test.c`, `record_test.c`; `userland/userland/rc.jobs.{sound,speakers,mic,loud,volume}` | Ready to use once the kernel has a sink |
| Host tests | `workbench/{audio_device,audio_plugin,speaker_driver,sound_driver,mic_driver,adsp_driver}_test.c`, `guard_test.c`, `record_analysis_test.c` | Part of `workbench/run.sh` |

The alioth board file today:

- `arch/arm64/boot/dts/alioth/board.dts`: `mic { codec-reset = <32>; }` is present; the
  `adsp { }` node is commented out; there is no `speaker { }` node; `features` has no
  `adsp`, `mic-wcd938x` or `speaker-aw88261`.
- `arch/arm64/boot/dts/alioth/soc.dtsi`: `smmu { audio-stream = <0x1801 0x0>; }` is present;
  the `lpass { }` block is entirely commented out and several fields still say `TO FILL IN`.
- The board's boot arguments in `board.dts boot { bootargs = ... }` have no `adsp=`,
  `sound=` or `mic=`.

## 3. Gap analysis

| Part | alioth | 27.2 tree | Gap |
| --- | --- | --- | --- |
| Darwin HAL and `/dev/hakios-audio` | present | works | none for output plumbing |
| Kernel sink | CS35MI2S + CS35L41 | AW88261/TDM only | a MI2S profile and a CS35L41 driver |
| Audio DSP | ADSP on LPASS, 37 MB | driver exists | `adsp { }` data, `adsp` feature, firmware in the system image |
| Microphones | WCD938x on SoundWire | driver exists | `lpass { }` data, `mic-wcd938x` feature, verification |
| Speaker amplifiers | 2 x CS35L41 | AW88261 only | a new amplifier driver (the 16.5 port has one) |
| Speaker protection | CS35L41's own CSPL | `guard.c` for AW88261 | decide whether to keep the guard as a second limit |
| Call audio | SDX55 + ADSP voice | voice stack exists, dormant | needs working mic and amps first |

## 4. Firmware and data

Nothing here is in the repository, and nothing here may be committed. `firmware/` is ignored by
git; the phone's vendor files are not ours to redistribute.

| Data | Source | Destination | Notes |
| --- | --- | --- | --- |
| `adsp.mdt`, `adsp.b00`..`b18` (21 MB) | Android `/vendor/firmware_mnt/image` | `/fw/` in the Darwin system image (adsp=1 reads it from the root) | Qualcomm signed; never commit |
| `cs35l41-dsp1-spk-prot-revb2.wmfw` | Android `/vendor/firmware` | `/fw/` (or `/fw/cs35l41/`) in the small image | Cirrus; already in the private `firmware/alioth/fw` |
| `cs35l41-dsp1-spk-prot-revb2.bin` (for 0x41) | Android `/vendor/firmware` | same | per-channel WMDR tuning |
| `cs35l41-dsp1-spk-prot-RCV-revb2.bin` (for 0x40) | Android `/vendor/firmware` | same | receiver tuning |
| `cs35l41_cal.bin`, `cs35l41_cal_right.bin` | Android `/mnt/vendor/persist` (per-unit speaker resistance) | same | **not present** in the handoff firmware; without them the reference falls back to 8392 ohm |
| `Forte_*.acdb`, `adsp_avs_config.acdb` | Android `/vendor/etc/acdbdata` | optional | Android's DSP calibration; HakiOS's direct AFE/ASM/ADM path does not load them. Keep as reference for voice/tuning only |
| `spk1_*`, `spk2_* delta.txt` | Android vendor data | optional | vendor speaker tuning deltas; not used by the reference driver |

Where the pieces are today:

- The private `firmware/alioth/fw` has the CS35L41 firmware and the ACDB data (29 MB total,
  3.2 MB of ACDB). `root26-darwin.sh` copies it into the small image's `/fw` (71 files in the
  current root26 tree).
- `firmware/alioth/fw-audio` has the ADSP image (20 files, 21 MB), but the current root26 does
  **not** contain `adsp.*`, and neither does the installed system image's `/fw` (which has only
  `mdm/` and `sdx55m/`). `adsp=1` would stop at its step 2 today.
- The ADSP image does not fit the small image: the loader takes about 63-64 MB, and the current
  payload is already 59.5 MB. It belongs in the Darwin system image, or the payload must be
  reduced first.
- The private `fw/network` file (Wi-Fi name and passphrase) is in the small image. Do not publish
  any root26 or payload built with it.

Staging commands (no passwords in them; run with the private firmware present):

```sh
# In the audio worktree on the build server.
# ADSP firmware for the system image. Under the build lock: add it to the shared pruned
# tree, build an audio-only image (never another agent's output), then take it out again.
flock /home/build/work/hakios-build.lock -c '
  cd /home/build/work/hakios-audio && mkdir -p "$IOS/image-tree-prune/fw" && cp /home/build/work/hakios/firmware/alioth/fw-audio/adsp.* "$IOS/image-tree-prune/fw/" &&
  WORK="$IOS/image-tree-prune" SAPD_DIR=/home/build/hakios-build/sapd-go125 \
    MODEM=1 SDX55_FW="$PWD/firmware/alioth/modem" LAUNCHDAEMONS="$IOS/jobs26" \
    python3 darwin/tools/mkimage26.py --prune --metal --dsu "$IOS/system27-audio-research.apfs"; rm -f "$IOS/image-tree-prune/fw/adsp.*"'
```

The CS35L41 firmware is already staged in the small image, but the driver currently looks for it
in `fw/cs35l41/` in the reference source while the files are flat in `/fw`. Either move them to
`/fw/cs35l41/` at staging time or make the port read them from `/fw` directly.

## 5. Darwin's side

iOS 27 does not have `mediaserverd` or `coreaudiod` as a file in this image. The CoreAudio
services are published by **`audiomxd`** (`/usr/libexec/audiomxd`, job `com.apple.audiomxd`);
the camera stack is in `cameracaptured`. Older HakiOS documents (and the 16.5 port) say
"mediaserverd" for the same HAL host.

The audio files that matter in the image:

| Piece | Path |
| --- | --- |
| Audio server | `/usr/libexec/audiomxd` |
| Apple virtual audio device | `/Library/Audio/Plug-Ins/HAL/VirtualAudio.plugin` |
| AirPlay HAL driver | `/System/Library/Audio/Plug-Ins/HAL/AirPlayHalogen.driver` |
| Our HAL driver | `/System/Library/Audio/Plug-Ins/HAL/HakiosAudio.driver` -> `/hakios/lib/HakiosAudio.driver` |
| Main frameworks | `CoreAudio.framework`, `AudioToolbox.framework`, `AVFAudio.framework`, `AudioServerDriver.framework`, `AudioDSPManager.framework`, `AudioDSPGraph.framework`, `MediaExperience.framework` |
| Related daemons | `audioanalyticsd`, `audioaccessoryd`, `bluetoothaudiod`, `mediaplaybackd`, `mediaparserd`, `mediasetupd` |

The kernel side of Apple's audio (IOAudio2 drivers for the speaker, codec and microphones) is not
in this port: HakiOS replaces it with board drivers and the HAL plug-in.

What the port already provides:

- `components/audio/audio_plugin.c` builds `HakiosAudio.driver`, an AudioServerPlugIn with four
  devices: **Speaker** (stereo output written to `/dev/hakios-audio`; a silent stereo input),
  **Hawking** (a silent input the virtual audio device needs as a companion), **Actuator**
  (one-channel output to `/dev/hakios-haptic`) and **Codec** (one-channel input from
  `/dev/hakios-mic`). `VirtualAudio.plugin` turns those into the iPhone-like ports
  ("Speaker", "iPhone Microphone").
- `drivers/board/audio.c` is the `/dev/hakios-audio` queue, its recording and its volume ioctl.
  The HAL opens it and writes; the kernel forwards to a sink if one is registered.
- `drivers/board/sound.c` registers the sink on the phone (`sound=4`), and
  `components/audio/{sound_test,record_test}.c` plus `rc.jobs.*` exercise it from userland.

What the handoff logs show:

- `hakios: audio: the speaker is with the HAL (/dev/hakios-audio: open)` in several runs.
- `hakios: audio: playing`, then `hakios: audio: stopped after 9.30 s (0 frames not taken by
  /dev/hakios-audio)` in `logdump-nfcmdmd2.bin`.
- No `adsp:`, `sound:`, `speaker:` or `mic:` line in any handoff log. The haptic lines
  are the Actuator path, not the speakers.

So Darwin's half of the plumbing is proven; the kernel half for alioth's speakers is not.

## 6. The alioth 16.5 reference

The earlier port (xiongnemo/hakios-alioth, `devices/redmi-k40`) ran on the same phone and its
status page says: "Sound | The audio DSP started and driven over APR; two CS35L41 amplifiers; the
WCD938x codec's microphone over SoundWire | Works". Its daily boot line is:

```
bootcpu=7 cpus=7 adsp=1 adsp_umi=1 sound=4 gpu=1 fb_threads=4 fb_filter=0 cpufreq=1 wifi=1 \
umi_bt=1 cam=5 torch=3 usb=3
```

`adsp_umi=1` selected two things: the ADSP memory profile (0x8bb00000, 37 MB -- the same region
as alioth's DTB) and the UMI audio profile in `hakios.sound.c`. Its README says `mic=4` (with
`adsp=1 adsp_umi=1`) gives iOS the bottom microphone.

Useful pieces of that tree (device-layer code is MIT-licensed there; keep its notices):

| Piece | What it does |
| --- | --- |
| `hakios.sound.c` UMI branch | TERT MI2S port 0x1004, clock 0x104 at 1.536 MHz, I2S config, MI2S pins and slot mapping |
| `hakios.speaker.c` UMI section (~1150 lines) | CS35L41 I2C, reset, OTP trims, HALO firmware/coefficient load, DSP boot, health, start/stop, volume, per-unit calibration |
| `umi_cs35l41_otp.h` | OTP trim map for the CS35L41 |
| `umi_cs35l41_audio.h` | 11-bit volume register encoding |
| `umi_voice_audio*`, `hakios.voice.inc` | Call audio over the same MI2S port and amplifiers |

What must not be copied blindly: the AW88261 parts around the UMI section, the old HakiOS APIs
(`hakios.audio.h`, `hakios_image_file` signatures), and the boot-arg profile switch. The 27.2
tree has a board-driven design; alioth's wiring belongs in `board.dts`/`soc.dtsi`, not in a
`adsp_umi=1` flag.

## 7. Implementation plan

The milestones are ordered so that each one is independently observable and the risky audible
part comes last. None of them was run on the phone in this task.

### M0 -- host baseline and data

- Add alioth's audio data to `soc.dtsi`/`board.dts` (Appendix A) as the schema allows.
- Extend `tools/boards.py` and `workbench/boards_test.py` for any new field.
- Run `workbench/run.sh` (or its audio subset) and `tools/boards.py check`.
- Success: the tree still builds, all audio host tests pass, no board file claims a feature that
  is not enabled.

### M1 -- audio DSP

- Files: `arch/arm64/boot/dts/alioth/board.dts` (`adsp` feature and node).
- Firmware: `adsp.*` in `/fw` of the system image (not the small image: size).
- Try: `adsp=1` (optionally `adsp_keep=1` while watching). Expect the DSP up, GLINK/QRTR and the
  APR audio services; then a clean shutdown at the run's end.
- Success: `adsp:` lines say the DSP came up and the services were listed, no panic, and the
  run returns to the loader.
- If it fails: `adsp_step=1..11` shows which step; do not start sound yet.

- Phone evidence, 2026-12-18 (the main agent, `run27-audio-research-adsp.bin`):
  `adsp: 6: made GLINK's host queue (item 479), at 0x80acf198, 16384 bytes`;
  `adsp: 8: GLINK found after 0 ms: descriptor 0x1d3310, ours 0x1cf198 of 16384 bytes, the DSP's 0x1d3340 of 16384`;
  `adsp: THE AUDIO DSP IS UP AND LINKED, its audio services up (APR), 5408 ms after the kernel began on it
  (the root's waited for included): node 5, 8 services; it stays on`.
  The battery manager was not opened by the DSP (`PMIC_RTR_ADSP_APPS`): a separate service, not the DSP's start.
- What it took, in the kernel: the ADSP image is a **relocatable MDT** (its segments from 0x89500000 are moved to
  the 0x8bb00000 carveout); its hash block is not at the offset the header names; and the **GLINK host queue**
  (item 479) is the kernel's to allocate before the DSP starts.

### M2 -- capture (microphones)

- Files: `soc.dtsi lpass { }` (values in Appendix A), `board.dts` `mic-wcd938x` feature.
- Try: `adsp=1 mic=1` (look only), then `mic=2` (codec enumerated on SoundWire), then `mic=3`
  (10 s of capture, `rec_sound=10 rec_sound_mic=1` to fetch it), then `mic=4` with
  `RC_JOBS=rc.jobs.mic`.
- Success: codec chip ID and TX device `0x000d01170223`; `mic:` levels change when the room is
  noisy; the recording has a signal; no register mismatch.
- This is the safest audible-free path and should come before any speaker work.
- Phone evidence, 2026-12-18: `mic=1` read the macros, SWR and HCTL without abort;
  `mic=2 mic_step=1` set the codec's reset at TLMM offset 0x420000 (the south tile) and the pins, and was clean;
  `mic=2 mic_step=3`: `the SoundWire link IS UP (COMP_STATUS 0x1)` and
  `the codec's TX device is device 1 on the bus (ID 0xd01170223, status 1) after 0 ms`.
  The TX master is a 1.5.1 one (COMP_HW_VERSION 0x1050001): the HCTL workaround is for 1.6 and later only.

### M3 -- playback port without amplifiers

- Files: `drivers/board/sound.c` (an `afe_i2s` parameter and a MI2S profile), `board.h`
  (per-pin mux function and MI2S index), `board.dts` (pins 133/135/137, mux 1/1/3, MI2S 2),
  `workbench/sound_driver_test.c`.
- Try: `adsp=1 sound=1` (bit clock on the pins only), then `sound=2` (a test tone into a stream;
  amplifiers untouched).
- Success: `sound:` says the AFE port 0x1004 started and the pins toggle; the ASM stream reports
  writes done; no underflow.
- This proves the DSP path before any chip is powered.

### M4 -- CS35L41 amplifiers

- Files: a new `drivers/board/cs35l41.c` (or a CS35L41 half of `speaker.c`), `include/board/audio.h`,
  `drivers/board/Kconfig`, `drivers/board/drivers.c`, `board.h` (feature bit and wiring),
  `board.dts` (`speaker-cs35l41 { }`), `tools/boards.py`, `workbench/cs35l41_driver_test.c`.
- Port from the 16.5 reference in this order: I2C read/write (32-bit register address), chip ID
  and reset, OTP trims and board limits, HALO `.wmfw` load, WMDR coefficients, DSP start,
  health/error words, digital volume, start/stop. Keep the "read back everything" discipline.
- Try, in order: `speaker_probe=1` (pins only), `speaker_probe=2` (IDs), a read-only firmware
  staging test, then `sound=3` (a one-second tone capped at -40 dB digital) and finally
  `sound=4` (Darwin's sound).
- Success: both chips answer `0x00035a40`/`0xb2`; the HALO heartbeat advances; the protection
  error word stays 0; a quiet tone is audible; no I2C verification failure.
- Abort rule: any amplifier fault powers both chips down and holds them in reset.

### M5 -- Darwin integration

- No new kernel code if M4 is right: boot with `adsp=1 sound=4` and `RC_JOBS=rc.jobs.speakers`,
  then `rc.jobs.volume`, then `rc.jobs.loud` (the guard's limits).
- Success: the HAL's `hakios-audio:` lines show frames written, the amplifiers start on the
  first sound and stop after silence, volume buttons move the plug-in's control, and there are no
  underflows.

### M6 -- microphone for apps and calls

- `mic=4` with `rc.jobs.mic` / `rc.jobs.voicememos`: Voice Memos records and draws a waveform.
- Call audio: the existing `voice_audio=3` stack with `voice_route=0/1` (earpiece CS35L41 @40,
  loudspeaker @41); the modem work is separate (see `Documentation/alioth-external-modem.md`).
- Headset playback/capture through the WCD938x RX/TX path is a later extra.

## 8. Risks and uncertainties

| Risk | Why | Mitigation |
| --- | --- | --- |
| No phone verification | This task forbids phone tests; the main agent runs them later | Host tests first; staged boot args; the plan's milestones are each observable |
| CS35L41 driver size | The reference is ~1150 lines plus board plumbing | Port in the order above; keep a host model test; do not merge until the probe passes |
| I2C timing | The 16.5 port documents misframed reads: a repeated START too close to the ACK, all-ones reads, wrong firmware bytes | Use the careful timing (read back each line change, full low time before START, data high before clock) or verify `i2c_gpio.h` is sufficient |
| Unknown HCTL register | alioth's DTB does not name `qcom,swrm-hctl-reg`; `0x032a90a8` is from the same-SoC template | Read it under `mic=1` first; do not write blindly |
| Supplies and reset polarity | The codec/amplifier supply rails are left by the boot chain; the CS35L41 nodes name no regulators | Start with read-only probes; check PM8150 S4 / PM8150A BOB state on the phone before enabling |
| Per-pin mux | MI2S SD1 is mux 3 while BCLK/WS are mux 1; the current schema has one function for all pins | Extend the board schema (M0/M3) |
| ADSP firmware version | The image must match the DSP the Android firmware was built for | It ran on this phone in the 16.5 port; keep the exact firmware set together |
| Loader size | ADSP is 21 MB, the payload already 59.5 MB, the loader takes ~63-64 MB | Put ADSP in the system image, not in root26 |
| Speaker calibration | `cs35l41_cal*.bin` from persist is not in the handoff firmware | Fallback 8392 ohm works; pull the real files read-only from Android if allowed |
| Guard vs. CS35L41 protection | Two protection systems could fight | Keep the guard at unity gain first; disable it only after the CS35L41's CSPL is proven |
| Firmware licensing | Qualcomm/Cirrus images cannot be redistributed | Keep them under `firmware/` (git-ignored); never in a commit or shared image |

## 9. Test plan

### Host

```sh
cd /home/build/work/hakios-audio
export PATH="$HOME/.local/bin:/usr/local/bin:/usr/bin:/bin"
./workbench/run.sh                    # the whole suite
python3 tools/boards.py check
```

Audio tests in the suite: `speaker_driver_test`, `audio_device_test`, `sound_driver_test`,
`mic_driver_test`, `adsp_driver_test`, `guard_test`, `audio_plugin_test`,
`record_analysis_test`.

On 2026-12-18, on the build server, every scenario of `speaker_driver_test`,
`audio_device_test`, `sound_driver_test`, `mic_driver_test`, `adsp_driver_test` and
`guard_test` passed. `workbench/run.sh` as a whole still exits 1 because of pre-existing
failures in checks unrelated to audio (boards, porting, boot-args, mkimage26) on an unmodified
tree at the base commit.

Kernel and userland builds (under the shared build lock, with audio-specific output names):

```sh
flock /home/build/work/hakios-build.lock -c '
  cd /home/build/work/hakios-audio &&
  XNU_CLANG_DIR=/usr/lib/llvm-20/bin bash kernel/build.sh -j16'
flock /home/build/work/hakios-build.lock -c '
  cd /home/build/work/hakios-audio && BUILD=24B119 bash darwin/userland/inj26.sh'
```

### Phone (run by the coordinating agent)

**Capture result, 2026-12-19:** `run27-audio-research-mic3-k40.bin` (`72914243…`, commit `ab9d603e`) with
`adsp=1 mic=3 mic_dec=0 mic_afe_ch=0 mic_input=1 mic_master_port=2 mic_adc_vol=20 mic_adc_mode=3` gave the
microphone's samples (rms 45..164, peaks 219..3567, 0 errors over 10 s). The recipe is the Redmi K40
reference's (xiongnemo/hakios-alioth, `tools/patch-mic-alioth.py`): decimator 0 from SMIC MUX0 input 1,
master port 2, the port timing above.

Prerequisites: a kernel built with the milestone's board features; a root26 (small image) with
the CS35L41 firmware and the amplifier/microphone pieces; the ADSP firmware in the system image
for `adsp=1`; the phone-test lock held; a payload whose command line adds the audio boot args to
the usual line.

The usual payload line from the handoff, with audio added:

```
cpus=7 serial=0 loader_return_after=1800 launchd_unsecure_cache=1 ufs=2 root_apfs=ufs_dsu
bootcpu=7 gpu=1 metal=1 touchscreen=1 cpufreq=1 cpu_gov=0 gpu_recover=1 buttons=1 battery=1
fb_hz=120 wifi=1 bt=2 gpu_fair_ms=8 slpi=1 sensors=1 sbx=2 backlight=2 arcturus_hud=0
adsp=1 sound=4 mic=4
```

(Use one milestone's arguments at a time; `sound=1`, `sound=2`, `sound=3`, `sound=4` and
`mic=1..4` have the meanings in `Documentation/boot-args.md`.)

Run a payload and read the log:

```powershell
powershell -File handoff/run_payload.ps1 -Payload C:\path\run27-audio-research.bin ^
  -LogOut C:\path\logdump-audio-research.bin -SleepSecs 70
```

Then always:

```powershell
fastboot -s xnuloader oem stop    # max ~12 s
fastboot -s xnuloader reboot
adb devices                      # the phone back in Android
```

What to grep in the log:

| Boot args | Lines that prove it |
| --- | --- |
| `adsp=1` | `adsp:` ... up, the APR services |
| `adsp=1 mic=1` | `mic:` the LPASS votes and clocks, the registers read |
| `adsp=1 mic=2` | `mic:` the TX device ID, the codec's chip ID |
| `adsp=1 mic=3 rec_sound=10 rec_sound_mic=1` | `mic:` per-second levels; `hakios-audio:` recording line |
| `adsp=1 sound=1` | `sound:` the port 0x1004 started; the pin activity lines |
| `adsp=1 sound=2` | `sound:` the stream's write-done events |
| `adsp=1 sound=3` | `speaker:` chip IDs, firmware verified, volume; the audible capped tone |
| `adsp=1 sound=4` | `speaker:` start/stop; `hakios-audio:` written; the HAL's own lines |

Safety rules for every phone run: 35-100 seconds, one payload at a time, stop and reboot
immediately afterwards, never flash or repartition, never leave the loader or a test kernel
unattended, and start with the quiet paths (`mic`, `sound=1/2`) before `sound=3/4`.

## 10. Open questions

1. `tx-swr-hctl`: is alioth's register really `0x032a90a8`? (Read it under `mic=1`.)
2. Which TX SoundWire data line does the WCD938x use, data1 or data2? (The DTB wires both.)
3. Are the PM8150 S4 and PM8150A BOB rails already on when the HakiOS kernel starts?
4. Does alioth's CS35L41 need its IRQ lines, or is polling the status registers enough (as in the
   reference)?
5. Are the CS35L41 `wmfw`/`bin` revisions the ones the B2 chips accept? (The reference used revb2.)
6. Can the per-unit calibration be pulled read-only from Android's persist partition?
7. Does the 27.2 WCD938x driver match alioth's split codec (RX and TX slaves) without changes?
8. Should the speaker guard stay on for CS35L41, or does its own CSPL protection replace it?

## Appendix A -- proposed board data (not applied in this commit)

`arch/arm64/boot/dts/alioth/soc.dtsi`:

```dts
lpass {
	tx-macro = <0x03220000>;
	va-macro = <0x03370000>;
	tx-swr = <0x03230000>;
	tx-swr-hctl = <0x032a90a8>;      // same-SoC template value: verify with mic=1
	lpi = <0x033c0000>;
	lpi-slew = <0x0355a000>;
	swr-tx-pins = <0 1 2>;           // LPI0 clock, LPI1 data1, LPI2 data2
	swr-tx-slew = <0 2 4>;           // the LPI pins' fields in the slew register
};
```

`arch/arm64/boot/dts/alioth/board.dts`:

```dts
adsp {
	firmware = "fw";                // /fw/adsp.mdt in the system image
	memory = <0x8bb00000>;
	memory-size = <0x02500000>;
};
mic {
	codec-reset = <32>;
};
// Proposed new feature, not in the current schema:
// speaker-cs35l41 {
//     sda = <119>; scl = <120>; reset = <114>;
//     addresses = <0x40 0x41>;     // slot 0 (left/RCV) first, as the current speaker { } orders them
//     interrupts = <113 112>;
//     sound-pins = <133 135 0xff 137>;   // bit clock, frame sync, no data in, data out
//     sound-functions = <1 1 0 3>;
//     mi2s = <2>;                 // tertiary: AFE port 0x1004, clock 0x104
// };
```

The feature bit (`HAKIOS_HAS_...`) and the `board.h` struct are for the milestone that adds the
driver; `tools/boards.py` must learn the same schema in the same commit.

## Appendix B -- where the evidence is

- Phone DTBs: `/home/build/work/ref/alioth-dtb.img` (decoded to `/tmp/alioth.dts` during this
  research with `dtc -I dtb -O dts`).
- Earlier alioth port: `/home/build/work/ref/hakios-alioth16` (device layer and docs; the
  `devices/redmi-k40` package).
- Current tree: `drivers/board/{adsp,sound,speaker,mic,audio,guard}.c`,
  `include/board/audio.h`, `components/audio/`, `arch/arm64/boot/dts/alioth/`.
- Handoff logs: `logdump-nfcmdmd2.bin` (the 9.30 s HAL sound), others for the actuator.
- Firmware: private `firmware/alioth/{fw,fw-audio}` (never commit).
