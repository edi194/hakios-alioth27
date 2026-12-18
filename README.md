# iOS 27.2 on the Redmi K40 / POCO F3 (alioth)

A HakiOS port of iOS 27.2 (Darwin 27.2, build **24B119**) to the Xiaomi Redmi K40 / POCO F3
(`alioth`, Snapdragon 870 SM8250-AC, Adreno 650), running on the open-source HakiOS kernel,
our loader and **Arcturus Engine** for Metal.

**Nothing is flashed.** The loader starts from RAM with `fastboot boot`, the system image lives
on the phone as an Android DSU image in `/data` (no repartitioning, no `userdata` changes), and a
reboot returns the phone to Android with its data untouched.

## Screenshot

Home screen on the phone (1080x2400 panel), drawn by the Adreno 650 through Arcturus Engine:

<img src="docs/alioth27-home-battery.png" width="360" alt="iOS 27.2 home screen on alioth (Adreno 650, Metal)">

## Hardware support (2026-12-18)

What this alioth port actually enables today. A driver existing for another HakiOS phone does not mean it is
wired up here.

| Feature | Notes | Status |
| --- | --- | --- |
| 🔊 Audio | Not ported yet (ADSP/audio not enabled on alioth) | ❌ |
| ♋ Cellular Data | Modem not brought up on this port yet | ❌ |
| 🛜 Wi-Fi | QCA6390 on PCIe0 + MHI through Linux ath11k: firmware loads, scans 2.4/5 GHz, joins WPA2 networks with the phone's real MAC, and iOS 27 Settings connects (`wifi=1`; firmware local in `firmware/alioth/fw/qca6390/`) | ✅ |
| 🔵 Bluetooth | QCA6390 Bluetooth on QUPv3 SE6 UART: controller identified, phone firmware (`htbtfw20.tlv`/`htnv20.bin`) loaded at 921600 baud, handed to Darwin `bluetoothd` with HCI traffic flowing (`bt=2`; firmware local in `firmware/alioth/fw/bt_image/`) | ✅ |
| 📦 UFS | Reads the Android DSU system image; Android storage untouched | ✅ |
| 🎆 GPU | Adreno 650 through Arcturus Engine with demand clock scaling (305 MHz idle, `490 MHz active floor, 587 MHz boost; `adreno_dcvs=0` / `adreno_speed=N` fix it), `gpu_fair_ms=8`; Metal home screen, icons and wallpaper clean, no GPU recoveries or SMMU faults | ✅ |
| 🖥️ Display | 1080x2400 K11A command-mode panel: DSI0 switches the UEFI's 60 Hz timing to 120 Hz (DCS + tear-check + MDP 400 MHz); `display-scan` + `fb_flip`/`fb_scanout` show window-server surfaces by address through VIG0 (0 underruns, sustained `120 fps) | ✅ |
| 🔆 Brightness | K11A DCS backlight (1..2047, 2 bytes MSB-first) through `hw.backlight.*`; Control Center and Settings sliders work through BackBoardServices `BKSDisplayBrightness*` and `BrightnessSystemClientInternal` hooks (`backlight=2`, optional `bl_trace=1`) | ✅ |
| 🧩 Metal / SpringBoard | iOS 27.2 (24B119) boots to the home screen; wallpaper, icons, dock and labels drawn (`iconservicesagent` and `WidgetRenderer_Default` on Metal); baked Arcturus stage cache preloads 356 entries and cuts CoreAnimation warm-up from `53 s to `2.6 s | ✅ |
| 🧠 CPU | 7 cores (3×A55 + 4×big/prime; core 0 stays with the resident loader); EPSS frequency scaling with `cpufreq=1 cpu_gov=0` holds top rows | ✅ |
| 👆 Touch | FocalTech FT3658U on QUP SPI; touch input works | ✅ |
| 🔋 Battery | Real Qualcomm UEFI charger/fuel-gauge status (SOC, voltage, current, temperature, charging) in the status bar and lock screen | ✅ |
| ⌨️ Buttons | PMIC power, volume-up and volume-down presses via SPMI; volume and power actions work | ✅ |
| 🌏 Location | Not ported yet | ❌ |
| 🪵 USB | Loader/fastboot USB works; kernel USB for Darwin is not ported yet | ⚠️ |
| 🧭 Sensors | Sensor hub (SSC) on the SLPI over FastRPC + QRTR (`slpi=1 sensors=1`): LSM6DSO accelerometer and gyroscope, AK0991x magnetometer, TCS3701 ambient light, step counter, pick-up/raise-to-wake; device orientation works. Proximity is not exposed by SSC (alioth uses a separate ultrasonic HAL: Documentation/alioth-proximity.md) | ✅ |
| 🔌 Type-C Charge | Qualcomm UEFI charger firmware manages charging and reports presence/current/state; the loader passes read-only status to Darwin | ✅ |
| 📳 Vibration motor | Awinic AW8697 on QUP11 I2C (`haptic=1..5`): waveforms loaded to RAM, boost-short interrupt handled as Android does (`haptic_bst_ignore=1`), CoreHaptics through D53p audio tuning aliases; taps, CoreHaptics vibrations and system feedbacks work (`sound_test haptic`, `rc.jobs.haptic`) | ✅ |
| 🔦 LED | PM8150L flash LED module (`torch=3`): AVFlashlight / FigFlashlight through `/dev/hakios-torch`, phone torch and Control Center flashlight work (`torch_test`, `rc.jobs.torch`) | ✅ |
| 📸 Camera | Not ported yet | ❌ |
| 📸 Camera Flash | Not ported yet | ❌ |
| 🏷️ NFC | NXP SN100U on QUP1 I2C (`nfc=2`): kernel reader `/dev/hakios-nfc`, CoreNFC via `com.hakios.corenfc` job and `corenfc_probe` (reader session, tag activation and connect callback work; ISO-DEP bank-card APDU still to verify); Wallet/Apple Pay need AppleNFC kext + SE/SEP | ✅ |
| 🧬 Fingerprint | Side-mounted fingerprint sensor not ported yet | ❌ |

Also currently open: widget cards (`Weather`, `Calendar`) render as blank white placeholders; a few glass
corners briefly show artifacts during the first frames, and icon generation at first boot can still drop
frames. The stale `iconservicesagent` Metal workaround (`metal_not=iconservicesagent`) is no longer needed.

## What makes it work

- **Sensors (SLPI / SSC)**: the sensor DSP is booted through TrustZone (relocatable `slpi.mdt`, image 12,
  reserved memory `0x88c00000`/`0x2f00000`), GLINK/QRTR links are opened, FastRPC serves `/fw/sensors` to
  the sensors' protection domain, and QMI service 400 streams the hub's sensors for backboardd and
  CoreMotion (`drivers/board/slpi.c`, `drivers/board/fastrpc.c`, `drivers/board/ssc.c`; boot args
  `slpi=1 sensors=1`).
- **Kernel / GPU bring-up** for SM8250-AC (Adreno 650): GPUCC/GMU/SMMU/zap firmware loading,
  SMMU stream setup, 1.125 MiB GMEM, 3 CCUs, `tile_align_w = 96`, A650 magic values and early
  preamble (`drivers/board/adreno.c`, `drivers/iokit/BoardGPU.cpp`, `arch/arm64/boot/dts/alioth/`).
- **Arcturus Engine** (AIR -> NIR -> ir3 Metal driver and PM4/GMEM scheduler) on the A650:
  12 KiB GMEM pages (3 CCUs x 4 KiB), division-based rounding for the 96-pixel tile alignment,
  `SP_FS_CTRL_REG0 = 0` batch tail for the early preamble, and `RB_RENDER_CNTL` written through
  `CP_REG_WRITE` with the `TRACK_RENDER_CNTL` tracker. Private memory is sized for all 3 SPs
  (6 MiB at 512 B/fiber); compute dispatches are bounded by the SP register/wave occupancy
  (`maxLocalThreads`, e.g. 512 instead of 1024 for `compute_average_luma`); unbound IBO slots use the
  table's hole descriptor, and RenderBox processes specialize their deciding buffer.
- **Battery, buttons and CPU**: Qualcomm charger protocols are read through the Mu-Silicium UEFI
  (no-`This` firmware ABI, as in the working iOS 16 alioth port); `battery=1` maps the loader's
  read-only cache into XNU. PMIC buttons come through the SPMI arbiter (`buttons=1`). The alioth
  EPSS block uses the EPSS register layout (table `+0x100`, `perf_state `+0x320`); `cpufreq=1
  cpu_gov=0` raises all groups to their top rows (measured loop 152 -> 513).
- **Image / payload plumbing**: `mkimage26.py --metal --dsu`, `arcturus.sh`,
  `root26-darwin.sh`, `mkpayload.py` and the alioth loader/board files.
- **120 Hz display and GPU smoothness**: `drivers/board/panel_alioth.c` switches the K11A panel to 120 Hz via
  DSI0 DCS, reprograms INTF1's tear-check `vsync_count` (133 -> 64) and raises the MDP clock to 400 MHz
  (PLL1 / 1.5, with MMCX vote). `arch/arm64/boot/dts/alioth/soc.dtsi` names VIG0 and CTL0, `board.dts`
  adds `display-scan` and the `0x2300000` flip reservation, so `MiniIOMobileFramebuffer` shows the window
  server's surfaces by address without a CPU copy. `drivers/board/adreno.c` scales the A650 from GPU work
  ticks every 100 ms: 305 MHz when idle (500 ms of light samples), `490 MHz on interaction and 587 MHz
  when busy; `adreno_dcvs=0` or `adreno_speed=N` pins a fixed speed. `gpu_fair_ms=8` bounds other
  apps' submissions ahead of the window server. The root image carries the pre-baked
  `/hakios/share/arcturus-engine-cache` seed (pulled from a live boot with `out_mb=64` and `bench out`),
  which `ArcturusEngine` preloads at startup.

## Credits and authorship

This port is built on HakiOS: [oosexgang/hakios-xnu-kernel](https://github.com/oosexgang/hakios-xnu-kernel)
branch `common`. The A650 work adapts and credits:

- **nemo** ([xiongnemo/hakios-alioth27](https://github.com/xiongnemo/hakios-alioth27)) - alioth 27 device
  tree, A650 tables and GMEM planner fixes (`df2c6be6` and earlier alioth commits).
- **xm6661885** ([hakios-xnu-kernel-umi-fixes](https://github.com/xm6661885/hakios-xnu-kernel-umi-fixes)) -
  A650 GMEM page alignment, `RB_RENDER_CNTL` through `CP_REG_WRITE` (`05f74778`).
- **LeSteakDePoulet** ([hakios-r8q](https://github.com/LeSteakDePoulet/hakios-r8q)) - r8q Adreno 650
  bring-up adapted from `810870bb`.
- **DenialOfGravity** ([ios27-redfin](https://github.com/DenialOfGravity/ios27-redfin)) - compute
  occupancy/`maxLocalThreads`, RenderBox specialization and unbound-IBO hole descriptor findings
  (`66e5da4`, `021debe`).
- **xiongnemo** ([hakios-alioth](https://github.com/xiongnemo/hakios-alioth)) - working iOS 16
  alioth battery/UEFI-charger ABI and EPSS frequency-layout reference.

Authorship is preserved in the commit history and with `Co-authored-by` trailers. No Apple or
vendor firmware files are committed to this repository.

## Building and booting

Build host: Linux x86-64 with the XNU dependencies and iPhoneOS 16.5 SDK (see
`Documentation/building.md`).

```sh
# Kernel for alioth
bash kernel/build.sh

# Loader (alioth-boot27.img)
bash arch/arm64/boot/mkpayload.py -o run.bin kernel=.../mach.development.bcm2837     ramdisk=.../root26-darwin.apfs --cmdline 'cpus=7 serial=0 loader_return_after=400 launchd_unsecure_cache=1 ufs=2 root_apfs=ufs_dsu bootcpu=7 gpu=1 metal=1 touchscreen=1 cpufreq=1 cpu_gov=0 buttons=1 battery=1 fb_hz=120 gpu_recover=1'

# Arcturus Engine, small image and system image
bash darwin/userland/arcturus.sh
bash darwin/userland/root26-darwin.sh
LAUNCHDAEMONS=.../jobs26 WORK=.../image-tree-prune     python3 darwin/tools/mkimage26.py --prune --metal --dsu .../system27-metal.apfs
```

Install the system image into Android as a DSU image (`gsi_tool install --install-dir=/data/gsi/dsu/alioth27 --gsi-size=...`),
then boot:

```sh
adb reboot bootloader
fastboot boot alioth-boot27.img
fastboot -s xnuloader oem ramdisk
fastboot -s xnuloader stage flashboot.apfs
fastboot -s xnuloader stage run.bin
fastboot -s xnuloader oem run
```

Diagnostics: `fastboot -s xnuloader oem log`, `oem screenshot`, `get_staged <file>`,
`fastboot -s xnuloader reboot` to return to Android.

## Repository layout

- `arch/arm64/boot/dts/alioth/` - alioth / SM8250-AC device tree and board data
- `drivers/board/adreno.c`, `drivers/iokit/BoardGPU.cpp`, `drivers/iokit/MiniIOMobileFramebuffer.cpp` - GPU and display
- `graphics/arcturus/` - Arcturus Engine: PM4/GMEM scheduler, AIR->NIR->IR3 compiler, Metal plug-in
- `darwin/` - user-space libraries, images and payload scripts
- `kernel/`, `Documentation/`, `tools/`, `workbench/` - HakiOS kernel build tools and tests
