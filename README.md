# iOS 27.2 on the Redmi K40 / POCO F3 (alioth)

A HakiOS port of iOS 27.2 (Darwin 27.2, build **24B119**) to the Xiaomi Redmi K40 / POCO F3
(`alioth`, Snapdragon 870 SM8250-AC, Adreno 650), running on the open-source HakiOS kernel,
our loader and **Arcturus Engine** for Metal.

**Nothing is flashed.** The loader starts from RAM with `fastboot boot`, the system image lives
on the phone as an Android DSU image in `/data` (no repartitioning, no `userdata` changes), and a
reboot returns the phone to Android with its data untouched.

## Screenshot

Home screen on the phone (1080x2400 panel), drawn by the Adreno 650 through Arcturus Engine:

<img src="docs/alioth27-home.png" width="360" alt="iOS 27.2 home screen on alioth (Adreno 650, Metal)">

## Hardware support (2026-12-16)

What this alioth port actually enables today. A driver existing for another HakiOS phone does not mean it is
wired up here.

| Feature | Notes | Status |
| --- | --- | --- |
| 🔊 Audio | Not ported yet (ADSP/audio not enabled on alioth) | ❌ |
| ♋ Cellular Data | Modem not brought up on this port yet | ❌ |
| 🛜 Wi-Fi | Not ported yet | ❌ |
| 🔵 Bluetooth | Not ported yet | ❌ |
| 📦 UFS | Reads the Android DSU system image; Android storage untouched | ✅ |
| 🎆 GPU | Adreno 650 through Arcturus Engine; Metal home screen, no GMEM artifacts | ✅ |
| 🖥️ Display | 1080x2400 panel; presenter scanout works | ✅ |
| 🧩 Metal / SpringBoard | iOS 27.2 (24B119) boots to the home screen; wallpaper, icons, dock and labels drawn | ✅ |
| 👆 Touch | FocalTech FT3658U on QUP SPI; touch input works | ✅ |
| 🔋 Battery | Status UI is present, but the real gauge/charger is not verified yet | ⚠️ |
| ⌨️ Buttons | PMIC button block exists in the board file but is not enabled yet | ❌ |
| 🌏 Location | Not ported yet | ❌ |
| 🪵 USB | Loader/fastboot USB works; kernel USB for Darwin is not ported yet | ⚠️ |
| 🧭 Sensors | Accelerometer/orientation service not available yet | ❌ |
| 🔌 Type-C Charge | Kernel charger/PMIC driver not ported yet | ❌ |
| 🔌 Wireless charge | Not present on the Redmi K40 / POCO F3 hardware | ❌ |
| 📳 Vibration motor | Not ported yet | ❌ |
| 🔦 LED | Torch/flash not ported yet | ❌ |
| 📸 Camera | Not ported yet | ❌ |
| 📸 Camera Flash | Not ported yet | ❌ |
| 🏷️ NFC | Not ported yet | ❌ |
| 🧬 Fingerprint | Side-mounted fingerprint sensor not ported yet | ❌ |

Also currently open: animations stutter and `iconservicesagent` still hits two GPU recoveries at boot
(SMMU refused the 3D core); widget cards render as blank white placeholders; the GPU is still reported as
"Adreno 642L" by user space; some glass corners briefly show artifacts during the first frames.

## What makes it work

- **Kernel / GPU bring-up** for SM8250-AC (Adreno 650): GPUCC/GMU/SMMU/zap firmware loading,
  SMMU stream setup, 1.125 MiB GMEM, 3 CCUs, `tile_align_w = 96`, A650 magic values and early
  preamble (`drivers/board/adreno.c`, `drivers/iokit/BoardGPU.cpp`, `arch/arm64/boot/dts/alioth/`).
- **Arcturus Engine** (AIR -> NIR -> ir3 Metal driver and PM4/GMEM scheduler) on the A650:
  12 KiB GMEM pages (3 CCUs x 4 KiB), division-based rounding for the 96-pixel tile alignment,
  `SP_FS_CTRL_REG0 = 0` batch tail for the early preamble, and `RB_RENDER_CNTL` written through
  `CP_REG_WRITE` with the `TRACK_RENDER_CNTL` tracker.
- **Image / payload plumbing**: `mkimage26.py --metal --dsu`, `arcturus.sh`,
  `root26-darwin.sh`, `mkpayload.py` and the alioth loader/board files.

## Credits and authorship

This port is built on HakiOS: [oosexgang/hakios-xnu-kernel](https://github.com/oosexgang/hakios-xnu-kernel)
branch `common`. The A650 work adapts and credits:

- **nemo** ([xiongnemo/hakios-alioth27](https://github.com/xiongnemo/hakios-alioth27)) - alioth 27 device
  tree, A650 tables and GMEM planner fixes (`df2c6be6` and earlier alioth commits).
- **xm6661885** ([hakios-xnu-kernel-umi-fixes](https://github.com/xm6661885/hakios-xnu-kernel-umi-fixes)) -
  A650 GMEM page alignment, `RB_RENDER_CNTL` through `CP_REG_WRITE` (`05f74778`).
- **LeSteakDePoulet** ([hakios-r8q](https://github.com/LeSteakDePoulet/hakios-r8q)) - r8q Adreno 650
  bring-up adapted from `810870bb`.

Authorship is preserved in the commit history and with `Co-authored-by` trailers. No Apple or
vendor firmware files are committed to this repository.

## Building and booting

Build host: Linux x86-64 with the XNU dependencies and iPhoneOS 16.5 SDK (see
`Documentation/building.md`).

```sh
# Kernel for alioth
bash kernel/build.sh

# Loader (alioth-boot27.img)
bash arch/arm64/boot/mkpayload.py -o run.bin kernel=.../mach.development.bcm2837     ramdisk=.../root26-darwin.apfs --cmdline 'cpus=7 serial=0 loader_return_after=400 launchd_unsecure_cache=1 ufs=2 root_apfs=ufs_dsu bootcpu=7 gpu=1 metal=1 touchscreen=1 cpufreq=1 gpu_recover=1'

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
