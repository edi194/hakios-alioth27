# Redmi K40 / POCO F3 (`alioth`)

| | |
| --- | --- |
| Device | Redmi K40 / POCO F3 |
| SoC | Snapdragon 870 (sm8250, SM8250-AC); `soc.dtsi` |
| State | **Not booted.** A skeleton: nothing in this package has been seen to work with this kernel. |

The same phone runs iOS 16.5 on the earlier HakiOS kernel (xnu-8796) in
[hakios-alioth](https://github.com/xiongnemo/hakios-alioth), with its own drivers for this phone. This package is the
start of the phone on this branch's kernel (xnu-12377, iOS 27.2). Nothing in it writes to the phone's storage: the
UEFI is started with `fastboot boot`, everything runs from RAM, and a reboot brings Android back.

## State

| What | Feature / boot argument | State |
| --- | --- | --- |
| Loader recognises the phone | `loader { }` | Not tried with this loader |
| Boot to the home screen | `phone_first` | Not tried |
| Buttons | `buttons-pmic` / `buttons=1` | Not tried; the same PMIC peripherals as the POCO F4 |
| Touch (FT3658U) | `touch-ft3658u` / `touchscreen=1` | Not tried; not listed until it is. `soc.dtsi` gives SM8250's three pin blocks (`tiles`, `tile-of`), which `board/tlmm.h` takes |
| Brightness | `backlight { }` / `backlight=` | Not tried |
| GPU (Adreno 650) | `gpu-a660` / `gpu=1` | Not listed: the A650 needs changes in `board/adreno.c` |
| Storage, system image | `ufs=2` | Not tried; the system image is meant to be an Android DSU image (the loader's `dsu` partition) |
| Sound, modem (SDX55), camera, NFC | | No driver on this branch yet |
| Wi-Fi (QCA6390, PCIe0 + MHI) | `wifi-wcn6750` / `wifi=1` | Working: PCIe0/MHI bring-up, Linux ath11k firmware load, 2.4/5 GHz scan, WPA2 join with the phone's real MAC; iOS 27 Settings connect works (needs `fw/qca6390/` from the phone) |
| Bluetooth (QCA6390, QUPv3 SE6 UART) | `bluetooth-qca6390` / `bt=2` | Working: identified (product 0x10, ROM 0x200, SoC 0x400a0200), phone firmware `htbtfw20.tlv`/`htnv20.bin` loaded at 921600 baud, handed to Darwin `bluetoothd`; BlueTool stand-in, kernel control and HCI packets work (needs `fw/bt_image/` from the phone) |
| Sensors (SLPI / SSC) | `slpi` / `slpi=1 sensors=1` | Working: SLPI booted through TrustZone (image 12, relocatable `slpi.mdt`, carveout `0x88c00000` + `0x2f00000`), GLINK/QRTR up (node 9), FastRPC serves `/fw/sensors` to the sensors domain, QMI service 400 finds LSM6DSO accel/gyro, AK0991x mag, TCS3701 light, pedometer and pickup; orientation, light, steps and raise-to-wake reach Darwin. Proximity is not exposed by SSC |

`tools/boards.py status alioth` lists every feature with what it still needs.

## Where the values come from

- `board.dts`, `soc.dtsi`: started by `tools/boards.py new` from the phone's own device tree (never committed). Then
  checked by hand against the 16.5 port's drivers for this phone and against Linux's `sm8250.dtsi`,
  `pinctrl-sm8250.c`, `gcc-sm8250.c` and `dispcc-sm8250.c`. Each correction of the generator's output says so in a
  comment: the keys' power-on block, the pin controller.
- The layout follows the POCO F4 (`munch`) package of [olzhas0986](https://github.com/olzhas0986) (same SoC, PMICs,
  touch wiring and framebuffer address). The kernel fork in the same account has the pin blocks and the Adreno 650
  changes this phone will need. Its pin controller in blocks, recount fix and arm64e CPU subtype fix are on this
  branch as its own commits, with its author (`NOTICE.md`); its Adreno 650 commit is not yet (the first boot is
  without the GPU). [hakios-r8q](https://github.com/LeSteakDePoulet/hakios-r8q) (Galaxy S20 FE,
  SM8250) shows the Adreno 650 under Metal.

## What a boot needs besides this package

- The phone's UEFI build in `firmware/alioth/uefi/`: the 16.5 port's Mu-Silicium package. It carries the vendor's
  drivers, so it is not published.
- The firmware files taken from the same phone, for the parts that need them: never published.
- Apple's files (IPSW): never in this repository.

## Notes

- `loader { fb-base }` is the POCO F4's as well. The loader tells boards apart by that address alone, so a build must
  not have both packages present.
- No `storage { }`: this phone has no `darwin` partition. Its system image is to live in an Android DSU image, which
  the loader serves as the partition `dsu` (`init/stage0dsu.c`, or `root_apfs=ufs_dsu`).

## Wi-Fi (QCA6390) firmware and boot arguments

The QCA6390 uses PCIe0 + MHI, not the WCN6750 WPSS path in the shared driver: the board lists
`wifi-wcn6750` with `wifi { radio-model = <1>; early-pool-mb = <80>; }` and `smmu { wifi-stream = <0x1c01 0x0>; }`.
The transport lives in `drivers/board/lx.c` (`lx_qca6390.inc`, adapted from
[xiongnemo/hakios-alioth](https://github.com/xiongnemo/hakios-alioth)'s working iOS 16 port) and the
kernel's Wi-Fi driver object must be built with `bash kernel/lx/build.sh` before `bash kernel/build.sh`.

Firmware is never committed. On the phone in Android (rooted, USB debugging on):

```sh
adb shell su -c 'for f in amss20.bin m3.bin regdb.bin bd_k11a.elf; do cp /vendor/firmware_mnt/image/qca6390/$f /sdcard/ 2>/dev/null || cp /vendor/firmware/qca6390/$f /sdcard/; done'
adb pull /sdcard/amss20.bin firmware/alioth/fw/qca6390/
adb pull /sdcard/m3.bin firmware/alioth/fw/qca6390/
adb pull /sdcard/regdb.bin firmware/alioth/fw/qca6390/
adb pull /sdcard/bd_k11a.elf firmware/alioth/fw/qca6390/
# the phone's real Wi-Fi MAC (wlan_mac.bin is "wlan0=9c5a817555a7", the format the kernel reads)
adb shell su -c 'cat /vendor/firmware/wlan/qca_cld/wlan_mac.bin' > firmware/alioth/fw/wlan_mac.bin
# or, if that path is missing: adb shell cat /sys/class/net/wlan0/address > firmware/alioth/fw/mac
```

The kernel reads the real MAC from `fw/mac` (colon-separated text) or `fw/wlan_mac.bin` (Android's
`wlan0=<12 hex>` form); `wifi_mac=AA:BB:CC:DD:EE:FF` still overrides it. It never uses the loader's
random `mac-address-wifi0` identity for the radio. Rebuild the small image with
`bash darwin/userland/root26-darwin.sh` (it copies `firmware/alioth/fw` to `/hakios/fw`) and boot with
`wifi=1`. Optional: `umi_wifi_irq=1` (the rings' interrupts through the radio's SMMU) or `umi_wifi_irq=2`
(also MHI's own interrupts); default polls. `fw/network` (name then passphrase) is joined automatically
when present; `wifi_file=0` leaves it unjoined. Diagnostics: `umi_wifi_step=N umi_wifi_return=1` returns
to the loader after the first N PCIe/MHI steps.

On Darwin 26/27 `apple80211`'s ASSOCIATE request is 656 bytes with 32-bit `mode`/`auth_lower`/`auth_upper`/
`ssid_length` fields (key at `0x4c`); `ASSOCIATE_RESULT` (21) returns `{version, result}` with `0xffff` meaning
pending, and `EVENT_ASSOC_DONE` carries the 540-byte join report with `result` at `0x214` and `result_valid` at
`0x218`. `drivers/board/apple80211.c` handles that layout as well as Darwin 16.5's, so Settings reports a
successful join.

## Bluetooth (QCA6390)

The QCA6390's Bluetooth half is on serial engine 6 of QUPv3 (`0x00998000`, wrapper `0x009c0000`) as
`bt-qca6390 { serial-engine = <0x00998000>; wrapper = <0x009c0000>; }` in `board.dts`, with board feature
`bluetooth-qca6390`. The driver is `drivers/board/bt_qca6390.c`: it enables the shared QUPv3 clocks, votes the
shared RPMh rails through `umi_rpmh_bluetooth_power()` in `lx_qca6390.inc`, resets the controller with GPIO21 and
raises awake GPIO124, asks the ROM version at 115200 baud, switches the UART to 921600 baud (unless
`bt_baud=115200`), sends the phone's TLV patch and NVM, disables controller logging, issues HCI_Reset and hands the
controller to Darwin's `bluetoothd` via `bt_host.c`. Boot argument `bt=2`; `bt=-1` only reads the hardware state and
`bt=1` identifies the controller.

Firmware is never committed: pull the phone's `htbtfw20.tlv` and `htnv20.bin` into
`firmware/alioth/fw/bt_image/` (the small image copies `firmware/alioth/fw` to `/hakios/fw`). The NVM is made fit
for this host at boot: tag 2 is Darwin's loader address, tag 17 matches the chosen UART speed and disables in-band
sleep, tag 27 disables deep sleep, and tag 161 bit 17 is cleared so the shared QCA6390 Wi-Fi can keep joining 5 GHz
networks.

## Sensors (SLPI / SSC)

The sensor hub (Qualcomm SSC, QMI service 400) runs on the SLPI, not on the audio DSP, so alioth lists the
`slpi` feature and `slpi { firmware = "fw"; memory = <0x88c00000>; memory-size = <0x02f00000>; }` in
`board.dts`; `soc.dtsi` gives the FastRPC stream `sensor-stream = <0x0541 0x0>`. The driver is
`drivers/board/slpi.c` (booted with `slpi=1`, debug `slpi_step=N`): it loads the phone's relocatable
`slpi.mdt`/`slpi.b00-b20` into the carveout, creates SMP2P item 430 (`master-kernel` + `sleepstate`) and
GLINK host queue item 479 in our shared-memory partition, starts the DSP with TrustZone image 12, and
runs `IPCRTR` (QRTR) and `fastrpcglink-apps-dsp`. `drivers/board/fastrpc.c` serves the sensors'
protection domain from `/fw/sensors` (the phone's registry, JSON configs and SoC files under
`firmware/alioth/fw/sensors/`; writes to `temp.json`/`sns_reg_version` are accepted and dropped), and
`drivers/board/ssc.c` streams the hub's sensors into `kern.hakios.motion`, which backboardd's injected
motion service turns into HID events and raise-to-wake.

Boot with `slpi=1 sensors=1`. On the phone the log shows `slpi: THE SENSOR DSP IS UP AND LINKED`, the
FastRPC attach and SMMU stream `0x541`, then the SSC sensors: `lsm6dso` accelerometer (52 Hz) and
gyroscope, `ak0991x` magnetometer, `tcs3701` ambient light (10 Hz), `pedometer` and `pickup` (XiaoMi).
The accelerometer/orientation, light and pick-up services reach Darwin (`hakios: motion: ...`,
`raise to wake`). SSC does not publish a `proximity` sensor on alioth (Android uses a separate ultrasonic
HAL), so proximity stays unavailable.

## 120 Hz display and GPU performance

The UEFI brings the K11A command-mode panel up at 60 Hz. `drivers/board/panel_alioth.c` (called once from
`hakios_display_scan_start()` in `drivers/board/adreno.c`) switches DSI0 to the 120 Hz timing with the panel's
DT DCS sequence, updates INTF1's tear-check count to 64 lines, and raises the MDP clock from 300 to 400 MHz
(`PLL1 / 1.5`) with an MMCX NOM vote. On the phone the driver log shows `panel: MDP 400 MHz (cfg 0x100403 ->
0x100402, update taken)` and `24 frames in 201 ms (119 Hz)`; the interface then runs at its 8.2 ms TE.

`board.dts` lists `display-scan` and a `screen { flip-region = <0x2300000>; }` reservation; `soc.dtsi` names the
firmware's scanout pipe VIG0 (`0x0ae05000`), CTL0 (`0x0ae02000`) and flush bit 0 (`qcom,sde-sspp-off` /
`qcom,sde-ctl-off` from the phone's runtime DT). `MiniIOMobileFramebuffer` therefore shows the window server's
single full-screen IOSurface directly through the pipe (`fb_flip` / `fb_scanout`, no per-frame copy in the idle
window-server path), and paces both the panel and the user-space refresh from the panel's TE. `fb_hz=120`,
`gpu_fair_ms=8` and a 587 MHz A650 OPP (`gpu { default-speed = <5>; }`) are in the default boot arguments.
The Vsync thread call uses zero leeway with `THREAD_CALL_DELAY_SYS_CRITICAL`.

GPU clock scaling: `drivers/board/adreno.c` starts the GMU at 587 MHz, then samples completed 3D-core work
ticks every 100 ms and sends quiet runtime `HFI_GX_BW_PERF_VOTE` updates through `HakiosGPUTick()`
(`drivers/iokit/BoardGPU.cpp`). Idle (500 ms of <5% busy) drops directly to 305 MHz; an interaction sample
of >=15% busy raises it to the ~490 MHz floor; >=65% busy boosts to 587 MHz, and the active level is held while
the GPU is busy. `adreno_dcvs=0` disables the governor and `adreno_speed=N` selects a fixed OPP
(1 = 305 MHz ... 5 = 587 MHz); the minute GPU line reports the current level and changes. On the phone the
log shows idle settling at 305 MHz and taps/swipes boosting 305 -> 490 -> 587 MHz while 120 Hz frames keep
arriving without underruns.

The Arcturus shader seed cache can be collected without SSH: boot with `out_mb=64`, let `/hakios/bin/to_bench`
copy `/private/var/db/arcturus-engine-cache/501` (etc.) into `/dev/hakios-out`, stop the kernel so it returns
to the loader, fetch with `fastboot oem sound` / `get_staged`, and run
`python3 darwin/tools/bench-out.py RAW ~/work/ios27/obj/metal-cache-seed --stages` before rebuilding
`root26-darwin.apfs`. The seed is private generated data, not committed; 356 entries cut CoreAnimation's
warm-up from ~53 s to ~2.6 s.
