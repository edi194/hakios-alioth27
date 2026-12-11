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
| Sound, Wi-Fi (QCA6390), modem (SDX55), camera, NFC | | No driver on this branch yet |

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
