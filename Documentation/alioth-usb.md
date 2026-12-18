# USB on alioth

The USB of the Redmi K40 / POCO F3 as this port has it: the loader's fastboot link, and the kernel's
own USB controller as this branch brings it up.

## Where it stands

| Piece | State |
| --- | --- |
| Loader / fastboot USB | Works. The firmware's `UsbDeviceDxe` (or HakiOS U-Boot) provides a polled USB device protocol, and the loader in `arch/arm64/boot/src/usb.c` serves fastboot over it: `fastboot stage`, `oem run`, `get_staged`, `oem log`, `oem stop`. |
| Kernel USB for Darwin | Not ported before this branch. XNU's open source has no `IOUSBHostFamily` / `IOUSBDeviceFamily` (Apple's are kernelcache extensions), `drivers/board` had no controller, and the board file named no USB block. |
| This branch | `usb=1`: a read-only look at the DWC3, GCC's USB power and clocks, and the apps SMMU's stream 0. `usb=2`: the DWC3 in device mode, a CDC ACM serial port carrying the kernel log and `/dev/hakios-usb` (see the section below for how the controller is handed over). |

## What "kernel USB" means on this phone

Three different things, which the 16.5 port of this phone (xiongnemo/hakios-alioth, in
`../ref/hakios-alioth16`) had all working, and which this port brings up one at a time:

1. **Device mode.** The phone is a USB peripheral of a computer:
   - a CDC ACM serial port (`usb=2`) for the kernel's log and a shell on `/dev/hakios-usb`;
   - Apple's `usbmux` interface (`usb=3`), the phone seen as an iPhone (`05ac:12a8`): the computer's
     `usbmuxd` / Apple Mobile Device Service talks to `lockdownd` through a userland mux on the phone.
2. **Host / OTG mode.** A keyboard, mouse, hub or disk on a USB-C adapter: libpayload's xHCI stack,
   HID, mass storage, and the PM8150B Type-C / PD policy that decides the role and supplies 5 V.
3. **Power and role.** The Type-C port's mode, the OTG boost, USB PD, and the charger's VBUS state.

The loader's fastboot link is not kernel USB: it belongs to the firmware's device stack, and the kernel
only gets the controller if the loader gives it up.

## Hardware (SM8250-AC, alioth)

| Block | Where | Notes |
| --- | --- | --- |
| USB3 DRD controller (Synopsys DWC3) | `0x0a600000` (the core), Qualcomm wrapper QSCRATCH at `+0xf8800` | `usb_1` / `usb_1_dwc3` of Linux's `sm8250.dtsi`. XHCI part at `+0`, DWC3 globals at `+0xc100`. |
| USB2 HS PHY (QUSB2 / SNPS 7 nm) | `0x088e3000` | The 16.5 port's host stack keeps it as the firmware leaves it. |
| USB3/DP QMP PHY | `0x088e8000` | For SuperSpeed and DisplayPort; not needed for the USB2 work first. |
| GCC USB30_PRIM | `clock-controller@100000` (`0x00100000`): GDSC `0xf004`, BCR `0xf000`, branches `0xf010` (master), `0xf018` (sleep), `0xf01c` (mock UTMI), `0xf054`-`0xf05c` (PHY aux/com/pipe) | The power domain and clocks the DWC3 registers need before they can be read. |
| Apps SMMU | `0x15000000`, stream 0 | The firmware leaves stream 0 matched to a context bank with translation off: the controller DMA uses physical addresses and the kernel does not touch the SMMU.
| PM8150B Type-C / charger | SPMI peripherals `0x211` (SMB5 DCDC, the OTG boost), `0x213` (USBIN), `0x215` (Type-C port), `0x217` (PD PHY at `0x1700`) | The 16.5 port reads and writes them through the SPMI arbiter (`hakios.otg.c`, `hakios.pd.c`). `vdd-pdphy` is PM8150 LDO2. |
| PMIC charger data for Darwin | The loader's UEFI charger protocols (`charger.c`) | Already gives Darwin the battery and charger state; not a USB stack.

The DWC3 is a dual-role controller. The firmware starts it in device mode for fastboot; host mode
needs the role switched and the PHY/clocks kept up (the 16.5 port's `switch_to_host()`).

## What Darwin needs

On iOS, USB is Apple's closed `IOUSBHostFamily` (host controllers, hubs, devices) and
`IOUSBDeviceFamily` (the phone as a device), both inside the kernelcache, plus userland
(`usbmuxd`, `lockdownd`, `afcd`, HID, `usbaudiod` and so on). The system image here has the
userland pieces; the kernel extensions are Apple's and not in XNU's source.

This port's way with closed kernel extensions is a stand-in in `drivers/iokit` (as
`MiniIOMobileFramebuffer`, `BoardGPU`, `BoardBluetooth` do). For USB the 16.5 port wrote the
smaller pieces itself instead of porting Apple's family:

- `hakios.dwc3.c`: a DWC3 device core (from Asahi Linux's m1n1, MIT, via FFT-infra's
  QcomXnuUsbDebug), with CDC ACM and Apple's usbmux interface;
- `hakios.usb.c`: the kernel side: controller bring-up, log to the serial port, `/dev/hakios-usb`,
  the iPhone mode and its packet interface;
- `hakios.usbhost.c`, `hakios.lp.*`: host mode on libpayload's xHCI stack (coreboot, BSD-3);
- `hakios.usbhid.c`, `hakios.usbmsc.c`: HID and mass storage;
- `hakios.otg.c`, `hakios.pd.c`, `hakios.pd_pe.c`: the Type-C role, the OTG boost and a USB PD
  policy engine;
- `hakios.usbmux.cpp` and userland `usbmux`: the `AppleUSBDeviceMux` service `lockdownd` looks for,
  and the phone's side of the mux protocol.

## Handing the controller over

The firmware owns the DWC3 while fastboot runs. The loader's USB device protocol has
`stop()` and `start_ex()` (`arch/arm64/boot/efi.h`), so a payload that asks for `usb=2..9` can be
given the controller:

1. the kernel is started on another core (`bootcpu=7`);
2. the loader stops its device side, appends `usbfree=1` to the kernel's boot arguments, and runs it;
3. the kernel's USB driver takes the controller from scratch (core soft reset, event rings, endpoints);
4. at the run's end the kernel quiesces its DMA and the loader starts its fastboot link again
   (`start_ex`), so the run's log can still be fetched.

With `bootcpu=0` the kernel has every core and the loader does not run during the run; the kernel
takes the controller the same way, but the loader is not there to take the link back afterwards (a
reboot returns to Android). The 16.5 port froze this phone twice in eight-core mode, so `bootcpu=7`
with the loader handoff is the path to prefer.

## Milestones on this branch

| Step | What | State |
| --- | --- | --- |
| M0 | Board data (`usb { controller }`, feature `usb-dwc3`), `usb=1` look, host test | Done (this branch) |
| M1 | DWC3 device core + log tee + CDC ACM serial + /dev/hakios-usb | Ported from the 16.5 reference; built into the kernel; the host test passes; not run on the phone |
| M2 | Loader handoff (usbfree=1) and take-back | Added to the loader; it builds; not run on the phone |
| M3 | iPhone/usbmux mode: `AppleUSBDeviceMux` stand-in, userland `usbmux`, lockdownd pairing | Not started |
| M4 | Type-C role, OTG boost, PD, host mode (xHCI/HID) | Not started |
| M5 | Mass storage, exFAT, USB Ethernet | Not started |

## Testing on the phone (for the main agent)

The look is safe with the loader's own link: boot the payload with `usb=1` and read the log.

    usb: level 1: a look, reading only
    usb: GCC USB30_PRIM GDSC ...: powered
    usb: DWC3 GSNPSID 0x... (DWC_usb31 1.10a), ... port role 2: device
    usb: SMMU ... SMRn ... takes stream 0: ... BYPASS ...

For `usb=2` the loader must lend the controller (it does when the payload's line has `usb=2` and the
kernel runs on another core). The computer then sees `1209:316d` and a CDC ACM port; the kernel log
and `/dev/hakios-usb` follow. Afterwards `fastboot -s xnuloader oem log` should work again once the
loader's link is back. The phone heats quickly: keep runs to 35-100 s, then `oem stop` and reboot.

This subagent does not run anything on the phone.

## Risks

- **Controller state after `stop()`.** Whether the firmware's stop leaves the GDSC, clocks and PHYs up
  is not known until it runs; the driver checks the power and clocks before touching the DWC3 and
  refuses (says so) if they are off.
- **UEFI driver state.** The firmware's USB driver has DMA and state the kernel resets; a full DWC3
  soft reset should take it over, but this is the first time it is done on this port.
- **No link back.** If the kernel hangs after taking USB, the loader cannot be reached; the phone must
  be restarted. On a failed take-back the loader says so.
- **Cache and SMMU.** The controller does not snoop the processor caches: the event ring, TRBs and
  buffers are cleaned/invalidated around DMA. The firmware's stream 0 bypass is relied on; if it
  translates, the kernel's physical addresses would fault (the look shows which).
- **DMA memory.** Device mode uses 32 KiB in the kernel's own image (physically contiguous, checked).
  Host mode needs 2 MiB below 4 GiB, which the 16.5 loader reserved; the new loader does not yet.
- **Heat and battery.** USB bring-up keeps the controller polling; short runs only.
- **Not tested on the phone here.** Host tests model the registers; they cannot show that the model
  is the hardware.

## Where things are

- `drivers/board/usb.c`: the driver (look; device mode).
- `drivers/board/usb_dwc3.c`, `usb_dwc3.h`, `usb_dwc3_regs.h`: the DWC3 device core (MIT, from
  m1n1 through QcomXnuUsbDebug; the notice is in the file).
- `arch/arm64/boot/dts/alioth/soc.dtsi`: `usb { controller }`.
- `arch/arm64/boot/src/usb.c`, `run.c`: the loader handoff.
- `arch/arm64/kernel/loader_return.c`: the log tee and the USB quiesce.
- `workbench/usb_driver_test.c`: the host test.
- The 16.5 reference: `/home/build/work/ref/hakios-alioth16/devices/redmi-k40/overlays/xnu/files/bsd/dev/hakios.usb*.c` and its README (`docs/alioth/boot-args.md`).

