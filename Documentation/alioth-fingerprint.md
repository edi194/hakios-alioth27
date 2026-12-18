# Fingerprint on alioth: the hardware, and what Darwin expects

> Research note, 2026-12-18, branch `fingerprint-savant`. It answers the README row
> "Side-mounted fingerprint sensor not ported yet" (❌): what is in the phone, what Darwin's biometric
> stack needs, and whether a port is worth starting. The recommendation is to park it. No driver was
> written: the first useful step would need hardware facts nobody has read from this phone yet, and the
> end of the road is blocked by Apple's SEP, not by the sensor.

## The short answer

The sensor is an FPC side-mounted capacitive sensor (FPC1542) in the power button. The application
processor (AP) owns only its power, reset and interrupt lines: on alioth the sensor's data path, image
matching and template storage belong to Qualcomm's TEE (QTEE), not to the Linux kernel. Darwin's Touch ID
stack is built around a different secure world, Apple's SEP, and this port has none: no kext is ever
loaded, the keybag is a stand-in without a passcode, and the biometric daemon's launchd job waits for a
`pearl-sep` device that a Snapdragon cannot provide. A secure fingerprint reader is out of reach;
a research demo on top of the TEE, or a faked biometric service, would be a large project whose result
is neither secure nor Touch ID.

## 1. The hardware

| What | Value | Where it comes from |
| --- | --- | --- |
| Sensor | FPC1542, capacitive, side-mounted in the power button | FPC's launch announcement for the Redmi K40 / K40 Pro; Device Info HW (M2012K11AC) says `fpc` |
| Android vendor | `fpc` (`persist.vendor.sys.fp.vendor=fpc`), driver `fpc1020` | the SteamOSforAlioth hardware notes |
| AP-visible pins | interrupt GPIO 23, reset GPIO 24 | the vendor device tree, `fingerprint_fpc` |
| Supply | `fp_vdd_vreg` = `L13A`, 3.304 V | the vendor device tree |
| Sensor data path | not on the AP: the TEE | `fpc1020_tee.c` |
| TEE interface | `qseecom@82400000` | the vendor DTB (Android boot image in the handoff) |

The vendor kernel (a LineageOS tree) declares the part under `&soc`:

    fingerprint_fpc {
        status = "ok";
        compatible = "fpc,fpc1020";
        interrupt-parent = <&tlmm>;
        interrupts = <23 0x0>;
        fpc,gpio_rst    = <&tlmm 24 0x0>;
        fpc,gpio_irq    = <&tlmm 23 0x0>;
        fp_vdd_vreg-supply = <&L13A>;
        ...
    };

It also carries a `fingerprint_goodix` node (the same pins and supply, `goodix,fingerprint`), for
SKUs or prototypes with the other vendor; the phone itself reports `fpc`.

The AP-side driver, `drivers/input/fingerprint/fpc/fpc1020_tee.c`, says in its header:

> This driver will NOT send any commands to the sensor it only controls the electrical parts.

It enables the regulator, toggles reset, and handles the IRQ. There is no SPI transfer anywhere in it,
and the alioth device tree declares no SPI controller for the sensor (the touch screen is the only
fingerprint-adjacent SPI device, on `qupv3_se4`). The sensor is wired into the secure world's
SPI and Android's fingerprint HAL talks to QTEE, which captures, matches and stores the templates.
Phones whose kernel has the plain `fpc1020_main.c` driver do let the AP read the chip's identity over
SPI; alioth's kernel has the TEE variant instead.

Consequences for a port:

- From the AP alone, without QTEE: power, reset and the IRQ line are reachable; the chip's identity,
  an image, or a match are not.
- There is no public FPC1542 register map or matcher. A leaked FPC1140 datasheet circulates, and
  FPC's host-side matching library is licensed to OEMs and TEE vendors.
- The SPI controller the TEE uses is not described in the AP device tree, so even the bus pins are
  unknown from public sources.

## 2. What the Darwin side needs

The image this port runs is for `n104ap` (iPhone 11), so its biometric daemon is the Face ID one:
**Pearl** is Face ID, **Mesa** is Touch ID. The pieces a fingerprint would touch:

| Piece | What it is | Where |
| --- | --- | --- |
| `com.apple.biometrickitd.pearl.plist` | job matching `IOProviderClass = ApplePearlSEPDriver`, `_LimitLoadToDeviceTree = pearl-sep`, Mach service `com.apple.pearld` | rootfs `LaunchDaemons` |
| `biometrickitd` | opens `ApplePearlUserClient` and `AppleBiometricServicesUserClient`; entitled `com.apple.private.applepearl.allow`, `com.apple.private.applemesa.allow` | `/usr/libexec` |
| `PearlSupport.framework` | `PearlSecureSession`, `SEPCameraProxy`, secure streaming, FDR key unwrap | `/System/Library/PrivateFrameworks` |
| `seputil` | `com.apple.driver.AppleSEPManager`, `IODeviceTree:/arm-io/sep` | `/usr/libexec` |
| `AppleBiometricSensor.kext` (with `AppleMesaLib.plugin`) | Apple's closed sensor kext | `/System/Library/Extensions` |

What HakiOS has instead:

- **No kext is ever loaded** (Documentation/kernel patches, 0003-iokit). Apple's biometric kext, the
  SEP drivers and AppleBiometricSensor cannot run even though files exist in the image. Anything of
  the sort would have to be a stand-in written from scratch, as `MiniAppleKeyStore.cpp` is for
  AppleKeyStore.
- **No `sep` node and no SEP hardware.** `seputil` looks for `IODeviceTree:/arm-io/sep`; the loader's
  tree comes from `board.dts`, and nothing there describes one. SM8250 has no SEP.
- **The biometric jobs are denied**: `userland/userland/mkjobs.py` lists `biometrickitd`, `pearld`,
  `sepd`, `seputil` among what "must not run (… biometrics, the Secure Enclave …)".
- **No passcode.** Touch ID enrollment needs one, and biometric unlock protects the passcode's keybag,
  whose keys the SEP holds. `MiniAppleKeyStore.cpp` describes a device without a passcode (never
  locked, no keys); what it wraps is a reversible transformation. `components/apple-id/src/inject_kc.c`
  works around one keychain class for Apple ID because of exactly this.
- **No Wallet.** `passd`, the Secure Element and the SEP are all needed for Apple Pay; the NFC work
  in this port already says Wallet is out of reach.
- **The modality itself is wrong.** The image has the Pearl (Face ID) job, not a Mesa one, and the
  iPhone 11 identity has no home button. A fingerprint port would first have to make Darwin believe
  it is a Touch ID device (an iPhone SE or an iPad) or patch SpringBoard's biometric UI.

One nuance worth writing down: HakiOS does reach Qualcomm's secure world for SCM calls (the modem, the
SLPI and the sensors DSP are booted through TrustZone; `drivers/board/scm.h`). QTEE therefore runs
while HakiOS runs. But QTEE is not the SEP, and iOS software has no protocol for it.

## 3. What could be done without Apple's SEP

| Option | What it gives | Effort | Security |
| --- | --- | --- | --- |
| A. Electrical bring-up only (L13A on, GPIO 24 reset, poll GPIO 23) | The sensor powered; perhaps a finger-detect IRQ | Small | None; no biometric function |
| B. Use QTEE's fingerprint TA: QSEECom in XNU, load the vendor-signed TA from the Android vendor partition, reverse the HAL protocol, then bridge into a faked `ApplePearlSEPDriver` | Real capture and matching, in Qualcomm's secure world | Very large | Android's model, not Apple's; templates in QTEE; still no SEP-backed keybag |
| C. Fake the biometric provider: stand-in IOKit service and user clients, an injected library into `biometrickitd` replacing Pearl/Mesa secure sessions with plaintext storage and a naive matcher | A "Touch ID" that a file copy can fool | Very large reverse engineering | None; worse than none because it pretends |
| D. Raw SPI demo: find the bus, read images, match in userland | A toy that can recognise a finger | Medium to large | None; templates in plaintext |

A is the only small one, and alone it shows nothing a user would see. B is the only one that could ever
match a finger with the vendor's own algorithm, and it does not lead to Touch ID.

## 4. Milestones if it is ever pursued

0. **On the phone (main agent only):** confirm `persist.vendor.sys.fp.vendor`, find which QUP serial
   engine QTEE drives for the sensor (vendor dmesg, TEE logs or a schematic), confirm L13A powers it.
1. **AP driver:** power, reset, IRQ polling (`fingerprint-fpc` feature, board keys). Host-testable.
2. **SPI identity:** read the chip's ID. Needs milestone 0 and the FPC register map.
3. **Image capture:** needs FPC documentation or reverse engineering of the TEE TA.
4. **Matching:** FPC's matcher (NDA) or an own algorithm.
5. **Darwin bridge:** stand-in SEP user clients and a biometric daemon that accepts them.
6. **Keybag/unlock integration:** blocked by the missing SEP; would stay insecure.

## 5. Risks and limits

- A fake Touch ID is worse than none: keychain items, Apple ID tokens and Wallet would look protected
  by something anyone can bypass.
- Without an SEP there are no passcode-derived keys; the port's keychain is already a reversible
  stand-in.
- FPC's protocol and matcher are NDA material; the vendor TA is signed and only usable inside QTEE.
- Months of reverse engineering would end in a demo, not in Touch ID or Apple Pay.

## 6. Recommendation

**Park it.** Keep the README row ❌ and do not start a driver. The sensor cannot be talked to from the
AP without QTEE, and Darwin's biometric stack cannot be satisfied without an SEP. The only honest small
step is the electrical bring-up, and it gives nothing a user would see. Revisit only as a research
project on TEE reuse (option B), with the expectation that it will never be Touch ID or Apple Pay.

## Evidence

- Repository: `README.md` (the row), `userland/userland/mkjobs.py` (the denied jobs),
  `kernel/patches/README.md` (no kext is loaded), `drivers/iokit/MiniAppleKeyStore.cpp`,
  `components/apple-id/src/inject_kc.c`, `arch/arm64/boot/dts/alioth/board.dts`.
- The iOS 27.2 image on the build server: `/home/build/work/ios27/rootfs` and
  `/home/build/work/ios27/image-tree-prune` (the paths in section 2).
- The handoff's Android boot image `artifacts/alioth-boot27.img` (its header is `ANDROID!`) carries the
  vendor DTB with `fingerprint_fpc`, `fingerprint_goodix` and `qseecom@82400000`.
- Vendor kernel: `GreenDamTan/kernel_xiaomi_sm8250_mod`, `arch/arm64/boot/dts/vendor/qcom/alioth-sm8250.dtsi`
  and `drivers/input/fingerprint/fpc/fpc1020_tee.c`.
- Hardware notes: `ShouChenICU/SteamOSforAlioth`, `docs/alioth-hardware.md`; Device Info HW, model
  M2012K11AC; FPC's FPC1542 launch announcement (Redmi K40 / K40 Pro).
