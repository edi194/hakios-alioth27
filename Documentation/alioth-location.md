# Location on alioth

What the port has of iOS's location stack, what each piece is, and how to test it on the phone. The
proximity sensor, which is not a sensor-hub sensor here, is in `alioth-proximity.md`.

## The stack, layer by layer

| Layer | On an iPhone | Here |
| --- | --- | --- |
| Clients | apps, `CLLocationManager`, Settings > Privacy & Security > Location Services | the same; TCC decides who is allowed |
| `locationd` | `/usr/libexec/locationd`, root, on demand | the same binary, with two libraries inserted (`liblocationd-silo.dylib`, `libhakios-locationd.dylib`) |
| GNSS daemon | `gpsd` (`/usr/libexec/gpsd`, user `_gpsd`) loads a device library | `libhakios-gnss.dylib`, inserted into gpsd, in place of `/usr/lib/libolaf.dylib` |
| Receiver | Apple baseband GNSS over PCIe | the SDX55M's own GNSS, QMI LOC over QRTR: `drivers/board/alioth_mdm.c` |
| Wi-Fi position | `wifid` + CoreWiFi, Apple's network location service | `wifid` runs (the QCA6390 works); the service itself is untested |
| Cell position | `CommCenter` | the modem path is being fixed (DAD/contexts) |

### `locationd`

Apple's daemon is unchanged except for the two inserted libraries:

- `liblocationd-silo.dylib` (`components/location/inject_locationd.c`) makes
  `-[CLMescalSigner initInSilo:]` return nil at once. Without it the silo waits for ever on a
  fairplayd that exits as soon as it starts here, and Settings > Privacy & Security, and every app
  that asks for its location before its first frame, wait behind it.
- `libhakios-locationd.dylib` (`components/location/inject_locationd_gnss.c`) does the rest:
  it answers `proc_pidpath_audittoken()` for clients that are already gone, forces
  `CoreGPS.isAvailable()` to true (locationd otherwise uses the legacy libxpc protocol, which this
  gpsd does not serve), refuses the `fairplayd` lookup at once, patches locationd's nil-bundle-path
  check, its multi-constellation "fake fix" test, the compass and device-motion choices (no sensor
  processor here), the fitness-tracking gate, and the orientation notifier. Each patch compares the
  words it replaces first; a different locationd build is left alone and says so.
  - `/private/var/root/hakios_locationd.log`: what it did (patch applied or not).
  - `/private/var/root/locd.err`: locationd's stderr, when the file `/private/var/root/locd.debug`
    exists at its start.

### `gpsd` and the GNSS device

gpsd loads its device library by name. `libhakios-gnss.dylib` (`components/location/gnss_device.cpp`)
is that library: gpsd's `dlopen("/usr/lib/libolaf.dylib")` is answered with it, and the
`libPCITransport` calls gpsd makes before the device exists are interposed (there is no Apple baseband
PCIe here). The library implements `gnss::Device`'s 62 virtual functions, in libolaf's slot order.

A fix comes from the kernel, once a second while a session runs:

- `kern.hakios.alioth_gnss` (`struct alioth_gnss`, version 1): the external SDX55M driver's QMI LOC
  session, read through `components/location/alioth_gnss.h`;
- or `kern.hakios.gnss` (`struct hakios_gnss_fix`, version 2) on ports with the generic SM7325 driver.

The device's log is `/var/db/gpsd/hakios_gnss.log` (the directory is made at boot by
`root26-darwin.sh`, owned by `_gpsd`; 256 KB at most).

### The modem's GNSS session

`drivers/board/alioth_mdm.c` opens a QMI LOC client of its own on the SDX55M (service 0x10):

- boot-args `mdm_step=6` (the modem bring-up) and `mdm_loc=1` (the GNSS session); with
  `mdm_xtra=1` (the default) the session waits for XTRA;
- `kern.hakios.alioth_gnss`: state, engine state, the last report's status/accuracy/satellites;
- `kern.hakios.alioth_gnss_xtra`: XTRA's state (0 not asked, 1 waiting, 2 giving, 3 given,
  4 refused); `xtra_fetch` fetches the file from Qualcomm's servers and writes it here;
- `kern.hakios.gnss_seed` and `gnss_time`: a coarse position and a precise time from userland,
  given to the engine while it has no fix (root or `_gpsd`; see below).

The session runs for 240 s after the modem is up (`mdm_loc=1`), and the modem keeps running with
`mdm_keep=1` (the default). The console says what it does:
`mdm: 7: loc: STARTED (accepted)`, `mdm: 7: loc: A FIX ...`, `mdm: 7: loc: INJECT_UTC_TIME ...`.

### XTRA

`darwin/userland/xtra_fetch.m` runs from the job list. On the generic driver it asks
`kern.hakios.gnss_xtra_info` what the receiver has and gives the file to `kern.hakios.gnss_xtra`.
On alioth the interface is `kern.hakios.alioth_gnss_xtra`, which only says the state and takes a
file while it is 1: `xtra_fetch` uses the fallback server list and the state as the receiver's word.
It looks at the state every five seconds until a session begins (a minute once it has one), and
gives the receiver the HTTP answer's own time (`kern.hakios.gnss_time`, +-2 s) with the file: the
calendar at boot is the kernel's build date until the network sets it, so the driver's first
INJECT_UTC_TIME can be days off.

### Seed and time

locationd's Wi-Fi (or cell) position reaches gpsd's device as `injectAssistancePosition()`, and
the time as `injectAssistanceTime()`. The device turns them into `kern.hakios.gnss_seed` and
`kern.hakios.gnss_time`. gpsd runs as `_gpsd` (uid 267), not root, so the kernel's sysctls take
the write from root or `_gpsd` (`gnss_writer()` in `alioth_mdm.c`); before that, every hint was
refused with EPERM and the receiver never got one.

### Wi-Fi positioning

`wifid` is in the job list and starts (WiFiManager comes up), and locationd has the Wi-Fi
entitlements (`com.apple.wifi.manager-access`, `com.apple.wifi.scan.live`). A Wi-Fi position is
computed by Apple's network location service, which locationd talks to over the internet
(`gsp-ssl.ls.apple.com` and others); the service working from an unactivated phone has not been
tested. It is the one path that does not need the modem.

### TCC and the master switch

`/private/var/mobile/Library/Preferences/com.apple.locationd.plist` (seeded, binary) has
`LocationServicesEnabled` and `LocationServicesEnabledIn8.0` true. Each app's permission is
TCC's, asked for by the usual prompt; `/private/var/mobile/Library/TCC/TCC.db` is made at first boot.
`loc_enable` (`userland/userland/src/loc_enable.m`) sets the master switch through CoreLocation's
own API and an app's authorization through locationd's, as Settings does, for a test boot where the
seed is not read.

## Testing on the phone

The phone test is the coordinating agent's; this is what to boot and what to look for.

1. Build in a worktree, under the build lock, with the private firmware (Wi-Fi network) linked:
   ```
   export PATH="$HOME/.local/bin:/usr/local/bin:/usr/bin:/bin" THEOS="$HOME/theos" IOS="$HOME/work/ios27" DARWIN_FW="$IOS" OBJ="$IOS/obj"
   XNU_CLANG_DIR=/usr/lib/llvm-20/bin bash kernel/build.sh -j16
   BUILD=24B119 bash darwin/userland/inj26.sh
   MESCAL=1 MODEM=1 RC_JOBS=darwin/userland/rc.jobs.location-test bash darwin/userland/root26-darwin.sh
   python3 arch/arm64/boot/mkpayload.py -o "$IOS/run27-location.bin" \
       kernel=/home/build/work/xnu-12377-hakios/BUILD/obj/mach.development.bcm2837 \
       ramdisk="$IOS/root26-darwin.apfs" --cmdline 'cpus=7 serial=0 loader_return_after=1800 launchd_unsecure_cache=1 ufs=2 root_apfs=ufs_dsu bootcpu=7 gpu=1 metal=1 touchscreen=1 cpufreq=1 cpu_gov=0 gpu_recover=1 buttons=1 battery=1 fb_hz=120 wifi=1 bt=2 gpu_fair_ms=8 slpi=1 sensors=1 sbx=2 backlight=2 arcturus_hud=0 mdm_pon_type=7 mdm_msi=1 mdm_irq=1 mdm_auto_restart_ms=4000 mdm_step=6 mdm_loc=1 mdm_listen=240'
   ```
   `mdm_step=6` alone did not bring the modem's BHI up (`BHI DID NOT TAKE THE IMAGE`): `mdm_pon_type=7
   mdm_msi=1 mdm_irq=1` are what worked. `mdm_listen` is how long the modem thread runs; the GNSS
   session's own window is 240 s. With `mdm_cc=1`, `mdm_loc=1` is not usable yet (the two boot
   argument parses are being made to share).
   `rc.jobs.location-test` makes locationd's stderr log (`location_status debug`), starts
   `loc_enable 1 com.apple.Maps` (Location Services on, and Maps allowed while in use, as Settings
   does it) and `location_status loop 10 &` (below); the standard prefix starts `xtra_fetch`.
2. Boot it, open Maps (or Settings > Privacy & Security > Location Services), allow the prompt,
   wait one to three minutes. GNSS wants the sky; indoors only a seed or Wi-Fi will do.
3. On the console, in order:
   - `mdm: 7: loc: a GNSS session once LOC is there (mdm_loc=1)` and `STARTED (accepted)`;
   - `location_status: alioth_gnss: state 3 ...` (state 1: LOC not seen, 2: starting);
   - `location_status: alioth_gnss_xtra: 3 (given)` after `xtra_fetch` fetched it, or its refusals;
   - `#hkgnss,created`, `#hkgnss,dlopen,libolaf,->`, `#hkgnss,start,...` from gpsd's device;
   - `#hkgnss,fix,...` and `mdm: 7: loc: A FIX ...` once the receiver has one;
   - `location_status: hints given to the engine: N position seeds, M times` when locationd has a
     Wi-Fi position to give.
4. UI: Maps shows the blue dot; Settings > Privacy & Security > Location Services opens and lists
   apps.
5. After the test, stop the modem and reboot to Android (`fastboot -s xnuloader oem stop`, then
   `reboot`), as for every test.

## What the phone has shown

2026-12-18, the first GNSS test whose session started (kernel of `alioth-integration` at `7760b375`,
this branch's root and test job; `mdm_pon_type=7 mdm_msi=1 mdm_irq=1 mdm_auto_restart_ms=4000
mdm_step=6 mdm_loc=1 mdm_listen=110`, no `mdm_cc=1`):

- the modem came up (`BHI took the image`, mission mode), QRTR had 50 services and LOC was at node 3
  port 75;
- the session ran: DMS low power (5 -> 1), INFORM_CLIENT_REVISION, `STARTED (accepted)`,
  INJECT_UTC_TIME; LOC has 141 messages (0x35, 0xa7, 0x38 and 0x39 among them) and the engine was on;
- XTRA was fetched and given: 61,150 bytes in 60 parts of 1024 with message 0xa7, 60 taken, 0 refused,
  `alioth_gnss_xtra: 3` -- 71 s after the reset, so only ~40 s of the 110 s run had it;
- every position report was IN PROGRESS (status 1) with an accuracy of 9,999,000 m -- the engine's
  "no measurement" value, ~10,000 km -- and every satellite report had 0 satellites: nothing was
  heard, so there was no fix (`NO FIX ... 0 FIXES`).

What it means: the LOC session, the receiver's engine and XTRA all work; nothing was heard in that
run. A cold receiver needs tens of seconds with the sky in view and can take minutes indoors: the
reference port (iOS 16.5, this phone) took 716 s for its first fix indoors with no help, 41-63 s
with all of it. This run gave the engine 110 s, 40 of them with XTRA. A full 240 s session near a
window (or outdoors) is the next test; 0 satellites is not yet a fault.

gpsd's device was not seen in this run (no `#hkgnss` line): locationd did not start it, or it did
not get to log. The locationd -> gpsd -> kernel path is the next layer after the receiver.

Later indoor runs: the engine listed 21 to 50 satellites in view, every signal 0 dB-Hz, and no
fix. With the modem online (the driver now asks for mode 0 when `mdm_loc=1`, and that run set it)
48 satellites were listed at the start, 21 later, XTRA 48,510 bytes in 48 parts given at 16.9 s,
the network time at 17.9 s -- and still 0 dB-Hz, 0 tracked, no fix. A run that tracked one
satellite at 26-27 dB-Hz was online too: the mode decides what the engine reports, the signal is
the RF path and the place. The list is the almanac's (or XTRA's); a zero SNR means that nothing was heard. That is what
an indoor test away from a window gives, and no software setting makes a signal: the levers left
are a place with the sky in view, the full 240 s (or `mdm_listen=86400`, as the reference port's
line had it), the modem online (`mdm_opmode=0`, now the default for a GNSS session: in low power
the engine reported no satellite at all; the reference port's line used 0 too), a seed position
from Wi-Fi, and the network time above. SUPL/AGPS would
need a SUPL server and ASN.1 in the device (its SUPL methods answer "not supported"), and NMEA
would only show what the engine has, not get a fix.

## `location_status`

`/hakios/bin/location_status` (`userland/userland/src/location_status.c`) reads the kernel's numbers
and tails the logs, on the console:

```
location_status [state] [tail] [loop [SECONDS]] [seed LAT LON HACC]
```

`seed` writes a position hint (Wi-Fi source) and a time hint as root, which shows the kernel path
works with no modem fix. The position is never printed, as the kernel driver never prints it.

## Risks and next steps

- GNSS needs the modem up (`mdm_pon_type=7 mdm_msi=1 mdm_irq=1`) and the sky; a first fix can take
  minutes indoors.
- gpsd's device has not been seen yet; locationd's request for GNSS is the next thing to check.
- A Wi-Fi position depends on Apple's service; if it does not answer, only GNSS and the seed are left.
- The locationd patches are for one build (24B119); a different locationd is left unpatched by design.
- TCC prompts in SpringBoard have not been tested yet.
- XTRA's validity is unknown on alioth (the interface says nothing of it): `xtra_fetch` fetches
  when the session asks and stays quiet for six hours after a give.

Where that leaves it: the software side is done as far as the phone's own GNSS is reachable
without a signal -- the session, XTRA, the time, the seed path, the fix filter and gpsd's device.
What is left is not code:

- a place with the sky in view, or a window. The reference port (iOS 16.5, this phone) needed
  716 s for its first fix indoors with no help, and 41-63 s with everything (XTRA, time AND a
  Wi-Fi seed);
- a position seed, which only Wi-Fi positioning gives (locationd gave none: 0 seeds);
- the antenna: it is the phone's own, the one Android uses, so checking it is an Android GPS test
  outdoors, not HakiOS work -- the port has no RF test interface.
