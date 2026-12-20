# External SDX55M modem and native CommCenter on alioth


## Darwin 27.2 status (2026-12-17)

- Low-level SDX55M bring-up reaches mission mode on alioth with `mdm_pon_type=7 `mdm_msi=1 `mdm_dma_cached=1` (HARD reset; without them the PBL refuses the SBL with `0xef0e0003`).
- The iOS 27.2 iPhone12,1 identity is `N104AP / iPhone12,1` (Intel ICE19). For the external SDX55M AppleBaseband bridge, `mdm_cc=1` makes the loader report `baseband-chipset = "mav20"` instead: Mav20 (SDX55/X55) is the Apple baseband firmware family shipped in the iOS 27.2 `iPhone13,2_27.2_24B119_Restore.ipsw`. The Sahara device stub reports Mav20's chip id `0x000E50E1`.
- Darwin 27.2 `libBasebandManagerICE`'s CPMSModule asserts (`ABM ASSERT fCPMSAgent` -> CommCenter SIGTRAP) unless `+[CPMSAgent isCPMSSupportedForAnyClient]` finds IORegistry class `ApplePPM` with an `OSNumber` property `CPMSSupported != 0`. The baseband bridge publishes that service from `hakios.alioth_baseband.cpp`.
- Mav20 images must be unpacked in `/usr/local/standalone/firmware/Baseband/Mav20/` and the matching preboot path; `mkimage26.py` stages them from `firmware/alioth/modem/baseband/Mav20`.


The Redmi K40 / POCO F3 (alioth, SM8250-AC) has an external SDX55M modem on PCIe2. HakiOS does
not use the iOS 16.5 port's en1/fake-Ethernet cellular workaround; this port goes towards the
native CommCenter/AppleBaseband path:

- PCIe2 host bridge/PHY/ATU/DBI plus the SDX55's PMX55 PON block on SPMI slave 8 and TLMM pins
  (`drivers/board/alioth_mdm.c`, `alioth_mhi.c`, `alioth_pcie2_phy.h`).
- The modem's stream 0x1d01 in apps SMMU through context banks and our PTE tables (the same
  `hakios_smmu_lock` used by Wi-Fi/camera; stream from `soc.dtsi smmu { modem-stream = <0x1d01 0x0> }`).
- MHI (BHI SBL + 10-channel MHI), Sahara image transfer, QRTR on IPCR channels 20/21, TFTP and
  EFS-only Sahara (read and discarded, never stored), GNSS QMI LOC, and the AppleBaseband bridge.
- `drivers/iokit/hakios.alioth_baseband.cpp` (ported from the alioth 16.5 port / UniXNU QcomBaseband):
  publishes `AppleBaseband`, `AppleBasebandPCIControl`, `AppleBasebandPCIInterface` channels,
  the PDP manager, `AppleIPAppender`, `pdp_ip0..3`, and bridges QMUX/QMI to the modem's QRTR
  services over IP_HW0 (channels 100/101, QMAP mux 1..4).

Board feature: `modem-sdx55` in `arch/arm64/boot/dts/alioth/board.dts`; kernel config
`CONFIG_MODEM_SDX55` (default y). Nothing touches the modem unless a boot argument asks for it.

## Private firmware staging (never committed)

Put private data under `firmware/alioth/modem/` (ignored by git; never pass it to a shared
image or commit it: `mdm1m9kefs*` holds the phone's IMEI/calibration).

```sh
# From Android (adb + Magisk su): /vendor/firmware_mnt/image/sdx55m, the EFS/DDR/MSADP
# partitions, and TFTP /readonly/firmware/image modem_pr + *.jsn.
tools/pull-modem-fw.sh pull

# Apple baseband firmware Mav20 (from the iOS 27.x IPSW: Firmware/Mav20-*.bbfw + .plist).
# The .bbfw is a zip of loose .mbn files + Info.plist; it is unpacked beside them.
tools/pull-modem-fw.sh unpack-baseband /path/to/iPhone13,2_27.2_*.ipsw
```

Output layout consumed by `darwin/tools/mkimage26.py`:

```
firmware/alioth/modem/
  sdx55m/        sbl1.mbn multi_image.mbn xbl_cfg.elf qdsp6sw.mbn apps.mbn ... (Android sdx55m)
  parts/         mdm1m9kefs1.img mdm1m9kefs2.img mdm1m9kefs3.img mdmddr.img msadp.img
  mdm/           TFTP /readonly/firmware/image files (direct <=80 chars, longer paths under h/<fnv1a>)
  baseband/Mav20/ Info.plist + *.mbn
  sahara.txt     copy of tools/sdx55m-sahara.txt (the SBL image table)
```

`mkimage26.py` with `SDX55_FW=firmware/alioth/modem` (or `MODEM=1`, which defaults to
`firmware/alioth/modem`) stages them into the system image:

- `/fw/sdx55m/` (images + partition copies + `sahara.txt`) and `/fw/mdm/` (TFTP files), read
  through `hakios_image_file()` by the kernel (the small `root26-darwin.apfs` payload stays under
  the loader's 63 MB limit);
- `/usr/local/standalone/firmware/Baseband/Mav20/` and the
  `/private/preboot/<boot-manifest-hash>/usr/local/standalone/firmware/Baseband/Mav20/`
  hard-link copy BBUpdater checks (manifest hash is the loader's fixed 48-byte value).

## Building the images

```sh
# Kernel (contains drivers/board/alioth_mdm.c, alioth_mhi.c, umi_voice_stub.c,
# iokit/Kernel/hakios.alioth_baseband.cpp, loader dt_baseband wiring).
bash kernel/build.sh

# Small image libraries + jobs (libhakios-commcenter.dylib is built unconditionally and
# injected into CommCenter when MODEM=1/COMMCENTER=1).
bash darwin/userland/inj26.sh
MODEM=1 bash darwin/userland/root26-darwin.sh

# System image (SDX55 firmware + Mav20). SDX55_FW=... is optional if firmware/alioth/modem exists.
MODEM=1 SDX55_FW=$PWD/firmware/alioth/modem \
  LAUNCHDAEMONS=$IOS/jobs26 WORK=$IOS/image-tree-prune \
  python3 darwin/tools/mkimage26.py --prune --metal --dsu $IOS/system27-modem.apfs
```

Without `MODEM=1`/`COMMCENTER=1` the image is unchanged (CommCenter not in the job list, no
injection, no baseband firmware). With it, CommCenter's stock plist keeps
`_LimitLoadToDeviceTree=baseband`, so launchd starts it only when the loader adds the baseband
node with `dt_baseband=1`. The extra jobs are `com.apple.CommCenter`,
`com.apple.telephonyutilities.callservicesd`, `com.apple.abm-helper`,
`com.apple.CommCenterRootHelper`, `com.apple.CommCenterMobileHelper` and
`com.apple.WirelessRadioManager`.

## Loader wiring and boot arguments

The loader (`arch/arm64/boot/src/run.c`) parses:

- `dt_baseband=1`: adds `/baseband` and `/arm-io/baseband` (`device_type = "baseband"`,
  `compatible = "baseband,sdx55"`) so MobileGestalt's HasBaseband/cellular and launchd's
  CommCenter gate see a modem.
- `mdm_cc=1` (or `pcie2_mhi=2`): also implies `dt_baseband=1`, sets product
  `baseband-chipset = "mav20"`, and makes the bridge nodes `compatible = "baseband,n41"`
  with `class = 3` and the baseband config property.

Boot arguments (all opt-in; plain boots do not touch the modem):

| Argument | Effect |
| --- | --- |
| `mdm_step=N` | N=1..6, run the low-level SDX55 steps and stop: 1 SPMI PON table, 2 power/reset (warm reset + GPIOs), 3 PCIe2 + BAR/MHI probe, 4 SMMU stream 0x1d01 + MHI ready (BHI/SBL), 5 Sahara SBL images -> mission mode, 6 QRTR/IPCR listen. |
| `mdm_keep=0` | Stop the modem after the diagnostic steps (default keeps a modem in mission mode running). |
| `mdm_cc=1` | Native CommCenter bridge: runs through step 6, publishes AppleBaseband IOKit services, waits for QRTR services, brings up IP_HW0, then loops serving QMI/QMAP/EFS/TFTP. Implies `dt_baseband=1`. |
| `dt_baseband=1` | Loader-only: add the baseband device-tree nodes (above). |
| `pcie2_mhi=2` | Alias for `mdm_cc=1` (loader sets baseband nodes). |
| `mdm_msi=1` | Enable the modem's MSI capability (SPI 960 by default). |
| `mdm_irq=1` | Attach the modem's MHI MSI vectors (SPI 864..870 if `mdm_irq` is set with `mdm_msi`; see source comments) to wake the listen thread. |
| `mdm_dma_cached=1` | Use cacheable SMMU PTEs for the modem's DMA window and clean in `mdm_sync`. |
| `mdm_idle=N` | Listen loop nap option (1..100 ms after idle seconds). |
| `mdm_listen=S` | Diagnostic listen duration in seconds (default 60; 240 with `mdm_loc=1`). |
| `mdm_loc=1` | Start a QMI LOC GNSS session over QRTR (also with `mdm_cc=1`); exposes `kern.hakios.gnss`, `gnss_seed`, `gnss_time`, `gnss_xtra`. With `mdm_cc=1` the DMS operating mode is left to CommCenter (online); the GNSS-only path sets low power unless `mdm_opmode` says otherwise. |
| `mdm_xtra=0`, `mdm_time=0`, `mdm_xtra_part=N` | LOC assistance switches. |
| `mdm_bhi_probe=N`, `mdm_bhi_corrupt=N`, `mdm_bhi_corrupt_at=N`, `mdm_ats=1`, `mdm_gen=N`, `mdm_pon_type=N` | Low-level diagnostic probes from the 16.5 port (see `alioth_mdm.c`); leave at defaults for normal runs. |
| `mdm_dma_reuse=0` | Turn off the restart's reuse of the last bring-up's DMA memory: by default a restarted X55 gets that same physical memory at new modem addresses instead of another `kmem_alloc_contig` (after a few bring-ups there is no 4 MB piece left for it). |
| `mdm_timing=0` | Turn off the `mdm: timing: <stage> at N ms` lines of a CommCenter bring-up (on by default). |
| `mdm_auto_restart_ms=N` | ms to wait for ABM's restart request after the modem's link is taken down before requesting it ourselves (default 1000 since 2026-12-19; 4000 was the old test value). |
| `wds_serial=0` | Turn off the WDS start gate: by default the bridge keeps one WDS Start Network in flight to the X55 and holds the others in order (the X55's WDS blocks on the first and answers the ones behind it "device not ready"); after 30 s without an answer the waiting ones are answered by the bridge, not sent. |
| `wds_restart_delay_ms=N` | Milliseconds to wait after a Stop answer before the next Start of that client (default 1500); 0 sends it at once. |

A typical native test boot cmdline adds `mdm_cc=1` (which adds the baseband tree via the
loader) or explicitly `dt_baseband=1 mdm_cc=1`. Use `loader_return_after=` large enough for
CommCenter to start; `OSLOG=com.apple.CommCenter,com.apple.abm-helper` brings its os_log to
the console.

## Expected log lines (loader's log)

Low-level diagnostics (`mdm_step=N`):

```
mdm: 1: SPMI ... PMX55 PON ...
mdm: 2: ... warm reset ... MDM2AP_STATUS ... MDM2AP_ERRFATAL ...
mdm: 3: PCIe2 ... SDX55 17cb:0306 ... BAR ... MHI version ...
mdm: 4: SMMU: context N gets our tables ... match register ... sends stream 1d01 ...
mdm: 4: MHI: ... READY ...
mdm: 5: Sahara: ... image ... mission mode
mdm: 6: HELLO from node ... NEW service ...
```

Native bridge (`mdm_cc=1`):

```
mdm: cc: CommCenter bridge live (N services, dms=... uim=... wda=..., IP_HW0 up)
ALIOTH BB: ... (from hakios.alioth_baseband.cpp: AppleBaseband published, QMUX/QMI traffic counts)
mdm: cc: IP_HW0 tx=... rx=... drop=...
```

On the way back to the loader, `alioth_mdm_quiesce()` holds PERST, restores the SMMU
match/context, and replays the kept modem log lines (the loader log keeps only the first 256 KB
and last 1 MB).

## What is stubbed / not yet done

- Call-audio Phase C (`umi_voice_audio_control.inc`, `umi_voice.inc` and the adsp/sound/mic
  drivers) is dormant by default (`voice_audio=0`); `drivers/board/umi_voice_stub.c` makes its
  hooks return ENOSYS/off so the bridge links. QRTR forwarding to the audio DSP is off
  (`hakios_adsp_fwd_node() == 0`); the satellite/MHI-offload hooks are no-ops.
- `libhakios-commcenter.dylib::inject_commcenter.c` is the dual-SIM personality shim,
  dormant unless `dualsim=1/2` with `mdm_cc=1`; `sim_single=1` (with `dualsim=1`) caches
  `supportsDualPhysicalSIM` and `supportsGemini` as 0 instead. Its GOT offsets are Darwin 27.2's
  and every word is checked before it is written.
- Hardware validation (PCIe2 link training, BHI/Sahara timing, SMMU grants, CommCenter/ABM
  bring-up, QMAP data path, Mav20 matching, antenna/RF calibration) remains to be run on the
  phone. Use `mdm_step=1..6` first, one step at a time.
- Data activation is iOS's on demand. With Wi-Fi joined, a run can have LTE PS registered
  (`lte_svc=2 vops=1`), the bridge live and the X55 healthy, and still no WDS Start Network at all:
  nothing asked for cellular data (2026-12-18: two runs with the same root image and `rc.jobs`, one
  started a context and the other did not; the location-test root, with Maps, did start one).
- 2026-12-18, LTE PS and the location-test root: iOS stopped the only context about 10 s after its
  Start, the X55 answered the Stop, and the next Start (held, then sent 1.5 s later,
  `wds_restart_delay_ms`) was never answered. The 5 s silent-Start wedge restarted the modem
  before the reset that used to follow at about 8 s; the restarted modem reached mission mode, the
  bridge came live again and WDS was served again. One such Start was answered with QMI error 3
  after about 7.4 s, i.e. after the restart decision: the 5 s threshold is a trade-off. Next to try:
  recycle the WDS client after a Stop instead of restarting the modem.
- Dual SIM: the X55's UIM reports both slots and iOS makes a subscription for each (`dualsim=1` runs the
  personality shim; `sim_single=1` forces one). NAS clients are kept on wire ports per subscription (their
  Bind Subscription; 0 is the primary), and WDS clients bind 1 or 2. Data is DSDS -- one line at a time -- and
  a Stop/Start switch is what the X55's WDS has hung on; the bridge detects and restarts it. A line whose SIM
  is inactive must not be expected to register. Verified on the phone, 2026-12-19 (`dualsim=1 sim_single=0`,
  Settings opened by `rwtouch`): both cards read, NAS ports split per subscription with serving indications
  for both, the active line registered at least for a while (`NAS registration now 1: CS-attach 1 PS-attach 1`),
  and Settings on screen; the "iPhone is not Activated" alert over it is mobileactivationd's
  (`libhakios-mad`), not the modem's.
- To do a Start after a Stop without restarting the modem: recycle the WDS client (let iOS's next Start go
  to a fresh QRTR port, or migrate the host client to one) instead of leaving it on the client whose call
  state wedged. Not tried: it needs a run that produces the Stop.
- The first IP_HW0 RX START of a cold boot takes the endpoint away (`MHISTATUS` all ones) and the same open works after a modem restart. Ruled out as its cause on the phone (2026-12-19): the window's low addresses, a 2 s delay before IP_HW0, ring sizes of 32 or 128, RX 101 before TX 100 (that fails every time), a 500 ms gap between the two STARTs, arming the HW event rings after the channels (that fails every time), and a second power-on sequence. The restart after the fault is the recovery; `mdm_auto_restart_ms` is how long it waits before it (1000 by default since 2026-12-19, measured stable on the phone; 4000 is the old value).

## 2026-12-19: the BSP activation accepted, and what is still open

- The activation indication is sent in two phases (`86bf14ab`). The first, right after
  ActivationRegister, carries only 0x01 (activated), 0x53/0x54, 0x56/0x57 (SIM accepted), 0x58/0x59
  and 0x15. The second carries 0x4f=2, 0x50=3 for slot one and 0x51=3 for slot two (iOS 27's LUT maps
  2 to kNotProvisioned and 3 to kProvisioned, not 2), plus ICCID/IMSI as 0x42/0x43 and 0x46/0x47. UIM
  sessions map to slots as 0/1/4/6 -> one and 2/3/5/7 -> two (the secondary GW provisioning session is 2).
- `124a710a`: the second phase never shares a batch with the first; it goes out at least 4 s after
  the phase 1 indication (and 4 s after a slot's ICCID read), from the service poll. CommCenter's
  0xb00c handler checks ActivationInfo before it moves the baseband to activated, and a card
  provisioning queued before that carries the stale kUnknown ("Baseband activation result is
  unexpected!", provisioned state back to kUnknown).
- Verified on the phone 2026-12-19 (joint UI run, kernel `86bf14ab`, root r3w with the MAD fix,
  130 s): activation accepted, carrier bundles matched (Orange_pl for kOne, Play_pl for kTwo), the
  Cellular pane in Settings populated (Orange, My Number, Wi-Fi Calling, APN, SIM PIN),
  MobileHelperImpl Started/CheckingIn 18 lines (644 in the earlier run), NAS
  `Serving System: MCC: 260 MNC: 03 Registration Status: kRegisteredHome`, one IPv4 context
  active and then stopped, and the next (IPv6) Start wedged: no answer in 5 s, the modem was
  restarted (restart 3/4) and was still in Sahara at the end of the capture.
- Not yet verified on the phone: `124a710a` (payload `run27-modem-savant-ui-cellular9-r3w.bin`,
  `2aeed376dd862d2879fa07a4863a2e7c13140171ee0a64c5d53e37624d63a56d`).
- Still open: BSP 0x6603 and 0x0008 (card provisioning) are forwarded to the X55 and answered
  NOT_SUPPORTED; emulate them locally from the card state next. CommCenter was restarted during
  the run ([41] -> [321]) after a synchronous XPC chain from Preferences
  (getSIMToolkitMenuForContext and friends; the main thread stuck 30 s), with no explicit kill
  reason in the log; the new instance did not register a BSP client again, so no fresh activation
  indication was exchanged after the restart.

## 2026-12-20: the WDS wedge fix verified, no modem restart in the run

- `e44d1754`: a Start answer releases the one-Start gate by its transaction id (the port it comes back
  on can differ), and a Start timeout no longer restarts the modem at all -- after 15 s the gate gives up
  and answers the waiting starts with an error. A Stop with no answer still restarts it.
- Why: in `cellular10-r3w` (`1f960b58`) the X55 answered the Start of cid 23 txn 16 with error 3 after
  8.0 s, but the gate never released (port mismatch), so the 10 s Start wedge restarted the modem anyway.
  Both Starts and the Stop of the earlier runs were answered by the X55 4.6-8 s late with error 3.
- Verified on the phone 2026-12-20 (`cellular11-r3w`, `e44d1754`, payload
  `745f999d33d663adad52893ecc98cc468686931b68ceec604b263e10c9492c23`, 150 s): 0 WDS wedges, no modem
  restart (the only HARD reset is the first power-on), 0 crashes. Activation: phase 1, then phase 2 4000 ms
  later; `Service provisioned` kUnknown -> kProvisioned for both slots, no revert, `fisDataAttached: true`,
  `kRegisteredHome` MCC 260 MNC 03 (LTE), SMS/VVM started, AttachAPN has settings for both slots. A
  transient `Not handling service provisioned change` / `Service Provisioned changed to false` right after
  phase 1 is self-corrected by phase 2 -- expected, phase 2 must not move earlier.
- Still open: BSP 0x6603 and 0x0008 answered NOT_SUPPORTED by the X55 (emulate them locally if the schema
  is ever found), the second SIM in the UI (a UI matter, not the modem), and a data transmission test
  (a PDP context has come up, but payload traffic over it has not been shown).
