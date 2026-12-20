# Settings on alioth (iOS 27.2, 24B119)

## Cellular and About freeze in Settings

Tapping Cellular (or General -> About) in Preferences left the main thread in a synchronous
XPC reply wait and the picture frozen. libhakios-ui.dylib (injected into Preferences) samples the
main thread (ui-prof, with a run-loop filter) and watches NSXPCConnection proxies:

- CellularPlanDaemon.xpc was waited on while making the proxy, before any message. The proxy is
  failed in xpc_sync with error 4097 ("no plans"); Cellular then builds its empty SIM page.
- CommCenter needToLaunchSetUpeSIMWithCompletion is called synchronously by SettingsCellular and
  waits for the baseband. CommCenter's handler had no answer path when its plan controller was
  nil. libhakios-commcenter patches the waiting call at CommCenter+0x960420 (blraa in the
  shipped binary, blr in the pacstripped image; both encodings accepted) to answer NO, so the
  handler sends its own reply. Log: hakios.commcenter: needToLaunchSetUpeSIM call -> NO.
- Other synchronous waits seen during the freeze (commcenter.coretelephony.xpc,
  lsd.mapdb, corefollowup.agent, cache_delete.public, mobilerepaird) resolve on their own and
  do not need stubs.

Wallet's notification alert can cover Settings; jobs dismiss it with two taps on the home
screen (0.31, 0.587) before opening Preferences. /dev/hakios-touch is not writable from inside
Preferences, so coordinate taps use rwtouch from the rc job. ui-ax dumps the Settings tree
(windows, SwiftUI accessibility elements, cells) with ui-plan files under /hakios/etc.

## About: verified (run27-ui-savant-settings-3u.bin, b1c0ab6e...)

In logdump-ui-settings3u.bin, 220 s, screenshots 120/160/210 s:

- ui-plan: done; Settings Experience loads bundleName AboutSettings and PSGAboutController:
  viewDidLoad 21:22:43.929, viewWillAppear 44.046, specifiers did load 44.570,
  viewDidAppear 44.990 (about 1.23 s after the tap at 21:22:43.762).
- The 210 s screenshot shows the About page: Network, Songs 0, Videos 0, Photos 0,
  Capacity Zero KB, Available 884.8 MB, Carrier, Wi-Fi Address, Bluetooth, Modem Firmware,
  Certificate Trust Settings.
- No Preferences crash and no ui-prof main-thread stuck after viewDidAppear (five earlier
  stacks were during boot/startup). mobilerepaird makes a short synchronous wait while repair
  history is inserted after Serial Number; it finishes and About appears.
- Empty Carrier/Modem Firmware are expected without a SIM/baseband in this payload. Capacity
  Zero KB comes from the missing migrated data volume in this pre-var_store root; verify with
  the data volume/var_store root before changing any UI code.

3u's root (r3u) still had the old MAD hook, so mobileactivationd crashed at 21:22:29 reading
the activation dictionary as a string. The UI root for modem joint runs must include the MAD
fix below.

## MAD / "iPhone is not Activated"

iOS 27's -[MobileActivationDaemon getActivationStateWithCompletionBlock:] returns a dictionary
@{@"ActivationState": ...}. The old hook read it with CFStringGetCString, ending the daemon
(-[__NSSingleEntryDictionaryI _getCString:maxLength:encoding:]: unrecognized selector) with an
IPC error and SpringBoard's "iPhone is not Activated" alert; on a data volume whose migration
is incomplete the daemon's own state is Unavailable. libhakios-mad now reads the state by type
and, by default, answers a dictionary with Activated (mad_state=0 passes the daemon's answer
on unchanged). Ported from data-savant fc9717fc; it is in the 3w root used for cellular8.

## Joint Cellular payload

run27-modem-savant-ui-cellular8.bin combines the modem branch kernel (86bf14ab: baseband
activation in two phases, card provisioned 3, every UIM session slot; plus 4d6cc7bb) with the
UI root r3w (libhakios-ui with the CellularPlanDaemon stub and log-only dispatch waits,
libhakios-commcenter with the needToLaunch patch, libhakios-mad with the dictionary fix) and
rc.jobs.modem-ui-cellular / ui-plan-cellular2. Boot args keep mdm_cc=1, mdm_pon_type=7,
mdm_msi=1, mdm_irq=1, bb_state=1, mdm_auto_restart_ms=1000, main_prof=100000,
ui_plan=ui-plan-cellular2.

Expected in the cellular8 log: hakios: mad: getActivationState -> a dictionary ... answering
"Activated" (no crash, no alert); baseband activation stories 0xb00c phases / 0x50=3; UIM
sessions present; Settings Cellular page populated from the modem instead of "no SIMs".

## Joint Cellular run (run27-modem-savant-ui-cellular8-r3w.bin, 2d7475aa...)

130 s, plan ui-plan-cellular2, screenshots 60/90/115 s. The 60 s frame is black
(the framebuffer is all zero); 90 s and 115 s are the same Cellular page (sampled
pixels: mean absolute difference 14.5 of 255, 8% of samples differ), so the page
was already drawn at 90 s.

- MAD: hakios: mad: getActivationState -> a dictionary of 1, ActivationState
  "Activated" (err 0x0); answering "Activated", eight times. No mobileactivationd
  crash and no "iPhone is not Activated" alert from MAD.
- Cellular is populated: Orange carrier bundle, My Number, Wi-Fi Calling Off,
  Cellular Data Network, Carrier Services, SIM PIN, Cellular Data on, Call Time.
- MobileHelperImpl loop: 18 lines (644 in cellular7); needToLaunchSetUpeSIM call
  -> NO twice.
- The plan: dump_tree has one caller (run_plan), and the log has one 69-element
  dump of the Cellular page, so ui-plan-cellular2 ran at least to its dump. Its own
  "running"/"done" markers are absent; plan_log now prints every line both to the
  console and to oslog (timestamped), so the next run shows the plan's progress.
- CommCenter[41] handled Preferences' synchronous calls until
  getSIMToolkitMenuForContext at 21:43:05.166, which has no reply; CommCenter[321]
  starts at 21:43:11.717. No crash, SIGKILL, jetsam or watchdog line in this log
  names the end of 41, and the new process registers with watchdogd at
  21:43:11.793. Preferences' main thread was in a synchronous XPC wait on CommCenter
  at 21:43:05.163 (ui-prof). After the restart getSIMStatus is NotReady, then Ready
  at 21:43:33.300, and the page fills in.
- Of the twelve ui-prof stacks, seven are synchronous XPC waits (Foundation ->
  libxpc), two are SwiftUI/AttributeGraph layout, one is SettingsHost Swift
  concurrency, one is CoreFoundation allocation in SettingsCellularUI, one is
  UIKit/QuartzCore compositing: only the XPC ones are blocked waits.
- At the end WDS stops answering: "WDS has not answered since the Stop: taking the
  link down for a restart", "waiting for restart request (restarts 3/4,
  auto-restart armed)", "no ABM restart request after 1000 ms; requesting restart"
  -> PMX55 HARD reset and Sahara re-download (the known X55 WDS wedge after Stop).

## Second SIM

The baseband has both cards: "UIM inventory: 2 reported slots, 2 cards present,
2 ready SIMs", activation phase 2 "slot1 1 slot2 1", ICCIDs read in UIM sessions 0
and 2. The Play_pl carrier bundle is resolved for MCC 260/MNC 06 (slot two) at
21:42:28.805 and again after the restart. But every CTXPCServiceSubscriptionInfo in
the log carries only slotID=CTSubscriptionSlotOne: the UI has no second line.
libhakios-commcenter says "hakios.commcenter: off (dualsim=1 with mdm_cc=1 turns it
on)" -- the joint cmdline did not have dualsim=1. That is a boot-arg/CommCenter
matter, not a ui-savant change.

## State at the end of 2026-12-19

- About opens and draws (3u). Cellular opens with the Orange carrier bundle and
  its groups (8r3w); the MobileHelperImpl loop is gone (18 lines, 644 before).
- MAD: getActivationState is read by type and a dictionary is answered
  Activated (data-savant fc9717fc, ported as f852136f). The "iPhone is not
  Activated" alert is gone in 8r3w (eight answers, no mobileactivationd crash).
- CommCenter[41] was restarted at 21:43:11 (new PID 321) after Preferences'
  synchronous XPC call to getSIMToolkitMenuForContext went unanswered. No killer
  is named in the log; the timing is that of a watchdog restart of a hung
  process.
- The second SIM is inventoried by the baseband but not exposed by CT while
  dualsim=1 is absent; cellular9b carries dualsim=1.
- Next step: stub getSIMToolkitMenuForContext in libhakios-commcenter (the same
  pattern as needToLaunchSetUpeSIM), so Preferences does not wait on CommCenter.
- cellular9b (plan logging, ui_stub_cpd=0 option, dualsim=1, frozen modem kernel
  13a6cebd) is queued, not built yet: no payload SHA.

## 2026-12-20: cellular9b, the SIGBUS and the second SIM

cellular9b (run27-modem-savant-ui-cellular9.bin, c2dbaabe..., root r3x, kernel 13a6cebd, dualsim=1):

- CT returned SlotOne and SlotTwo (SIM present, good, exposed, voice+data); CommCenter
  showed Orange_pl (kOne) and Play_pl (kTwo). Preferences still logged "showing single sim
  specifiers" at 22:21:20.008 and the subscription menus group was given only SlotOne,
  while DataSpecifier saw 2 subscription contexts and 0 plan items.
- In SettingsCellularUI (extracted from the dyld shared cache with ipsw),
  -[PSUICellularController deviceIsDualSIMCapableAndPlansExist] checks the plan, carrier
  and remote plan arrays; the CellularPlanDaemon stub leaves them empty. libhakios-ui now
  logs the controller and plan-cache ivars and, with ui_force_dualsim=1, answers YES and
  reloads the specifiers once.
- CommCenter[41] ended with SIGBUS (signal 10) at pc 100b9819c = CommCenter+0x96019c,
  a function prologue on the same 16 KB page as the needToLaunch patch at 0x960420.
  cap_make_writable asked for RW|COPY without EXECUTE and never restored the page; code
  now gets EXECUTE and the page is restored to RX after the write.
- getSIMToolkitMenuForContext was the last request before the watchdog-like restart in
  cellular8-r3w. libhakios-commcenter scans the class list for it and, for a void
  (context, block) method, answers the block with an empty NSArray.

cellular10 is built and not run: run27-modem-savant-ui-cellular10.bin
eaadaa43b4a90be8abb4aff3deed9cba67f29bc8539f4dd20f197ee36306116c, root
root26-ui-savant-settings-r3y.apfs
c154b3c59c08bda2a73a62542369ad258b3cd2e9e47056eced78b1ebd40629f0, frozen modem kernel
356d0326d8db790126de0497c54df7336231107da0209553a28ca3fdccc32bd4 (modem-savant
4a95b3fa). rc.jobs.modem-ui-cellular2 opens Cellular and About by URL, and
ui-plan-cellular3 dumps Cellular, scrolls twice and dumps About. The cmdline has
dualsim=1 ui_force_dualsim=1 ui_plan=ui-plan-cellular3. Test 130 s, screenshots
60/90/115; look for "ui-plan: line ..." (now timestamped through oslog), the Orange and
Play sections, and deviceIsDualSIMCapableAndPlansExist 1.

## 2026-12-20: cellular10 was locked; cellular10b

cellular10 (eaadaa43...) ran 130 s, but the device was locked: the 60 s frame is
the loader, and 90 s and 115 s are the lock screen. Settings ran in the
background, so ui-plan-cellular3 dumped the Settings sidebar (65 elements), and
no ui-cell line appeared because SettingsCellularUI was never loaded. The root
r3y does carry rc.jobs.modem-ui-cellular2 (checked in /etc/rc.jobs), so the URL
commands were issued; the lock screen kept Settings from being shown. The
CellularPlanDaemon STK stub did work (getSIMToolkitMenuForContext:completion: on
CTXPCClientHandler, types v32@0:8@16@?24, stubbed), and CommCenter kept PID 41
for the whole log.

fa7d92b8 fixes the test: the job swipes up twice before opening Preferences, the
plan dumps 6 s after launch, scrolls, dumps, and dumps About 8 s later, and
libhakios-ui says once when PSUICellularController or the plan cache is not
loaded yet.

cellular10b is built and not run: run27-modem-savant-ui-cellular10b.bin
ab1996a842c779dec1be4712d009b27b1128e7464e4bf24657f5e1bc6f81b7e0, root
root26-ui-savant-settings-r3z.apfs
ebf8ff8aff59080a60cf1f31464631c566da915c0bd37e89c52405590377fd46, kernel
356d0326d8db790126de0497c54df7336231107da0209553a28ca3fdccc32bd4, libhakios-ui
c3345c7ca2ab6d7a596e2f893e91013efbe3dfab68ffe03bc488f401ff7ecdd1. Test 130 s,
screenshots 60/90/115.

## 2026-12-20: cellular10b, the Wallet alert, and cellular10c

cellular10b (ab1996a8...) ran its plan fully (line 2 wait 6 through line 10
wait 15), and the STK stub worked, but Settings never opened Cellular: the
Wallet notification alert is SpringBoard's, not in Preferences' tree, so
ui-plan's "tap Allow" found nothing (no Allow of 165 elements), and the
ui-ax dumps were the Settings sidebar. libhakios-ui said once that
PSUICellularController and the plan cache were not loaded yet, and then no
ui-cell line followed. The URL prefs:root=Cellular was asked of SpringBoard but
left Settings on its sidebar. CommCenter stayed PID 41 (no crash) and reported
2 plans. The unlock swipes worked; the alert was the blocker.

d485bdcd fixes the test: the job taps Don't Allow twice at 0.28/0.596 after
Settings is up, opens Cellular with prefs:root=MOBILE_DATA_SETTINGS_ID (the URL
the earlier Cellular job used), and the plan dumps 25 s after launch, scrolls and
dumps About 12 s later.

cellular10c is built and not run: run27-modem-savant-ui-cellular10c.bin
4d8473704cb72e80ce988cecd41d55d0a71abfe2c3bbf2e17413a0757db9a6fb, root
root26-ui-savant-settings-r4a.apfs
abc1ee059ecb727dc3949cbb59d8e6b34a7c2fa4c8d225859e5a2b5a55c96b10, kernel
356d0326d8db790126de0497c54df7336231107da0209553a28ca3fdccc32bd4. It also has
ui_stub_cpd=0, so the real CellularPlanDaemon is asked instead of the stub (the
plan cache was empty with the stub). Test 130 s, screenshots 60/90/115.

## 2026-12-20: cellular10c and cellular10d

cellular10c (4d847370...) ran 130 s with no CommCenter/MAD crash (PID 41 the
whole log), phase 2 4000 ms after phase 1, both CT slots, and no WDS wedge. The
Wallet alert was gone by the 115 s frame, which shows the Settings root. But
Cellular did not open: rwtouch's prefs:root=MOBILE_DATA_SETTINGS_ID was reported
opened by UIApplication, yet Settings stayed on its root, and no ui-cell hook
ran (only the two "not loaded yet" lines).

The root r4a was checked in APFS: /etc/ui-plan-cellular3 is the new plan and
/etc/rc.jobs is rc.jobs.modem-ui-cellular2. "wait 25" is line 2 of the new plan,
so the log stopping after it is not an old plan; the run ended before the
following dump (the main thread had repeated stuck samples) or the line was
not flushed.

a7ae41db taps the Cellular row at 0.5/0.669 (the coordinate that opened it in
cellular8) two seconds after the Wallet touch, keeps the About URL for the
second screen, and the plan dumps 30 s after launch, scrolls, and dumps again
8 s later.

cellular10d is built and not run: run27-modem-savant-ui-cellular10d.bin
fe42da1f5f094231a44f48017da051d922fb5c9bfc0366575a453bdc81221556, root
root26-ui-savant-settings-r4b.apfs
1a22e7c87fdfcffa540a527b9ab43635e42ef7f654c78dfd77b8b66067ab9e36, kernel
356d0326d8db790126de0497c54df7336231107da0209553a28ca3fdccc32bd4. Test 130 s,
screenshots 60/90/115.

## 2026-12-20: cellular10d -- dual SIM in the UI (closed)

cellular10d (fe42da1f..., root r4b, 130 s) shows the dual-SIM Cellular page:
Cellular Data -> Primary, Default Voice Line -> Primary, and SIMs with Primary
(+48 453 109 744) On and Travel On (the second line, Play).

Preferences[325] logs "setUpCellularListGroup: showing dual sim cellular plans
list group" (9415), a Regular plan item with selected/activeData/defaultVoice
and carrier Orange (9419), and a plan item with activeData 0, defaultVoice 0 and
carrier Play (9422), then "setUpDefaultVoiceGroup",
"setUpCellularDataOptionsGroup" and "plan items count is non-zero; continuing
with normal specifier layout".

The difference from 10c is ui_stub_cpd=0: the real CellularPlanDaemon answered
("ui-xpc: the plan daemon is not stubbed", 6763) and gave two plan items. The
ui_force_dualsim hook did not run (ui-cell still only says the classes were not
loaded before the dumps), so the dual layout came from the real plan data, not
from the force.

The Wallet alert was gone, the plan ran from wait 30, and the Cellular row tap
opened the page. 0 CommCenter/MAD crashes (PID 41), phase 2 4000 ms after phase
1, no WDS wedge. Two PMX55 HARD resets remain with the frozen modem v3 kernel
(356d0326); the integration should use modem v5 e44d1754.

## Final state of the UI thread (2026-12-20)

- About opens and draws (3u); Cellular is dual SIM in the UI (10d), Primary and
  Travel from the real plan daemon.
- MAD fc9717fc: the activation state is read by type, no "iPhone is not
  Activated" alert.
- CommCenter: needToLaunchSetUpeSIM answered NO; the SIM toolkit handler is
  stubbed; the patched page is restored to RX after the write (the SIGBUS).
- The joint job unlocks, touches the Wallet alert away, taps the Cellular row,
  and opens About by URL; the plan dumps after 30 s, scrolls, and dumps About.
- Use modem v5 (e44d1754) with this UI in the integration; v3 still hard-resets
  the modem.

## 2026-12-20: the long integration plan (ui-plan-cellular4)

The integration smoke (v16/v20, ui_plan=ui-plan-cellular3) showed Bluetooth and a
Cellular Data usage page: rc.jobs.modem-ui-cellular2 tapped Don't Allow and the
Cellular row blindly, so when the Wallet alert was absent those taps navigated
into other rows. ui-plan-cellular4 and rc.jobs.ui-cellular4 fix that: the job
only unlocks and opens Preferences, with no blind taps; the plan goes back to the
Settings root, opens Cellular by its label, scrolls once, returns to the top, and
dumps again every 60 s.

run27-ui-savant-cellular4.bin is built: 39ac6028ad84daa94275dc7883615e0623b236a5e216458a122fb1d33ac3e659
(59 531 848 B), root root26-ui-savant-cellular4.apfs
756dbee28da29ea40a6078b60c80b1db4f2e6d1daaccc8b636b20db67d970dc6, kernel
kernel-ui-savant-cellular4.bin
fe2b67d4a34ab2b4a58eff8096de4920023d925278e1ee8b3c23672c5ea41057. It is the
ui-savant payload with the integration cmdline (dualsim=1, mdm_cc=1,
ui_stub_cpd=0, ui_force_dualsim=1, main_prof=100000,
oslog=Preferences,CommCenter,CommCenterMobileHelper, ui_plan=ui-plan-cellular4).
The kernel is ui-savant's, not the integration kernel, so modem v6 is not in it;
the integration will combine the UI with its modem.

Test 290 s, screenshots 120/240/280. All three should show Settings -> Cellular
with Cellular Data Primary and the SIMs section (Primary +48 453 109 744,
Secondary/Travel). The first dump may still be the Settings root; the late dumps
are Cellular at the top.
