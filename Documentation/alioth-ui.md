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
