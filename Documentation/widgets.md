# Home-screen widgets on alioth (iOS 27.2, 24B119)

The Weather and Calendar cards on the home screen stay blank white. What was
seen on the phone (18.12, logdump-ui-home2.bin, screen-ui-home2.png) says this
is WidgetKit's configuration and placeholder path, not the Metal plug-in.

## Who draws what

- **chronod** (ChronoCore) discovers each widget extension's descriptors and
  default intents, starts the widget extension processes, and keeps their
  timelines.
- The **widget extension** (WeatherWidget, CalendarWidgetExtension) answers
  WidgetKit's XPC requests for a timeline and a placeholder and archives the
  rendered view.
- **WidgetRenderer_Default** renders the archives into 512x512 (or wider)
  BGRA surfaces and hands them to the window server. It is shown the Metal
  device (graphics/arcturus/runtime/ArcturusEngineCA.m, HM_SHOWN).

## What the log shows

- WidgetRenderer_Default starts late (about 35 s after chronod) and creates
  its surfaces; no render pipeline is refused and no AIR module fails to
  read. Arcturus Engine is not the limit here.
- Both extensions get a request for "systemSmall:(noIntent)" and log
  "intent = nil". The request ends with
  'CHSErrorDomain Code=1103 "Intent configuration is required but was not
  provided."' (WidgetKit's WidgetExtensionXPCServer, GetTimeline; the string
  lives in WidgetKit.framework). The Calendar one is
  com.apple.CalendarWidget.CalendarUpNextWidget, the Weather one
  com.apple.weather.widget.
- Because no timeline is produced, WidgetRenderer finds no archive:
  "Content load failed: initial search for an existing archive was not
  found" and "Security policy determined view will be empty: Keybag
  unlocked; Policy would prefer live entry, but couldn't find one to show;
  Couldn't find a placeholder to show." The white card is the empty view with
  the home screen's card background behind it.
- Every other widget extension in the run reports the same missing
  placeholder archive, so this is not Weather's or Calendar's own bug.
- WeatherKit and weatherd are a second layer only: Calendar does not use
  them and fails the same way.

## Why the intent is nil

A widget instance's configuration (its intent) is made by SpringBoard when it
puts the widget on the home screen, and kept by chronod. /private/var starts
empty at every boot here (init/var_store.c; chronod's state is deliberately
not restored, it hung SpringBoard once), so the instance is made fresh each
boot. chronod does resolve the extensions' default intents (it logged
"Resolved default intent (EKUICalendarsIntent)"), but the request to the
extension still carries no intent. Whether SpringBoard's default layout
carries none on a real device too, or the default intent is meant to be
filled in from AppIntents metadata at request time, has not been established.

## Paths tried and not taken

- **Seeding chronod's state**: restoring it made SpringBoard stand at the boot
  logo (var_store.c). A selective seed (configuration only, no timelines) is
  not known to be safe.
- **Seeding the widget configuration**: the layout lives in SpringBoard's
  icon state and chronod's store; no known-good copy for 24B119 is at hand.
- **Filling the default intent in the request**: it is WidgetKit/ChronoCore
  Swift, not a C entry point, so a hook would be guesswork without a debugger
  on the phone.
- **Configuring the widget by touch** (long press, Edit Widget, pick a
  calendar): possible with rwtouch, but blind multi-step UI automation.

Leave this for a session with a working widget debugger or a known-good
SpringBoard layout. It is not a graphics issue.
