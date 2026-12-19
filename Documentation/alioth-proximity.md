# Proximity on alioth

The README's Sensors row says "Proximity is not exposed by SSC (alioth uses a separate ultrasonic
HAL)". This is what that means, from the phone's own vendor data, and what a port would take.

## The hardware and its Android stack

The Redmi K40 / POCO F3 has no ordinary infrared proximity sensor. It has an **ultrasonic**
proximity sensor: the earpiece speaker sends an ultrasound burst and the microphone listens for the
echo, and the DSP decides whether something (an ear, a pocket) is close.

The vendor data on the build server (`/home/build/alioth-fw-extra`) says how Android drives it:

- `vendor/etc/sensors/hals.conf` loads three sensor HALs:
  ```
  sensors.mius.proximity.so
  sensors.ssc.so
  sensors.touch.so
  ```
  The sensor hub (SSC, the SLPI) is `sensors.ssc.so`; the proximity sensor is a HAL of its own,
  `sensors.mius.proximity.so`.
- The SSC registry and sensor list from the phone's sensor partition
  (`fw-sensors/sensors/mnt/vendor/persist/sensors/`) have no proximity sensor in them: the
  proximity sensor is not a sensor-hub sensor at all.
- "mius" is Xiaomi's ultrasound module in the ADSP audio firmware; other Xiaomi phones' trees ship
  the same pieces: `sensors.mius.proximity.so` together with `libultrasound.so` and
  `libnotifyaudiohal.so` (e.g. `sweet`, `umi`, `munch` in their LineageOS device trees). The HAL
  talks to the audio layer, which drives the ADSP's AFE (the kernel side is the "mius" module in
  Xiaomi's audio driver, `dsp: mius: ...`).

So the signal path is: `sensors.mius.proximity.so` -> audio HAL socket -> ADSP AFE (ultrasound
burst through the earpiece, capture from the mic, echo score) -> the HAL reports a proximity event.

## What Darwin and HakiOS have

- The ADSP (and SLPI) boot and are used by HakiOS (`slpi=1`, the audio and sensor work in
  `HakiosAudio.driver`, `drivers/board/...`).
- There is no ultrasonic processing, no mius protocol, and no proximity device for
  `backboardd`/`SpringBoard` to read. iOS's proximity is a HID event from Apple's sensor
  processor; here the HID services are the ones `inject.c` makes from our sensors (accelerometer,
  gyroscope, magnetometer, ambient light, ...), and none of them is proximity.
- The earpiece and the microphone are ordinary audio paths; nothing measures an echo.

## What a port would take

1. **The ultrasonic path.** Either the ADSP's mius AFE protocol (reverse-engineered from
   `sensors.mius.proximity.so`/`libultrasound.so`/`libnotifyaudiohal.so`, which are not part of
   the firmware dump on this machine), or a native implementation on top of the audio driver: play a
   chirp on the earpiece, record the microphone, correlate. The chirp, its band, its rate and the
   threshold are the vendor's.
2. **Calibration and thresholds.** The HAL decides "near"; without its numbers a native
   implementation would have to be tuned on the device, for every unit.
3. **Integration.** A proximity event has to reach `backboardd` (an IOKit/HID service, or a
   userland daemon posting the HID event) so `SpringBoard` turns the screen off during a call.
   That part is HakiOS-side work and is reusable whatever produces the signal.
4. **Power.** The burst needs the ADSP awake while a call runs.

## Is it worth it?

The sensor's only user-visible job on iOS is turning the screen off when the phone is at the ear
during a call (and pocket detection in a few places). It is not needed for calls to work, and the
port has more central gaps. The effort is high (a closed Android HAL, a DSP protocol, per-unit
tuning) for a small gain.

Cheap alternatives are not faithful: "screen off when the ambient light sensor is covered" also
fires in a pocket or at night, and would need care not to break raise-to-wake. A virtual proximity
driven by the accelerometer (phone upright, not moving) is a guess, not a measurement.

The plumbing after the sensor is already there: `drivers/board/ssc.c` reads the hub's proximity
event (769, `HAKIOS_MOTION_PROXIMITY`) and `userland/userland/src/inject.c` exposes it as a HID
service. If the hub ever reported one, the port would take it; it is the ultrasonic source that is
missing.

Recommendation: leave it out of the port for now, as the README says. If it is ever done, the
integration (HID event to backboardd) can be built and tested first with a fake source, and the
ultrasonic measurement added behind it.

