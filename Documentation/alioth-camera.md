# The camera on the Redmi K40 / POCO F3 (alioth)

The camera driver is drivers/board/camera.c: one driver for Qualcomm's
camera blocks, an SM7325's (VFE-lite 165) and an SM8250's (VFE-lite 480,
Titan 480). Alioth's package is arch/arm64/boot/dts/alioth/ with
camera { } in board.dts and in soc.dtsi, and the feature is
camera-sm8250 (an alias of camera-sm7325: the same driver).

## What was seen working on the phone

- cam=1: a look only -- clocks, power domain, pins, PM8008, SMMU, PLLs
  when the domain is on. It ended without a panic (log
  logdump-camera-cam1-v3.bin).
- cam=2: the wide IMX582 powered up, its chip ID read as 0x0582, and
  powered down again (logdump-camera-cam2.bin).
- cam=3: the CSID's test pattern through RDI 0 and IFE-lite 0 into
  memory, a frame written.
- cam=4: eight real frames from the IMX582 (mode 3, 1920x1080):
  packets 16851, ecc 0, crc 0, bytes whole.
- cam=5 (the kernel's side, /dev/hakios-camera): the wide camera's
  tables and modes are read and the device serves frames. The probe
  (camera_test raw 5, a program reading the device directly) got five
  frames of five in 0.7 s, none skipped, and made the picture (2000x1500
  NV12) in 62.7 ms; no "no frame in its time", no panic (log
  logdump-camera-probe2.bin). Re-arming the write master's address after
  the frame's done interrupt (as cam=4 does) was the fix.

## What does not work: Camera.app

(This was before v152: Camera.app works now; see the v152 section at the end.)

Camera.app shows no camera: +[AVCaptureDevice _registerVideoDevicesOnce]
finds none, and "hakios: Camera: 0 video device(s)" -- while the camera
authorization is 3 (authorized). In cameracaptured our capture device
(components/camera/src/camera_device.c, in libhakios-capture.dylib)
is made and asked for a few properties (StreamArray, PortType,
UniqueID, SupportedSynchronizedStreamsGroups), then its streams are
finalized. No FigCaptureSource is made from it, so
FigCaptureSourceAttributes (which has deviceType, position,
sourceType) is never asked anything, and RequestStreams is never
called. Tried, with no effect: DeviceType/Position on the capture
device (the stack does not ask it there); logging of the source
attributes and of FigCaptureSourceManager/FigCaptureSourceServer at
addSource:/registerSource: -- neither is ever called. Logs:
logdump-camera-cam5-inst2.bin, -v9, -v10, -v11.

## The flashlight

The LED works: torch=3 gives /dev/hakios-torch (PM8150L), and
libhakios-capture.dylib gives FigFlashlightLocal a device, so
AVFlashlight and Control Center's torch work. A photograph's flash is not
implemented: FlashMode is advertised but ignored, and the still request's
flash setting is not acted on. That is separate work in camera_device.c.

## Next steps

1. The kernel's cam=5 stream: a still through the device is the next
   thing to try; the probe's five frames and its NV12 picture are in.
2. Camera.app: reverse engineer how iOS 27.2's FigCaptureSourceManager
   makes sources of a capture device (and what goes over XPC to
   AVFoundation), or iterate in QEMU; or write our own application that
   reads /dev/hakios-camera (as camera_test does) and shows or saves
   the pictures, without Camera.app.
3. A photograph's flash, if wanted, in camera_device.c.

## Artifacts

Everything in /home/build/work/ios27/ is private (the root26 images and
payloads carry fw/network): kernel-camera-savant.bin,
root26-camera-savant-darwin.apfs and root26-camera-savant-probe.apfs,
run27-camera-savant-cam2.bin .. cam5.bin and run27-camera-savant-probe.bin,
and camera-savant-fw/ (the sensor tables made from fw-camera/). The
sensor module files and the tables are the vendor's and are never
committed.

## 2026-12-19: v40-v43, the inputs connected, the diagnostics made safe
- v40: safelyConnectOutput:toInput:pipelineStage:deferredAttach: accepted the substituted
  outputs (14 times), with one new BWNodeOutput per connect added by -addOutput:; no
  "already has a consumer" and no NSRangeException.
- v42: the kernel's IMX582 gives 4000x3000 frames (stream: frames begin, frames of 4000x3000
  from the kernel, CSID rx packets, IFE), but the diagnostic getters crashed cameracaptured
  (SIGSEGV: an int getter's result was taken as an object).
- v43 (payload e63a776d7417ca78aead565dcf88af8a98e60e2be9dc282c792c20490ca459ea): a getter
  is called only when its type encoding is an object type; passthrough mode 1 is set.
  Waiting for a test. Next: no crash -> see whether the preview comes up.

## 2026-12-23: v152, Camera.app and the photograph work (payload 80c6c1ef)

Camera.app runs on alioth: the session starts, the preview shows, and photographs are taken on the
back and the front camera, each given to the delegate as a JPEG (AVCapturePhoto data of 2.3-4.8 MB,
error nil). What was needed, in the order it was found:

- the fake stream's output handler is a block, kept with _Block_copy: a stack block kept with
  CFRetain is gone when the setter returns (the SIGBUS in the stream worker's deliver);
- the graph's start group is left by the blocks of notifyWhenActive: and notifyWhenIdle: -- for the
  QuickTime movie sink (metadata only, never live) the block is copied and called, once, off the
  hook; notifyWhenConfigurationID:becomesLive: is the commit group's, not the start's;
- the kernel's sensor is asked for before the first read (it keeps the last one);
- the still image step hooks give their argument back to the original;
- the Camera test is a chain of steps: it begins only when the session is live, waits for each
  photograph's last delegate callback (10 s at most), retries a failed step, and begins again if
  the session stops; it takes back -> front -> back photographs;
- the lock screen: unlockUIFromSource:withOptions: answers 0, and
  _attemptUnlockWithPasscode:finishUIUnlock: and _finishUIUnlockFromSource:withOptions: unlock it.

Still open: the ultra-wide (IMX355, 8 MP) and the macro (S5K5E9, 5 MP) have no sensor driver in
this tree; the front camera's preview monitor reports a timeout at its low frame rate while its
frames still come; the second power-up of the front sensor in one run is not always reliable.

## 2026-12-23: v166, the ultra-wide (IMX355) in Camera.app

The ultra-wide is a third stream of the capture device and a device of Camera.app: a photograph
from it is a JPEG (uid25, 3280x2464, 5.2 MB, error nil), beside the back and front ones. What it
needed:

- the source's port type: CMCapture's device type 7 is SuperWide (its string table, read from the
  cache), so PortTypeBackSuperWide, and the ultra-wide stream's unique ID is …:5, as AVFoundation
  names the source;
- a third stream in camera_device.c (cameras[3], all_streams[3]) with the IMX355's one 4:3 mode
  (3280x2464 at 30) and the kernel's sensor 2, asked for before the first read;
- the plist's Back Ultra Wide Camera entry kept -- in the stock plist it is a constituent of the
  virtual dual wide -- with FigCaptureStreamFormats['Photo-IMX355'] (3280x2464, 30 fps),
  AVCaptureDeviceFormats['Photo-IMX355'] (CaptureStreamFormat, width, height) and
  AVCaptureSessionPresetPhoto -> Photo-IMX355. Without them the device does not support the
  session's Photo preset and canAddInput: answers NO ("the device does not support
  AVCaptureSessionPresetPhoto");
- the device is found by defaultDeviceWithDeviceType:
  AVCaptureDeviceTypeBuiltInUltraWideCamera mediaType:vide position:1: it is not in
  devicesWithMediaType's list on this stack.

The plist is made at build time from the N104 one and is not tracked in the repository; the filter
and the entries are in the build script (rc.jobs and the payload's command line too).

Still open: the macro (S5K5E9) the same way; the front camera's preview monitor timeout at its low
frame rate; the second power-up of the front sensor in one run.

## 2026-12-23: v167, the macro (S5K5E9) photographs too

The macro is the device's fourth stream: PortTypeBackTelephoto (CMCapture's device type 3 is
Tele), the kernel's sensor 3, one 4:3 mode (2592x1944), unique ID …:3. The plist gets a Back
Telephoto Camera entry (it has none in the stock N104 plist) with Photo-S5K5E9 in
FigCaptureStreamFormats and AVCaptureDeviceFormats and the Photo preset. Camera.app finds it by
AVCaptureDeviceTypeBuiltInTelephotoCamera; a photograph from it is 2592x1944 (uid26, 3.5 MB,
error nil), after the ultra-wide one, and the chain ends on the back camera.

## 2026-12-23: v168, the preview monitor

_previewMonitorTimeout is only a log, but it fired at the front and after preview restarts. The
timer's arming (_activatePreviewMonitorTimeoutTimer) is logged; at every image queue slot the
layer is given _previewMonitorDidDisplayFirstPreviewFrame and _cancelPreviewMonitorTimeoutTimer
is called too, so no arming outlives the next slot; and _previewMonitorTimeout is hooked to say
it and not log the fault.
