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
  (camera_test raw 5, a program reading the device directly) got the
  first frame whole (4000x3000, stride 5008) and then no second one: the
  write master stayed at the first buffer though the CSID counted the
  second frame's bytes. A fix that re-arms the address after the frame's
  done interrupt (as cam=4 does) is committed but NOT yet tested on the
  phone.

## What does not work: Camera.app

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

1. The kernel's cam=5 stream: test the write-master re-arm fix with the
   probe payload, then more frames and a still.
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
