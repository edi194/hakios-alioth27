# Charging on alioth (Redmi K40 / POCO F3)

What the charger is made of, what the firmware and HakiOS each own, and what has been
measured. The probe's boot argument is `chgprobe=` (board/charging.c): 1 looks once,
2 looks again every 5 s, and 3 reads the PD PHY's configuration and status as well.

## The parts

| Part | Where | What it does |
| --- | --- | --- |
| PM8150B charger and PD PHY | SPMI, slave 2, CHGR at 0x1000 | the main charger (SMB5): input current limit, battery current and float voltage, JEITA, Type-C and USB PD PHY |
| BQ2597x charge pump | qupv3_se15_i2c (i2c@884000), 0x66, GPIO44/45 | 2:1 charge pump for the high-power path |
| LN8282 | qupv3_se16_i2c (i2c@888000), 0x55, GPIO48/49 | another charge pump |
| IDTP9415 | qupv3_se16_i2c, 0x3b | the wireless receiver |

The vendor tree (alioth-sm8250.dtsi) has `qcom,usbpd-phandle = <&pm8150b_pdphy>`,
`mi,use-bq-pump`, `mi,pd-power-max = <33>` (33 W), `qcom,usb-icl-ua = <3000000>`,
`qcom,fcc-max-ua = <6000000>` and `qcom,fv-max-uv = <4460000>`.

## Who owns charging

- **UEFI (resident in the loader).** On this phone the loader keeps Qualcomm's UEFI
  charger stack running on core 0 and publishes a read-only cache (SOC, voltage,
  current, temperature, charger action) that XNU consumes (board/battery.c,
  iokit/BoardBattery.cpp). Its limits and JEITA are the firmware's. The cache has no
  limit fields, and the only control the stack exposes is `take_action` -- which the
  loader never calls. Its `GOOD_TO_BOOT` action turns charging off (the charger app is
  for charging before boot), so it is not a runtime control.
- **The audio DSP's battery manager.** HakiOS asks it (PMIC_RTR_ADSP_APPS) for the
  Android-side figures, but on this firmware the DSP never opens that channel. The
  service registry experiment showed why it is not a matter of our code: the DSP's
  root PD reports UP (0x1fffffff) through our listener, while the charger PD reports
  UNINIT (0x7fffffff) and never sends a state indication. The ADSP firmware names only
  `msm/adsp/root_pd` and `audio_pd`; `charger_pd` is a Linux pmic_glink notion.
- **Android** runs the charging policy in the application processor: `usbpd` +
  `pd_policy_manager` negotiate PD/PPS with `pm8150b_pdphy`, `usbpd_pm` drives the
  BQ2597x charge pump, and the DSP's charger service is only a proxy. HakiOS has none
  of that policy.

## Measured (chgprobe=1, on the charger at 100 % SOC)

- **BQ2597x answers**: device ID 0x13 = 0x16 (the BQ25968 ID of the vendor driver's
  table), status 0x0A = 0x20 (VBUS error low), 0x0D/0x0E = 0x06/0x00. ADC words:
  IBUS 0, VBUS 4996 mV, VAC 5003 mV, VOUT 0, VBAT 4453 mV, IBAT 0. So the pump is
  powered and sees 5 V at its input, but is not switching -- expected at 100 % and
  with no PD contract: a 2:1 pump needs about twice the battery voltage at its input.
- **LN8282 and IDTP9415 do not answer** (no address acknowledge): unpowered or held
  in reset by their enable lines, which nothing here drives.
- **SMB5**: charger state 4 (taper), charging enabled (0x42 = 0x01), APSD result 0x04
  (CDP -- a charging downstream port, so the port was classified like a computer's),
  QC status 0x01 (5 V), HVDCP autonomous mode off (USBIN options 1 = 0x18), ICL max
  0x1e and ICL 0x0d, battery current 0x1e, float voltage 0x50, JEITA enabled (0x90 =
  0x1b). At Android's 1.5 A for 0x1e, one ICL/FCC step is 50 mA: 1.5 A maximum and
  0.65 A in use. The float-voltage raw value is not decoded here.

So under HakiOS the phone charges at 5 V with at most 1.5 A of input (`~7.5 W`),
tapering at high charge, exactly as the firmware leaves it. There is no PD contract
and the charge pump is idle.

## Measured again with the monitor (chgprobe=2)

The same look, then one line every 5 s (`run27-charging-monitor.bin`, SHA256
`32a770d789c3b185ca83ec54363b34f176660df114ffcc75566438eb652e94ee`). At 99-100 % SOC,
in taper:

- charger enabled, adapter CDP, QC at 5 V, ICL 30 of 30 (1.5 A), FCC 30 (1.5 A);
- the BQ2597x answers on its bus: VBUS 5030 mV, VBAT 4452 mV, IBUS and IBAT 0 mA --
  the pump is idle, as at the one-shot look.

The monitor works (a line every 5 s for the whole run). The firmware keeps the
phone at 5 V and at most 1.5 A of input, and the pump is not used. Fast charging
would need PD/PPS negotiation on the application processor, and the pump driver
with it: the next session's work.

## What fast charging would take

1. **PD/PPS policy** in the application processor (or wherever the PD PHY is
   driven), as Android has it: read the source capabilities, request a fixed PDO or
   PPS, and set the input current limit to the contract.
2. **Charge pump control** (BQ2597x over I2C): enable the 2:1 divider once VBUS is
   high enough, and regulate battery current and voltage with the main charger.
3. **Battery protection**: JEITA stays the charger's (it is enabled), but a driver
   must stop at the battery profile's limits and on faults.

This is a multi-stage project, and a wrong write to a charger can hurt the battery
or the phone. The safe order is: read-only monitoring first (`chgprobe=2`), then a
gated single-write experiment on a discharged battery with the JEITA limits left as
they are, then the pump only with a PD contract, and the PD policy last.

## The PD PHY, and whether PD can be driven from HakiOS

The USB PD PHY is a peripheral of PM8150B of its own (SPMI slave 2, 0x1700; the vendor
tree's `qcom,usb-pdphy@1700`). Mainline's `qcom_pmic_typec_pdphy.c` names its registers:
a message config (data and power role, spec revision), TX size and control, enable
control, RX size, status and acknowledge, a frame filter and a BIST mode; received
frames are taken from an RX buffer (reading it takes a message out, so the probe
never does).

Android runs the PD policy on the application processor: `usbpd` and
`pd_policy_manager` drive this PHY, `usbpd_pm` manages the BQ2597x pump, and the
ADSP's charger service is only a proxy for the figures. Two things are missing for
the same in HakiOS:

- the Type-C/PD policy itself (source capabilities, the request, PPS, roles), and
- somewhere for the negotiated power to go: the main charger's limits and JEITA are
  owned by the resident UEFI charger stack, which also holds PMIC GLINK (the ADSP's
  charger PD is UNINIT and the DSP's battery manager never opens its channel).

A read-only look at the PHY's config and status (`chgprobe=3`) is safe and says what
state the firmware left it in. Driving the PHY is not safe while the UEFI stack owns
the charger: two masters of the PMIC would fight, and a PD contract without
coordinating the main charger and the pump would not charge anyway.

Recommendation: leave charging to the firmware for now. If fast charging from
HakiOS is wanted, the project is to take the charger over completely -- stop the
resident UEFI charger stack, run PD policy, the pump and JEITA from XNU -- rather
than to add a PD client beside it.

## What chgprobe=3 found (20 December)

The PD PHY's SPMI channel is there and ours (channel 37). Its registers on the
charger:

| Register | Value | Meaning |
| --- | --- | --- |
| 0x40 message config | 0x01 | spec revision 1, power role sink, data role UFP |
| 0x42 TX size | 0 | nothing sent |
| 0x44 TX control | 0 | |
| 0x46 enable control | 0 | **the PHY is disabled** |
| 0x48 RX size | 0 | nothing received |
| 0x4A RX status | 0 | |
| 0x4B RX acknowledge | 0 | |
| 0x4C frame filter | 0 | |
| 0x4E BIST mode | 0 | |

Type-C: sink status 0x08, source 0x00, state machine 0x23, misc 0xa9, debug
accessory 0, legacy cable 0x06, uUSB 0. The BQ2597x answered again (VBUS 5053 mV,
VBAT 4453 mV, IBUS/IBAT 0 mA), and APSD said **SDP** this time -- ICL max 10
(500 mA at 50 mA a step), where the earlier look had CDP and 30 (1.5 A). QC stayed at
5 V, and the monitor saw the charger go from terminate to fast at about 50 s.

So the resident UEFI stack does not negotiate PD: the PHY is disabled and no frame
has been through it. The port is at best classified as a computer's port, which
holds the input limit to 500 mA.

## Recommendation after it

Do not enable or drive the PD PHY from HakiOS yet. The PHY being ours and disabled
does not make a PD client safe: a half stack that acknowledges a source's
capabilities with no charger policy behind it can make the source hard-reset, and a
full PD contract would still have nowhere to go while the UEFI charger stack owns
SMB5's limits, JEITA and PMIC GLINK.

The cheaper and safer next question is why the port is classified SDP (500 mA) here
and DCP in Android -- a factor of three in input current at 5 V, with no PD at all.
A monitor run with the charger attached from cold boot, the same figures from
Android's power supply, and the loader's USB state would say whether it is a
boot-chain leftover (the gadget's pull-up) or a Type-C/CC difference. That is a run
of the payloads already built (chgprobe=2 or 3), not a new driver.

If fast charging from HakiOS is wanted later, it is a charger takeover, as above.

## The phases as built

| Phase | Boot argument | What it does | Writes |
| --- | --- | --- | --- |
| 0 | `chgprobe=1` / `2` / `3` | the read-only look; 2 repeats it every 5 s; 3 adds the PD PHY and the rest of Type-C | none |
| 1 | `chgprobe=3 chgapsd=1` | the look, then one write: CMD_APSD's rerun bit (0x1341 bit 0), with the APSD figures before and after | one byte, 0x1341 |
| 2 (not built) | -- | ICL override for a DCP source (0x1342 bit 0, 0x1365 bit 4, 0x1370) | only after phase 1 shows a DCP |

Phase 1's question: does the port's classification change (SDP, CDP or DCP) when the detection
is run again, and does a DCP bring the input current limit up (ICL max 30, 1.5 A at 50 mA a
step)?  The figures to compare are in the log as "APSD before" and "APSD after".

Phase 1 has run twice (`run27-charging-apac-20261222.bin`, 150 s each, no panic):

- on a computer's port (SDP, ICL max 10): the rerun finished after 2000 ms, the port became FLOAT,
  and the input limit stayed 10 (500 mA);
- on the charger (CDP, ICL max 30): the port became FLOAT and the limit went to 28-30 (1.4-1.5 A),
  with the monitor reading adapter FLOAT, QC 5 V, FCC 30, the BQ2597x at VBUS ~5 V and VBAT ~4.45 V
  and IBUS/IBAT 0.

So the one write does make the SMB5 reclassify and can raise the input limit to 1.5 A at 5 V, but
never to DCP, and the charge pump stays idle.  More than that needs the SMB5 (and the pump)
taken from the UEFI stack -- not done.

