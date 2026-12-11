# 2026 Palisade HYBRID (LX3 HEV) findings

Owner's vehicle: 2026 Hyundai Palisade Hybrid Calligraphy, LX3 platform, HDA2, CAN-FD, comma 3X, harness N with the CAN H/L pairs swapped (same as the gas car in `LX3_FINDINGS.md`).
Software: this branch (`palisade-lx3-hda2`) at 98ae18c9, plus the fingerprint patch in this PR.
Status: the hybrid **fingerprints** with the patch in this PR. Without a panda change it cannot engage (sections 2 and 3). A separate panda RX-check fix is NOT part of this PR; it is on luck-y13/opendbc `palisade-hybrid` (commit 2ecc41cb) and first on-car tests with it engage lateral and the car's stock cruise (section 7). Testing is ongoing. VIN and location data are deliberately not included.

Related: sunnypilot/opendbc PR #472 (`Matt-Wash-Burn`, `HYUNDAI_PALISADE_HEV`) is the same car with the same radar and camera strings. Its review (`sunnyhaibin`, Dec 3) reports `canValid` false from `0x105`/`0x130` counters stepping by 2 and `0x411`/`0x413`/`0x2AF` never appearing on any bus. Our data agrees with that and adds the panda-side finding below.

## 1. Fingerprint (this PR)

Captured from `CarParamsPersistent` after a boot with the car on (carFingerprint was `MOCK`). Only the camera and radar strings are added to the existing `HYUNDAI_PALISADE_LX3` entry; the gas strings are unchanged and the lists stay sorted.

| ECU | addr | gas (existing) | hybrid (added) |
|---|---|---|---|
| fwdCamera | 0x7c4 | `\xf1\x00LX31.001.011.002551000HKP_LX325_50430099211P9020` | `\xf1\x00LX31.001.001.002591000HKP_LX325_50919099211P9030` |
| fwdRadar | 0x7d0 | `\xf1\x00LX3__               1.00 1.01 99110P9200          ` | `\xf1\x00LX3__               1.00 1.00 99110P9210          ` |

EPS is deliberately **not** added. A hybrid-only string under a new `(Ecu.eps, 0x7d4)` key would make EPS a required match and break the gas car (its EPS is not in the list and it fingerprints fine today).

Other hybrid ECUs seen (not in the fingerprint, listed for reference):

| ECU | addr | fwVersion |
|---|---|---|
| eps | 0x7d4 | `\xf1\x00LX3 MDPS R 1.00 1.02 57700DU000  2561_LX3kH_RLN102` (gas, per LX3_FINDINGS.md: `...1.03 57700P9000  2551_LX3kI_RLN103`) |
| hvac | 0x7b3 | `\xf1\x00LX3   97255-DU090CONTROL UNIT        2561.1.05.00 v24.05.01   ` |
| combinationMeter | 0x7c6 | `\xf1\x00471` |
| transmission | 0x7e1 | `\xf1\x00PSBG2913  P28\x00\x00\x00\x00\x00\x00\x002561HLX3T25HXNS19\xe7\x15b` |
| engine | 0x7e0 | answers only the subaru/VW queries (`2591LXXHHMXXXX9F`), not the hyundai query |

Result on the car after reboot: `carFingerprint=HYUNDAI_PALISADE_LX3`, `fuzzyFingerprint=False`.

## 2. Engagement fails: `controlsMismatch` (panda RX checks) -- NOT changed

Observed (route logs, hyundaiCanfd safety loaded, `safetyParam`=178 = LKA_STEER_MSG_ALT 128 + ALT_BUTTONS 32 + LKA_STEER_MSG 16 + **HYBRID_GAS 2**):
- `pandaStates.safetyRxChecksInvalid = True` for the whole drive; `onroadEvents` has `controlsMismatch` (immediateDisable) continuously.
- On a press of the car's main cruise button `controlsAllowed` goes True then False ~0.2 s later; no faults, no txBlocked.

Messages the panda checks (`HYUNDAI_CANFD_ALT_WHEEL_BUTTONS_RX_CHECKS`, bus 1) vs what the hybrid sends on bus 1 (60 s sample):

| addr | panda wants | hybrid |
|---|---|---|
| 0x0a0 | 24 B, 100 Hz, +1 | matches |
| 0x0ea | 24 B, 100 Hz, +1 | matches |
| 0x175 | 24 B, 50 Hz, +1 | matches |
| 0x1aa | 16 B, 50 Hz | matches |
| 0x10b | 16 B, 25 Hz, +2 | matches |
| **0x100** | 32 B, 50 Hz, +2 | **absent on bus 1**; only on bus 0 / bus 130 (mirror), 24 B, 100 Hz, +1 |
| **0x105** | not checked (excluded for the gas car, counter never moves there) | **present on bus 1, 32 B, 50 Hz, counter +2 (it moves)** |
| 0x035, 0x1cf | n/a | absent |

The required `0x100` never arrives on the checked bus, so the RX check never validates. On the hybrid the gas data is `0x105` (which is what `HYBRID_GAS` makes the rx hook read). Likely fix: a hybrid variant of the RX checks that validates `0x105` (+2) instead of `0x100`. **Not implemented here**: it is panda safety code. Checksum validity of `0x105` and its gas-pedal field decode are **not verified**.

## 3. Stock cruise is cancelled by the comma (carcontroller) -- NOT changed

The driver pressed the car's own cruise main button 42 times in one 15-minute drive with the comma installed. Car-side `SCC_CONTROL` (0x1A0, bus 1): `ACCMode` 1/2 then back to 0 with `MainMode_ACC` 0.
- 40 of 42 attempts lasted about 0.2-1 s. One lasted 27 s (ended by a brake press).
- In every short attempt the comma transmitted a 6-frame burst of `WHEEL_BUTTONS_ALT` (0x10B, bus 1) ~0.11 s after cruise came on; the car's cruise went off ~0.07 s later. Frames have byte 10 = `0x08` (the cruise main-button code), which is the `CC.cruiseControl.cancel` path in `carcontroller.py` (`create_wheel_buttons_alt(... Buttons.CANCEL)`).
- With the panda never allowing controls (section 2) openpilot requests cancel whenever the car's cruise turns on.
- **Unexplained:** in the 27 s attempt the comma sent 0x10B continuously (624 frames, byte 10 = 0x08) and cruise stayed on. So the cancel frames correlate strongly with the drops but are not the whole story.
- Not yet done: a drive with the comma unplugged to confirm stock cruise holds on its own.

## 4. Other observations

- `0x105` counter steps by 2 (measured on bus 1); PR #472's review reports the same for `0x105`/`0x130`, and that `0x411`, `0x413`, `0x2AF` never appear. On this branch `carstate.py` already handles those cases for LX3 (`CANFD_ALT_BODY_MSGS`: `DOORS_ALT`/`SEATBELTS_ALT`/`BLINKERS_ALT`, no HOD message; `CANFD_HALF_RATE_COUNTERS` sets counter step 2 on the gear message and, with `HYBRID` set, on `ACCELERATOR_ALT`). So the car-state side may already cover the hybrid. Not yet verified on the hybrid: whether `canValid` is true, and whether the `ACCELERATOR_ALT` pedal decode and the alt door/seatbelt/blinker signals are right. `onroadEvents` showed `doorOpen`, `seatbeltNotLatched` and `wrongGear` events in the drives; the cause was not investigated.
- Comma transmits `0x110` and `0x362` on bus 0 even while `controlsAllowed` is False (137k and 27k frames in the drive).
- Radar answers the firmware query on both bus 0 and bus 1.
- `gasPressed` and `steeringPressed` flip frequently at standstill; not investigated (could be real input or a hybrid decode issue).

## 5. Not covered / open

- No route with stock LFA2 steering engaged, so `0x110` vs `0xCB` is unresolved.
- Blinker, door, seatbelt, hands-on-wheel sources not identified (PR #472: right blinker `0x35B` bit 40 on E-CAN).
- Hybrid-specific gear, engine start/stop and the `HYBRID` flag handling were not examined.
- Raw rlogs are not in this repo (they contain VIN and GPS); available to the maintainer on request.

## 6. Parked test (comma installed, car on, stock features only, controls blocked as in section 2)

Two parked routes, with the driver marking each step with brake-pedal taps (N taps = step N), so each action was matched to the log. Results on this branch (car state, not panda):
- `canValid` is true for the whole route (false only for the first ~0.1 s).
- Driver door (`DOORS_ALT` 0x3e2 byte 8), driver seatbelt (`SEATBELTS_ALT`), left and right blinkers (`BLINKERS_ALT`) all transition with the real actions, with sensible durations. (Left blinker works here; PR #472's base only saw it once.)
- Gear: P, R, N, D, P all parse correctly (`GEAR_SHIFTER` 0x130, counter step 2).
- Gas pedal: three presses show as three `gasPressed` transitions (`ACCELERATOR_ALT` 0x105, counter step 2).
- Buttons seen: mainCruise, cancel (speed knob pushed in), lkas (LFA), accel/decel cruise. No cruise state came up in park, and the comma sent no `0x10B` frames in park (it only did so when cruise turned on while driving, section 3).
- LFA button press while controls are blocked raises `controlsMismatch` with an audible alert.
- No passenger-door-specific signal found; a bit in `0x3e1` byte 8 changes for both doors. Not needed by openpilot.

Conclusion: on this branch the car-state layer works on the hybrid, at least parked. The blocker is section 2 (panda RX checks), with section 3 (cancel) interacting with it. Not covered: values while moving, steering-angle/torque behavior, `ACCELERATOR_ALT` pedal value scaling.

## 7. Fix and first on-car results (fix is NOT in this PR; testing ongoing)

Fix: luck-y13/opendbc `palisade-hybrid` commit 2ecc41cb, `opendbc/safety/modes/hyundai_canfd.h` plus tests. The gas address in the half-rate RX-check macros becomes an argument: the gas car's tables pass 0x100 (unchanged); new hybrid tables pass 0x105 (32 B, 50 Hz, exact counter step 2, checksum). The table is chosen with `hyundai_hybrid_gas_signal`, the same bit the rx hook uses to pick the gas message. No limits or TX rules are changed.
- Tests: hybrid subclasses for both half-rate tables (inherited suites plus: 0x105 required, 0x100 does not satisfy it, wrong bus/length not counted, gas car still requires 0x100, gas read from 0x105). 22 of them fail on the previous C code; the whole opendbc safety suite passes (12961 tests).
- Before flashing, the new table was emulated (checksum, exact counter step with the 5-strike rule, lag) on ~34 min of real frames from three drives: all seven checked messages pass (0x105: no bad checksums, exact +2, no gaps). 0x1a0 has one bad-checksum startup frame (0xffff) per route.
- On the car (sunnypilot fork `palisade-hybrid` @ 2f5fb8d1, panda firmware rebuilt and flashed): `safetyRxChecksInvalid` 0.0% in all three test routes (was ~99%); fingerprint HYUNDAI_PALISADE_LX3; `canValid` true; `controlsMismatch` gone.
- Engaged drive (581 s, max 52 mph): `controlsAllowed` true in 5 periods (11 to 38 s, 134 s total); the car's stock cruise was on for exactly those periods and the comma sent **no** 0x10B cancel frames (before the fix 40 of 42 stock-cruise engagements were cancelled within ~1 s). Openpilot steering (MADS) active 483 s: at >=25 mph hands-off the commanded vs measured angle error had median 0.19 deg, p99 1.73 deg, max 4.1 deg; three lane changes worked. Large errors only at <10 mph while the driver was steering. The driver reports it holds lanes and takes corners well.
- Still to verify: engine-off/EV behavior, long drives, the gas-pedal decode in the panda directly, tuning and limits, and which of 0x110 / 0xCB the stock LFA2 steering follows. Openpilot longitudinal was not used (the cruise was the car's own).
