# Port plan: openpilot 1.0 on a comma 3, 2019 Subaru Crosstrek

Written 2026-12-18, updated 2026-12-21. This is the autospeed branch, `comma3-crosstrek-autospeed-1.0`. It adds stage B on top of `comma3-crosstrek-1.0`, the steering-only branch, which was cut from tag `v1.0` (`8773a6b3f`).

**Do not install this branch in the car yet.** All the comma 3 code is in place, but none of it has run on a real comma 3.

| Phase | Code | Tested without hardware | Tested on a device |
|---|---|---|---|
| 1 Operating system | Done | Yes, 5 tests | No |
| 2 CAN firmware | Done | Yes, the compiled firmware runs on an emulated board, 29 tests | No |
| 3 USB link | Done | Yes, against a simulated USB chip | No |
| 4 Camera, sound, device settings | Done | Compiles only | No |
| 5, 6, 8 | Not started | | |
| 7 Autospeed | Done, off by default | Yes, opendbc's safety tests and 5 tests on the emulated firmware | No |

## Summary

- The port is feasible. A fork, StarPilot, already runs openpilot code from 2026-11-02 on the comma 3. 1.0 is 237 commits newer.
- Keep comma's 1.0 as the base and bring over only the comma 3 layer. Do not merge a whole fork: most of their changes are unrelated features.
- Port in two stages. Stage A is 1.0 with steering only, and EyeSight keeps the gas and brakes. Stage B adds autospeed.
- Not certain: the large Springbok model, and EyeSight's automatic emergency braking (AEB) while autospeed is on.

## What each 1.0 feature needs

Reviewed 2026-12-21. No 1.0 feature was removed: the branch only adds comma 3 support on top of the release. What differs is what each one can do on this car and device.

| 1.0 feature | On a comma 3 in a 2019 Crosstrek | State |
|---|---|---|
| Scarab, the on-device driving model | Included. Same processor family and camera resolution as the 3X | Must be timed on the device |
| Steering | Included. EyeSight keeps the gas, the brakes and automatic emergency braking | Tested in emulation |
| Always-on sleep detection | Included. 1.0 still uses the comma 3's cabin camera as its reference geometry | Must be tested on the device |
| **Autospeed**: red lights, curves, scene-based speed | **Included on this branch**, behind the alpha longitudinal toggle, off by default | Tested in emulation |
| **Driving personalities** | Work with the autospeed toggle on | Must be tested on the device |
| Connect live stream and clips | Included. Over cellular it needs the comma 3 modem fix below | Must be tested on the device |
| New alert sounds | Included, with the comma 3 amplifier settings | Must be tested on the device |
| Large-screen UI, Romanian translation | Included. comma's scripted UI walkthrough completes | Tested with stand-in artwork |
| Springbok, the large model | Needs comma's external GPU ("chestnut"), not tested on a comma 3 | Out of scope |
| New comma four UI | Not for this screen | Not applicable |

### Found in the 2026-12-21 review

| Problem | Effect on the device | Fix |
|---|---|---|
| The build needed the `comma-deps-libusb` package, which openpilot 1.0 installs for PC tools only | openpilot might not have started | Bundled in `third_party/libusb`, used only when the package is missing |
| 1.0 leaves the modem to comma's OS. The comma 3's SIM detect pin reads "removed" | No cellular connection | `modem.py` runs on the comma 3, with StarPilot's fix |
| The wait for the CAN chip was 5 s. StarPilot allows 15 s, because USB permissions can come late | Needless reflashing at startup | Raised to 15 s |

## What blocks 1.0 on a comma 3

I reversed comma's removal commits on top of 1.0. None reversed cleanly. I then tried StarPilot's comma 3 changes instead.

| Area | Removed by | Reversing the removal | Taking StarPilot's version |
|---|---|---|---|
| Camera (AR0231 sensor) | `1d8dc8a69` | 4 files conflict | **Applies cleanly** (11 files, 490 lines added) |
| Device support | `3e2549f2b` | 17 files conflict | 6 files conflict, including the updater and launch scripts |
| CAN firmware (STM32F4 chip) | panda `1ce986f` | 19 files conflict | 65 files merge cleanly, 30 new files, 11 files conflict (14 places) |
| USB link to the CAN chip | `96d1b876b` | 9 files conflict | 2 files conflict. The part needed is mostly `panda_usb.cc` (158 lines) |

"Applies cleanly" means the text merged.

Places in 1.0 that fail or misbehave on a comma 3 even after that:

- `openpilot/common/hardware/comma/hardware.h`: the device list has no `tici` (comma 3), so native programs that ask for the device type stop on an assert.
- `openpilot/common/hardware/comma/agnos.json`: the bootloader image is for the 3X and four. StarPilot refuses to install an incompatible bootloader on a comma 3. **Never flash comma's 1.0 OS manifest on this device.**
- `openpilot/system/loggerd/loggerd.h`: live stream width and height return -1.
- `openpilot/selfdrive/ui/soundd.py`: volume settings cover only the 3X.
- `openpilot/common/hardware/comma/amplifier.py`: comma 3 speaker settings are gone.
- `launch_chffrplus.sh`: no USB permission rule for the comma 3's internal CAN chip.

## Sources

| Source | Used for | Why |
|---|---|---|
| comma openpilot `v1.0` | Base | Official 1.0 |
| StarPilot `testing` | OS manifest, camera, CAN firmware, USB link, device settings | Newest comma 3 support found. Its base is 2026-11-02 |
| sunnypilot `staging-tici` | Known-good fallback, reference behavior on this car | It is the comma 3 branch of what is installed now |
| dragonpilot, carrotpilot | Second opinion on comma 3 hardware code | Both still support the comma 3, on 0.11.1 |
| mpurnell1 `subaru-long-op` | Subaru gas and brake control | Built on stock 1.0, with a throttle limit that changes with speed |

Keep each source's license and credit its authors in the commit message.

## Phases

Each phase ends with a gate. Do not start the next one until the gate passes.

### Phase 0: know the device, keep a way back

1. Record the installed branch, OS version, camera sensor, storage type, and how the CAN chip connects (USB or SPI). Unofficial hardware notes say late comma 3 units changed cameras and the CAN connection, so do not assume.
2. Record whether the parking brake is a lever or a button. It affects stop-and-go.
3. Back up drives and settings.
4. Confirm the device can be restored to the current sunnypilot install.
5. Save several normal drives, including EyeSight cruise, as comparison data.

Gate: hardware is identified, and the restore has been done once, not just read about.

### Phase 1: operating system

1. Replace comma's `agnos.json` with StarPilot's comma 3 manifest. This branch is for the comma 3 only, and older updaters read that path directly, so comma's images must not be there at all.
2. Accept only the known comma 3 bootloader, and only on a device that reports `comma tici`. StarPilot blocks one known bad bootloader, but 1.0 ships a different one that its check would miss.
3. Resolve the conflicts in `agnos.py`, `hardware.py`, `updater` and the two launch scripts.
4. Compare OS versions. 1.0 expects 20.8, and StarPilot ships 20.8.3 for the comma 3. Check the 1.0 commits that prepared for a new kernel (`f37cf702d`) and removed permission workarounds (`c86429dfd`).

The boot and system images (4.7 GB) come from StarPilot's hosting, not comma's. This was accepted on 2026-12-18.

Gate: tests prove a comma 3 can never select comma's bootloader. Then the device boots, reboots, and recovers after an interrupted update.

### Phase 2: CAN firmware

1. Add the STM32F4 files, `dos.h` and the `bxcan` driver to the panda version pinned by 1.0 (`2ac5253d`).
2. Leave out StarPilot's own features: remote start, Tesla wake, and its always-on steering.
3. Resolve the 14 conflicts. 33 firmware commits landed after StarPilot's base, including duplicate safety state, dual computation and self-tests. Port each one to this chip, or write down why it cannot be.
4. Build debug firmware for the bench and release firmware for steering-only use.

Gate: builds without warnings, passes the panda and opendbc safety tests, and runs on the bench with no faults. No car yet.

Status: everything except the bench run. The firmware lives on the branch `panda-autospeed-1.0` of this repository. comma's safety code is used unmodified, and the firmware for comma's newer devices is functionally unchanged.

| 1.0 firmware check | On the comma 3 |
|---|---|
| Write detection on the safety state, stack guard | Yes |
| Duplicate safety state and computation | Yes |
| CPU, FPU, RAM and flash self-tests | Yes, in smaller slices so CAN frames are not lost |
| Clock, voltage reference, interrupt and option byte checks | Yes |
| RAM test before startup | No, RAM is only tested while running |
| Memory error correction, second ADC, DMA test | No, the chip does not have the hardware, or nothing uses it |
| Chip temperature | Not read, reports 0 |

Found and fixed on the way: the older comma 3 CAN driver erased the chip's "frame lost" flag without counting it, so lost CAN frames were invisible.

Run the emulated tests with `scons` in `panda/`, then `pip install unicorn pyelftools` and `python tests/test_comma3_emulated.py`. Without those two packages the tests are skipped.

Measure on the bench, because an emulator cannot show it:

- `total_rx_lost_cnt` has to stay 0 on all three buses. The chip buffers 3 frames, about 0.9 ms on a full bus. The longest interrupt is estimated at 0.3 to 0.4 ms.
- `interrupt_load` with the car's full CAN traffic.
- `faults` has to stay 0 from cold to hot.
- Relay, harness orientation, ignition and fan.

### Phase 3: USB link

1. Add `panda_usb.cc` and the connection interface to `pandad`. 1.0 speaks only SPI.
2. Add the USB permission rule and the longer reset delays the comma 3 needs.

Gate: one hour on the bench with no dropped connections. Unplugging the CAN chip must disengage the system.

### Phase 4: cameras, sound, device settings

1. Apply the AR0231 camera change.
2. Add `tici` to the device list, stream size, sound and amplifier settings.
3. Check motion sensor, GPS, cellular, fan and storage. 1.0 supports one motion sensor family only (LSM6DS3).

Gate: all three cameras run at full rate with correct color and exposure, day and night.

### Phase 5: driving and driver monitoring models

1. Build the 1.0 models on the device.
2. Measure model time, temperature and dropped frames in a hot car. The driving model runs 20 times a second, so it has 50 ms per frame.
3. Replay recorded drives and compare the output with a 3X running 1.0.
4. Check driver monitoring and sleep alerts, including at night and with sunglasses. Do not change their thresholds.

Gate: no dropped frames over a one-hour run at summer cabin temperature.

### Phase 6: Stage A, steering only

1. Parked: check that the car is recognized, with no dash faults.
2. Drive with openpilot off and compare its predictions with the road.
3. First engagement in daylight, on a quiet road. Confirm that brake, cancel and steering override all work at once.
4. Build up to normal drives. EyeSight still controls speed and its emergency braking still works.

Gate: 500 miles with no unexplained disengagement, dash fault or process crash.

Stage A is a complete, usable result: 1.0 steering and sleep detection, with EyeSight safety intact.

### Phase 7: Stage B, autospeed

comma turned this off for Subaru because its limits did not change with speed. Read this whole section before starting.

**Do not use it in a car before the steering-only branch has passed the bench and the road.**

The car code is mpurnell1's `subaru-long-op` at `07d682f`, on the exact opendbc commit 1.0 pins, with the authors' commits kept. It is on branch `opendbc-autospeed-1.0`.

| | |
|---|---|
| Gas limit | This car has its own. By the 2017-19 tables, the shared one allows up to 2.6 m/s² here. Ours stays at or below 2.0 m/s² at every speed, enforced by the CAN firmware |
| Emergency braking | The code hands the gas and brakes to EyeSight when EyeSight brakes for a collision. **Do not rely on it.** That is proven in emulation only, and the upstream notes still say it is disabled |
| Tuning | From recordings of stock EyeSight in 26 cars from 2017-19. No report of a 2018-19 car driven by this code was found |
| Name | The safety code is changed, so by comma's rules this branch cannot be called openpilot. The name is set in `openpilot/common/brand.py` |
| Safety tests | comma's full opendbc suite passes, with 100% line and branch coverage and no MISRA findings |

To do:

1. Check the tables against recordings of this car: throttle and acceleration under stock EyeSight.
2. Closed course first: gentle launches, stops behind a soft target, brake override, cancel, and a cable pull while braking.
3. Public roads last, in light traffic, with a foot over the brake.

Gate: every safety test passes, launch acceleration stays at or below 2 m/s² in measured data, and there are no unexplained stops. If any of this fails, stay on Stage A.

### Phase 8: upkeep

- Keep each area in its own commit, so it can be reapplied to the next release.
- Rerun phases 2 to 6 for every new openpilot version.
- Watch StarPilot. If it moves to the 1.0 base, switching to it may cost less than maintaining this branch.

## Rules that do not bend

- Do not weaken driver monitoring or the checks for excessive steering, gas or braking.
- All safety tests must pass, with new tests for new behavior. comma can ban devices from its servers if a fork breaks these rules.
- If `opendbc/safety/` changes, the fork cannot be called openpilot. Phase 7 changes it, so this branch uses another name.
- Never test new firmware for the first time in a moving car.

## Open decisions

1. The name of this branch. "Switchback" is a placeholder.
2. The bench setup for phases 2 to 5 is being put together.

## Not verified

- Phases 1, 3 and 4 compile on a PC. They have not been compiled or run on a comma 3.
- The modem code, the bundled USB library and the OS image download have not been tried on a comma 3.
- The driving models could not be built here, because their files could not be downloaded.
- Firmware timing is estimated from instruction counts.
- Conflict counts in this plan come from trial merges.
- The Subaru branch's safety tests were not run.
- Everything about the specific device is unknown until Phase 0.
