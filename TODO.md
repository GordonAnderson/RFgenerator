# TODO / Issues

Findings from a code review of the firmware. Items are grouped by severity.
File:line references point at the current source.

## In progress: fast drive ramp (version 1.11, Dec 5, 2026; shapes, delay, standby and startup file 1.13, Dec 11, 2026)

A hardware-timed RF drive (PWM) ramp, independent of the main loop and the
scripting system. Needed because the script-based ramp
([scripts/drive_ramp.gs](scripts/drive_ramp.gs)) only runs once per main loop
pass (about 1 mS, up to 3 mS), far too slow for the 4–5 kHz update rate
required. The scripted ramp stays for lower performance ramps.

Code: [src/DriveRamp.cpp](src/DriveRamp.cpp) and
[include/DriveRamp.h](include/DriveRamp.h). Timer TC3 (48 MHz GCLK1 / 16 =
3 MHz) interrupts at the update rate and writes the next PWM value to
`TCC0->CCBUF`. The trigger interrupt starts a ramp and writes the start level
directly. Settings are held in RAM; in 1.13 `SAVERAMP`/`LOADRAMP` save and load
them in `ramp.txt` on the SPI flash, and the startup file can run `LOADRAMP` at
power up.

Commands: `SFRENA`/`GFRENA` (mode on/off), `SFRSD`/`GFRSD` (start %),
`SFRED`/`GFRED` (end %), `SFRTM`/`GFRTM` (duration, 0.1–10000 mS),
`SFRRATE`/`GFRRATE` (update rate, 100–20000 Hz, default 5000),
`SFRTRG`/`GFRTRG` (`OFF|ACTIVE|INACTIVE` trigger edge), `TFR` (software
trigger), `GFRRUN` (TRUE during the delay and the ramp). Added in 1.13:
`SFRSHP`/`GFRSHP` (`LINEAR|TABLE`), `SFRTBL`/`GFRTBL` (up to 32 points,
normalized time 0–1, level 0–100 % of start to end, points at 0 and 1 added
when missing), `SFRDLY`/`GFRDLY` (trigger delay, 0–10000 mS),
`SFRSTBY`/`GFRSTBY` (standby %, or `HOLD`), `SAVERAMP`, `LOADRAMP`.

Behavior: after the trigger delay the first level is output and the ramp
runs; its last update outputs the standby level, or holds the end level if
the standby is `HOLD` (the default). The standby level is also output when the
mode is enabled and while waiting for a trigger. A trigger during the delay or
the ramp restarts the delay. While the mode is on,
`SDRV`, closed loop control and script `set_drive()` don't change the output.
Levels are limited to `SMDRV`. Power over `SMPWR` during the delay or the ramp
stops it and outputs the lowest of start, end and standby. RF off during a
ramp stops it; RF on outputs the standby level.

- [x] Firmware written; default and `-DRFGEN2` builds compile clean
- [ ] Bench test: scope D10 (drive PWM) and the trigger input. Check the
  trigger-to-start latency, the step spacing at 5 kHz, the end level timing,
  retrigger, `TFR`, RF off/on during a ramp, and `SFRENA,FALSE` restoring the
  `SDRV` level
- [x] 1.13: table shape, delay, standby, `SAVERAMP`/`LOADRAMP` written;
  default and `-DRFGEN2` builds compile clean. The plan and interpolation
  math was checked off target: LINEAR output matches the 1.11 code exactly.
- [x] 1.13 tested on a bare ItsyBitsy M4 with [tests/hwtest.py](tests/hwtest.py)
  (test build `-DDRAMP_TEST`, adds `GFROUT`), Dec 11, 2026: 110 of 110 passed.
  Every sampled level of 13 ramps matched the plan within 1 count; durations
  within 3–4 µS over 0.5–2 s; trigger to first level 6–7 µS with no delay;
  delays (5 mS to 1.5 s, multi-period included) read a steady 9–10 µS long
  (timer register sync and interrupt entry, could be subtracted). Retrigger,
  plan change during a ramp, `SMDRV`, over power, RF off, `SAVERAMP`/`LOADRAMP`
  and the startup file at power up all passed. Times are from `micros()` in
  the interrupts; the PWM duty register is double buffered, so D10 changes at
  the next 50 kHz period, up to 20 µS later.
- [ ] Bench test 1.13 on D10: a table with a step and a flat section, points
  added at 0 and 1, start above end; `SFRDLY` at 0, 5 and 50 mS (50 mS uses
  more than one timer period) and its accuracy; retrigger during the delay;
  `SFRSTBY` at enable, ramp end and RF on; over power during the delay; a table
  change during a ramp (used from the next trigger); `SAVERAMP`, power cycle,
  `LOADRAMP`; `LOADRAMP` with no file NAKs with error 105
- [ ] Update the MIPS host app control panel to use the `SFR*`/`TFR` commands,
  including the table editor, delay, standby and `SAVERAMP`
- [ ] Field firmware update (see below)
- [x] Note: drive resolution was about 6 counts per % and drive above ~60 %
  saturated. Fixed in 1.12: 2400 PWM steps (24 per %), so a 0→20 % ramp has
  480 distinct levels.

### Field firmware update procedure

1. The UF2 file is made by every build (`generate_uf2.py`, base 0x4000 =
   application start after the 16 KB bootloader). Versioned copies are in
   [firmware/](firmware/), e.g. `RFgenerator-v1.12.uf2`; hardware variant
   builds add the define names, e.g. `RFgenerator-v1.12-RFGEN2.uf2`.
2. **Back up the settings first. The update wipes the settings saved with
   `SAVE`, including the calibration.** `FlashStorage` keeps them in a block
   inside the firmware image (currently 0x16000), so the new image overwrites
   it with zeros and the board falls back to the built-in defaults
   (`Rev_1_rfgendata`). Before updating send `SAVEF` (settings) and `SAVECAL`
   (calibration). Both write to the SPI flash chip, which the update doesn't
   touch. Check that each replies with a byte count, not an error.
3. `BLOAD` puts the board in the UF2 bootloader. It shows up as a USB drive
   (normally `ITSYM4BOOT`). Copy the `.uf2` file onto it; the board writes it
   and reboots. Double-tapping reset also enters the bootloader.
4. After the update send `LOADF`, `LOADCAL`, then `SAVE`. `LOADF` checks the
   settings size; it works here because `RFgenData` didn't change in 1.11
   or 1.12.
5. `GVER` should report the new version.
6. Updating from before 1.12: drive % scaling changed, multiply old drive %
   values by 1.664 to get the same output (see the README field update note).

- [ ] Possible improvement: have `setup()` load `default.dat` from the SPI
  flash automatically when the internal settings fail the signature check,
  so a field update never silently falls back to defaults. (A startup file
  line `LOADF` would do it on every power up, but would also undo any
  setting saved with `SAVE` but not `SAVEF`.)

## In progress: startup file (version 1.13, Dec 11, 2026)

`startup.txt` on the SPI flash holds host commands run at the end of
`setup()`. Code: [src/Startup.cpp](src/Startup.cpp). Each line runs through
the command table like a script `cmd()` (`RunCommandLine()` in
[src/RFgenScript.cpp](src/RFgenScript.cpp)), reply discarded. Commands:
`STARTUPCLR`, `STARTUPADD,<line>`, `GSTARTUP`, `SSTARTUPENA`/`GSTARTUPENA`
(`startup.off` flag file), `STARTUPRUN`, `GSTARTUPST`
(`state,lines,errors,firstErrLine,firstErr`). Holding the front panel button
at power up skips it; `setup()` then waits for the release so `loop()` does
not toggle RF.

- [x] Firmware written; default and `-DRFGEN2` builds compile clean
- [x] Startup file commands and power up run tested with
  [tests/hwtest.py](tests/hwtest.py), see above
- [ ] Button bypass not tested yet (D11 to GND at power up)
- [ ] Bench test: `LOADRAMP`/`SFRTRG`/`SFRENA`/`DELAY`/`SENA` startup file runs
  at power up (`GSTARTUPST` = `RAN,5,0,0,0`); button held at power up gives
  `SKIPPED` and RF stays off after the release; `SSTARTUPENA,FALSE` gives
  `OFF`; `STARTUPADD,XYZ` NAKs; a failing line is reported in `firstErrLine`;
  `SAVEF`/`LOADF` still work
- [ ] Note: lines are limited to 640 characters, so a script can't be loaded
  with one `SCRIPTLOAD` line; use `SCRIPTAPPEND` chunks. Raise the limit if
  scripts need to load at startup.
- [ ] Note: a stuck front panel button holds the board in `setup()`.

## To measure: trigger started script latency

Reported: a script started by the external trigger seems slow to respond.
Measure first, then decide if a change is needed.

How it works now: `trig_isr` responds in µS, but `ScriptTriggerEdge()`
([src/RFgenScript.cpp:86](src/RFgenScript.cpp#L86)) only counts the edge.
The script runs when `loop()` next reaches `ScriptTask()`, called once per
pass after `ProcessSerial()` and `control.run()`
([src/RFgenerator.cpp:859-861](src/RFgenerator.cpp#L859-L861)), and then runs
in the VM; each `cmd()` goes through the command parser. Latency = the rest
of the current loop pass + the script's run time.

What makes a loop pass long (estimates, not measured):

- `Update()` (40 Hz thread) reads 4 ADC channels × 20 `analogRead()` each.
  The Adafruit core enables the ADC, does a dummy and a real conversion and
  disables it on every call (~25–30 µS), so ~2–3 mS every 25 mS. Main cost.
- `ProcessSerial()` runs host commands inline: `SAVE` writes flash (tens of
  mS), calibration routines much longer.
- `Update()` has `delay(100)` on RF on/off changes
  ([src/RFgenerator.cpp:365](src/RFgenerator.cpp#L365),
  [377](src/RFgenerator.cpp#L377)).
- Polling scripts such as `scripts/drive_ramp.gs` (`STINT,Script0,0` +
  `trig_active()`) only see an edge between passes and lengthen every pass.
- Only one pending edge runs per loop pass.

Expected today: typically 0 to ~3 mS, occasionally tens to 100+ mS during
host commands or RF on/off.

Possible fixes, in order:

- [ ] 1. Measure. Added in 1.12: `GTRIGSCRIPT` returns
  `slot,mode,edges,missed,runs,min,avg,max`, latency in µS from the trigger
  edge (`micros()` in the ISR) to the start of the script run. `STRIGSCRIPT`
  clears it. Doesn't include the script's own run time up to the action it
  takes; for end to end, scope the trigger input against an output the
  script sets. Record results here.
- [ ] 2. Cheap ADC reads (biggest win): leave the ADC enabled and use the
  SAMD51 hardware averaging (`AVGCTRL`, e.g. 16 samples), or a free-running /
  DMA channel scan so `Update()` only reads results. ~2–3 mS → <100 µS, and
  tightens closed loop timing too.
- [ ] 3. Check trigger edges more often: run the trigger part of
  `ScriptTask()` both before and after `control.run()`, and let all pending
  edges run in one pass.
- [ ] 4. Use `STRIGSCRIPT` in `drive_ramp.gs` instead of polling; for a plain
  drive ramp the fast ramp (`SFRENA`) already responds in µS.
- [ ] 5. Optional, more work: run a trigger script from a low priority
  software interrupt (tens of µS regardless of the main loop), syscalls only,
  no `cmd()` (the command processor is not interrupt safe). Only if 1–4 are
  not enough.

After 2 and 3 the latency should be mostly the script's own run time (likely
a few hundred µS at most), except during long host commands.

## Functional bugs

- [x] **Fixed in 1.12 (PWM_STEPS = 2400, TCC0 at 120 MHz).** **PWM duty-cycle register can exceed the PWM period, saturating drive
  above ~60%.** [src/Hardware.cpp:86](src/Hardware.cpp#L86) configures
  `TCC0->PER.reg = 600`, but `MAXDRIVE` is `999`
  ([include/Hardware.h:42](include/Hardware.h#L42)) and `setD10pwm()`
  ([src/Hardware.cpp:97-102](src/Hardware.cpp#L97-L102)) clamps to 999, not
  600. `setDrive()` computes `value = MAXDRIVE * percent / 100`, so any
  drive request above ~60% writes a `CC` value greater than the timer
  period — the comparator never matches within the period and the output
  saturates instead of continuing to scale linearly. Either restore
  `PER.reg = 999` or change `MAXDRIVE`/the `setD10pwm` clamp to 600 so the
  duty-cycle range matches the configured period. (The initial `CC[0].reg =
  740` in [src/Hardware.cpp:89](src/Hardware.cpp#L89) has the same
  >PER mismatch.)

- [ ] **`setFrequency()` doesn't do what its comment says.** A frequency
  outside 400 kHz–5 MHz should "turn off the RF signal to FET" but the code
  only `return`s — the FET/RF drive is left in whatever state it was in.
  [src/Hardware.cpp:130-138](src/Hardware.cpp#L130-L138).

- [ ] **DAC/ADC count clamp doesn't match configured resolution.**
  `Value2Counts()` clamps to `0..65535` (16-bit) in both overloads
  ([src/Hardware.cpp:29-47](src/Hardware.cpp#L29-L47)), but `setup()` configures
  12-bit resolution (`analogReadResolution(12)`, `analogWriteResolution(12)`,
  [src/RFgenerator.cpp:558-559](src/RFgenerator.cpp#L558-L559)) and the SAMD51
  DAC data register is 12-bit. A calibration (`m`/`b`) that produces a count
  above 4095 will silently write an out-of-range value to the DAC instead of
  saturating at 4095.

- [ ] **`si5351initPLL()`'s return value is discarded**, so a failed PLL init
  (chip not powered/not present) is never retried or reported — `init` is
  still latched `true` after the first call.
  [src/Hardware.cpp:139-145](src/Hardware.cpp#L139-L145) calling
  [src/Hardware.cpp:104-121](src/Hardware.cpp#L104-L121). The changelog
  ("Improved startup, it was locking up trying to turn off the PLL with no
  power on the chip", v1.3) suggests this area has bitten before.

- [ ] **Possible stale `FreqMax` on the scan-down→scan-up transition in
  auto-tune.** In `RFdriver_tune()`'s `TUNE_SCAN_DOWN` case
  ([src/RFgenerator.cpp:689-714](src/RFgenerator.cpp#L689-L714)), `rfgendata.Freq`
  is decremented, then (if the down-scan just finished) reset back to the
  scan's starting frequency *before* the `if(Current > Max)` check that
  records `FreqMax = rfgendata.Freq`. On the iteration where the state
  transitions to `TUNE_SCAN_UP`, `FreqMax` can be recorded as the scan's
  start frequency rather than the frequency at which `Current` was actually
  sampled. Worth re-verifying against a scope/known-good tune, especially
  given the comment "Move this code here to force tune system to not use the
  limit value" suggesting this was already adjusted once.

## Concurrency / real-time hazards

- [ ] **Bias ramp execution disables all interrupts for the full ramp
  duration, and can be triggered from inside a GPIO ISR.**
  `executeRamp()` ([src/RFgenerator.cpp:1313-1328](src/RFgenerator.cpp#L1313-L1328))
  wraps its loop in `noInterrupts()`/`interrupts()`; `trigRamp_isr()`
  ([src/RFgenerator.cpp:1355-1392](src/RFgenerator.cpp#L1355-L1392)), attached
  with `attachInterrupt(..., CHANGE)`, calls `prepairRamp()` +
  `executeRamp()` directly. For long ramp times this can block SysTick
  (`millis()`/`delay()`), USB, and every other interrupt source for tens of
  milliseconds on every trigger edge — risking dropped USB/serial data,
  missed trigger edges, and `millis()` drift. Ramp execution should happen
  outside ISR context (e.g. flag it and run from the main loop or a thread).

- [ ] **Shared state is read/written from both ISR and main-loop/thread
  context without synchronization.** `currentBias` and fields of
  `rfgendata` (e.g. `.Bias`) are written from `trigRamp_isr`/`trigFast_isr`
  and also from `loop()` ([src/RFgenerator.cpp:770](src/RFgenerator.cpp#L770))
  and the `Update()` thread, with no `noInterrupts()`/atomic guard around the
  non-ISR accesses. `AtomicBlock.h` is already included in
  [src/Hardware.cpp:4](src/Hardware.cpp#L4) but never actually used anywhere
  in the project — consider applying it to these shared variables.

- [ ] `loop()` unconditionally calls `writeBIAS` on every iteration when
  `currentBias > 0` with a comment acknowledging it "causes 10uS interrupt
  jitter on IO lines" ([src/RFgenerator.cpp:770](src/RFgenerator.cpp#L770)).
  Worth re-evaluating whether this still needs to run every loop iteration
  now that DMA-based output (`USEDMA`) exists as an alternative.

## Dead code

- [ ] `ProcessEthernet()` ([src/ethernet.cpp:194-204](src/ethernet.cpp#L194-L204))
  is never called — `Serial1` is already drained directly inside
  `ProcessSerial()` ([src/RFgenerator.cpp:606-610](src/RFgenerator.cpp#L606-L610)).
  Remove it or remove the duplicate logic in `ProcessSerial`.
- [ ] `LoadAltRev()` ([src/Serial.cpp:196-209](src/Serial.cpp#L196-L209)) is
  never called from anywhere (not in `setup()`, not in the command table).
  Either wire it up or remove it.
- [ ] `valueUpdate(bool *bval, char *cval)` overload
  ([src/RFgenerator.cpp:841-856](src/RFgenerator.cpp#L841-L856)) has no call
  sites.
- [ ] Globals `dmaDAC` ([src/RFgenerator.cpp:170](src/RFgenerator.cpp#L170))
  and `PWLch` ([src/RFgenerator.cpp:1050](src/RFgenerator.cpp#L1050)) are
  declared but never read or written elsewhere.
- [X] `Debug()` ([src/RFgenerator.cpp:899-1038](src/RFgenerator.cpp#L899-L1038))
  is ~140 lines of leftover scratch/bring-up code (large commented-out
  blocks, hardcoded magic numbers, direct register pokes). Either delete it
  or move actual bring-up tests behind a clearly-named, documented debug
  build flag.
- [X] Large commented-out block in `TUNE_SCAN_DOWN`
  ([src/RFgenerator.cpp:690-694](src/RFgenerator.cpp#L690-L694)).

## Robustness / error handling

- [ ] I2C transactions don't check status: `Wire.endTransmission()` return
  value is ignored in `FS7140setup()`
  ([src/FS7140.cpp:123](src/FS7140.cpp#L123)), so a bus error or missing
  device fails silently.
- [ ] `UserInput()` ([src/Serial.cpp:364-381](src/Serial.cpp#L364-L381)) has
  no timeout — calibration wizards (`calBias`, `calCurrent`,
  `genPWLcalTable`) block forever waiting for host input. If the host
  app hangs or disconnects mid-wizard, the device needs a manual reset to
  resume normal command processing.
- [ ] `genPWLcalTable()` instructs the user that "Voltage must be
  increasing" but never validates that entered `ADCvalue`/`Value` points are
  monotonically increasing before storing them
  ([src/RFgenerator.cpp:1058-1111](src/RFgenerator.cpp#L1058-L1111)).
  `PWLlookup()`'s interpolation assumes sorted input
  ([src/RFgenerator.cpp:1116-1132](src/RFgenerator.cpp#L1116-L1132)) and will
  produce nonsensical results if it isn't.
- [ ] `ExecuteCommand()`'s `CMDint`/`CMDfloat` cases rely on a `break`
  inside every `if` to avoid falling through into the next `case`
  ([src/Serial.cpp:450-475](src/Serial.cpp#L450-L475)) — correct today only
  because no `CMDint`/`CMDfloat` table entry has `NumArgs` outside `{0,1}`.
  Add a trailing `break`/`default` so this can't silently misbehave if a
  future command entry changes that.

## Maintainability

- [x] (Fixed in 1.12) `setDrive()` flips `percent = 100 - percent` and then computes
  `MAXDRIVE * (100 - percent) / 100`, which is algebraically just
  `MAXDRIVE * percent / 100` — the double negation cancels out but makes the
  function read backwards and is an easy trap for a future "fix."
  [src/Hardware.cpp:154-170](src/Hardware.cpp#L154-L170).
- [ ] Redundant DAC write in `setup()`: `analogWrite(rfgendata.DCbias.Chan,
  ...)` immediately followed by `writeBIAS` (which itself calls
  `myAnalogWriteFunction`, i.e. a second, different write path to the same
  DAC channel). [src/RFgenerator.cpp:560-562](src/RFgenerator.cpp#L560-L562).
- [ ] Hardware variant selection (`RFGEN2`, `SINGLEENDED`, `TRIGINVERTED`,
  `QUENCH`) is done via `#define` in
  [include/RFgenerator.h:10-17](include/RFgenerator.h#L10-L17) rather than
  per-environment `build_flags` in `platformio.ini`. Building firmware for a
  different board revision currently means editing and recommitting a
  header rather than selecting a PlatformIO environment.
- [ ] Heavy use of the Arduino `String` class throughout the serial command
  parser and calibration wizards (`src/Serial.cpp`, `src/RFgenerator.cpp`)
  risks heap fragmentation on a long-running embedded target; consider
  bounded C-string parsing for the hot command path.
- [ ] `FS7140setup()` declares its working variables `static` for no
  apparent reason ([src/FS7140.cpp:42-45](src/FS7140.cpp#L42-L45)) — they're
  fully reassigned before use each call, so `static` only adds confusion
  about lifetime/reentrancy.
- [x] (Fixed in 1.12) The PWM clock-setup comments in `setupD10pwm()`
  ([src/Hardware.cpp:61-67](src/Hardware.cpp#L61-L67)) describe a different
  divider/source ("48MHz...100MHz/2 = 50MHz") than what the code actually
  configures (`DIV(4)` off `DPLL0`), and the resulting PWM frequency with
  `PER = 600` is ~42 kHz, not the stated 50 kHz. Worth reconciling comment
  vs. actual configuration.
