# RF Generator Device Scripting: Implementation Plan

Status (December 4, 2026): phases 1 to 4 written and building for all four variants, and bench tested
on a bare ItsyBitsy M4 over USB: `gsc.py --upload` (single and chunked), thread commands, deny list,
bool and fixed-argument commands, `SCRIPTFREE`, and 370 host commands with 0 bad replies while a script
ran every 2 ms. Not yet tested on a generator (RF output, Ethernet, gating and ramping).

Added after the plan: a trigger started script. `STRIGSCRIPT,<slot>,ACTIVE|INACTIVE|BOTH|OFF` runs
one slot once per matching trigger edge (active level per `STRGL`) instead of on its timer; `STENA`
arms it; `GTRIGSCRIPT` returns `slot,mode,edges,missed,runs,min,avg,max` (latency from edge to script start, µS, cleared by `STRIGSCRIPT`). The trigger interrupt only counts edges (up to
100 waiting) and `ScriptTask()` runs the script from the main loop. Gate mode and the script share
one dispatcher interrupt, `trig_isr()`, which calls the gate handler first. Bench tested with a D12 to
D2 jumper driven by `SGATE`. Not yet tested: gate mode and a trigger script together, and the latency
from edge to script.

Also fixed: `executeRamp()` (RFGEN2) returned with interrupts disabled for a single stage ramp
(change point 0 or at or past the ramp time), which stopped USB, timers and scripts.

Found while bench testing, not caused by scripting: after a firmware upload the board sometimes does
not start (no USB) until it is reset. The pre-scripting firmware does it too. Check on a generator
whether a host app firmware update leaves the unit needing a power cycle. Phase 5 (persistence and autorun) not started. Defaults used for Phase 0: 2 slots, always
built in, memory allocated on first load. Cost: about 16.7 KB flash and 430 bytes static RAM, plus
about 2.5 KB RAM per loaded slot. Expected `GSYSCALLS` hash: `2C947EEB` (from `gsc.py` against the
Phase 4 table).

Files: `lib/GAACE_Script` (pinned VM core), `src/RFgenScript.cpp`, `include/RFgenScript.h`, the script
and thread commands in `src/Serial.cpp`, and three hooks in `src/RFgenerator.cpp` (`ScriptInit()` in
`setup()`, `ScriptTask()` after `control.run()` in `loop()`, and the `ScriptCmdActive()` guard in
`ProcessSerial()`).

## Goal

Let a host download small control scripts to the RF generator and run them on the controller, using
the GAACE_Script bytecode VM, the same way MIPS and the GAACE Gateway (USBrepeater) do. Scripts can
call existing RF generator commands, call fast built-in functions (syscalls), loop and make
decisions, without a PC in the loop. `gsc.py` and the MIPS host app's Device Scripts window must work
unchanged.

## Approach

`GAACEScriptRuntime` cannot be used as is: it is built on GAACE_Core's `commandProcessor` and
`executeLine()`, and the RF generator has its own command table in `src/Serial.cpp`.

MIPS solved the same problem (MIPS commit `e363093`): it uses only the VM core, as a pinned copy in
`lib/GAACE_Script`, plus its own runtime, `src/MIPSScript.cpp`, written for this style of command
table. The RF generator's command processor is a copy of the MIPS one:

- the same `ProcessCommand()` state machine with static state;
- the same 4 KB ring buffer `RB` and `GetToken()`;
- the same `ExecuteCommand(cmd, arg1, arg2, args1, args2, farg1)` signature;
- `CMDfunctionLine` support (no existing commands use it);
- `GCMDS` already sends an ACK first, which `gsc.py` needs.

So the work is mostly a port of `MIPSScript.cpp`.

Resources are not a concern: the firmware uses 72 KB of 512 KB flash and 12.8 KB of 192 KB RAM.
MIPS measured about 9 KB flash and about 2.5 KB RAM per loaded slot. The ArduinoThread library already
has the `ThreadController::remove()` fix MIPS needed, and 1 of 15 thread slots is in use.

## Phase 0: decisions (open)

- Number of slots. Suggested: 2, like MIPS.
- Whether scripts can be saved and restored, and whether they can start automatically at power up
  (autorun).
- The built-in function list (Phase 4).
- Always built in, or behind a build flag. Suggested: always built in, with no memory used until a
  script is loaded, as MIPS does.

## Phase 1: VM core

- Copy MIPS's `lib/GAACE_Script` (GAACE_Script commit `8aed0f1`) into `lib/`, with its README.
- Build all four variants: default, `RFGEN2`, `SINGLEENDED`, `QUENCH`.

## Phase 2: runtime, `src/RFgenScript.cpp` and `include/RFgenScript.h`

Port from `MIPSScript.cpp`.

- A slot's 2 KB buffer, VM and thread are allocated by its first load and released by `SCRIPTFREE`.
- Commands, with the same reply formats as GAACE_Script: `SCRIPTLOAD`, `SCRIPTAPPEND`,
  `SCRIPTCOMMIT`, `GSCRIPTLIMITS`, `GSYSCALLS`, `GSCRIPTST`, `GSCRIPTVAR`, `GSCRIPTERR`,
  `SCRIPTSTOP`, `SCRIPTFREE`, `GFREEMEM`.
- The three load commands are `CMDfunctionLine` and read the hex from the ring buffer, because tokens
  are limited to 20 characters (`MaxToken`).
- A slot's thread only marks the script due. `ScriptTask()`, called from `loop()` after
  `control.run()`, runs it. The calibration routines call `control.run()` themselves, so a script
  never runs inside them.
- Thread commands:
  - The host app's Device Scripts window sends `STENA,Script<n>,TRUE|FALSE`; the RF generator only
    has `STHRDENA`. Add `STENA`, `GTENA`, `STINT`, `GTINT` and `STHRDINT`, as MIPS did.
  - `SetThreadEnable` replies with `SendACKonly` (no line ending). Check the host app accepts it, or
    change it to a full ACK.

## Phase 3: the `cmd()` bridge (highest risk)

Port the MIPS approach. A script command runs directly through `ExecuteCommand()` with its own
argument buffers and `serial` pointed at a capture stream, so the host's ring buffer, partly received
line and `ProcessCommand()` state are never touched.

- `ProcessSerial()` must return at once while a script command runs (`ScriptCmdActive()`), because it
  reassigns `serial` whenever a character arrives on USB or Serial1 (Ethernet).
- The host's mute, echo mode and error code are saved and restored around each script command.
- Deny list, NAKed to the script and never executed:

  | Reason | Commands |
  |---|---|
  | Reset or jump | `RESET`, `BLOAD`, `GOTO`, `ERASEU`, `FORMAT` |
  | Wait for typed input and flush `RB` (`UserInput`) | `CALBIAS`, `CALRFL`, `CALCUR` |
  | Block the loop | `DELAY` |
  | Flash wear if called every tick | `SAVE` (internal flash), `SAVEF`, `SAVECAL` |
  | Re-initialise the SPI flash and print messages | `LOADF`, `LOADCAL` |
  | Talk to the Ethernet adapter | `ENTEST`, `SEIP`, `SESNIP`, `SEPORT`, `SEGATE` and their read versions |
  | Change how the host's replies behave | `MUTE`, `ECHO` |
  | Scripting itself | all script commands |

- Add a comment at `CmdArray` reminding whoever adds a command to check the deny list.

## Phase 4: syscalls

Fast paths that avoid the command parser. One table, identical in every build variant; a function that
does not apply to a variant returns 0. Append only: reordering changes the table hash and every saved
script is refused.

Proposed:

| Name | Returns |
|---|---|
| `millis()` | mS since power up |
| `rf_vp()`, `rf_vn()` | RF+ and RF- level, volts (float) |
| `drive_v()`, `drive_i()`, `power()` | driver voltage, current, power (float) |
| `get_drive()` | drive, percent (float) |
| `set_drive(pct)` | 1 if set |
| `set_bias(volts)` | 1 if set |
| `rf_enabled()` | 1 if RF is on |
| `trig_read()` | trigger input level, 0 or 1 |
| `print_int(v)`, `print_float(v)` | prints `SCRIPT<slot>,<value>` to the host |

## Phase 5: persistence and autorun (optional)

- `SCRIPTSAVE`, `SCRIPTRESTORE`, `SCRIPTERASE`: `SCRIPT<n>.BIN` on the existing SPI flash FAT
  filesystem, with a header holding a magic number, version, syscall table hash and interval.
- Autorun: a `SCRIPT<n>.RUN` marker file, set with `SAUTORUN,<slot>,TRUE|FALSE`. Restore refuses a
  script whose syscall hash no longer matches the firmware.
- `FSsetup()` calls `flash.begin()` and `fatfs.begin()` and prints messages every time. Script
  save/restore and the boot-time restore need a quiet version.
- Safe boot: holding the push button (PB, D11) at power up skips autorun. Check this against the
  existing button behaviour (hold 3 s to tune).

## Phase 6: test and document

- `gsc.py --upload` (single and chunked) and the host app's Device Scripts window.
- A script calling commands while the host sends commands continuously, over USB and Ethernet.
- A script running during trigger gating and ramping.
- Every deny list command is refused.
- Save, power cycle, autorun, safe boot.
- A long run (hours).
- An RF generator appendix in the GAACE Script User's Manual, firmware version 2.0, and the version
  history in `src/RFgenerator.cpp`.

Estimate: about 700 to 900 lines, most of it adapted from `MIPSScript.cpp`. Phases 1 to 3 give a
usable first version.

## Bench testing on a bare ItsyBitsy M4

About 80% of the plan can be tested without a generator.

| Area | Bare board | Notes |
|---|---|---|
| Phase 1, VM core | Yes | All variants build without hardware. |
| Phase 2, load/status/thread commands | Yes | All over USB, including the host app. |
| Phase 3, `cmd()` bridge | Mostly | Script commands against continuous host traffic on USB, deny list, no output leaks. The Ethernet path cannot be tested: with no adapter `Ethernet_init()` ends Serial1. |
| Phase 4, syscalls | Partly | Variable-based ones work. ADC readbacks need a voltage or potentiometer on A1 to A4. `trig_read` works with a jumper on D2. |
| Phase 5, persistence | Yes | The ItsyBitsy M4 has the same 2 MB SPI flash. A jumper from D11 to GND tests safe boot. |

Needs the generator: RF output under script control, closed loop under a script, timing with
gating and ramping, the Ethernet path, the PLL, and the safety behaviour (autorun turning RF on,
stopping scripts when RF is turned off with the button).

Bare-board setup:

- **D25 (PWRON, the SCK pin) needs a pull-up to 3.3 V.** It floats on a bare board; `setup()` waits
  while it reads LOW and `loop()` resets the board when it reads LOW.
- If boot hangs, add 4.7 kOhm pull-ups from SDA and SCL to 3.3 V. The default build talks to the
  FS7140 over I2C at start up (the Si5351 on `RFGEN2`), and with nothing connected the bus floats.
- Relay and LED pins toggle with nothing connected, which is harmless.

## Risks

Overall: medium-low for the firmware, medium for safety.

### Medium

- **Unattended RF high voltage.** A script can turn RF on, set drive or switch to closed loop with no
  host watching, and autorun repeats it after every power cycle. Mitigation: scripts off by default,
  loading never starts a script, `SCRIPTSTOP`, safe boot. Consider stopping all scripts when RF is
  turned off with the front button, or holding off autorun until the host enables it.
- **Shared command processor.** A script command running while the host is part way through a line
  could corrupt both. Mitigation: use the MIPS capture approach, which is tested, rather than a new
  design. Simpler here than on MIPS because no existing commands use `CMDfunctionLine`.
- **Incomplete deny list.** The calibration routines would flush the host's ring buffer and wait for
  input that never comes. Mitigation: the Phase 3 table and the reminder comment at `CmdArray`.

### Low

- **Timing.** The 40 Hz `Update()` thread, the trigger ISRs and the ramp do not run from `loop()`
  and are unaffected. The bias rewrite in `loop()` gains a little jitter while a script runs
  (500 VM steps at most).
- **Flash wear.** Covered by the deny list.
- **Build variants.** One syscall table for all variants; the table hash protects against mismatches.
- **RAM and flash.** Plenty of room.
- **GAACE_Core.** The local copy is 4 commits behind GitHub. Not relevant, because the MIPS-style
  runtime does not use GAACE_Core.

## Reference projects

- `../GAACE_Script`: VM core, `tools/gsc.py`, and the GAACE_Core-based runtime.
- `../MIPS`: `MIPS_SCRIPTING_PLAN.md`, `MIPS_SCRIPTING_TESTPLAN.md`, `src/MIPSScript.cpp`,
  `include/MIPSScript.h`, `lib/GAACE_Script`. The template for this port.
- `../../USBrepeater/GAACE_Script_Users_Manual.docx`: the user manual; add an RF generator appendix.
