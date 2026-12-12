# RF Generator Firmware

Firmware for the GAA Custom Electronics RF Generator board — a standalone RF
driver with USB and Ethernet host interfaces, built on the Adafruit ItsyBitsy
M4 (SAMD51) and managed with PlatformIO.

Author: Gordon Anderson

## Hardware

- **MCU**: Adafruit ItsyBitsy M4 Express (ATSAMD51, `adafruit_itsybitsy_m4`)
- **RF clock source**: Si5351 PLL (Rev 2 boards) or FS7140 PLL (Rev 1 boards)
- **Bias control**: on-board 12-bit DAC drives a FET to set RF drive level / DC bias
- **Relays**: up to 4 relays for symmetrical inductance switching on the RF coil
- **I/O**: push button (on/off + tune), status/RF LEDs, TTL gate input, hardware
  trigger input (ramp/quench), external RS-232 port, optional Ethernet-to-RS232
  adapter (USR-TCP232-T) bridged over the RS-232 port

### Board revisions

| Revision | Clock chip | Relays | Notes |
|---|---|---|---|
| Rev 1 | FS7140 | 3 | Original design (April 2022) |
| Rev 2 | Si5351 | 4 | Adds fast bias ramping, gate input, symmetric relay switching |

## Features

- USB virtual COM port and external RS-232 port, both running the same ASCII
  command protocol (see below)
- Optional Ethernet bridge auto-detected at boot (USR-TCP232-T over TWI/RS-232)
- Push-button control: short press toggles RF on/off, press-and-hold (3 s)
  starts auto-tune
- RF level lookup table (piecewise-linear calibration) as an alternative to
  the analog calibration model
- Closed-loop drive control (setpoint + gain) or open-loop drive control
- Hardware trigger input for gating the RF output, with selectable active
  level and an optional fast bias ramp on trigger edges
- Calibration wizards for DC bias, drive current sensor, and RF level (PWL
  table) run interactively over the serial connection
- Settings and calibration data persisted to internal flash (`FlashStorage`)
  and/or external SPI flash filesystem (`SAVEF`/`LOADF`/`SAVECAL`/`LOADCAL`)

## Building

This is a [PlatformIO](https://platformio.org/) project.

```bash
pio run                  # build
pio run -t upload        # build and flash
pio run -t clean         # clean build artifacts
```

Environment: `adafruit_itsybitsy_m4` (see [platformio.ini](platformio.ini)).
Library dependencies (fetched automatically by PlatformIO) include
`GAACE_Core`, `ArduinoThread`, `Adafruit_DotStar`, `FlashStorage`,
`arduino-timer`, `Adafruit_SPIFlash`, and `Si5351Arduino`.

### Build-time hardware configuration

The firmware currently selects its hardware variant via `#define`s at the top
of [include/RFgenerator.h](include/RFgenerator.h) rather than via PlatformIO
build flags/environments, so switching hardware variants means editing and
rebuilding from source:

| Define | Effect |
|---|---|
| `RFGEN2` | Build for Rev 2 hardware (Si5351 clock, 4 relays, fast bias ramping) |
| `SINGLEENDED` | Force the RF- channel reading to 0 (single-ended RF sense) |
| `TRIGINVERTED` | Invert the sense of `STRGL`/`GTRGL` for boards with an inverting trigger buffer |
| `QUENCH` | Enable the fast RF-quench relay logic for boards with the quench module installed |

## Serial command protocol

Commands are ASCII, comma-delimited, and terminated with `;`, `\r`, or `\n`.
A `G`-prefixed command reads a value; the matching `S`-prefixed command writes
it. Successful commands are acknowledged with `ACK` (`0x06`); failures return
`NAK` (`0x15?`) and set an error code retrievable with `GERR`. The full,
authoritative list is in [src/Serial.cpp](src/Serial.cpp) (`CmdArray`) and can
be queried live with `GCMDS`.

| Category | Commands |
|---|---|
| General | `GVER`, `GERR`, `GNAME`/`SNAME`, `MUTE`, `ECHO`, `DELAY`, `GCMDS`, `RESET`, `SAVE`, `RESTORE`, `FORMAT`, `THREADS`, `STHRDENA` |
| Ethernet | `ENTEST`, `GEIP`/`SEIP`, `GESNIP`/`SESNIP`, `GEPORT`/`SEPORT`, `GEGATE`/`SEGATE` |
| Flash filesystem | `SAVEF`/`LOADF`, `SAVECAL`/`LOADCAL`, `SAVERAMP`/`LOADRAMP` |
| RF generator | `SENA`/`GENA`, `SFREQ`/`GFREQ`, `SDRV`/`GDRV`, `SRFV`/`GRFV`, `GRFAVP`/`GRFAVN`, `GDRVV`, `GDRVI`, `GPWR`, `SGAIN`/`GGAIN`, `SMODE`/`GMODE`, `SMDRV`/`GMDRV`, `SMPWR`/`GMPWR`, `SRLY`/`GRLY`, `SBIAS`/`GBIAS` |
| Auto-tune | `TUNE`, `ISTUNE`, `SMAXTF`/`GMAXTF`, `SMINTF`/`GMINTF` |
| Bias ramp (RFGEN2 only) | `SRPSV`/`GRPSV`, `SRPEV`/`GRPEV`, `SRPTM`/`GRPTM`, `STRP`, `SRPTRG`/`GRPTRG`, `SRPCT`/`GRPCT`, `SRPRM`/`GRPRM` |
| Fast drive ramp | `SFRENA`/`GFRENA`, `SFRSHP`/`GFRSHP`, `SFRSD`/`GFRSD`, `SFRED`/`GFRED`, `SFRTM`/`GFRTM`, `SFRRATE`/`GFRRATE`, `SFRTBL`/`GFRTBL`, `SFRDLY`/`GFRDLY`, `SFRSTBY`/`GFRSTBY`, `SFRTRG`/`GFRTRG`, `TFR`, `GFRRUN` |
| Startup file | `STARTUPCLR`, `STARTUPADD`, `GSTARTUP`, `SSTARTUPENA`/`GSTARTUPENA`, `STARTUPRUN`, `GSTARTUPST` |
| Hardware trigger | `STRIG`/`GTRIG`, `STRGL`/`GTRGL` |
| Misc | `SGATE`/`GGATE`, `USEDMA` |
| Calibration | `CALBIAS`, `CALRFL`, `CALCUR` |

## Fast drive ramp

A hardware timed drive (PWM) ramp started by a trigger input edge (`SFRTRG`)
or by `TFR`. While enabled (`SFRENA,TRUE`) it owns the drive output. Full
details are in the header of [src/DriveRamp.cpp](src/DriveRamp.cpp).

- **Shape** (`SFRSHP`): `LINEAR` runs in a straight line from the start level
  (`SFRSD`) to the end level (`SFRED`) over the ramp time (`SFRTM`). `TABLE`
  uses up to 32 points set with `SFRTBL,t1,p1,t2,p2,...`. `t` is the normalized
  time, 0 to 1, and must not go backwards; two equal times give an instant
  step. `p` is the level from 0 % (start level) to 100 % (end level). If the
  first point is after 0, the point (0, 0 %) is added; if the last point is
  before 1, the point (1, 100 %) is added. `SFRTBL` with no points clears the
  table.
- **Delay** (`SFRDLY`): 0 to 10000 mS from the trigger to the ramp start.
- **Standby** (`SFRSTBY`): the drive % output when the mode is enabled, while
  waiting for a trigger and at the end of the ramp. `HOLD` (the default) holds
  the end level instead.
- **Update rate** (`SFRRATE`): 100 to 20000 Hz, default 5000.

Example, a fast rise to 80 % of the span, a hold, then the rest:

```
SFRSD,0
SFRED,40
SFRTM,20
SFRSHP,TABLE
SFRTBL,0.1,80,0.6,80
SFRDLY,1.5
SFRSTBY,0
SFRTRG,ACTIVE
SFRENA,TRUE
SAVERAMP
```

The ramp settings are held in RAM. `SAVERAMP` writes them (all but `SFRENA`
and `SFRTRG`) to `ramp.txt` on the SPI flash, and `LOADRAMP` loads them.

## Startup file

`startup.txt` on the SPI flash holds host commands that run at power up, at
the end of `setup()`, one per line (`#` starts a comment line). Use it to put
the system in its operating mode without a host:

```
STARTUPCLR
STARTUPADD,LOADRAMP
STARTUPADD,SFRTRG,ACTIVE
STARTUPADD,SFRENA,TRUE
STARTUPADD,DELAY,500
STARTUPADD,SENA,TRUE
```

- `STARTUPADD` adds the rest of its line as is, commas included, and NAKs an
  unknown command or one that is not allowed in a startup file. Reset, jump,
  calibration and flash write commands are not allowed.
- `GSTARTUP` lists the file and ends with `END`.
- `SSTARTUPENA,FALSE` turns the file off without deleting it.
- `STARTUPRUN` runs it now.
- `GSTARTUPST` returns `state,lines,errors,firstErrLine,firstErr` for the last
  run. `state` is `RAN`, `NOFILE`, `OFF`, `SKIPPED`, `NOFS` or `NONE`. A failed
  line does not stop the rest of the file.
- **Holding the front panel button at power up skips the startup file.** The
  firmware waits for the button to be released before it starts, so the
  release does not turn RF on.

## Repository layout

```
include/    Header files (Hardware.h, RFgenerator.h, ethernet.h, FS7140.h, Serial.h, Button.h,
            DriveRamp.h, Startup.h, RFgenScript.h)
src/        Implementation files (RFgenerator.cpp is the sketch entry point: setup()/loop())
platformio.ini  Build configuration
```

## Version history

See the header comment in [src/RFgenerator.cpp](src/RFgenerator.cpp) for the
full design log. Latest released version: **1.13** (Dec 11, 2026).

### Field update note, version 1.13

Version 1.13 adds the table ramp shape, the trigger delay, the standby level,
`SAVERAMP`/`LOADRAMP` and the startup file. The saved settings layout
(`RFgenData`) is unchanged, so the usual `SAVEF`/`SAVECAL` before and
`LOADF`/`LOADCAL`/`SAVE` after procedure works. `ramp.txt` and `startup.txt`
are on the SPI flash and are not touched by a firmware update. Updating from
before 1.12: see the 1.12 note below.

### Field update note, version 1.12: drive % scaling changed

Versions before 1.12 scaled drive % wrongly: the drive PWM reached 100% duty
cycle at a setting of about 60%, and a setting of X% gave about 1.66 × X% output.
Version 1.12 fixes this (drive % is now the true duty cycle, 0–100%) and raises
the drive resolution from 601 to 2400 steps.

**Existing drive settings will give a lower output after the update.** To keep
the same output, multiply old drive % values by **1.664** (any old value of about
60% or more was already giving 100%). Review:

- Saved drive level (`SDRV`) and max drive (`SMDRV`), then `SAVE`
- Closed-loop gain, which now acts on the new scale
- Fast ramp start and end levels (`SFRSD`, `SFRED`)
- `set_drive()` values in scripts, e.g. `scripts/drive_ramp.gs`

Firmware files are in [firmware/](firmware/); upgrade by sending `BLOAD` and
copying the `.uf2` file to the USB drive that appears.

## Known issues

See [TODO.md](TODO.md) for a list of bugs, dead code, and robustness issues
found during review.
