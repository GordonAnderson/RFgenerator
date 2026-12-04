# RF generator scripts

GAACE Script programs for the RF generator. They are compiled on the PC with `gsc.py` from the
GAACE_Script project (`tools/gsc.py`) and loaded over the command port, or loaded with the MIPS host
app's Tools > Device Scripts window. See `RFGEN_SCRIPTING_PLAN.md` for the firmware side and the
GAACE Script User's Manual for the language.

Scripts are held in RAM: they are lost at power off and must be loaded again.

## drive_ramp.gs

Ramps the RF drive from a start level to an end level over a set time each time the trigger input
becomes active, then returns the drive to the start level. Defaults: 0 to 20 % over 50 mS.

Change the ramp by editing the three parameters at the top of the file (`START_PCT`, `END_PCT`,
`RAMP_MS`) and loading it again.

Load and start it (replace the port, for example `COM5` on Windows):

```
python3 gsc.py scripts/drive_ramp.gs --upload /dev/cu.usbmodem13401 --slot 0
```

Then send:

```
SMODE,FALSE            open loop
SMDRV,20               MaxDrive at least END_PCT
STRGL,HIGH             trigger active level, HIGH or LOW
SENA,TRUE              RF on
STRIGSCRIPT,0,OFF      slot 0 runs on its timer
STINT,Script0,0        run on every main loop pass
STENA,Script0,TRUE     start
```

`STENA,Script0,FALSE` stops it. `GSCRIPTST,0` should return `TRUE,1`; `GSCRIPTERR,0` shows any
refused commands.

Timing, measured on a bench board: drive steps are about 1 mS apart and at most 3 mS apart, and the
ramp starts within 3 mS of the trigger edge. A trigger pulse shorter than about 3 mS can be missed.
While the script runs it sets the drive at each trigger and at the end of each ramp, so `SDRV`
from the host does not stay in effect.
