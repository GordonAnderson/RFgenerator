// drive_ramp.gs - RF drive ramp started by the trigger input.
//
// Each time the trigger input becomes active (active level set with STRGL) the drive ramps in a
// straight line from START_PCT to END_PCT over RAMP_MS, then returns to START_PCT and waits for the
// next trigger. A trigger during a ramp restarts it.
//
// The script runs on every pass of the main loop (STINT,Script0,0) and sets the drive for the
// time since the trigger, so the ramp is made of steps about 1 mS apart (at most 3 mS, measured).
// The ramp starts within 3 mS of the trigger edge. A trigger pulse shorter than about 3 mS can be
// missed.
//
// Setup (see scripts/README.md):
//   python3 gsc.py scripts/drive_ramp.gs --upload <port> --slot 0
//   SMODE,FALSE            open loop, the closed loop control would fight the ramp
//   SMDRV,<n>              MaxDrive must be at least END_PCT, the drive is limited to it
//   SENA,TRUE              RF on, the drive is only output while RF is on
//   STRIGSCRIPT,0,OFF      slot 0 runs on its timer, not once per edge
//   STINT,Script0,0        run on every main loop pass
//   STENA,Script0,TRUE     start; STENA,Script0,FALSE stops it (the drive stays where it was)
//
// While the script runs it owns the drive: SDRV from the host is overwritten at the next trigger
// and at the end of each ramp.

// ---- Parameters: edit these and upload the script again ----------------------------------------
START_PCT = 0.0;     // drive before, after and between ramps, percent (0 to 100)
END_PCT   = 20.0;    // drive at the end of the ramp, percent (0 to 100, at most MaxDrive)
RAMP_MS   = 50;      // ramp time, mS, a whole number (for example 30 to 100)
// -------------------------------------------------------------------------------------------------

var init;            // 0 until the first run has set the drive to START_PCT
var last;            // trigger state on the previous run, 1 = active
var ramping;         // 1 while a ramp is running
var t0;              // millis() when the ramp started

if (init == 0) {
  ok = set_drive(START_PCT);
  last = trig_active();          // a trigger already active when the script starts is not an edge
  init = 1;
}

// Start a ramp on the trigger becoming active
active = trig_active();
if (active == 1 && last == 0) {
  ramping = 1;
  t0 = millis();
}
last = active;

// Set the drive for the time since the trigger. The end level is reached at RAMP_MS, the drive
// returns to the start level on the next run after that.
if (ramping == 1) {
  elapsed = millis() - t0;
  if (elapsed > RAMP_MS) {
    ramping = 0;
    ok = set_drive(START_PCT);
  } else {
    drive = START_PCT + (END_PCT - START_PCT) * (float)elapsed / (float)RAMP_MS;
    ok = set_drive(drive);
  }
}
