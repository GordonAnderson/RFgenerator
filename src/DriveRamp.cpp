// DriveRamp: hardware timed RF drive ramp.
//
// Ramps the drive PWM (TCC0 on D10) in a straight line from a start level to an end level over a
// set time, updating it at a set rate (100 Hz to 20 kHz, default 5 kHz). It does not use the main
// loop or the scripting system: timer TC3 interrupts at the update rate and its handler writes the
// next PWM value, so the timing does not depend on what the main loop is doing. The bias DAC is not
// touched.
//
// A ramp is started by the trigger input (SFRTRG, ACTIVE or INACTIVE edge, active level set with
// STRGL) or by the TFR command. The first level (the start level) is output when the ramp starts,
// the end level is output RAMP time later and is held until the next ramp. A trigger during a ramp
// restarts it.
//
// Fast ramp mode (SFRENA,TRUE) hands the drive output to the ramp: the normal drive setting (SDRV),
// closed loop control and script set_drive() no longer change the output. When the mode is enabled
// the start level is output. When it is disabled the output returns to the SDRV drive level.
// Start and end levels are limited to MaxDrive (SMDRV) when the ramp starts. If the power limit
// (SMPWR) is exceeded a running ramp is stopped and the lower of the start and end levels is output.
//
// Settings are held in RAM only, they are not saved with SAVE.
//
// Commands
//   SFRENA,TRUE|FALSE   GFRENA     Fast ramp mode enable
//   SFRSD,<pct>         GFRSD      Start drive level, 0 to 100 %
//   SFRED,<pct>         GFRED      End drive level, 0 to 100 %
//   SFRTM,<mS>          GFRTM      Ramp duration, 0.1 to 10000 mS
//   SFRRATE,<Hz>        GFRRATE    Update rate, 100 to 20000 Hz
//   SFRTRG,OFF|ACTIVE|INACTIVE  GFRTRG   Trigger input edge that starts a ramp
//   TFR                            Start a ramp now (software trigger)
//   GFRRUN                         TRUE while a ramp is running
#include <Arduino.h>
#include "Hardware.h"
#include "RFgenerator.h"
#include "Serial.h"
#include "Errors.h"
#include "DriveRamp.h"

bool valueUpdate(float *fval, char *cval, float LL, float UL);
bool valueUpdate(bool *bval, char *cval);

// TC3 is clocked from GCLK1, 48 MHz, divided by 16
#define DRAMP_TC_CLOCK  3000000

enum DriveRampTrig { DRAMP_TRIG_OFF, DRAMP_TRIG_ACTIVE, DRAMP_TRIG_INACTIVE };

// Settings
static volatile bool    rampMode  = false;
static float            startPct  = 0.0;
static float            endPct    = 20.0;
static float            rampMs    = 50.0;
static int              rampRate  = 5000;
static volatile uint8_t trigMode  = DRAMP_TRIG_OFF;

// Ramp state, written by startRamp() and the timer interrupt
static volatile bool    running   = false;
static volatile int32_t outCounts = 0;      // PWM counts being output by the ramp
static int32_t          rStart, rDelta, rSteps, rStep;

static inline void tcSyncCtrlb(void) { while (TC3->COUNT16.SYNCBUSY.bit.CTRLB); }

static void stopTimer(void)
{
  tcSyncCtrlb();
  TC3->COUNT16.CTRLBSET.reg = TC_CTRLBSET_CMD_STOP;
  tcSyncCtrlb();
}

static float limitDrive(float pct)
{
  if (pct > rfgendata.MaxDrive) pct = rfgendata.MaxDrive;
  if (pct < 0) pct = 0;
  return pct;
}

// Starts (or restarts) a ramp. Called from the trigger interrupt, or with interrupts disabled.
static void startRamp(void)
{
  if (!rampMode || !rfgendata.Enable) return;
  rStart = driveCounts(limitDrive(startPct));
  rDelta = driveCounts(limitDrive(endPct)) - rStart;
  int32_t n = (int32_t)(rampMs * (float)rampRate / 1000.0 + 0.5);
  if (n < 1) n = 1;
  rSteps = n;
  rStep  = 0;
  outCounts = rStart;
  setD10pwm(rStart);
  // Restart the timer from 0 at the update rate, the first step is one period from now
  TC3->COUNT16.CC[0].reg = (DRAMP_TC_CLOCK / rampRate) - 1;
  while (TC3->COUNT16.SYNCBUSY.bit.CC0);
  tcSyncCtrlb();
  TC3->COUNT16.CTRLBSET.reg = TC_CTRLBSET_CMD_RETRIGGER;
  tcSyncCtrlb();
  TC3->COUNT16.INTFLAG.reg = TC_INTFLAG_OVF;
  NVIC_ClearPendingIRQ(TC3_IRQn);
  running = true;
}

// Outputs the next ramp step. C linkage so it replaces the core's weak TC3_Handler.
extern "C" void TC3_Handler(void)
{
  TC3->COUNT16.INTFLAG.reg = TC_INTFLAG_OVF;
  if (!running || !rampMode || !rfgendata.Enable)
  {
    running = false;
    stopTimer();
    return;
  }
  int32_t i = ++rStep;
  int32_t c;
  if (i >= rSteps)
  {
    c = rStart + rDelta;
    running = false;
    stopTimer();
  }
  else
  {
    int32_t p = rDelta * i;      // At most PWM_STEPS * 200000, fits
    c = rStart + ((p >= 0) ? (p + rSteps / 2) : (p - rSteps / 2)) / rSteps;
  }
  outCounts = c;
  setD10pwm(c);
}

void DriveRampInit(void)
{
  GCLK->PCHCTRL[TC3_GCLK_ID].reg = GCLK_PCHCTRL_CHEN | GCLK_PCHCTRL_GEN_GCLK1;   // 48 MHz
  while (!GCLK->PCHCTRL[TC3_GCLK_ID].bit.CHEN);
  MCLK->APBBMASK.bit.TC3_ = 1;

  TC3->COUNT16.CTRLA.bit.ENABLE = 0;
  while (TC3->COUNT16.SYNCBUSY.bit.ENABLE);
  TC3->COUNT16.CTRLA.reg = TC_CTRLA_SWRST;
  while (TC3->COUNT16.SYNCBUSY.bit.SWRST);
  TC3->COUNT16.CTRLA.reg = TC_CTRLA_MODE_COUNT16 | TC_CTRLA_PRESCALER_DIV16 | TC_CTRLA_PRESCSYNC_PRESC;
  TC3->COUNT16.WAVE.reg = TC_WAVE_WAVEGEN_MFRQ;                   // Counter resets at CC0
  TC3->COUNT16.CC[0].reg = (DRAMP_TC_CLOCK / rampRate) - 1;
  while (TC3->COUNT16.SYNCBUSY.bit.CC0);
  TC3->COUNT16.INTENSET.reg = TC_INTENSET_OVF;
  TC3->COUNT16.CTRLA.bit.ENABLE = 1;
  while (TC3->COUNT16.SYNCBUSY.bit.ENABLE);
  stopTimer();                                                    // Enabled but stopped until a ramp starts
  TC3->COUNT16.INTFLAG.reg = TC_INTFLAG_OVF;

  NVIC_DisableIRQ(TC3_IRQn);
  NVIC_ClearPendingIRQ(TC3_IRQn);
  NVIC_SetPriority(TC3_IRQn, 0);                                  // Same as the trigger interrupt
  NVIC_EnableIRQ(TC3_IRQn);

  outCounts = driveCounts(limitDrive(startPct));
}

bool DriveRampOn(void)        { return rampMode; }
bool DriveRampTriggerOn(void) { return trigMode != DRAMP_TRIG_OFF; }

void DriveRampTriggerEdge(bool active)
{
  uint8_t m = trigMode;
  if (((m == DRAMP_TRIG_ACTIVE) && active) || ((m == DRAMP_TRIG_INACTIVE) && !active)) startRamp();
}

void DriveRampStop(void)
{
  noInterrupts();
  running = false;
  stopTimer();
  interrupts();
}

void DriveRampRFon(void)
{
  if (rampMode) setD10pwm(outCounts);
}

void DriveRampOverPower(void)
{
  if (!rampMode) return;
  noInterrupts();
  if (running)
  {
    running = false;
    stopTimer();
    float low = startPct < endPct ? startPct : endPct;
    outCounts = driveCounts(limitDrive(low));
    if (rfgendata.Enable) setD10pwm(outCounts);
  }
  interrupts();
}

// Host commands

void setDriveRampEnable(char *val)
{
  bool b;
  if (!valueUpdate(&b, val)) return;
  if (b && !rampMode)
  {
    noInterrupts();
    outCounts = driveCounts(limitDrive(startPct));
    rampMode  = true;
    if (rfgendata.Enable) setD10pwm(outCounts);
    interrupts();
  }
  else if (!b && rampMode)
  {
    noInterrupts();
    rampMode = false;
    running  = false;
    stopTimer();
    interrupts();
    if (rfgendata.Enable) setDrive(rfgendata.Drive);
  }
  SendACK;
}
void getDriveRampEnable(void) { SendACKonly; if (!SerialMute) serial->println(rampMode ? "TRUE" : "FALSE"); }

void setDriveRampStart(char *val) { if (valueUpdate(&startPct, val, 0, 100)) SendACK; }
void getDriveRampStart(void)      { SendACKonly; if (!SerialMute) serial->println(startPct); }
void setDriveRampEnd(char *val)   { if (valueUpdate(&endPct, val, 0, 100)) SendACK; }
void getDriveRampEnd(void)        { SendACKonly; if (!SerialMute) serial->println(endPct); }
void setDriveRampTime(char *val)  { if (valueUpdate(&rampMs, val, DRAMP_MIN_TIME, DRAMP_MAX_TIME)) SendACK; }
void getDriveRampTime(void)       { SendACKonly; if (!SerialMute) serial->println(rampMs); }

void setDriveRampRate(char *val)
{
  String token = val;
  int r = token.toInt();
  if ((r < DRAMP_MIN_RATE) || (r > DRAMP_MAX_RATE)) BADARG;
  rampRate = r;            // Used from the next ramp start
  SendACK;
}
void getDriveRampRate(void) { SendACKonly; if (!SerialMute) serial->println(rampRate); }

void setDriveRampTrigger(char *val)
{
  String token = val;
  if (token == "OFF")           trigMode = DRAMP_TRIG_OFF;
  else if (token == "ACTIVE")   trigMode = DRAMP_TRIG_ACTIVE;
  else if (token == "INACTIVE") trigMode = DRAMP_TRIG_INACTIVE;
  else BADARG;
  updateTrigInterrupt();
  SendACK;
}
void getDriveRampTrigger(void)
{
  SendACKonly;
  if (SerialMute) return;
  if (trigMode == DRAMP_TRIG_OFF)      serial->println("OFF");
  if (trigMode == DRAMP_TRIG_ACTIVE)   serial->println("ACTIVE");
  if (trigMode == DRAMP_TRIG_INACTIVE) serial->println("INACTIVE");
}

// Software trigger. NAKs if fast ramp mode is off or RF is off.
void triggerDriveRamp(void)
{
  if (!rampMode || !rfgendata.Enable) BADARG;
  noInterrupts();
  startRamp();
  interrupts();
  SendACK;
}

void getDriveRampRunning(void) { SendACKonly; if (!SerialMute) serial->println(running ? "TRUE" : "FALSE"); }
