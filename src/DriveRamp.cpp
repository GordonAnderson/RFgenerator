// DriveRamp: hardware timed RF drive ramp.
//
// Ramps the drive PWM (TCC0 on D10) from a start level to an end level over a set time, updating it
// at a set rate (100 Hz to 20 kHz, default 5 kHz). It does not use the main loop or the scripting
// system: timer TC3 interrupts at the update rate and its handler writes the next PWM value, so the
// timing does not depend on what the main loop is doing. The bias DAC is not touched.
//
// Ramp shape (SFRSHP)
//   LINEAR  A straight line from the start level (SFRSD) to the end level (SFRED). The default.
//   TABLE   A piecewise linear shape from a table of up to 32 points (SFRTBL). Each point is a
//           normalized time, 0 to 1 of the ramp duration, and a relative level, 0 to 100 %, where
//           0 % is the start level and 100 % is the end level. Times must not go backwards; two
//           points with the same time give an instant step. If the first point is after time 0 the
//           point (0, 0 %) is added, if the last point is before time 1 the point (1, 100 %) is
//           added, so the ramp always runs from the start level to the end level unless the table
//           sets points at 0 or 1. An empty table gives the linear ramp. A point closer to the one
//           before it than one update period is reached at the nearest update.
//
// A ramp is started by the trigger input (SFRTRG, ACTIVE or INACTIVE edge, active level set with
// STRGL) or by the TFR command. After the trigger delay (SFRDLY, 0 to 10000 mS, timed by TC3) the
// first level is output, the ramp runs for the ramp time, and its last update outputs the standby
// level (SFRSTBY), or holds the end level if the standby is HOLD. A trigger during the delay or
// the ramp restarts the delay.
//
// Fast ramp mode (SFRENA,TRUE) hands the drive output to the ramp: the normal drive setting (SDRV),
// closed loop control and script set_drive() no longer change the output. When the mode is enabled,
// and while waiting for a trigger, the standby level is output (the ramp's first level if the
// standby is HOLD). When the mode is disabled the output returns to the SDRV drive level. When RF
// is turned off a running ramp is stopped and the standby level is output when RF is turned on.
// All levels are limited to MaxDrive (SMDRV). If the power limit (SMPWR) is exceeded during the
// delay or the ramp, the ramp is stopped and the lowest of the start, end and standby levels is
// output.
//
// Each settings change builds a new ramp plan (levels in PWM counts and update numbers for each
// point) in the main loop, into a second buffer. A running ramp keeps the plan it started with,
// the new plan is used from the next trigger. The interrupts only do integer math.
//
// Settings are held in RAM, they are not saved with SAVE. SAVERAMP writes them to ramp.txt on the
// SPI flash file system as the commands that set them (shape, start, end, time, rate, delay,
// standby and table, not the mode enable or the trigger edge), LOADRAMP runs that file. A startup
// file can run LOADRAMP to restore the ramp at power up.
//
// Commands
//   SFRENA,TRUE|FALSE   GFRENA     Fast ramp mode enable
//   SFRSHP,LINEAR|TABLE GFRSHP     Ramp shape
//   SFRSD,<pct>         GFRSD      Start drive level, 0 to 100 %
//   SFRED,<pct>         GFRED      End drive level, 0 to 100 %
//   SFRTM,<mS>          GFRTM      Ramp duration, 0.1 to 10000 mS
//   SFRRATE,<Hz>        GFRRATE    Update rate, 100 to 20000 Hz
//   SFRTBL,t1,p1,...    GFRTBL     Shape table, up to 32 time,level pairs. SFRTBL with no points
//                                  clears the table. GFRTBL returns the points as entered.
//   SFRDLY,<mS>         GFRDLY     Delay from the trigger to the ramp start, 0 to 10000 mS
//   SFRSTBY,<pct>|HOLD  GFRSTBY    Standby drive level, 0 to 100 %, or HOLD to hold the end level
//   SFRTRG,OFF|ACTIVE|INACTIVE  GFRTRG   Trigger input edge that starts a ramp
//   TFR                            Start a ramp now (software trigger)
//   GFRRUN                         TRUE during the delay and the ramp
//   SAVERAMP                       Save the ramp settings to ramp.txt on the flash file system
//   LOADRAMP                       Load the ramp settings from ramp.txt
#include <Arduino.h>
#include "Hardware.h"
#include "RFgenerator.h"
#include "Serial.h"
#include "Errors.h"
#include "DriveRamp.h"
#include "Startup.h"

bool valueUpdate(float *fval, char *cval, float LL, float UL);
bool valueUpdate(bool *bval, char *cval);

// TC3 is clocked from GCLK1, 48 MHz, divided by 16
#define DRAMP_TC_CLOCK   3000000
// Delays longer than one timer period are timed as a first part and then whole chunks
#define DRAMP_DLY_CHUNK  60000      // Timer counts, 20 mS
#define DRAMP_DLY_MIN    30         // Shortest timer period used for a delay part, 10 uS

#define DRAMP_PLAN_POINTS (DRAMP_MAX_POINTS + 2)   // The table plus the added 0 and 1 points

enum DriveRampTrig  { DRAMP_TRIG_OFF, DRAMP_TRIG_ACTIVE, DRAMP_TRIG_INACTIVE };
enum DriveRampShape { DRAMP_LINEAR, DRAMP_TABLE };
enum DriveRampState { DRAMP_IDLE, DRAMP_DELAY, DRAMP_RUN };

// Settings, main loop only
static volatile bool    rampMode   = false;
static uint8_t          shape      = DRAMP_LINEAR;
static float            startPct   = 0.0;
static float            endPct     = 20.0;
static float            rampMs     = 50.0;
static int              rampRate   = 5000;
static float            delayMs    = 0.0;
static float            standbyPct = 0.0;
static bool             standbyHold = true;
static volatile uint8_t trigMode   = DRAMP_TRIG_OFF;
static float            tblT[DRAMP_MAX_POINTS];
static float            tblP[DRAMP_MAX_POINTS];
static int              tblN       = 0;

// A ramp plan, everything the interrupts need, built from the settings by buildPlan()
struct RampPlan
{
  int32_t  n;                             // Points, 2 to DRAMP_PLAN_POINTS
  int32_t  step[DRAMP_PLAN_POINTS];       // Update number of each point, step[0] = 0, step[n-1] = steps
  int32_t  level[DRAMP_PLAN_POINTS];      // Drive level of each point, PWM counts
  int32_t  steps;                         // Updates in the ramp
  uint16_t period;                        // TC3 CC0 for the update rate
  bool     delay;                         // True if there is a trigger delay
  uint16_t dlyFirst;                      // TC3 CC0 for the first part of the delay
  int32_t  dlyChunks;                     // Whole DRAMP_DLY_CHUNK parts after the first part
  bool     hold;                          // Hold the end level after the ramp, else output standby
  int32_t  standby;                       // Standby level, PWM counts
  int32_t  first;                         // The ramp's first level, PWM counts
  int32_t  low;                           // Lowest of start, end and standby, PWM counts
};

static RampPlan           plans[2];
static RampPlan *volatile plan        = &plans[0];   // The plan the ramp uses
static volatile bool      planPending = false;       // The other plan is newer, used from the next start
static float              builtMaxDrive = -1;        // MaxDrive the last plan's levels were limited to

// Ramp state, written by startRamp() and the timer interrupt
static volatile uint8_t rstate    = DRAMP_IDLE;
static volatile int32_t outCounts = 0;      // PWM counts being output by the ramp
static int32_t          rStep, rSeg, dlyLeft, maxCounts;

#ifdef DRAMP_TEST
// Test builds only (-DDRAMP_TEST): micros() at the trigger, the ramp's first level and its end
static volatile uint32_t tTrig = 0, tBegin = 0, tEnd = 0;
#define DRAMP_TIME(v) (v) = micros()
#else
#define DRAMP_TIME(v)
#endif

static inline void tcSyncCtrlb(void) { while (TC3->COUNT16.SYNCBUSY.bit.CTRLB); }

static inline void setPeriod(uint16_t cc)
{
  TC3->COUNT16.CC[0].reg = cc;
  while (TC3->COUNT16.SYNCBUSY.bit.CC0);
}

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

static inline int32_t limitCounts(int32_t c, int32_t lim)
{
  if (c > lim) c = lim;
  if (c < 0) c = 0;
  return c;
}

// Level at update i of plan p, 0 <= i < p->steps, PWM counts. Uses and advances the segment rSeg,
// so calls in one ramp must be in update order starting with rSeg = 0.
static inline int32_t levelAt(const RampPlan *p, int32_t i)
{
  int32_t j = rSeg;
  while ((j < p->n - 2) && (i >= p->step[j + 1])) j++;
  rSeg = j;
  int32_t len = p->step[j + 1] - p->step[j];
  if (len <= 0) return p->level[j + 1];
  int32_t x = (p->level[j + 1] - p->level[j]) * (i - p->step[j]);   // At most PWM_STEPS * 200000, fits
  return p->level[j] + ((x >= 0) ? (x + len / 2) : (x - len / 2)) / len;
}

// Builds a plan from the settings. A running ramp keeps its plan, the new one is used from the next
// start; when idle it is used now, and in ramp mode the standby level is output (unless HOLD).
static void buildPlan(void)
{
  noInterrupts();
  planPending = false;                                     // startRamp() won't swap to it while it is written
  RampPlan *p = (plan == &plans[0]) ? &plans[1] : &plans[0];
  interrupts();

  // Points as normalized time and relative level
  float t[DRAMP_PLAN_POINTS], r[DRAMP_PLAN_POINTS];
  int   n = 0;
  int   tn = (shape == DRAMP_TABLE) ? tblN : 0;
  if ((tn == 0) || (tblT[0] > 0.0)) { t[n] = 0.0; r[n] = 0.0; n++; }
  for (int k = 0; k < tn; k++)      { t[n] = tblT[k]; r[n] = tblP[k]; n++; }
  if ((tn == 0) || (tblT[tn - 1] < 1.0)) { t[n] = 1.0; r[n] = 100.0; n++; }

  int32_t steps = (int32_t)(rampMs * (float)rampRate / 1000.0 + 0.5);
  if (steps < 1) steps = 1;
  float s = limitDrive(startPct);
  float e = limitDrive(endPct);
  for (int k = 0; k < n; k++)
  {
    p->step[k]  = (int32_t)(t[k] * (float)steps + 0.5);
    p->level[k] = driveCounts(s + r[k] * (e - s) / 100.0);
  }
  p->step[0]     = 0;
  p->step[n - 1] = steps;
  p->n           = n;
  p->steps       = steps;
  p->period      = (DRAMP_TC_CLOCK / rampRate) - 1;

  // First level: the last point at update 0
  int k0 = 0;
  while ((k0 < n - 1) && (p->step[k0 + 1] == 0)) k0++;
  p->first = p->level[k0];

  // Trigger delay, a first part then whole chunks, no part shorter than DRAMP_DLY_MIN
  uint32_t ticks = (uint32_t)(delayMs * (float)(DRAMP_TC_CLOCK / 1000) + 0.5);
  p->delay = ticks > 0;
  if (p->delay)
  {
    if (ticks < DRAMP_DLY_MIN) ticks = DRAMP_DLY_MIN;
    uint32_t chunks = ticks / DRAMP_DLY_CHUNK;
    uint32_t rem    = ticks % DRAMP_DLY_CHUNK;
    if ((rem < DRAMP_DLY_MIN) && (chunks > 0)) { rem += DRAMP_DLY_CHUNK; chunks--; }
    p->dlyFirst  = rem - 1;
    p->dlyChunks = chunks;
  }
  else
  {
    p->dlyFirst  = 0;
    p->dlyChunks = 0;
  }

  p->hold     = standbyHold;
  p->standby  = driveCounts(limitDrive(standbyPct));
  int32_t cs  = driveCounts(s), ce = driveCounts(e);
  p->low      = cs < ce ? cs : ce;
  if (!p->hold && (p->standby < p->low)) p->low = p->standby;
  builtMaxDrive = rfgendata.MaxDrive;

  noInterrupts();
  if (rstate == DRAMP_IDLE)
  {
    plan = p;
    if (rampMode && !p->hold)
    {
      outCounts = p->standby;
      if (rfgendata.Enable) setD10pwm(outCounts);
    }
  }
  else planPending = true;
  interrupts();
}

// Outputs the ramp's first level and starts the updates. Interrupt context.
static void beginRun(const RampPlan *p)
{
  rStep  = 0;
  rSeg   = 0;
  int32_t c = limitCounts(levelAt(p, 0), maxCounts);
  outCounts = c;
  setD10pwm(c);
  DRAMP_TIME(tBegin);
  rstate = DRAMP_RUN;
}

// Starts (or restarts) a ramp, with its delay if set. Called from the trigger interrupt, or with
// interrupts disabled.
static void startRamp(void)
{
  if (!rampMode || !rfgendata.Enable) return;
  if (planPending)
  {
    plan = (plan == &plans[0]) ? &plans[1] : &plans[0];
    planPending = false;
  }
  const RampPlan *p = plan;
  DRAMP_TIME(tTrig);
  maxCounts = driveCounts(rfgendata.MaxDrive);
  // Restart the timer from 0, the first delay part or the first update is one period from now
  if (p->delay)
  {
    dlyLeft = p->dlyChunks;
    rstate  = DRAMP_DELAY;
    setPeriod(p->dlyFirst);
  }
  else
  {
    beginRun(p);
    setPeriod(p->period);
  }
  tcSyncCtrlb();
  TC3->COUNT16.CTRLBSET.reg = TC_CTRLBSET_CMD_RETRIGGER;
  tcSyncCtrlb();
  TC3->COUNT16.INTFLAG.reg = TC_INTFLAG_OVF;
  NVIC_ClearPendingIRQ(TC3_IRQn);
}

// Times the delay and outputs the ramp updates. C linkage so it replaces the core's weak TC3_Handler.
extern "C" void TC3_Handler(void)
{
  TC3->COUNT16.INTFLAG.reg = TC_INTFLAG_OVF;
  if ((rstate == DRAMP_IDLE) || !rampMode || !rfgendata.Enable)
  {
    rstate = DRAMP_IDLE;
    stopTimer();
    return;
  }
  const RampPlan *p = plan;
  if (rstate == DRAMP_DELAY)
  {
    // The counter has just restarted from 0, a new period applies to this pass
    if (dlyLeft > 0)
    {
      dlyLeft--;
      setPeriod(DRAMP_DLY_CHUNK - 1);
      return;
    }
    setPeriod(p->period);
    beginRun(p);
    return;
  }
  int32_t i = ++rStep;
  int32_t c;
  if (i >= p->steps)
  {
    c = p->hold ? p->level[p->n - 1] : p->standby;
    rstate = DRAMP_IDLE;
    stopTimer();
    DRAMP_TIME(tEnd);
  }
  else c = levelAt(p, i);
  c = limitCounts(c, maxCounts);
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
  setPeriod((DRAMP_TC_CLOCK / rampRate) - 1);
  TC3->COUNT16.INTENSET.reg = TC_INTENSET_OVF;
  TC3->COUNT16.CTRLA.bit.ENABLE = 1;
  while (TC3->COUNT16.SYNCBUSY.bit.ENABLE);
  stopTimer();                                                    // Enabled but stopped until a ramp starts
  TC3->COUNT16.INTFLAG.reg = TC_INTFLAG_OVF;

  NVIC_DisableIRQ(TC3_IRQn);
  NVIC_ClearPendingIRQ(TC3_IRQn);
  NVIC_SetPriority(TC3_IRQn, 0);                                  // Same as the trigger interrupt
  NVIC_EnableIRQ(TC3_IRQn);

  buildPlan();
  outCounts = plan->hold ? plan->first : plan->standby;
}

bool DriveRampOn(void)        { return rampMode; }
bool DriveRampTriggerOn(void) { return trigMode != DRAMP_TRIG_OFF; }

void DriveRampTriggerEdge(bool active)
{
  uint8_t m = trigMode;
  if (((m == DRAMP_TRIG_ACTIVE) && active) || ((m == DRAMP_TRIG_INACTIVE) && !active)) startRamp();
}

// Rebuilds the plan if MaxDrive has changed. Called from the main loop while in ramp mode.
void DriveRampPoll(void)
{
  if (builtMaxDrive != rfgendata.MaxDrive) buildPlan();
}

// RF off: stops a running ramp, the standby level (or the level reached if HOLD) is output when RF
// is turned on.
void DriveRampStop(void)
{
  noInterrupts();
  rstate = DRAMP_IDLE;
  stopTimer();
  if (!plan->hold) outCounts = plan->standby;
  interrupts();
}

void DriveRampRFon(void)
{
  if (rampMode) setD10pwm(limitCounts(outCounts, driveCounts(rfgendata.MaxDrive)));
}

void DriveRampOverPower(void)
{
  if (!rampMode) return;
  noInterrupts();
  if (rstate != DRAMP_IDLE)
  {
    rstate = DRAMP_IDLE;
    stopTimer();
    outCounts = limitCounts(plan->low, driveCounts(rfgendata.MaxDrive));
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
    buildPlan();                       // Picks up a changed MaxDrive
    noInterrupts();
    outCounts = plan->hold ? plan->first : plan->standby;
    rampMode  = true;
    if (rfgendata.Enable) setD10pwm(outCounts);
    interrupts();
  }
  else if (!b && rampMode)
  {
    noInterrupts();
    rampMode = false;
    rstate   = DRAMP_IDLE;
    stopTimer();
    interrupts();
    if (rfgendata.Enable) setDrive(rfgendata.Drive);
  }
  SendACK;
}
void getDriveRampEnable(void) { SendACKonly; if (!SerialMute) serial->println(rampMode ? "TRUE" : "FALSE"); }

void setDriveRampShape(char *val)
{
  String token = val;
  if (token == "LINEAR")     shape = DRAMP_LINEAR;
  else if (token == "TABLE") shape = DRAMP_TABLE;
  else BADARG;
  buildPlan();
  SendACK;
}
void getDriveRampShape(void) { SendACKonly; if (!SerialMute) serial->println(shape == DRAMP_TABLE ? "TABLE" : "LINEAR"); }

void setDriveRampStart(char *val) { if (valueUpdate(&startPct, val, 0, 100)) { buildPlan(); SendACK; } }
void getDriveRampStart(void)      { SendACKonly; if (!SerialMute) serial->println(startPct); }
void setDriveRampEnd(char *val)   { if (valueUpdate(&endPct, val, 0, 100)) { buildPlan(); SendACK; } }
void getDriveRampEnd(void)        { SendACKonly; if (!SerialMute) serial->println(endPct); }
void setDriveRampTime(char *val)  { if (valueUpdate(&rampMs, val, DRAMP_MIN_TIME, DRAMP_MAX_TIME)) { buildPlan(); SendACK; } }
void getDriveRampTime(void)       { SendACKonly; if (!SerialMute) serial->println(rampMs); }

void setDriveRampRate(char *val)
{
  String token = val;
  int r = token.toInt();
  if ((r < DRAMP_MIN_RATE) || (r > DRAMP_MAX_RATE)) BADARG;
  rampRate = r;            // Used from the next ramp start
  buildPlan();
  SendACK;
}
void getDriveRampRate(void) { SendACKonly; if (!SerialMute) serial->println(rampRate); }

// Reads a whole number or decimal token. False if it is not a number.
static bool tokenFloat(const char *tok, float *v)
{
  char *e;
  *v = strtof(tok, &e);
  return (e != tok) && (*e == 0);
}

// SFRTBL,t1,p1,t2,p2,... up to DRAMP_MAX_POINTS pairs, no pairs clears the table. The whole line
// is checked first, the table is only changed if all of it is valid.
void setDriveRampTable(void)
{
  float t[DRAMP_MAX_POINTS], p[DRAMP_MAX_POINTS];
  int   n = 0;
  char  tok[24];
  while (RB_Next(&RB) == ',')
  {
    float tv, pv;
    if (n >= DRAMP_MAX_POINTS) { flushLine(); BADARG; }
    if (!lineToken(tok, sizeof(tok)) || !tokenFloat(tok, &tv)) { flushLine(); BADARG; }
    if (!lineToken(tok, sizeof(tok)) || !tokenFloat(tok, &pv)) { flushLine(); BADARG; }
    if ((tv < 0.0) || (tv > 1.0) || (pv < 0.0) || (pv > 100.0)) { flushLine(); BADARG; }
    if ((n > 0) && (tv < t[n - 1])) { flushLine(); BADARG; }
    t[n] = tv;
    p[n] = pv;
    n++;
  }
  flushLine();
  for (int k = 0; k < n; k++) { tblT[k] = t[k]; tblP[k] = p[k]; }
  tblN = n;
  buildPlan();
  SendACK;
}

// Prints the table points as entered, t1,p1,t2,p2,...
static void printTable(Print *out)
{
  for (int k = 0; k < tblN; k++)
  {
    if (k > 0) out->print(",");
    out->print(tblT[k], 4);
    out->print(",");
    out->print(tblP[k], 2);
  }
}

// GFRTBL, the table points as entered, t1,p1,t2,p2,... An empty line if there are none.
void getDriveRampTable(void)
{
  SendACKonly;
  if (SerialMute) return;
  printTable(serial);
  serial->println();
}

void setDriveRampDelay(char *val) { if (valueUpdate(&delayMs, val, 0, DRAMP_MAX_DELAY)) { buildPlan(); SendACK; } }
void getDriveRampDelay(void)      { SendACKonly; if (!SerialMute) serial->println(delayMs, 3); }

void setDriveRampStandby(char *val)
{
  String token = val;
  if (token == "HOLD") standbyHold = true;
  else
  {
    if (!valueUpdate(&standbyPct, val, 0, 100)) return;
    standbyHold = false;
  }
  buildPlan();
  SendACK;
}
void getDriveRampStandby(void)
{
  SendACKonly;
  if (SerialMute) return;
  if (standbyHold) serial->println("HOLD");
  else serial->println(standbyPct);
}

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

void getDriveRampRunning(void) { SendACKonly; if (!SerialMute) serial->println(rstate != DRAMP_IDLE ? "TRUE" : "FALSE"); }

#ifdef DRAMP_TEST
// GFROUT, test builds only: state,step,outCounts,tTrig,tBegin,tEnd (state 0 idle, 1 delay, 2 run)
void getDriveRampOut(void)
{
  noInterrupts();
  int32_t  st = rstate, step = rStep, c = outCounts;
  uint32_t a = tTrig, b = tBegin, e = tEnd;
  interrupts();
  SendACKonly;
  if (SerialMute) return;
  char buf[80];
  snprintf(buf, sizeof(buf), "%ld,%ld,%ld,%lu,%lu,%lu", (long)st, (long)step, (long)c,
           (unsigned long)a, (unsigned long)b, (unsigned long)e);
  serial->println(buf);
}
#endif

// Writes the ramp settings as the commands that set them, for ramp.txt
static void writeRampSettings(Print *out)
{
  out->println("# Fast drive ramp settings, written by SAVERAMP");
  out->print("SFRSHP,");  out->println(shape == DRAMP_TABLE ? "TABLE" : "LINEAR");
  out->print("SFRSD,");   out->println(startPct, 3);
  out->print("SFRED,");   out->println(endPct, 3);
  out->print("SFRTM,");   out->println(rampMs, 3);
  out->print("SFRRATE,"); out->println(rampRate);
  out->print("SFRDLY,");  out->println(delayMs, 3);
  out->print("SFRSTBY,");
  if (standbyHold) out->println("HOLD");
  else out->println(standbyPct, 3);
  out->print("SFRTBL");
  if (tblN > 0) out->print(",");
  printTable(out);
  out->println();
}

// SAVERAMP, writes ramp.txt
void saveDriveRamp(void)
{
  int err = WriteCommandFile(DRAMP_FILE, writeRampSettings);
  if (err != 0) ERR(err);
  SendACK;
}

// LOADRAMP, runs ramp.txt. NAKs if the file can't be read or any line in it fails, with the error
// code of the first failed line; the lines that worked are still applied.
void loadDriveRamp(void)
{
  CmdFileStatus st;
  int err = RunCommandFile(DRAMP_FILE, &st);
  if (err != 0) ERR(err);
  if (st.errors > 0) ERR(st.firstErr);
  SendACK;
}
