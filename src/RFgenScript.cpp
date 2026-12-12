// RFgenScript: the RF generator runtime for GAACE_Script scripts. See include/RFgenScript.h and
// RFGEN_SCRIPTING_PLAN.md.
//
// Ported from the MIPS runtime (MIPS src/MIPSScript.cpp). The VM core is the pinned copy in
// lib/GAACE_Script. This file replaces GAACE_Script's GAACEScriptRuntime, which needs GAACE_Core's
// command processor, and keeps its command names, arguments and reply formats so the host compiler
// (gsc.py --upload) and the MIPS host app's Device Scripts window work unchanged.
//
// Memory: a slot (VM, 2 KB code buffer and thread, about 2.5 KB) is allocated on its first
// SCRIPTLOAD or SCRIPTAPPEND and released by SCRIPTFREE.
//
// Running: each slot is a thread, Script0 and Script1, started and stopped with STENA (or STHRDENA)
// and timed with STINT (or STHRDINT). The thread only marks the script due; ScriptTask(), called
// from loop() after control.run(), runs it. So a script runs only from the top level of the main
// loop, never inside another thread or a command (the calibration routines call control.run()
// themselves). Each run starts at the top of the script, var variables keep their values between
// runs.
//
// cmd(): a script command runs through ExecuteCommand() with its own arguments and with the output
// captured, so it never touches the host's ring buffer, its partly received command or the command
// processor state. CMDfunctionLine commands read their arguments from the ring buffer; those are
// put at the front of the ring buffer, ahead of any partly received host line, and the host's
// partial token is saved and restored. While a script command runs ProcessSerial() does nothing,
// so a command that calls ProcessSerial() itself cannot run host commands in between.
#include <Arduino.h>
#include <new>
#include <malloc.h>
#include <ThreadController.h>
#include "Hardware.h"
#include "RFgenerator.h"
#include "Serial.h"
#include "Errors.h"
#include "RFgenScript.h"
#include "DriveRamp.h"
#include "GAACEScript.h"

namespace GS = GAACEScript;

extern ThreadController control;
extern char Token[];
extern unsigned char Tptr;
extern bool echoMode;
extern int  ErrorCode;
Commands *FindCommand(const char *name);
void ExecuteCommand(Commands *cmd, int arg1, int arg2, char *args1, char *args2, float farg1);

#define SCRIPT_TOKEN_LEN   20          // MaxToken in Serial.cpp, command and argument token size
#define SCRIPT_LINE_LEN    96          // Longest command line a script can send

// Captures a command's output for a script
class CaptureStream : public Stream
{
public:
  char    buf[72];
  uint8_t len;
  void    clear(void) { len = 0; buf[0] = 0; }
  // The index is read once so the end of the buffer can not be passed even if an interrupt
  // writes in between
  size_t  write(uint8_t c) override
  {
    uint8_t i = len;
    if (i < sizeof(buf) - 2) { buf[i] = c; buf[i + 1] = 0; len = i + 1; }
    return 1;
  }
  using Print::write;
  int  available(void) override { return 0; }
  int  read(void) override { return -1; }
  int  peek(void) override { return -1; }
  void flush(void) override {}
};

// Trigger started script, set with STRIGSCRIPT,<slot>,<mode>. The trigger interrupt counts edges
// that match the mode in trigPending; ScriptTask() runs the slot once per counted edge. The slot's
// timer does not run it while it is the trigger slot. STENA still arms and disarms it.
// Latency: the interrupt saves micros() for each counted edge, ScriptTask() measures from it to
// the start of the run for that edge. GTRIGSCRIPT reports the min, average and max, STRIGSCRIPT
// clears them.
enum TrigScriptMode { TRIG_SCRIPT_OFF, TRIG_SCRIPT_ACTIVE, TRIG_SCRIPT_INACTIVE, TRIG_SCRIPT_BOTH };
#define TRIG_MAX_PENDING  100               // Edges waiting to run, more are counted as missed

static volatile uint8_t  trigMode    = TRIG_SCRIPT_OFF;
static volatile int8_t   trigSlot    = 0;
static volatile uint8_t  trigPending = 0;
static volatile uint32_t trigEdges   = 0;   // Edges that matched the mode
static volatile uint32_t trigMissed  = 0;   // Matching edges dropped because TRIG_MAX_PENDING were waiting
static volatile uint32_t trigTimes[TRIG_MAX_PENDING];   // micros() of each pending edge, oldest at trigTail
static volatile uint8_t  trigHead    = 0;
static volatile uint8_t  trigTail    = 0;
static uint32_t          latRuns     = 0;   // Runs measured
static uint32_t          latMin      = 0;   // uS
static uint32_t          latMax      = 0;   // uS
static uint64_t          latSum      = 0;   // uS

bool ScriptTriggerOn(void) { return trigMode != TRIG_SCRIPT_OFF; }

void ScriptTriggerEdge(bool active)
{
  uint8_t m = trigMode;
  if (m == TRIG_SCRIPT_OFF) return;
  if ((m == TRIG_SCRIPT_BOTH) || ((m == TRIG_SCRIPT_ACTIVE) && active) || ((m == TRIG_SCRIPT_INACTIVE) && !active))
  {
    trigEdges++;
    if (trigPending < TRIG_MAX_PENDING)
    {
      trigPending++;
      trigTimes[trigHead] = micros();
      trigHead = (trigHead + 1) % TRIG_MAX_PENDING;
    }
    else trigMissed++;
  }
}

// One script slot: the VM, its code buffer and the thread that schedules it
class ScriptSlot : public Thread
{
public:
  GS::VM     vm;
  uint8_t    code[SCRIPT_MAX_CODE_LEN];   // [codeLen:u16][code][pool], as sent by SCRIPTLOAD
  uint16_t   codeLen     = 0;
  uint16_t   totalLen    = 0;             // Bytes used in code[]
  bool       loaded      = false;
  bool       pending     = false;         // Due to run, set by the thread, cleared by ScriptTask
  uint32_t   syscallHash = 0;             // Table hash the script was compiled against, 0 = unchecked
  GS::Status lastStatus  = GS::VM_OK;
  uint32_t   nakCount    = 0;             // Script commands that were NAKed
  int        lastErr     = 0;             // Error code of the last NAKed command
  char       lastNak[24] = "";            // The last NAKed command line
  bool       isTrigSlot  = false;           // Run by trigger edges, not by the timer
  void run() override
  {
    runned();
    if (loaded && !vm.paused && !isTrigSlot) pending = true;
  }
  void setRunTime(unsigned long ms) { runTime = ms; }
};

static ScriptSlot   *slots[SCRIPT_SLOTS];
static int8_t        curSlot   = -1;      // Slot whose VM is running
static bool          cmdActive = false;   // A script command is executing
static CaptureStream capture;
static uint32_t      tableHash = 0;

bool ScriptCmdActive(void) { return cmdActive; }

// Commands a script may not call: they block, wait for typed input, reset or jump, wear the
// flash if called every tick, re-initialise the SPI flash, talk to the Ethernet adapter, change
// how the host's replies behave, or are the script commands themselves (also every name starting
// SCRIPT or GSCRIPT, see scriptCmdDenied). Check this list when adding a command to CmdArray.
static const char *const deniedCmds[] =
{
  // Reset or jump
  "RESET", "BLOAD", "GOTO", "ERASEU", "FORMAT",
  // Interactive calibration, these wait for typed input and flush the ring buffer
  "CALBIAS", "CALRFL", "CALCUR",
  // Blocking
  "DELAY",
  // Flash writes (wear if called every tick) and SPI flash file system access
  "SAVE", "SAVEF", "SAVECAL", "LOADF", "LOADCAL", "SAVERAMP", "LOADRAMP",
  "STARTUPCLR", "STARTUPADD", "GSTARTUP", "SSTARTUPENA", "GSTARTUPENA", "STARTUPRUN",
  // Ethernet adapter configuration and test
  "ENTEST", "SEIP", "SESNIP", "SEPORT", "SEGATE",
  // Host connection behavior, and the long command list
  "MUTE", "ECHO", "GCMDS",
  // Scripting
  "GSYSCALLS", "GFREEMEM",
  NULL
};

static bool scriptCmdDenied(const char *name)
{
  if (strncmp(name, "SCRIPT", 6) == 0) return true;
  if (strncmp(name, "GSCRIPT", 7) == 0) return true;
  for (int i = 0; deniedCmds[i] != NULL; i++) if (strcmp(name, deniedCmds[i]) == 0) return true;
  return false;
}

// Runs a CMDfunctionLine command. Its arguments (argText, ",a,b" or "") and a newline are put at the
// front of the ring buffer, the function reads them, and anything it left is removed. The host's
// partly received data stays behind them untouched, and its partial token is restored.
static bool runLineCommand(Commands *c, const char *argText)
{
  int len = strlen(argText) + 1;
  if (RB.Count + len > RB_BUF_SIZE - 16) return false;
  char          savedToken[SCRIPT_TOKEN_LEN];
  unsigned char savedTptr = Tptr;
  memcpy(savedToken, Token, SCRIPT_TOKEN_LEN);
  Tptr = 0;
  int h = RB.Head;
  for (int i = len - 1; i >= 0; i--)
  {
    h = (h == 0) ? RB_BUF_SIZE - 1 : h - 1;
    RB.Buffer[h] = (i == len - 1) ? '\n' : argText[i];
  }
  int start = h;
  RB.Head = h;
  RB.Count += len;
  RB.Commands++;
  c->pointers.funcVoid();
  int used = RB.Head - start;
  if (used < 0) used += RB_BUF_SIZE;
  for (int i = used; i < len; i++) RB_Get(&RB);
  memcpy(Token, savedToken, SCRIPT_TOKEN_LEN);
  Tptr = savedTptr;
  return true;
}

// Executes command c with argText (",arg,arg" or "") for a script, as ProcessCommand would, with the
// output in capture.buf. Returns the command's error code (0 if it set none), or ERR_BADARG if the
// arguments do not match the command. The host's serial port, mute, echo and error code are kept.
static int execCommand(Commands *c, const char *argText)
{
  int   arg1 = 0, arg2 = 0, count = 0;
  float farg1 = 0;
  char  s1[SCRIPT_TOKEN_LEN] = "", s2[SCRIPT_TOKEN_LEN] = "";

  capture.clear();
  if (c->Type == CMDlongStr) return ERR_BADCMD;
  if (c->Type != CMDfunctionLine)
  {
    // Split the arguments, the same way ProcessCommand's PCarg1 to PCarg3 states do
    const char *q = argText;
    while (*q == ',')
    {
      q++;
      const char *e = strchr(q, ',');
      size_t l = e ? (size_t)(e - q) : strlen(q);
      char tok[SCRIPT_TOKEN_LEN];
      if (l > SCRIPT_TOKEN_LEN - 1) l = SCRIPT_TOKEN_LEN - 1;
      memcpy(tok, q, l);
      tok[l] = 0;
      if (count == 0) { sscanf(tok, "%d", &arg1); sscanf(tok, "%s", s1); sscanf(tok, "%f", &farg1); }
      else if (count == 1) { sscanf(tok, "%d", &arg2); sscanf(tok, "%s", s2); }
      else if (count == 2) { sscanf(tok, "%f", &farg1); }
      count++;
      q = e ? e : q + strlen(q);
    }
    if (count != c->NumArgs) return ERR_BADARG;
    // A script has no strings, so a bool set takes 1 or 0
    if ((c->Type == CMDbool) && (c->NumArgs == 1))
    {
      if (strcmp(s1, "1") == 0) strcpy(s1, "TRUE");
      else if (strcmp(s1, "0") == 0) strcpy(s1, "FALSE");
    }
  }
  Stream     *savedSerial = serial;
  bool        savedMute   = SerialMute;
  bool        savedEcho   = echoMode;
  int         savedErr    = ErrorCode;
  char       *savedAck    = SelectedACKonlyString;
  serial     = &capture;
  SerialMute = false;
  echoMode   = false;
  ErrorCode  = 0;
  cmdActive  = true;
  int err = 0;
  if (c->Type == CMDfunctionLine) { if (!runLineCommand(c, argText)) err = ERR_INTERNAL; }
  else ExecuteCommand(c, arg1, arg2, s1, s2, farg1);
  if (err == 0) err = ErrorCode;
  cmdActive  = false;
  serial     = savedSerial;
  SerialMute = savedMute;
  echoMode   = savedEcho;
  ErrorCode  = savedErr;
  SelectedACKonlyString = savedAck;
  return err;
}

// Runs one command line from text, "NAME" or "NAME,arg,...", as if the host had sent it, with the
// reply discarded. Used by the command files (Startup.cpp), never while a script command runs.
// Returns 0 if the command was ACKed, else its error code (ERR_BADCMD for an unknown command).
int RunCommandLine(const char *line)
{
  char        name[SCRIPT_TOKEN_LEN];
  const char *a = strchr(line, ',');
  size_t      l = a ? (size_t)(a - line) : strlen(line);
  if ((l == 0) || (l >= sizeof(name))) return ERR_BADCMD;
  memcpy(name, line, l);
  name[l] = 0;
  Commands *c = FindCommand(name);
  if (c == NULL) return ERR_BADCMD;
  int err = execCommand(c, a ? a : "");
  if ((err == 0) && (strchr(capture.buf, 0x15) != NULL)) err = ERR_BADARG;   // NAKed without an error code
  return err;
}

// True if s, after spaces, is word followed by the end or a non alphanumeric character
static bool replyIsWord(const char *s, const char *word)
{
  while (*s == ' ' || *s == '\t') s++;
  for (; *word != 0; s++, word++) if (toupper((unsigned char)*s) != *word) return false;
  return !isalnum((unsigned char)*s);
}

// Converts the captured reply the way GAACE_Script's cmd() does: ACK and a number gives the number,
// a bare ACK gives 1, TRUE/FALSE give 1/0, a NAK or no reply gives 0. For wantFloat the result is a
// float32 bit pattern. acked is set false for a NAK or no reply.
static int32_t parseReply(bool wantFloat, bool *acked)
{
  const char *r = capture.buf;
  while (*r && *r != 0x06 && *r != 0x15) r++;
  *acked = (*r == 0x06);
  if (!*acked) return 0;
  const char *v = r + 1;
  while (*v == ' ' || *v == '\t') v++;
  int boolVal = -1;
  if ((*v == 0) || (*v == '\r') || (*v == '\n')) boolVal = 1;
  else if (replyIsWord(r + 1, "TRUE")) boolVal = 1;
  else if (replyIsWord(r + 1, "FALSE")) boolVal = 0;
  if (wantFloat)
  {
    float   f = (boolVal >= 0) ? (float)boolVal : (float)atof(v);
    int32_t bits;
    memcpy(&bits, &f, sizeof(bits));
    return bits;
  }
  if (boolVal >= 0) return boolVal;
  return (int32_t)atoi(v);
}

static void noteNak(const char *name, const char *argText, int err)
{
  if ((curSlot < 0) || (slots[curSlot] == NULL)) return;
  ScriptSlot *s = slots[curSlot];
  s->nakCount++;
  s->lastErr = err;
  snprintf(s->lastNak, sizeof(s->lastNak), "%s%s", name, argText);
}

// Runs command c (found by name if c is NULL) for the running script and returns its reply as cmd()
// or cmdf() would
static int32_t scriptCommand(Commands *c, const char *name, const char *argText, bool wantFloat)
{
  if (scriptCmdDenied(name)) { noteNak(name, argText, ERR_BADCMD); return 0; }
  if (c == NULL) c = FindCommand(name);
  if (c == NULL) { noteNak(name, argText, ERR_BADCMD); return 0; }
  int     err = execCommand(c, argText);
  bool    acked;
  int32_t result = parseReply(wantFloat, &acked);
  if (!acked) noteNak(name, argText, err);
  return result;
}

// The cmd() / cmdf() bridge. A script cannot pass strings, so the name may carry fixed leading
// arguments, for example cmd("SRLY,1,CLOSE") sends SRLY,1,CLOSE and cmd("STRIG,GATE") sends
// STRIG,GATE.
static int32_t cmdBridge(const char *name, int32_t *args, uint8_t argc, bool wantFloat, uint16_t floatMask)
{
  char line[SCRIPT_LINE_LEN];
  int  len = snprintf(line, sizeof(line), "%s", name);
  for (uint8_t i = 0; (i < argc) && (len < (int)sizeof(line) - 1); i++)
  {
    if ((i < 16) && (floatMask & (1u << i)))
    {
      float f;
      memcpy(&f, &args[i], sizeof(f));
      len += snprintf(line + len, sizeof(line) - len, ",%.7g", (double)f);
    }
    else len += snprintf(line + len, sizeof(line) - len, ",%d", (int)args[i]);
  }
  if (len >= (int)sizeof(line)) len = sizeof(line) - 1;
  char cmdName[SCRIPT_TOKEN_LEN];
  const char *comma = strchr(line, ',');
  size_t n = comma ? (size_t)(comma - line) : strlen(line);
  if ((n == 0) || (n >= sizeof(cmdName))) { noteNak(line, "", ERR_BADCMD); return 0; }
  memcpy(cmdName, line, n);
  cmdName[n] = 0;
  return scriptCommand(NULL, cmdName, comma ? comma : "", wantFloat);
}

// Syscalls

// Syscall arguments carry no type, so an int value (set_drive(50)) arrives as an int bit pattern.
// A real setting is never a denormal or NaN, so a float exponent of all zeros or all ones means an
// int: ints from -8388608 to 8388607 all fall there.
static float argFloat(int32_t bits)
{
  uint32_t exponent = ((uint32_t)bits >> 23) & 0xFF;
  if ((exponent == 0) || (exponent == 0xFF)) return (float)bits;
  float v;
  memcpy(&v, &bits, sizeof(v));
  return v;
}

static int32_t retFloat(float f)
{
  int32_t bits;
  memcpy(&bits, &f, sizeof(bits));
  return bits;
}

static int32_t sys_millis(int32_t *args, uint8_t argc)    { return (int32_t)millis(); }
static int32_t sys_rf_vp(int32_t *args, uint8_t argc)     { return retFloat(RFvoltageP); }
static int32_t sys_rf_vn(int32_t *args, uint8_t argc)     { return retFloat(RFvoltageN); }
static int32_t sys_drive_v(int32_t *args, uint8_t argc)   { return retFloat(DriveVolt); }
static int32_t sys_drive_i(int32_t *args, uint8_t argc)   { return retFloat(DriveCurrent); }
static int32_t sys_power(int32_t *args, uint8_t argc)     { return retFloat(Power); }
static int32_t sys_get_drive(int32_t *args, uint8_t argc) { return retFloat(rfgendata.Drive); }

// Sets the drive, 0 to 100 percent, limited to MaxDrive. Returns 1 if set, 0 if out of range.
// When RF is on the drive output is written now, not at the next 25 mS Update(), so a script can
// ramp the drive quickly. In closed loop mode the control loop also changes the drive.
static int32_t sys_set_drive(int32_t *args, uint8_t argc)
{
  float v = argFloat(args[0]);
  if ((v < 0) || (v > 100)) { noteNak("set_drive", "", ERR_BADARG); return 0; }
  if (v > rfgendata.MaxDrive) v = rfgendata.MaxDrive;
  rfgendata.Drive = v;
  if (rfgendata.Enable && !DriveRampOn()) setDrive(v);   // The fast drive ramp owns the output
  return 1;
}

// Sets the bias voltage through SBIAS, so it has the same range check and output update. Returns 1
// if set, 0 if NAKed.
static int32_t sys_set_bias(int32_t *args, uint8_t argc)
{
  static Commands *c = NULL;
  if (c == NULL) c = FindCommand("SBIAS");
  char argText[24];
  snprintf(argText, sizeof(argText), ",%.7g", (double)argFloat(args[0]));
  return scriptCommand(c, "SBIAS", argText, false);
}

static int32_t sys_rf_enabled(int32_t *args, uint8_t argc) { return rfgendata.Enable ? 1 : 0; }

// The trigger input pin level, 0 or 1. With TRIGINVERTED builds the input buffer inverts the signal.
static int32_t sys_trig_read(int32_t *args, uint8_t argc) { return (digitalRead(TRIG) == HIGH) ? 1 : 0; }

// 1 if the trigger is active, using the active level set with STRGL (as gate mode and STRIGSCRIPT do)
static int32_t sys_trig_active(int32_t *args, uint8_t argc)
{
  int pin = digitalRead(TRIG);
  return (((pin == LOW) && (rfgendata.triggerLevel == ACTIVE_HIGH)) || ((pin == HIGH) && (rfgendata.triggerLevel == ACTIVE_LOW))) ? 1 : 0;
}

// Prints SCRIPT<slot>,<value> to the host
static int32_t sys_print_int(int32_t *args, uint8_t argc)
{
  if (SerialMute) return 0;
  char buf[32];
  sprintf(buf, "SCRIPT%d,%ld", (int)curSlot, (long)args[0]);
  serial->println(buf);
  return 0;
}

static int32_t sys_print_float(int32_t *args, uint8_t argc)
{
  if (SerialMute) return 0;
  float f;
  memcpy(&f, &args[0], sizeof(f));
  char buf[40];
  sprintf(buf, "SCRIPT%d,%.7g", (int)curSlot, (double)f);
  serial->println(buf);
  return 0;
}

// The syscall table, the same in every build variant. A syscall's id is its index, append new ones
// at the end only: inserting, removing or reordering changes the table hash and scripts compiled
// before are refused.
static const GS::SyscallDesc syscallTable[] =
{
  {"millis",      sys_millis,      0, false},   // 0  mS since power up
  {"rf_vp",       sys_rf_vp,       0, true },   // 1  RF+ level, volts
  {"rf_vn",       sys_rf_vn,       0, true },   // 2  RF- level, volts (0 in SINGLEENDED builds)
  {"drive_v",     sys_drive_v,     0, true },   // 3  driver voltage, volts
  {"drive_i",     sys_drive_i,     0, true },   // 4  driver current, amps
  {"power",       sys_power,       0, true },   // 5  driver power, watts
  {"get_drive",   sys_get_drive,   0, true },   // 6  drive, percent
  {"set_drive",   sys_set_drive,   1, false},   // 7  set drive, percent 0 to 100. 1 if set
  {"set_bias",    sys_set_bias,    1, false},   // 8  set bias, volts. 1 if set
  {"rf_enabled",  sys_rf_enabled,  0, false},   // 9  1 if RF is on
  {"trig_read",   sys_trig_read,   0, false},   // 10 trigger input pin level, 0 or 1
  {"print_int",   sys_print_int,   1, false},   // 11 print SCRIPT<slot>,<int> to the host
  {"print_float", sys_print_float, 1, false},   // 12 print SCRIPT<slot>,<float> to the host
  {"trig_active", sys_trig_active, 0, false},   // 13 1 if the trigger is active (per STRGL)
};
#define NUM_SYSCALLS ((uint8_t)(sizeof(syscallTable) / sizeof(syscallTable[0])))

// Slot memory

static ScriptSlot *allocSlot(int i)
{
  if (slots[i] != NULL) return slots[i];
  void *mem = malloc(sizeof(ScriptSlot));
  if (mem == NULL) return NULL;
  ScriptSlot *s = new (mem) ScriptSlot();
  char name[10];
  sprintf(name, "Script%d", i);
  s->setName(name);
  s->setInterval(1000);
  s->enabled = false;
  s->isTrigSlot = (trigMode != TRIG_SCRIPT_OFF) && (trigSlot == i);
  GS::vmSetCmdBridge(s->vm, cmdBridge);
  for (uint8_t k = 0; k < NUM_SYSCALLS; k++) GS::vmRegisterSyscall(s->vm, syscallTable[k].fn);
  if (!control.add(s))
  {
    s->~ScriptSlot();
    free(mem);
    return NULL;
  }
  slots[i] = s;
  return s;
}

static void freeSlot(int i)
{
  if (slots[i] == NULL) return;
  ScriptSlot *s = slots[i];
  slots[i] = NULL;
  control.remove(s);
  s->~ScriptSlot();
  free(s);
}

// Validates the [codeLen][code][pool] payload in code[0..totalLen) and readies the VM. Leaves the
// slot stopped, it is started with STENA.
static bool finalizeSlot(ScriptSlot *s, int totalLen, uint32_t hash)
{
  if ((totalLen < 2) || (totalLen > SCRIPT_MAX_CODE_LEN)) return false;
  uint16_t codeLen = (uint16_t)(s->code[0] | (s->code[1] << 8));
  if (codeLen > totalLen - 2) return false;
  s->codeLen  = codeLen;
  s->totalLen = totalLen;
  GS::vmInit(s->vm, s->code + 2, codeLen);
  GS::vmSetPool(s->vm, s->code + 2 + codeLen, totalLen - 2 - codeLen);
  s->syscallHash = hash;
  s->loaded      = true;
  s->enabled     = false;
  s->pending     = false;
  s->setNextRunTime(millis());            // Runs as soon as it is enabled
  s->lastStatus  = GS::VM_OK;
  s->nakCount    = 0;
  s->lastErr     = 0;
  s->lastNak[0]  = 0;
  return true;
}

// Runs the scripts that are due, see the file header
void ScriptTask(void)
{
  // A trigger started script runs once per counted edge, one edge per pass so the main loop keeps
  // running. Edges that arrive while the slot is empty or disarmed are dropped, so arming it later
  // does not replay old edges.
  bool     trigTimed = false;
  uint32_t trigTime  = 0;
  if ((trigMode != TRIG_SCRIPT_OFF) && (trigPending > 0))
  {
    ScriptSlot *s = slots[trigSlot];
    noInterrupts();
    if ((s != NULL) && s->loaded && s->enabled && !s->vm.paused)
    {
      trigPending--;
      trigTime  = trigTimes[trigTail];
      trigTail  = (trigTail + 1) % TRIG_MAX_PENDING;
      trigTimed = true;
      s->pending = true;
    }
    else
    {
      trigPending = 0;
      trigTail    = trigHead;
    }
    interrupts();
  }
  for (int i = 0; i < SCRIPT_SLOTS; i++)
  {
    ScriptSlot *s = slots[i];
    if ((s == NULL) || !s->pending) continue;
    s->pending = false;
    if (!s->loaded || !s->enabled) continue;
    curSlot = i;
    if (trigTimed && (i == trigSlot))
    {
      uint32_t lat = micros() - trigTime;
      if ((latRuns == 0) || (lat < latMin)) latMin = lat;
      if (lat > latMax) latMax = lat;
      latSum += lat;
      latRuns++;
      trigTimed = false;
    }
    unsigned long t0 = millis();
    s->vm.pc = 0;
    s->vm.sp = 0;
    s->lastStatus = GS::vmRun(s->vm, SCRIPT_MAX_STEPS);
    s->setRunTime(millis() - t0);
    curSlot = -1;
  }
}

// Command line argument readers for the CMDfunctionLine commands. ProcessCommand leaves the comma
// after the command name in the ring buffer. flushLine() and lineToken() are in Serial.cpp.

// Reads ",<int>". False if it is missing or not a whole number.
static bool lineInt(int *v)
{
  char t[SCRIPT_TOKEN_LEN];
  if (!lineToken(t, sizeof(t))) return false;
  char *e;
  long  x = strtol(t, &e, 10);
  if ((e == t) || (*e != 0)) return false;
  *v = (int)x;
  return true;
}

static int hexValue(char ch)
{
  if ((ch >= '0') && (ch <= '9')) return ch - '0';
  if ((ch >= 'A') && (ch <= 'F')) return ch - 'A' + 10;
  if ((ch >= 'a') && (ch <= 'f')) return ch - 'a' + 10;
  return -1;
}

// Reads ",<hex>" directly from the ring buffer, it can be longer than a token, and decodes it into
// dst. Returns the number of bytes, or -1 if it is missing, has an odd length or a bad character,
// or is over max bytes.
static int lineHex(uint8_t *dst, int max)
{
  if (RB_Next(&RB) != ',') return -1;
  RB_Get(&RB);
  int  n = 0, nib = -1;
  bool ok = true;
  while (true)
  {
    char ch = RB_Next(&RB);
    if ((ch == (char)0xFF) || (ch == ',') || (ch == '\n') || (ch == ';')) break;
    RB_Get(&RB);
    int v = hexValue(ch);
    if (v < 0) { ok = false; continue; }
    if (nib < 0) { nib = v; continue; }
    if (n < max) dst[n] = (uint8_t)((nib << 4) | v);
    else ok = false;
    n++;
    nib = -1;
  }
  if ((nib >= 0) || (n == 0)) ok = false;
  return ok ? n : -1;
}

// Reads the optional ",<hash>" (8 hex digits). With none hash is 0 (unchecked). False if it is
// malformed or does not match this firmware's syscall table.
static bool lineHash(uint32_t *hash)
{
  *hash = 0;
  if (RB_Next(&RB) != ',') return true;
  char t[SCRIPT_TOKEN_LEN];
  if (!lineToken(t, sizeof(t))) return false;
  char *e;
  unsigned long v = strtoul(t, &e, 16);
  if ((e == t) || (*e != 0) || (strlen(t) > 8) || (v == 0)) return false;
  if ((uint32_t)v != tableHash) return false;
  *hash = (uint32_t)v;
  return true;
}

static bool validSlot(int slot) { return (slot >= 0) && (slot < SCRIPT_SLOTS); }

// Command handlers

// SCRIPTLOAD,<slot>,<hex>[,<hash>]
void cmdScriptLoad(void)
{
  int slot;
  if (!lineInt(&slot) || !validSlot(slot)) { flushLine(); BADARG; }
  bool isNew = (slots[slot] == NULL);
  ScriptSlot *s = allocSlot(slot);
  if (s == NULL) { flushLine(); ERR(ERR_CANTALLOCATE); }
  s->loaded  = false;
  s->pending = false;
  int n = lineHex(s->code, SCRIPT_MAX_CODE_LEN);
  uint32_t hash;
  bool hashOK = (n > 0) && lineHash(&hash);
  flushLine();
  if (!hashOK || !finalizeSlot(s, n, hash))
  {
    if (isNew) freeSlot(slot);
    BADARG;
  }
  SendACK;
}

// SCRIPTAPPEND,<slot>,<offset>,<hexchunk>
void cmdScriptAppend(void)
{
  int slot, offset;
  if (!lineInt(&slot) || !validSlot(slot)) { flushLine(); BADARG; }
  if (!lineInt(&offset) || (offset < 0) || (offset >= SCRIPT_MAX_CODE_LEN)) { flushLine(); BADARG; }
  ScriptSlot *s = allocSlot(slot);
  if (s == NULL) { flushLine(); ERR(ERR_CANTALLOCATE); }
  s->loaded  = false;
  s->pending = false;
  int n = lineHex(s->code + offset, SCRIPT_MAX_CODE_LEN - offset);
  flushLine();
  if (n <= 0) BADARG;
  SendACK;
}

// SCRIPTCOMMIT,<slot>,<totalLen>[,<hash>]
void cmdScriptCommit(void)
{
  int slot, totalLen;
  uint32_t hash;
  if (!lineInt(&slot) || !validSlot(slot)) { flushLine(); BADARG; }
  if (!lineInt(&totalLen) || !lineHash(&hash)) { flushLine(); BADARG; }
  flushLine();
  if (slots[slot] == NULL) BADARG;
  if (!finalizeSlot(slots[slot], totalLen, hash)) BADARG;
  SendACK;
}

// GSCRIPTLIMITS, slots,maxCodeLen,stackSize,varSlots,maxSyscalls
void cmdScriptLimits(void)
{
  char buf[40];
  SendACKonly;
  if (SerialMute) return;
  sprintf(buf, "%d,%d,%d,%d,%d", SCRIPT_SLOTS, SCRIPT_MAX_CODE_LEN, GS::STACK_SIZE, GS::VAR_SLOTS, GS::MAX_SYSCALLS);
  serial->println(buf);
}

// GSYSCALLS, count,hash then index,name,argc,int|float per syscall
void cmdSyscalls(void)
{
  char buf[48];
  SendACKonly;
  if (SerialMute) return;
  sprintf(buf, "%d,%08lX", NUM_SYSCALLS, (unsigned long)tableHash);
  serial->println(buf);
  for (int i = 0; i < NUM_SYSCALLS; i++)
  {
    sprintf(buf, "%d,%s,%d,%s", i, syscallTable[i].name, syscallTable[i].argc, syscallTable[i].returnsFloat ? "float" : "int");
    serial->println(buf);
  }
}

// GSCRIPTST,<slot>, loaded(TRUE|FALSE),lastStatus
void cmdScriptStatus(int slot)
{
  if (!validSlot(slot)) BADARG;
  ScriptSlot *s = slots[slot];
  SendACKonly;
  if (SerialMute) return;
  serial->print(((s != NULL) && s->loaded) ? "TRUE," : "FALSE,");
  serial->println((s != NULL) ? (int)s->lastStatus : 0);
}

// GSCRIPTVAR,<slot>,<var>, a variable as int,float
void cmdScriptVar(int slot, int var)
{
  if (!validSlot(slot) || (slots[slot] == NULL) || (var < 0) || (var >= GS::VAR_SLOTS)) BADARG;
  int32_t bits = slots[slot]->vm.vars[var];
  float   f;
  memcpy(&f, &bits, sizeof(f));
  char buf[48];
  sprintf(buf, "%ld,%.7g", (long)bits, (double)f);
  SendACKonly;
  if (!SerialMute) serial->println(buf);
}

// GSCRIPTERR,<slot>, NAKed command count,last error code,last NAKed command
void cmdScriptErr(int slot)
{
  if (!validSlot(slot)) BADARG;
  ScriptSlot *s = slots[slot];
  char buf[48];
  if (s == NULL) strcpy(buf, "0,0,");
  else sprintf(buf, "%lu,%d,%s", (unsigned long)s->nakCount, s->lastErr, s->lastNak);
  SendACKonly;
  if (!SerialMute) serial->println(buf);
}

// SCRIPTSTOP, stops every script
void cmdScriptStop(void)
{
  for (int i = 0; i < SCRIPT_SLOTS; i++)
  {
    if (slots[i] == NULL) continue;
    slots[i]->enabled = false;
    slots[i]->pending = false;
  }
  SendACK;
}

// SCRIPTFREE,<slot>, stops the script and releases the slot's memory
void cmdScriptFree(int slot)
{
  if (!validSlot(slot)) BADARG;
  freeSlot(slot);
  SendACK;
}

static bool slotFromString(const char *str, int *slot)
{
  char *e;
  long  v = strtol(str, &e, 10);
  if ((e == str) || (*e != 0) || !validSlot((int)v)) return false;
  *slot = (int)v;
  return true;
}

static const char *const trigModeNames[] = {"OFF", "ACTIVE", "INACTIVE", "BOTH"};

// STRIGSCRIPT,<slot>,ACTIVE|INACTIVE|BOTH|OFF. Runs the slot's script once on each trigger edge
// that matches: ACTIVE when the trigger becomes active, INACTIVE when it becomes inactive (active
// level set with STRGL), BOTH on every change. OFF returns the slot to its timer. Only one slot can
// be trigger started; setting another moves it. The slot is armed and disarmed with STENA.
void cmdSetTrigScript(char *slotStr, char *modeStr)
{
  int slot, mode = -1;
  if (!slotFromString(slotStr, &slot)) BADARG;
  for (int i = 0; i < 4; i++) if (strcasecmp(modeStr, trigModeNames[i]) == 0) mode = i;
  if (mode < 0) BADARG;
  noInterrupts();
  trigMode    = TRIG_SCRIPT_OFF;
  trigSlot    = slot;
  trigPending = 0;
  trigEdges   = 0;
  trigMissed  = 0;
  trigHead    = 0;
  trigTail    = 0;
  latRuns     = 0;
  latMin      = 0;
  latMax      = 0;
  latSum      = 0;
  for (int i = 0; i < SCRIPT_SLOTS; i++)
  {
    if (slots[i] == NULL) continue;
    slots[i]->isTrigSlot = (mode != TRIG_SCRIPT_OFF) && (i == slot);
    if (slots[i]->isTrigSlot) slots[i]->pending = false;
  }
  trigMode    = mode;
  interrupts();
  updateTrigInterrupt();
  SendACK;
}

// GTRIGSCRIPT, returns <slot>,<mode>,<edges>,<missed>,<runs>,<min>,<avg>,<max>. runs is the number
// of trigger runs measured, min, avg and max are the latency from the trigger edge to the start of
// the script run in uS, 0 when nothing has been measured. STRIGSCRIPT clears them.
void cmdGetTrigScript(void)
{
  char buf[96];
  uint32_t avg = (latRuns > 0) ? (uint32_t)(latSum / latRuns) : 0;
  sprintf(buf, "%d,%s,%lu,%lu,%lu,%lu,%lu,%lu", (int)trigSlot, trigModeNames[trigMode], (unsigned long)trigEdges,
          (unsigned long)trigMissed, (unsigned long)latRuns, (unsigned long)latMin, (unsigned long)avg, (unsigned long)latMax);
  SendACKonly;
  if (!SerialMute) serial->println(buf);
}

// GFREEMEM, free RAM in bytes: the space between the heap and the stack plus the freed blocks
// inside the heap (memory released by SCRIPTFREE returns there)
extern "C" char *sbrk(int incr);
void cmdFreeMem(void)
{
  char top;
  struct mallinfo mi = mallinfo();
  int free = (int)(&top - sbrk(0)) + (int)mi.fordblks;
  SendACKonly;
  if (!SerialMute) serial->println(free);
}

void ScriptInit(void)
{
  tableHash = GS::syscallTableHash(syscallTable, NUM_SYSCALLS);
}
