// Startup: command files on the SPI flash file system.
//
// A command file is a text file of host commands, one per line, as they would be sent over serial,
// for example "SFRSD,10" or "SFRTBL,0.2,50,0.8,90". Blank lines and lines starting with # are
// skipped, spaces at the start and end of a line are removed. Each command runs through the normal
// command table with its reply discarded (RunCommandLine() in RFgenScript.cpp). A line that is
// NAKed, not allowed, or longer than CMDFILE_LINE_MAX is counted as an error and the rest of the
// file still runs.
//
// Files
//   ramp.txt     The fast drive ramp settings, written by SAVERAMP, run by LOADRAMP
//   startup.txt  Run at power up, at the end of setup(), to put the system in its operating mode
//   startup.off  Present when the startup file is turned off with SSTARTUPENA,FALSE
//
// Startup file
//   Run at power up if it exists and is turned on, unless the front panel button is held at power
//   up (then setup() waits for the button to be released, so the release does not turn RF on).
//   For example:
//     LOADRAMP
//     SFRTRG,ACTIVE
//     SFRENA,TRUE
//     DELAY,500
//     SENA,TRUE
//
// Commands
//   STARTUPCLR                     Start a new, empty startup.txt
//   STARTUPADD,<command line>      Add a line to startup.txt, the rest of the line as sent, commas
//                                  included, e.g. STARTUPADD,SFRTRG,ACTIVE. NAKs if the command is
//                                  unknown or not allowed. A line starting with # is a comment.
//   GSTARTUP                       List startup.txt, one line per line, then END
//   SSTARTUPENA,TRUE|FALSE         Turn the startup file on or off without deleting it
//   GSTARTUPENA
//   STARTUPRUN                     Run startup.txt now. NAKs with the first failed line's error code
//   GSTARTUPST                     Result of the last run: state,lines,errors,firstErrLine,firstErr
//                                  state is NONE (not run), RAN, NOFILE, OFF, SKIPPED (button held)
//                                  or NOFS (file system not mounted)
//
// Not allowed in a command file: commands that reset or jump, the interactive calibrations, flash
// writes, and the commands that write or run command files (except LOADRAMP, which one file can
// run; a command file can run one other, CMDFILE_MAX_DEPTH).
#include <Arduino.h>
#include <Adafruit_SPIFlash.h>
#include "RFgenerator.h"
#include "Serial.h"
#include "Errors.h"
#include "Startup.h"

extern FatVolume fatfs;
bool FSmount(void);
int  RunCommandLine(const char *line);
Commands *FindCommand(const char *name);

static int depth = 0;          // Command files being run, nested

static const char *const fileDenied[] =
{
  // Reset or jump
  "RESET", "BLOAD", "GOTO", "ERASEU", "FORMAT",
  // Interactive calibration, these wait for typed input and flush the ring buffer
  "CALBIAS", "CALRFL", "CALCUR",
  // Flash writes
  "SAVE", "SAVEF", "SAVECAL", "SAVERAMP",
  NULL
};

// True if the command at the start of line may not be run from a command file
static bool fileCmdDenied(const char *line)
{
  char   name[24];
  size_t l = strcspn(line, ",");
  if (l >= sizeof(name)) return false;        // Not a valid name, RunCommandLine() rejects it
  memcpy(name, line, l);
  name[l] = 0;
  if (strncmp(name, "STARTUP", 7) == 0) return true;
  if (strncmp(name, "SSTARTUP", 8) == 0) return true;
  for (int i = 0; fileDenied[i] != NULL; i++) if (strcmp(name, fileDenied[i]) == 0) return true;
  return false;
}

// Reads one line from f into buf without the line end. tooLong is set if the line did not fit, the
// rest of it is skipped. False at the end of the file with nothing read.
static bool readLine(File32 &f, char *buf, int max, bool *tooLong)
{
  int  n = 0;
  int  ch;
  bool any = false;
  *tooLong = false;
  while ((ch = f.read()) >= 0)
  {
    any = true;
    if (ch == '\n') break;
    if (ch == '\r') continue;
    if (n < max - 1) buf[n++] = (char)ch;
    else *tooLong = true;
  }
  buf[n] = 0;
  return any;
}

// Removes spaces and tabs at the start and end of s, returns the start
static char *trim(char *s)
{
  while ((*s == ' ') || (*s == '\t')) s++;
  char *e = s + strlen(s);
  while ((e > s) && ((e[-1] == ' ') || (e[-1] == '\t'))) *--e = 0;
  return s;
}

int RunCommandFile(const char *fname, CmdFileStatus *st)
{
  st->lines = st->errors = st->firstErrLine = st->firstErr = 0;
  if (depth >= CMDFILE_MAX_DEPTH) return ERR_NESTINGTOODEEP;
  if (!FSmount()) return ERR_NOSDCARD;
  File32 f = fatfs.open(fname, O_READ);
  if (!f) return ERR_CANTOPENFILE;
  depth++;
  static char lines[CMDFILE_MAX_DEPTH][CMDFILE_LINE_MAX];   // One line buffer per nesting level
  char *buf    = lines[depth - 1];
  int   lineNo = 0;
  bool  tooLong;
  while (readLine(f, buf, CMDFILE_LINE_MAX, &tooLong))
  {
    lineNo++;
    char *line = trim(buf);
    if ((*line == 0) || (*line == '#')) continue;
    st->lines++;
    int err;
    if (tooLong)                  err = ERR_BADARG;
    else if (fileCmdDenied(line)) err = ERR_BADCMD;
    else                          err = RunCommandLine(line);
    if (err != 0)
    {
      st->errors++;
      if (st->firstErrLine == 0) { st->firstErrLine = lineNo; st->firstErr = err; }
    }
  }
  f.close();
  depth--;
  return 0;
}

// Startup file

enum StartupState { SU_NONE, SU_RAN, SU_NOFILE, SU_OFF, SU_SKIPPED, SU_NOFS };
static const char *const stateNames[] = { "NONE", "RAN", "NOFILE", "OFF", "SKIPPED", "NOFS" };

static uint8_t       suState = SU_NONE;
static CmdFileStatus suStatus = { 0, 0, 0, 0 };

// Runs startup.txt and records the result. Returns 0 if it was run, else an error code.
static int runStartup(void)
{
  suStatus = { 0, 0, 0, 0 };
  if (!FSmount()) { suState = SU_NOFS; return ERR_NOSDCARD; }
  if (!fatfs.exists(STARTUP_FILE)) { suState = SU_NOFILE; return ERR_CANTOPENFILE; }
  int err = RunCommandFile(STARTUP_FILE, &suStatus);
  suState = (err == 0) ? SU_RAN : SU_NOFILE;
  return err;
}

void StartupInit(bool bypass)
{
  if (bypass) { suState = SU_SKIPPED; return; }
  if (!FSmount()) { suState = SU_NOFS; return; }
  if (fatfs.exists(STARTUP_OFF_FILE)) { suState = SU_OFF; return; }
  runStartup();
}

// STARTUPCLR
void cmdStartupClear(void)
{
  if (!FSmount()) ERR(ERR_NOSDCARD);
  File32 f = fatfs.open(STARTUP_FILE, O_WRITE | O_CREAT | O_TRUNC);
  if (!f) ERR(ERR_CANTCREATEFILE);
  f.close();
  SendACK;
}

// STARTUPADD,<command line>. Reads the rest of the line as sent, spaces at the start and end
// removed, checks that the command is known and allowed, and adds it to startup.txt.
void cmdStartupAdd(void)
{
  static char line[CMDFILE_LINE_MAX];
  int  n = 0;
  bool tooLong = false;
  if (RB_Next(&RB) != ',') { flushLine(); BADARG; }
  RB_Get(&RB);
  while (true)
  {
    char ch = RB_Next(&RB);
    if ((ch == (char)0xFF) || (ch == '\n') || (ch == ';')) break;
    RB_Get(&RB);
    if (n < CMDFILE_LINE_MAX - 1) line[n++] = ch;
    else tooLong = true;
  }
  line[n] = 0;
  flushLine();
  char *s = trim(line);
  if (tooLong || (*s == 0)) BADARG;
  if (*s != '#')
  {
    char   name[24];
    size_t l = strcspn(s, ",");
    if (l >= sizeof(name)) ERR(ERR_BADCMD);
    memcpy(name, s, l);
    name[l] = 0;
    if ((FindCommand(name) == NULL) || fileCmdDenied(s)) ERR(ERR_BADCMD);
  }
  if (!FSmount()) ERR(ERR_NOSDCARD);
  File32 f = fatfs.open(STARTUP_FILE, O_WRITE | O_CREAT | O_APPEND);
  if (!f) ERR(ERR_CANTCREATEFILE);
  f.println(s);
  bool ok = !f.getWriteError();
  if (!f.close()) ok = false;
  if (!ok) ERR(ERR_CANTCREATEFILE);
  SendACK;
}

// GSTARTUP, lists startup.txt then END
void cmdStartupList(void)
{
  if (!FSmount()) ERR(ERR_NOSDCARD);
  File32 f = fatfs.open(STARTUP_FILE, O_READ);
  if (!f) ERR(ERR_CANTOPENFILE);
  SendACKonly;
  static char line[CMDFILE_LINE_MAX];
  bool tooLong;
  while (readLine(f, line, sizeof(line), &tooLong)) if (!SerialMute) serial->println(line);
  f.close();
  if (!SerialMute) serial->println("END");
}

// SSTARTUPENA,TRUE|FALSE. FALSE creates startup.off, TRUE removes it.
void cmdSetStartupEnable(char *val)
{
  String token = val;
  if ((token != "TRUE") && (token != "FALSE")) BADARG;
  if (!FSmount()) ERR(ERR_NOSDCARD);
  if (token == "TRUE")
  {
    if (fatfs.exists(STARTUP_OFF_FILE) && !fatfs.remove(STARTUP_OFF_FILE)) ERR(ERR_CANTDELETEFILE);
  }
  else
  {
    File32 f = fatfs.open(STARTUP_OFF_FILE, O_WRITE | O_CREAT | O_TRUNC);
    if (!f) ERR(ERR_CANTCREATEFILE);
    f.close();
  }
  SendACK;
}

void cmdGetStartupEnable(void)
{
  if (!FSmount()) ERR(ERR_NOSDCARD);
  SendACKonly;
  if (!SerialMute) serial->println(fatfs.exists(STARTUP_OFF_FILE) ? "FALSE" : "TRUE");
}

// STARTUPRUN, runs startup.txt now (even if it is turned off)
void cmdStartupRun(void)
{
  int err = runStartup();
  if (err != 0) ERR(err);
  if (suStatus.errors > 0) ERR(suStatus.firstErr);
  SendACK;
}

// GSTARTUPST, state,lines,errors,firstErrLine,firstErr
void cmdStartupStatus(void)
{
  SendACKonly;
  if (SerialMute) return;
  serial->print(stateNames[suState]);       serial->print(",");
  serial->print(suStatus.lines);            serial->print(",");
  serial->print(suStatus.errors);           serial->print(",");
  serial->print(suStatus.firstErrLine);     serial->print(",");
  serial->println(suStatus.firstErr);
}

int WriteCommandFile(const char *fname, void (*writer)(Print *out))
{
  if (!FSmount()) return ERR_NOSDCARD;
  File32 f = fatfs.open(fname, O_WRITE | O_CREAT | O_TRUNC);
  if (!f) return ERR_CANTCREATEFILE;
  writer(&f);
  bool ok = !f.getWriteError();
  if (!f.close()) ok = false;
  return ok ? 0 : ERR_CANTCREATEFILE;
}
