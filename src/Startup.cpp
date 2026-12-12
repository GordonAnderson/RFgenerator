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
