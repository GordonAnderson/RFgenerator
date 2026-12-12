// Startup: command files on the SPI flash file system, see src/Startup.cpp
#ifndef Startup_h
#define Startup_h

#include <Arduino.h>

#define CMDFILE_LINE_MAX   640      // Longest line in a command file, a 32 point SFRTBL is about 450
#define CMDFILE_MAX_DEPTH  2        // A command file can run one other (startup.txt runs ramp.txt)

// Result of running a command file
struct CmdFileStatus
{
  int lines;          // Command lines run, blank and comment lines not counted
  int errors;         // Lines that were NAKed, not allowed, or too long
  int firstErrLine;   // File line number of the first error, 0 if none
  int firstErr;       // Error code of the first error
};

// Runs the commands in file fname, one per line. Blank lines and lines starting with # are
// skipped. A failed line is counted in st and the rest of the file still runs. Returns 0 if the
// file was run, else an error code (no file system, can't open the file, nested too deep).
int RunCommandFile(const char *fname, CmdFileStatus *st);

// Writes file fname, replacing it, with the text writer() prints. Returns 0 or an error code.
int WriteCommandFile(const char *fname, void (*writer)(Print *out));

#endif
