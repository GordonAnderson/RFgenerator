// RFgenScript: runs GAACE_Script bytecode scripts on the RF generator. See RFGEN_SCRIPTING_PLAN.md.
//
// Memory is allocated only when scripting is used. A script slot (its VM, code buffer and thread)
// is allocated by the first SCRIPTLOAD or SCRIPTAPPEND to it, and released by SCRIPTFREE. With no
// slot in use scripting costs a few bytes of RAM.
#ifndef RFGENSCRIPT_H_
#define RFGENSCRIPT_H_

#include <stdint.h>

#define SCRIPT_SLOTS         2       // Number of script slots, threads Script0 and Script1
#define SCRIPT_MAX_CODE_LEN  2048    // Payload bytes per slot: 2 byte length, code and string pool
#define SCRIPT_MAX_STEPS     500     // VM steps per run, a script must finish (HALT) within this

// Computes the syscall table hash, call once in setup()
void ScriptInit(void);
// Runs the scripts that are due. Call from loop() after control.run(), never from a thread or a
// command, so a script command never runs in the middle of another command or thread.
void ScriptTask(void);
// True while a script command is executing. ProcessSerial() does nothing while this is true, so
// host commands wait until the script command is finished.
bool ScriptCmdActive(void);

// Trigger started script (STRIGSCRIPT). ScriptTriggerOn() is true while one is set up.
// ScriptTriggerEdge() is called from the trigger interrupt on every input change, active is true if
// the trigger is now active (per STRGL); it only counts the edge, ScriptTask() runs the script.
bool ScriptTriggerOn(void);
void ScriptTriggerEdge(bool active);

// Script command handlers, in CmdArray (Serial.cpp)
void cmdSetTrigScript(char *slot, char *mode);
void cmdGetTrigScript(void);
void cmdScriptLoad(void);
void cmdScriptAppend(void);
void cmdScriptCommit(void);
void cmdScriptLimits(void);
void cmdSyscalls(void);
void cmdScriptStatus(int slot);
void cmdScriptVar(int slot, int var);
void cmdScriptErr(int slot);
void cmdScriptStop(void);
void cmdScriptFree(int slot);
void cmdFreeMem(void);

#endif
