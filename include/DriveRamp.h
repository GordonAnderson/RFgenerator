// DriveRamp: hardware timed RF drive (PWM) ramp, see src/DriveRamp.cpp
#ifndef DriveRamp_h
#define DriveRamp_h

#include <Arduino.h>

// Ramp limits
#define DRAMP_MIN_RATE     100        // Update rate, Hz
#define DRAMP_MAX_RATE     20000
#define DRAMP_MIN_TIME     0.1        // Ramp duration, mS
#define DRAMP_MAX_TIME     10000.0
#define DRAMP_MAX_DELAY    10000.0    // Trigger delay, mS
#define DRAMP_MAX_POINTS   32         // Shape table points
#define DRAMP_FILE         "ramp.txt" // Ramp settings file, SAVERAMP / LOADRAMP

void DriveRampInit(void);
bool DriveRampOn(void);                 // True while fast ramp mode is enabled, the ramp owns the drive
bool DriveRampTriggerOn(void);          // True if the trigger input starts the ramp
void DriveRampTriggerEdge(bool active); // Called from the trigger interrupt
void DriveRampRFon(void);               // Called when RF turns on, outputs the held level
void DriveRampStop(void);               // RF off: stops a running ramp, standby is output at RF on
void DriveRampOverPower(void);          // Called when the power limit is exceeded
void DriveRampPoll(void);               // Called from the main loop in ramp mode, follows MaxDrive changes

// Host commands
void setDriveRampEnable(char *val);
void getDriveRampEnable(void);
void setDriveRampShape(char *val);
void getDriveRampShape(void);
void setDriveRampTable(void);           // CMDfunctionLine, reads its own arguments
void getDriveRampTable(void);
void setDriveRampDelay(char *val);
void getDriveRampDelay(void);
void setDriveRampStandby(char *val);
void getDriveRampStandby(void);
void setDriveRampStart(char *val);
void getDriveRampStart(void);
void setDriveRampEnd(char *val);
void getDriveRampEnd(void);
void setDriveRampTime(char *val);
void getDriveRampTime(void);
void setDriveRampRate(char *val);
void getDriveRampRate(void);
void setDriveRampTrigger(char *val);
void getDriveRampTrigger(void);
void triggerDriveRamp(void);
void getDriveRampRunning(void);
void saveDriveRamp(void);
void loadDriveRamp(void);
#ifdef DRAMP_TEST
void getDriveRampOut(void);
#endif

#endif
