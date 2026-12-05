// DriveRamp: hardware timed RF drive (PWM) ramp, see src/DriveRamp.cpp
#ifndef DriveRamp_h
#define DriveRamp_h

#include <Arduino.h>

// Ramp limits
#define DRAMP_MIN_RATE     100        // Update rate, Hz
#define DRAMP_MAX_RATE     20000
#define DRAMP_MIN_TIME     0.1        // Ramp duration, mS
#define DRAMP_MAX_TIME     10000.0

void DriveRampInit(void);
bool DriveRampOn(void);                 // True while fast ramp mode is enabled, the ramp owns the drive
bool DriveRampTriggerOn(void);          // True if the trigger input starts the ramp
void DriveRampTriggerEdge(bool active); // Called from the trigger interrupt
void DriveRampRFon(void);               // Called when RF turns on, outputs the held level
void DriveRampStop(void);               // Stops a running ramp, the output holds where it is
void DriveRampOverPower(void);          // Called when the power limit is exceeded

// Host commands
void setDriveRampEnable(char *val);
void getDriveRampEnable(void);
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

#endif
