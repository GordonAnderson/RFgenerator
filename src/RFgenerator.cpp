#include <Arduino.h>
#include <variant.h>
#include <wiring_private.h>
#include "SERCOM.h"
#include <Thread.h>
#include <ThreadController.h>
#include <Adafruit_DotStar.h>
#include <arduino-timer.h>
#include "si5351.h"

#include <Wire.h>
#include <SPI.h>
#include "Hardware.h"
#include "RFgenerator.h"
#include "ethernet.h"
#include "Errors.h"
#include "Serial.h"
#include "Button.h"
#include <Adafruit_SPIFlash.h>
#include <FlashStorage.h>
#include <FlashAsEEPROM.h>
#include <SerialBuffer.h>
#include "FS7140.h"
#include "RFgenScript.h"
#include "DriveRamp.h"
#include "Startup.h"


#include "wiring_private.h"

//
// Gordon Anderson
//
// The RFgenerator hardware uses an Adafruit ItsyBitsy M4 processor. The RF generator is a standalone
// RF driver with both USB and ethernet interfaces. The system has the following features:
// Relay details:
//  Gen2 has 4 relays
//    K1,K2 on RF+ coil's side
//    K3,K4 on RF- coil's side
//  1.) LED indicators:
//      - RED    = RF on
//      - Yellow = status
//                 flash when tuning
//                 fast flash when limit exceeded
//  2.) Push button control
//      - Push once short, RF on or off
//      - Push and hold = tune
//  3.) External serial port interface, USB virtual com port
//  4.) RF level lookup table
//  5.) Gate input, TTL
//  6.) Assignable
//  7.) Power and drive limits
//
// Rev 2 RF generator main board updates:
//  - Uses si5351 PLL
//  - Has 4 total relays to allow symmetrical inductance switching
//  - Bias supply used to control the RF level FET
//  - Supports DC bias external input or RF common mode drive input
//  - Software updates:
//    - Add gate input with level control
//    - Add RF ramp capability, ramp on trigger input edge, pos or neg
//      ramp using bias, ramp up or down, definable ramp rate
//      Could calibrate the bias to RF level. Do this after level calibration.
//      Calibrate bias to FET voltage output
//    - Support fast RF off, change frequency, adds latency
//    - Design details:
//        - Calibrate bias to gate drive voltage, use bias command as is
//        - Make lookup table from bias to RF level, RF+,RF-,RF for average
//        - RF level mode using FET driver
//        - Closed loop mode using bias to RF level. 
//        - Automatically control drive to set FET voltage above bias level by a few volts
//          may want to servo this parameter
//        - Ramp parameters
//            Ramp time in mS
//            RF start level
//            RF stop level
//        - Initially just ramp the bias value from its current setting to the 
//          given value. In this case you don't even indicate direction. Here are
//          initial commands:
//            SGENA,POS | NEG | OFF
//            GGENA
//            SRTRG,POS | NEG | OFF
//            GRTRG
//            SRV,voltage
//            GRV
//            SRTIME,time   // Ramp time in mS, 100 maximum
//            GRTIME
//            This is the fast off option and quenches the RF my changing the drive freq,
//            this does add latency
//            SFOENA,TRUE | FALSE, frequency
//            GFOENA
//            This command will stop the osc and set drive to 0 when gating, adds latency
//            SQUIET,TRUE | FALSE
//            GQUIET
//          Note; when disabled, after ramping is complete, turn off the oscillator and 
//          return drive to 0 if in quiet mode.
//          When enabled, turn on osc, turn on drive, set bias value to values when gated off.
//
//  August 8, 2024
//      - Add command to turn off the oscillator
//      - Calibrate the Bias to voltage at the driver, after the drive voltage control FET
//      - Calibrate Bias voltage to RF level?
//      - To define a ramp range we need the start and stop RF levels and we need to map them to
//        their respective Bias voltages. RF drive voltage must exceed Bias voltage
//      - The ramping function in the RF generator
//        - Set Drive
//        - Set start Bias
//        - Set end Bias
//        - Calculate step value
//        - Start via command or after trigger with a delay
//        - On trigger set to start Bias and after delay start ramping
//      - In a script in MIPS host app that talks to both generators
//        - System setup/calibration
//          - Set main RF drive to 0
//          - Set Bias on aux RF to 0
//          - Set aux RF drive to 100 percent
//          - Set Bias to 5V and measure RF level on main RF
//          - Set Bias to 10V and measure RF level on main RF
//          - Calculate Bias voltage to RF level
//          - Set Bias to high RF ramp level
//          - Calculate required drive %
//          - Set up the aux RF parameters
// August 11,2024
//    - Change default cal values for BIAS when building RFGEN2, done
//    - Look for bug in auto tune, fixed I think!
//    - Allow changing auto tune frequency limits, done
//    - Add tune status command, done
//    - Set BIAS in tune for RFGEN2, done
//    - Fix gate function using gate global variable
//      - Not sure how to use this
//    - Hardware update
//      - fix divider on FET gate
//      - Add filter cap (100pF) to bias amp, remove ref filter cap
//      - Add pull up on the trigger input signal to fet faster response
//
//  Version history:
//    Version 1.0, April 25, 2022
//      - Original version
//    Version 1.1, May 5, 2022
//      - Lowered low freq limit to 400KHz
//    Version 1.2, April 27, 2023
//      - Improved startup
//    Version 1.3, Aug 21, 2023
//      - Improved startup, it was locking up trying to turn off the PLL with no power on the chip
//    Version 1.4, Apr 24, 2025
//      - Added trigger gate option to gen 1 RF generator
//    Version 1.5, May 20, 2025
//      - Added support for PWL ramp
//      - Fixed bug in LOADCAL, it was saving!
//    Version 1.6, July 18, 2025
//      - Added quench logic and compile mode
//      - Added compile switch for trigger inverter
//      - Set DAC to high current mode
//    Version 1.7, July 19, 2025
//      - Added support for continuous DMA of bias value. Require USEDMA command to enable
//    Version 1.8, Aug 18, 2026
//      - Fixed bugs related to BIAS voltage updating, this bug was due to the 
//        updates performed for the other firmware variants.
//      - Fixed bug in the USEDMA command, it was not updating the bias value when the command was issued.
//    Version 1.9, Nov 18, 2026
//      - Added filtering to the RF level readback in PWL mode
//      - PWL lookup no longer divides by zero on duplicate ADC table values
//      - PWL lookup clamps extrapolated values below the first point to 0
//      - Closed loop control is suspended if a PWL table has less than 2 points
//      - CALRFL forces open loop mode and stops tuning during calibration
//      - CALCUR rejects degenerate calibration points (equal currents or ADC values)
//      - CALBIAS restores the bias output when done, and on RFGEN2 restores the drive
//    Version 1.10, Dec 4, 2026
//      - Added GAACE_Script scripting, see RFGEN_SCRIPTING_PLAN.md and src/RFgenScript.cpp
//        - 2 script slots, threads Script0 and Script1, memory allocated on first load
//        - Commands SCRIPTLOAD, SCRIPTAPPEND, SCRIPTCOMMIT, GSCRIPTLIMITS, GSYSCALLS, GSCRIPTST,
//          GSCRIPTVAR, GSCRIPTERR, SCRIPTSTOP, SCRIPTFREE, GFREEMEM
//        - cmd()/cmdf() run RF generator commands from a script, with a deny list for commands
//          that block, wait for input, reset, write flash or change the host connection
//        - 14 syscalls: millis, rf_vp, rf_vn, drive_v, drive_i, power, get_drive, set_drive,
//          set_bias, rf_enabled, trig_read, print_int, print_float, trig_active
//        - set_drive writes the drive output immediately when RF is on, for fast drive ramps
//        - STRIGSCRIPT / GTRIGSCRIPT: run one slot's script on trigger input edges, ACTIVE,
//          INACTIVE or BOTH. Gate mode and the script share one trigger interrupt handler
//        - Scripts are held in RAM only, no save, restore or autorun yet
//      - Added thread commands STHRDINT, STENA, GTENA, STINT, GTINT. STHRDENA and STENA accept
//        1/0 and reply with a full ACK
//      - Fixed executeRamp (RFGEN2), it returned with interrupts disabled for a single stage ramp
//      - Added scripts/drive_ramp.gs, a trigger started RF drive ramp
//    Version 1.11, Dec 5, 2026
//      - Added the fast drive ramp, see src/DriveRamp.cpp. A linear drive (PWM) ramp from a start
//        to an end level over a set time, updated by timer TC3 at 100 Hz to 20 kHz (default 5 kHz),
//        independent of the main loop and the scripting system. Started by a trigger input edge or
//        by command. While enabled it owns the drive output.
//        - Commands SFRENA, GFRENA, SFRSD, GFRSD, SFRED, GFRED, SFRTM, GFRTM, SFRRATE, GFRRATE,
//          SFRTRG, GFRTRG, TFR, GFRRUN
//        - Settings are held in RAM only, not saved
//    Version 1.12, Dec 5, 2026
//      - Fixed the drive % scaling. The drive PWM period was 601 counts but drive % was scaled to
//        999 counts, so the output reached 100% duty cycle at a setting of about 60% and a setting
//        of X% gave about 1.66 * X% duty cycle. Drive % now gives that duty cycle, 0 to 100%.
//      - Increased the drive PWM resolution from 601 to 2400 steps (0.042%), TCC0 now clocked at
//        120MHz, PWM stays at 50kHz. Applies to SDRV, closed loop control, scripts and the fast ramp.
//      - The drive PWM output now starts at 0% at power up, it was briefly 100%
//      - FIELD UPDATE NOTE: drive % settings from earlier versions give a lower output with this
//        version. To get the same output multiply old values by 1.664 (old values of about 60% and
//        above were all 100%). Check saved Drive (SDRV) and MaxDrive (SMDRV), the closed loop
//        gain, fast ramp start and end levels, and set_drive() values in scripts.
//      - GTRIGSCRIPT also returns the trigger started script latency, from the trigger edge to the
//        start of the script run: <slot>,<mode>,<edges>,<missed>,<runs>,<min>,<avg>,<max>, in uS.
//        STRIGSCRIPT clears it.
//    Version 1.13, Dec 11, 2026
//      - Fast drive ramp shapes, see src/DriveRamp.cpp. SFRSHP,LINEAR|TABLE; LINEAR is unchanged.
//        TABLE uses a piecewise linear table of up to 32 points (SFRTBL/GFRTBL), each a normalized
//        time (0 to 1) and a level relative to the start and end levels (0 to 100 %). Points at
//        time 0 and 1 are added when not entered. The ramp plan is built in the main loop, the
//        timer interrupt only does integer math.
//      - Fast ramp trigger delay, SFRDLY/GFRDLY, 0 to 10000 mS, timed by TC3, for both shapes
//      - Fast ramp standby level, SFRSTBY/GFRSTBY, output when the mode is enabled, while waiting
//        for a trigger and at the end of the ramp, or HOLD to hold the end level as before. RF off
//        during a ramp now returns to the standby level at RF on. The ramp follows SMDRV changes.
//      - SAVERAMP / LOADRAMP save and load the ramp settings (not SFRENA or SFRTRG) as commands in
//        ramp.txt on the SPI flash file system
//      - Startup file, see src/Startup.cpp. startup.txt holds host commands run at the end of
//        setup(), e.g. LOADRAMP, SFRTRG,ACTIVE, SFRENA,TRUE, SENA,TRUE. Holding the front panel
//        button at power up skips it. Commands STARTUPCLR, STARTUPADD, GSTARTUP, SSTARTUPENA,
//        GSTARTUPENA, STARTUPRUN, GSTARTUPST
//      - FSsetup() mounts the file system once, the messages are unchanged
//
// Coil details for first unit:
//   - Form 0.5"
//   - 16 gauge magnet wire
//   - 1st long section 2.5"
//   - All remaining sections (4 total) 0.55" long
//   - Monitor caps are 1500pF
//   - With two BNC shorting caps for 750pF across coil
//       - no relays 1.76MHz
//       - Relay 1          = 1.9MHz
//       - Relays 1 & 2     = 2.1MHz
//       - Relays 1 & 2 & 3 = 2.21MHz

// PLL is not stable below 250,000Hz
#define MinFreq    400000
#define MaxFreq    5000000

float   currentBias = 0;
bool    dmaDAC = false;

void myAnalogWriteDMA(int cnts)
{
  constantDacValue = cnts;
}

void myAnalogWrite(int cnts)
{
  while (DAC->SYNCBUSY.bit.DATA0);
	DAC->DATA[0].reg = cnts;
  while (DAC->SYNCBUSY.bit.DATA0);
}  

void (*myAnalogWriteFunction)(int) = myAnalogWrite;

#define writeBIAS  myAnalogWriteFunction(Value2Counts(currentBias,&rfgendata.DCbias));

const char   Version[] PROGMEM = "MIPS RF Generator Version 1.13, Dec 11, 2026";
RFgenData   rfgendata;

RFgenData Rev_1_rfgendata = {
                            sizeof(RFgenData),"RFgen",1,
                            false,
                            0x58,
                            1026000,0,500,0,0,false,false,
                            0.005,
                            60,25,
                            A1,.6184,-156.32,
                            A2,.6184,-156.32,
                            A3,118.29,0,
                            A4,138.5,430,
                            #ifdef RFGEN2
                            A0,36.72,1992.22,
                            #else
                            A0,36.76,1955.88,
                            #endif
                            true,
                            9,164,206,334,403,452,494,542,585,630,894,4,23,57,98,138,184,224,266,306,894,
                            9,164,206,334,403,452,494,542,585,630,894,4,23,57,98,138,184,224,266,306,894,
                            5,0,2,1,2,RAMP_TRIG_OFF,
                            TRIG_OFF,ACTIVE_HIGH,
                            SIGNATURE
                          };

// Ramp parameters
#define RAMPLOOPTIME  0.0010
int   rampLoops,rampLoops2;
float rampStepSize,rampStepSize2;

// System variables
State state;
float RFvoltageP = 0;
float RFvoltageN = 0;
float DriveVolt = 0;
float DriveCurrent = 0;
float Power = 0;

auto timer = timer_create_default();

// Auto tune parameters
bool TuneRequest   = false;
bool RetuneRequest = false;
bool Tuning        = false;
bool TuneReport    = false;

int  MaxTuneFreq = MaxFreq;
int  MinTuneFreq = MinFreq;
// Tune states
#define TUNE_SCAN_DOWN 1
#define TUNE_SCAN_UP 2

#define MaxNumDown 5
#define MAXSTEP    100000

Button functionPin;

// for flashTransport definition
#include "FlashFS/flash_config.h"
Adafruit_SPIFlash flash(&flashTransport);
// file system object from SdFat
FatVolume fatfs;
File32 file;

// Reserve a portion of flash memory to store configuration
// Note: the area of flash memory reserved is cleared every time
// the sketch is uploaded on the board.
FlashStorage(flash_rfgendata, RFgenData);

// ThreadController that will control all threads
ThreadController control = ThreadController();
//Threads
Thread SystemThread = Thread();

// Returns false if the RF level readback can't be trusted, i.e. PWL mode is
// selected but a table has fewer than 2 points (PWLlookup returns 0). Closed
// loop control is suspended in this case, otherwise it would drive to MaxDrive.
bool RFlevelValid(void)
{
  if(!rfgendata.UsePWL) return true;
  if(rfgendata.PWLcal[0].num < 2) return false;
  #ifndef SINGLEENDED
  if(rfgendata.PWLcal[1].num < 2) return false;
  #endif
  return true;
}

void Control(void)
{
  // In fast drive ramp mode the ramp owns the drive output, only the power limit is checked
  if(DriveRampOn())
  {
    DriveRampPoll();
    if(Power > rfgendata.MaxPower) DriveRampOverPower();
    return;
  }
  if((rfgendata.Mode) && (rfgendata.Enable) && RFlevelValid())
  {
    // Here if in closed loop control mode.
    #ifdef SINGLEENDED
    float error = rfgendata.Setpoint - RFvoltageP;
    #else
    float error = rfgendata.Setpoint - (RFvoltageP + RFvoltageN)/2;
    #endif
    rfgendata.Drive += error * rfgendata.Gain;
    if(rfgendata.Drive < 0) rfgendata.Drive=0;
  }
  // Limit testing
  if(rfgendata.Drive > rfgendata.MaxDrive) rfgendata.Drive = rfgendata.MaxDrive;
  if(Power > rfgendata.MaxPower) rfgendata.Drive -= 0.1;
  if(rfgendata.Drive < 0) rfgendata.Drive = 0;
}

// This function is called at 40 Hz
void Update(void)
{
  float val;

// Update all changes
  if((state.Enable != rfgendata.Enable) || (state.update))
  {
    state.Enable = rfgendata.Enable;
    if(rfgendata.Enable)
    {
      setFrequency(rfgendata.Freq);
      delay(100);
      if(DriveRampOn()) DriveRampRFon();
      else setDrive(rfgendata.Drive);
      #ifdef RFGEN2
      currentBias = rfgendata.Bias;
      writeBIAS;
      #endif
    }
    else
    {
      DriveRampStop();
      setDrive(0);
      delay(100);
      #ifdef RFGEN2
      currentBias = 0;
      writeBIAS;
      #else
      FS7140setup(rfgendata.TWIadd,rfgendata.Freq,true);
      #endif
    }
  }
  if((state.Freq != rfgendata.Freq) || (state.update))
  {
    state.Freq = rfgendata.Freq;
    if(rfgendata.Enable) setFrequency(rfgendata.Freq);
  }
  if((state.Drive != rfgendata.Drive) || (state.update))
  {
    state.Drive = rfgendata.Drive;
    if(rfgendata.Enable && !DriveRampOn()) setDrive(rfgendata.Drive);
  }
  if((state.Setpoint != rfgendata.Setpoint) || (state.update))
  {
    state.Setpoint = rfgendata.Setpoint;
  }
  if((state.Mode != rfgendata.Mode) || (state.update))
  {
    state.Mode = rfgendata.Mode;
  }
  if((state.Gate != rfgendata.Gate) || (state.update))
  {
    state.Gate = rfgendata.Gate;
    if(rfgendata.Gate) digitalWrite(RFDISABLE,HIGH);
    else digitalWrite(RFDISABLE,LOW);
  }
  state.update = false;
// Read the ADC values and convert
  if(!rfgendata.UsePWL)
  {
    val = ReadADCchannel(rfgendata.RFlevelP);
    RFvoltageP = (1.0 - FILTER) * RFvoltageP + FILTER * val;
    val = ReadADCchannel(rfgendata.RFlevelN);
    RFvoltageN = (1.0 - FILTER) * RFvoltageN + FILTER * val;  
  }
  else
  {
    val = PWLlookup(0,GetADCvalue(rfgendata.RFlevelP.Chan,20));
    RFvoltageP = (1.0 - FILTER) * RFvoltageP + FILTER * val;
    val = PWLlookup(1,GetADCvalue(rfgendata.RFlevelN.Chan,20));
    RFvoltageN = (1.0 - FILTER) * RFvoltageN + FILTER * val;
  }
  #ifdef SINGLEENDED
  RFvoltageN = 0;
  #endif
  val = ReadADCchannel(rfgendata.DriveV);
  DriveVolt = (1.0 - FILTER) * DriveVolt + FILTER * val;
  val = ReadADCchannel(rfgendata.DriveI);
  if(!rfgendata.Enable) val = 0;
  DriveCurrent = (1.0 - FILTER) * DriveCurrent + FILTER * val;
//  Power = DriveVolt * DriveCurrent;
  Power = 24 * DriveCurrent;
// Control functions
  RFdriver_tune();
  Control();
// Check limits and apply
  if(rfgendata.Drive > rfgendata.MaxDrive) rfgendata.Drive = rfgendata.MaxDrive;
}

bool RFonLED(void *)
{
  // If tuning then flash the LED
  // If RF on turn on the LED
  // If RF off turn off the LED
  //timer.at(500, RFonLED);
  if(rfgendata.Enable) digitalWrite(RFON,LOW);
  else digitalWrite(RFON,HIGH);
  return true;
}

bool StatusLED(void *)
{
  if(Tuning)
  {
    if(digitalRead(STATUS_LT) == HIGH) digitalWrite(STATUS_LT,LOW);
    else digitalWrite(STATUS_LT,HIGH);
    return true;
  }
  digitalWrite(STATUS_LT,HIGH);
  return true;
}

void configureRelays(void)
{
   #ifndef QUENCH
   if((rfgendata.Relay & 0x01) != 0) digitalWrite(RLY1, HIGH);
   else digitalWrite(RLY1, LOW);
   #endif
   if((rfgendata.Relay & 0x02) != 0) digitalWrite(RLY2, HIGH);
   else digitalWrite(RLY2, LOW);
   if((rfgendata.Relay & 0x04) != 0) digitalWrite(RLY3, HIGH);
   else digitalWrite(RLY3, LOW);
   #ifdef RFGEN2
   if((rfgendata.Relay & 0x08) != 0) digitalWrite(RLY4, HIGH);
   else digitalWrite(RLY4, LOW);
   #endif
}

void bootloader(void)
{
  __disable_irq();
 	//THESE MUST MATCH THE BOOTLOADER
	#define DOUBLE_TAP_MAGIC 			      0xf01669efUL
	#define BOOT_DOUBLE_TAP_ADDRESS     (HSRAM_ADDR + HSRAM_SIZE - 4)

	unsigned long *a = (unsigned long *)BOOT_DOUBLE_TAP_ADDRESS;
	*a = DOUBLE_TAP_MAGIC;
	//NVMCTRL->ADDR.reg  = APP_START;
	//NVMCTRL->CTRLB.reg = NVMCTRL_CTRLB_CMD_EB | NVMCTRL_CTRLB_CMDEX_KEY;
	
	// Reset the device
	NVIC_SystemReset() ;

	while (true);
}


// Functions supporting Circuit Python file system (CPFS). This is used to save
// the configuration and calibration data to the SPI flash filesystem.
// Provides non volatile storage of setup data.
static bool fsMounted = false;
bool FSsetup(void)
{
  // Mounted once, a remount could disturb a command file that is open (Startup.cpp)
  if (fsMounted)
  {
    serial->println("Flash chip initialized!");
    serial->println("Mounted filesystem!");
    return true;
  }
  // Init external flash
  if (!flash.begin()) serial->println("Error, failed to initialize flash chip!");
  else
  {
    serial->println("Flash chip initialized!");
    if(!fatfs.begin(&flash)) serial->println("Failed to mount filesystem!");
    else
    {
      serial->println("Mounted filesystem!");
      fsMounted = true;
      return true;
    }
  }
  return false;
}
// Mounts the file system if it is not mounted, without messages. For the command files.
bool FSmount(void)
{
  if (fsMounted) return true;
  if (!flash.begin()) return false;
  if (!fatfs.begin(&flash)) return false;
  fsMounted = true;
  return true;
}
void saveDefaults(void)
{
  if(!FSsetup()) return;
  if((file = fatfs.open("default.dat",O_WRITE | O_CREAT))==0) serial->println("Can't create default.dat!");
  else
  {
    size_t num = file.write((void *)&rfgendata,sizeof(RFgenData));
    file.close();
    serial->print("default.dat written, number of bytes = ");
    serial->println(num);
  }
}
void loadDefaults(void)
{
  RFgenData h;

  if(!FSsetup()) return;
  if((file = fatfs.open("default.dat",O_READ))==0) serial->println("Can't open default.dat!");
  else
  {
    size_t num = file.read((void *)&h,sizeof(RFgenData));
    file.close();
    if((num != sizeof(RFgenData)) || (h.Signature != SIGNATURE))
    {
      serial->println("Error reading default.dat file!");
      return;
    }
    rfgendata = h;
    serial->print("default.dat read, number of bytes = ");
    serial->println(num);
  }
}
void saveCalibrations(void)
{
  if(!FSsetup()) return;
  if((file = fatfs.open("cal.dat",O_WRITE | O_CREAT))==0) serial->println("Can't create cal.dat!");
  else
  {
    size_t num = file.write((void *)&rfgendata.RFlevelP,sizeof(ADCchan));
    num += file.write((void *)&rfgendata.RFlevelN,sizeof(ADCchan));
    num += file.write((void *)&rfgendata.DriveV,sizeof(ADCchan));
    num += file.write((void *)&rfgendata.DriveI,sizeof(ADCchan));
    num += file.write((void *)&rfgendata.DCbias,sizeof(DACchan));
    num += file.write((void *)rfgendata.PWLcal,sizeof(PWLcalibration) * 2);
    file.close();
    serial->print("cal.dat written, number of bytes = ");
    serial->println(num);
  }
}
void loadCalibrations(void)
{
  if(!FSsetup()) return;
  if((file = fatfs.open("cal.dat",O_READ))==0) serial->println("Can't open cal.dat!");
  else
  {
    size_t num = file.read((void *)&rfgendata.RFlevelP,sizeof(ADCchan));
    num += file.read((void *)&rfgendata.RFlevelN,sizeof(ADCchan));
    num += file.read((void *)&rfgendata.DriveV,sizeof(ADCchan));
    num += file.read((void *)&rfgendata.DriveI,sizeof(ADCchan));
    num += file.read((void *)&rfgendata.DCbias,sizeof(DACchan));
    num += file.read((void *)rfgendata.PWLcal,sizeof(PWLcalibration) * 2);
    file.close();
    serial->print("cal.dat read, number of bytes = ");
    serial->println(num);
  }
}
// End of CPFS

void setup() 
{
  setupD10pwm();
  setD10pwm(0);
  pinMode(PWRON,INPUT);
  if(digitalRead(PWRON) == LOW)
  {
    while(digitalRead(PWRON) == LOW) delay(100);
    delay(100);
    Software_Reset();
  }
  
//  while analogRead(SUPPLYV)
  // Turn off all the relays
  digitalWrite(RLY1,LOW);
  pinMode(RLY1,OUTPUT);
  digitalWrite(RLY2,LOW);
  pinMode(RLY2,OUTPUT);
  digitalWrite(RLY3,LOW);
  pinMode(RLY3,OUTPUT);
  #ifdef RFGEN2
  digitalWrite(RLY4,LOW);
  pinMode(RLY4,OUTPUT);
  #endif
  digitalWrite(RFDISABLE,LOW);
  pinMode(RFDISABLE,OUTPUT);
  pinMode(TRIG,INPUT_PULLUP);
   // Read the flash config contents and test the signature
  rfgendata = flash_rfgendata.read();
  if(rfgendata.Signature != SIGNATURE) rfgendata = Rev_1_rfgendata;
  // Init serial communications
  configureRelays();
  SerialInit();
  Serial1.begin(115200); // external RS232 port
  // Init the TWI interface
  Wire.begin();
  #ifdef RFGEN2
  Wire.setClock(400000);
  #endif
  // Init the driver timer
  setupD10pwm();
  // Init the DIO
  // This disables the  drive
  // This disables the RF
  analogReadResolution(12);
  analogWriteResolution(12);
  currentBias = rfgendata.Bias;
  analogWrite(rfgendata.DCbias.Chan,Value2Counts(currentBias,&rfgendata.DCbias));
  writeBIAS;
  // Put DAC is high current mode
	while (DAC->SYNCBUSY.bit.ENABLE || DAC->SYNCBUSY.bit.SWRST);
	DAC->CTRLA.bit.ENABLE = 0;     // disable DAC
	while (DAC->SYNCBUSY.bit.ENABLE || DAC->SYNCBUSY.bit.SWRST);
  DAC->DACCTRL[0].bit.CCTRL = 1;
 	while (DAC->SYNCBUSY.bit.ENABLE || DAC->SYNCBUSY.bit.SWRST);
	DAC->CTRLA.bit.ENABLE = 1;     // enable DAC
	while (DAC->SYNCBUSY.bit.ENABLE || DAC->SYNCBUSY.bit.SWRST);
  writeBIAS;
  // Configure Threads
  SystemThread.setName((char *)"Update");
  SystemThread.onRun(Update);
  SystemThread.setInterval(25);
  // Add threads to the controller
  control.add(&SystemThread);
   // Set the drive
  setDrive(0);
 // Set the frequency
  setFrequency(rfgendata.Freq);
  state.update = true; // force full update.
  functionPin.begin(PB);
  // Start connect status LED
  pinMode(PB,INPUT_PULLUP);
  // Front panel button held at power up skips the startup file (Startup.cpp). Held means low for
  // all of 20 mS.
  delay(1);
  bool startupBypass = true;
  for(int i = 0; i < 20; i++)
  {
    if(digitalRead(PB) == HIGH) startupBypass = false;
    delay(1);
  }
  pinMode(RFON,OUTPUT);
  digitalWrite(RFON,HIGH);
  pinMode(STATUS_LT,OUTPUT);
  digitalWrite(STATUS_LT,HIGH);
  timer.every(500, RFonLED);
  timer.every(500, StatusLED);
  rfgendata.Enable=false;
  functionPin.released();
  writeBIAS;
  delay(4000);
  Ethernet_init();
  ScriptInit();
  DriveRampInit();
  // If the button was held at power up wait for its release, so loop() does not see the release
  // as a press (RF on/off or tune), then fill the debounce history with released
  if(startupBypass)
  {
    while(digitalRead(PB) == LOW) delay(10);
    delay(50);
    for(int i = 0; i < 16; i++) functionPin.up();
  }
  StartupInit(startupBypass);
}

// This function process all the serial IO and commands
void ProcessSerial(bool scan)
{
  // A script command is running, it owns serial (the capture stream). Host input waits in the
  // UART and USB buffers until it is finished.
  if (ScriptCmdActive()) return;
  // Put serial received characters in the input ring buffer
  if (Serial.available() > 0)
  {
    serial = &Serial;
    PutCh(Serial.read());
  }
  if (Serial1.available() > 0)
  {
    serial = &Serial1;
    PutCh(Serial1.read());
  }
  if (!scan) return;
  // If there is a command in the input ring buffer, process it!
  if (RB_Commands(&RB) > 0) while (ProcessCommand() == 0); // Process until flag that there is nothing to do
}

// Auto tune algorithm, procedure is as follows:
// 1.) Set power tp 10%
// 2.) Set frequency to 1MHz
// 3.) Go down in frequency in 100KHz steps and record amplitude, stop when 5 steps in a row are all decreasing
// 4.) Go up in frequency from 1MHzin 100KHz steps and record amplitude, stop when 5 steps in a row are all decreasing
// 5.) Use the peak found in steps 3 and 4 and sweep in 10K steps using the same procedure in 3 and 4
// 6.) Use the peak found in step 5 and sweep in 1K steps using the same procedure in 3 and 4
// 7.) Done!
//
// Called from the main processing loop, this function does not block, uses a state machine to perform the logic
// States
//  TUNE_SCAN_DOWN
//  TUNE_SCAN_UP

void RFdriver_tune(void)
{
   static int    TuneStep = 100000, TuneState;
   static float  Max, Current, Last;
   static int    FreqMax, Freq;
   static int    NumDown,Nth;

   if(TuneRequest)
   {
     // Correct errors in tune parameters if needed
     if(MaxTuneFreq > MaxFreq) MaxTuneFreq = MaxFreq;
     if(MaxTuneFreq < MinFreq) MaxTuneFreq = MinFreq;
     if(MinTuneFreq > MaxFreq) MinTuneFreq = MaxFreq;
     if(MinTuneFreq < MinFreq) MinTuneFreq = MinFreq;
     if(MinTuneFreq > MaxTuneFreq) MinTuneFreq = MaxTuneFreq;
     rfgendata.Mode = false; // Make sure we are in open loop mode!
     // Set freq to 1MHz
     rfgendata.Freq = 1000000;
     // Set drive to 10%
     rfgendata.Enable = true;
     rfgendata.Drive = 10;
     #ifdef RFGEN2
     currentBias = rfgendata.Bias = 12;
     writeBIAS;
     #endif
     Tuning = true;
     TuneStep = MAXSTEP;
     Freq = 1000000;
     Last = Max = 0;
     NumDown = -MaxNumDown;
     TuneRequest = false;
     TuneState = TUNE_SCAN_DOWN;
     Nth = 20;
     TuneReport = true;
     if(TuneReport) serial->println("Tuning...");
     return;
   }
   if(RetuneRequest)
   {
     rfgendata.Mode = false; // Make sure we are in open loop mode!
     // Set freq to current
     Freq = rfgendata.Freq;
     Tuning = true;
     TuneStep = 1000;
     Last = Max = 0;
     NumDown = 0;
     RetuneRequest = false;
     TuneState = TUNE_SCAN_DOWN;
     Nth = 20;
     if(TuneReport) serial->println("Re-tuning...");
     return;
   }
   if(!Tuning) return;
   if(--Nth > 0) return;
   Nth = 20;
   // Here if the system is tuning
   Current = RFvoltageP + RFvoltageN;
   switch (TuneState)
   {
     case TUNE_SCAN_DOWN:
        if(Current <= (Last + 1)) NumDown++;
        else 
        {
          NumDown = 0;
          if(TuneStep == MAXSTEP) NumDown = -MaxNumDown;
        }
        rfgendata.Freq -= TuneStep;
        if((NumDown >= MaxNumDown) || (rfgendata.Freq < MinTuneFreq))
        {
          TuneState = TUNE_SCAN_UP;
          rfgendata.Freq = Freq;
          NumDown = 0;
          if(TuneStep == MAXSTEP) NumDown = -MaxNumDown;
        }
        if(Current > Max)  // Move this code here to force tune system to not use the limit value
        {
          Max = Current;
          FreqMax = rfgendata.Freq;
        }
        break;
     case TUNE_SCAN_UP:
        if(Current > Max)
        {
          Max = Current;
          FreqMax = rfgendata.Freq;
        }
        if(Current <= (Last +1)) NumDown++;
        else 
        {
          NumDown = 0;
          if(TuneStep == MAXSTEP) NumDown = -MaxNumDown;
        }
        rfgendata.Freq += TuneStep;
        if((NumDown >= MaxNumDown) || (rfgendata.Freq > MaxTuneFreq))
        {
          // Here we have found the peak for this step size, this
          // process repeats until step size is 1KHz
          Freq = FreqMax;
          if(Freq < MinTuneFreq) Freq = MinTuneFreq;
          if(Freq > MaxTuneFreq) Freq = MaxTuneFreq;
          rfgendata.Freq = Freq;
          if(TuneStep == 1000)
          {
            // If here we are done!
            Tuning = false;
            if(TuneReport && !SerialMute)
            {
              serial->print("Auto tune complete, frequency = ");
              serial->println(Freq);
            }
            TuneReport = false;
            return;
          }
          else 
          {
            if(TuneStep == MAXSTEP) TuneStep = 10000;
            else TuneStep /= 10;
          }
          TuneState = TUNE_SCAN_DOWN;
          NumDown = 0;
        }
        break;
     default:
        break;
   }
   Last = Current;
}

void loop() 
{
  static uint32_t now = millis();
  static uint32_t downTime, timeHeld = 0;
  static bool isDown = false;
  
  //noInterrupts();
  if(currentBias > 0) writeBIAS;      // This causes 10uS interrupt jitter on IO lines
  //interrupts();

  if(digitalRead(PWRON) == LOW) 
  {
    setD10pwm(0);
    //FS7140setup(rfgendata.TWIadd,rfgendata.Freq,true);   // This will lock up without power!
    //delay(1000);
    //while(digitalRead(PWRON) == LOW);
    Software_Reset();
    while(true);      // Should never get here
  }
  
  ProcessSerial();
  control.run();
  ScriptTask();       // Run the scripts that are due, only here at the top of the main loop
  timer.tick();

  if(now != millis())
  {
    now = millis();
    if(functionPin.down())
    {
      if(!isDown)
      {
        isDown = true;
        downTime = now;
      }
      // Record the length to time in mS the button is down.
      // Process when the button is released
      timeHeld = now - downTime;
    }
    else isDown = false;
    if(functionPin.released())
    {
      if(timeHeld >= 3000)
      {
        // Start a tune cycle
        TuneRequest = true;
      }
      else
      {
        // Cycle RF on/off state
        if(rfgendata.Enable) rfgendata.Enable = false;
        else rfgendata.Enable = true;
      }
    }
  }
}

//
// Host command functions
//

// Range test user entered value and update variable is valid value is entered.
// Return true is value value, retune false on error and send NAK to host
bool valueUpdate(float *fval, char *cval, float LL, float UL)
{
  float   val;
  String  token = cval;

  val = token.toFloat();
  if((val > UL) || (val < LL)) 
  {
    SetErrorCode(ERR_BADARG); 
    SendNAK;
    return false;
  }
  *fval = val;
  return true;
}

bool valueUpdate(bool *bval, char *cval)
{
  bool    v;
  String  token = cval;

  if(token == "TRUE") v = true;
  else if(token == "FALSE") v = false;
  else
  {
    SetErrorCode(ERR_BADARG); 
    SendNAK;
    return false;
  }
  *bval = v;
  return true;
}

void SaveSettings(void)
{
  rfgendata.Signature = SIGNATURE;
  flash_rfgendata.write(rfgendata);
  SendACK;
}

void RestoreSettings(void)
{
  static RFgenData fd;
  
  // Read the flash config contents and test the signature
  fd = flash_rfgendata.read();
  if(fd.Signature == SIGNATURE) rfgendata = fd;
  else
  {
    SetErrorCode(ERR_EEPROMWRITE);
    SendNAK;
    return;
  }
  SendACK;  
}

void Software_Reset(void)
{
  NVIC_SystemReset();  
  while(1);
}

void FormatFLASH(void)
{
  flash_rfgendata.write(Rev_1_rfgendata);  
  SendACK;
}

void ReadADC(int chan)
{
  SendACKonly;
  serial->println(GetADCvalue(chan, 20));
}

void Debug(int i)
{

}

//
// The following functions support the piece wise linear calibration model.
//

// These functions will generate the calibration table. The user will adjust the 
// drive to set a desired voltage and then enter the value. Up to ten points
// be defined. Enter an empty string to terminate data entry. It is assumed 
// that the channel has been tuned and is properly connected.
// channel is 1 through number of channels
// phase is RF+ or RF-
uint8_t PWLch;

void RFdriveAllowADJ(void)
{
  // Call the task system to allow all system processing
  control.run();
}

void genPWLcalTable(char *phase)
{
  String sToken;
  char   *res;
  int    brd,ph,i;
  float  Drive;
  bool   Mode;

  sToken = phase;
  if((sToken != "RF+") && (sToken != "RF-")) BADARG;
  if(sToken == "RF+") ph = 0;
  else ph = 1;
  // Force open loop mode and stop any tuning so the user's drive setting
  // is not overridden by the control loop during calibration
  Mode = rfgendata.Mode;
  rfgendata.Mode = false;
  Tuning = false;
  // Send the user instructions.
  serial->println("This function will generate a piecewise linear");
  serial->println("calibration table. Set the drive level to reach");
  serial->println("desired calibration points and then enter the");
  serial->println("measured value to the nearest volt. Press enter");
  serial->println("When finished. Voltage must be increasing!");
  // Loop to allow user to adjust drive and enter measured voltage
  rfgendata.PWLcal[ph].num = 0;
  i=0;
  Drive = rfgendata.Drive;
  while(true)
  {
     serial->print("\nPoint ");
     serial->println(i+1);
     res = UserInput((char *)"Set drive level, %: ", RFdriveAllowADJ);
     if( res == NULL) break;
     sToken = res;
     rfgendata.Drive = sToken.toFloat();
     res = UserInput((char *)"\nEnter measured voltage: ", RFdriveAllowADJ);
     if( res == NULL) break;
     sToken = res;
     rfgendata.PWLcal[ph].Value[i] = sToken.toInt();
     // Read the ADC raw counts
     if(ph == 0) rfgendata.PWLcal[ph].ADCvalue[i] = GetADCvalue(rfgendata.RFlevelP.Chan,20);
     else rfgendata.PWLcal[ph].ADCvalue[i] = GetADCvalue(rfgendata.RFlevelN.Chan,20);
     i++;
     rfgendata.PWLcal[ph].num = i;
     if(i>=MAXPWL) break;
  }
  serial->println("");
  // Report the table
  serial->print("Number of table entries: ");
  serial->println(rfgendata.PWLcal[ph].num);
  for(i=0;i<rfgendata.PWLcal[ph].num;i++)
  {
    serial->print(rfgendata.PWLcal[ph].Value[i]);
    serial->print(",");
    serial->println(rfgendata.PWLcal[ph].ADCvalue[i]);
  }
  // Done!
  serial->println("\nData entry complete!");
  rfgendata.Drive = Drive;
  rfgendata.Mode = Mode;
}

// This function will use the piecewise linear table to convert the 
// adcval to output voltage.
// ph = phase, 0 = RF+, 1 = RF-
float PWLlookup(int ph, int adcval)
{
  int            brd,i;
  PWLcalibration *pwl;
  
  pwl = &rfgendata.PWLcal[ph];
  if(pwl->num < 2) return 0;
  for(i=0;i<pwl->num-1;i++)
  {
    if(adcval < pwl->ADCvalue[i]) break;
    if((adcval >= pwl->ADCvalue[i]) && (adcval <= pwl->ADCvalue[i+1])) break;
  }
  if(i == pwl->num-1) i--;
  // Guard against a zero width segment (duplicate ADC values), this would
  // divide by zero and return inf/NaN
  if(pwl->ADCvalue[i+1] == pwl->ADCvalue[i]) return (float)pwl->Value[i];
  // The points at i and i+1 will be used to calculate the output voltage
  // y = y1 + (x-x1) * (y2-y1)/(x2-x1)
  float v = (float)pwl->Value[i] + ((float)adcval - (float)pwl->ADCvalue[i]) * ((float)pwl->Value[i+1]-(float)pwl->Value[i])/((float)pwl->ADCvalue[i+1] -(float)pwl->ADCvalue[i]);
  // Extrapolating below the first point can go negative, clamp to 0
  if(v < 0) v = 0;
  return v;
}

void SetRelay(char *rly, char *state)
{
  String token;
  int    i,msk;

  if(rfgendata.Enable) BADARG;
  token = rly;
  i = token.toInt();
  token = state;
  if(i==1)      msk = 0x01;
  else if(i==2) msk = 0x02; 
  else if(i==3) msk = 0x04;
  #ifdef RFGEN2
  else if(i==4) msk = 0x08;
  #endif
  else BADARG;
  if((token!="OPEN") && (token!="CLOSE")) BADARG;
  if(token=="CLOSE") rfgendata.Relay |= msk;
  else rfgendata.Relay &= ~msk;
  configureRelays();
  SendACK;
}

void GetRelay(int rly)
{
  #ifdef RFGEN2
  if((rly<1) || (rly>4)) BADARG;
  #else
  if((rly<1) || (rly>3)) BADARG;
  #endif
  SendACKonly;
  if((rfgendata.Relay & (1 << (rly-1))) != 0) serial->println("CLOSE");
  else serial->println("OPEN");
}

void SetBias(char *bias)
{
  #ifdef RFGEN2
  if(!valueUpdate(&rfgendata.Bias, bias, 0, 24)) return;
  #else
  if(!valueUpdate(&rfgendata.Bias, bias, -50, 50)) return;
  #endif
  currentBias = rfgendata.Bias;
  writeBIAS;
  SendACK;
}

void calBias(void)
{
  float V1,V2;
  int   C1,C2;

  #ifdef RFGEN2
  // Send the user instructions.
  serial->println("This function will generate the calibration");
  serial->println("parameters for the DC bias supply. Measure");
  serial->println("the DC voltage across R39.");
  UserInput((char *)"Press enter to continue...",RFdriveAllowADJ);

  // Turn off the oscillator and set the drive to 100%
  si5351.output_enable(SI5351_CLK0, 0);
  setDrive(100);

  C1 = 2000;
  C2 = 2500;
  #else
  // Send the user instructions.
  serial->println("This function will generate the calibration");
  serial->println("parameters for the DC bias supply. Make sure");
  serial->println("the RF is disabled and measure the DC voltage");
  serial->println("on the RF+ output.");
  UserInput((char *)"Press enter to continue...",RFdriveAllowADJ);

  C1 = 2000;
  C2 = 3500;
  #endif
  analogWrite(rfgendata.DCbias.Chan,C1);
  V1 = UserInputFloat((char *)"Enter measured voltage: ", RFdriveAllowADJ);

  analogWrite(rfgendata.DCbias.Chan,C2);
  V2 = UserInputFloat((char *)"Enter measured voltage: ", RFdriveAllowADJ);

  // Calculate the calibration parameters
  // C = V * m + b
  // C1-C2 = (V1 - V2) * m
  // m = (C1 - C2)/(V1 - V2)
  // b = C - V * m
  rfgendata.DCbias.m = (float)(C1 - C2) / (V1 - V2);
  rfgendata.DCbias.b = (float)C1 - (V1 * rfgendata.DCbias.m);
  serial->print("Slope, "); serial->println(rfgendata.DCbias.m);
  serial->print("Intercept, "); serial->println(rfgendata.DCbias.b);
  // Restore the bias output to the current bias value using the new calibration,
  // otherwise the DAC is left at the C2 calibration point.
  writeBIAS;
  #ifdef RFGEN2
  // Set the drive to 0 and turn on the oscillator
  setDrive(0);
  delay(100);
  si5351.output_enable(SI5351_CLK0, 1);
  // Restore the drive if the RF is enabled, Update() will not do this because
  // rfgendata.Drive has not changed
  if(rfgendata.Enable) setDrive(rfgendata.Drive);
  #endif
  SendACK;
}

void calCurrent(void)
{
  serial->println("Calibrate current sensor.");
  // Set first drive level and ask for the current value
  rfgendata.Drive  = UserInputFloat((char *)"Enter drive level 1 : ", RFdriveAllowADJ);
  float cur1 = UserInputFloat((char *)"Enter current, amps : ", RFdriveAllowADJ);
  int   adc1 = GetADCvalue(rfgendata.DriveI.Chan,100);
  // Set second drive level and ask for the current value
  rfgendata.Drive = UserInputFloat((char *)"Enter drive level 2 : ", RFdriveAllowADJ);
  float cur2 = UserInputFloat((char *)"Enter current, amps : ", RFdriveAllowADJ);
  int   adc2 = GetADCvalue(rfgendata.DriveI.Chan,100);
  // Calculate the calibration parameters and apply.
  // counts = value * m + b
  // adc1 = cur1 * m + b
  // adc2 = cur2 * m + b
  // adc1 - adc2 = (cur1 - cur2) * m
  // m = (adc1 - adc2) / (cur1 - cur2)
  // b = adc2 - cur2 * m
  rfgendata.Drive = 10;
  // Reject degenerate points, these would give m = 0 or inf/NaN and break the
  // current and power readback (Counts2Value divides by m)
  if((cur1 == cur2) || (adc1 == adc2))
  {
    serial->println("Calibration error, the two points must have different currents and ADC values!");
    serial->println("Calibration not changed.");
    SetErrorCode(ERR_BADARG);
    SendNAK;
    return;
  }
  rfgendata.DriveI.m = (float)(adc1 - adc2) / (cur1 - cur2);
  rfgendata.DriveI.b = (float)adc2 - cur2 * rfgendata.DriveI.m;
  serial->print("m = "); serial->println(rfgendata.DriveI.m); 
  serial->print("b = "); serial->println(rfgendata.DriveI.b); 
}

#ifdef RFGEN2
// Ramp with a user defined time point during the ramp to change the ramp
// rate by a multiplier.
// The overall ramp time is defined by the user
void prepairRamp(void)
{
  // Set drive level to support highest ramp level
  float maxV = rfgendata.rampStartV;
  if(rfgendata.rampEndV > maxV) maxV = rfgendata.rampEndV;
  rfgendata.Drive = (maxV / 24) * 100 + 5;
  if(rfgendata.Drive > 100) rfgendata.Drive = 100;
  // Set initial level
  currentBias = rfgendata.rampStartV;
  // Calculate the ramp rates
  rampLoops2 = rampStepSize2 = 0;
  if((rfgendata.changePoint == 0) || (rfgendata.changePoint >= rfgendata.rampTime))
  {
    // Calculate loop steps and step size
    rampLoops = rfgendata.rampTime / RAMPLOOPTIME;
    rampStepSize = (rfgendata.rampEndV - rfgendata.rampStartV) / (float)rampLoops;
    if(rfgendata.Enable) setDrive(rfgendata.Drive);
    return;
  }
  //serial->println(rfgendata.rampStartV);
  //serial->println(rfgendata.rampEndV);
  //serial->println(rfgendata.rampMult);
  //serial->println(rfgendata.rampTime);
  //serial->println(rfgendata.changePoint);
  float r1 = (rfgendata.rampStartV - rfgendata.rampEndV)/((rfgendata.rampMult*(rfgendata.rampTime - rfgendata.changePoint)) + rfgendata.changePoint);
  float r2 = r1 * rfgendata.rampMult;
  float c = rfgendata.rampStartV - rfgendata.changePoint * r1;
  //serial->println(r2,4);
  //serial->println(c,4);
  rampLoops = rfgendata.changePoint / RAMPLOOPTIME;
  rampStepSize = (c - rfgendata.rampStartV) / (float)rampLoops;
  rampLoops2 = (rfgendata.rampTime - rfgendata.changePoint) / RAMPLOOPTIME;
  rampStepSize2 = (rfgendata.rampEndV - c) / (float)rampLoops2;
  if(rfgendata.Enable) setDrive(rfgendata.Drive);
}

void prepairRamp2(void)
{
  // Set drive level to support highest ramp level
  float maxV = rfgendata.rampStartV;
  if(rfgendata.rampEndV > maxV) maxV = rfgendata.rampEndV;
  rfgendata.Drive = (maxV / 24) * 100 + 5;
  if(rfgendata.Drive > 100) rfgendata.Drive = 100;
  // Set initial level
  currentBias = rfgendata.rampStartV;
  // Calculate loop steps and step size
  rampLoops = rfgendata.rampTime / RAMPLOOPTIME;
  rampStepSize = (rfgendata.rampEndV - rfgendata.rampStartV) / (float)rampLoops;
  if(rfgendata.Enable) setDrive(rfgendata.Drive);
}
void executeRamp(void)
{
  noInterrupts();
  for(int i=0;i<rampLoops;i++)
  {
    currentBias += rampStepSize;
    writeBIAS;
  }
  if(rampLoops2<=0)
  {
    interrupts();     // Single stage ramp, interrupts must be re-enabled here too
    return;
  }
  for(int i=0;i<rampLoops2;i++)
  {
    currentBias += rampStepSize2;
    writeBIAS;
  }
  interrupts();
}

void setRampStartV(char *val) { if(valueUpdate(&rfgendata.rampStartV, val, 0, 24)) SendACK;}
void setRampEndV(char *val)   { if(valueUpdate(&rfgendata.rampEndV, val, 0, 24))   SendACK;}
void setRampTime(char *val)   { if(valueUpdate(&rfgendata.rampTime, val, 0.1, 10)) SendACK;}
void setRampChangePoint(char *val) { if(valueUpdate(&rfgendata.changePoint, val, 0.1, 10)) SendACK;}
void setRampMult(char *val) { if(valueUpdate(&rfgendata.rampMult, val, 0, 10)) SendACK;}
void setRampStart(void)       { prepairRamp(); executeRamp(); SendACK; }
void setRampTrigger(char *val)
{
  String token = val;
  if(token == "OFF")           rfgendata.rampTriggerOptions = RAMP_TRIG_OFF;
  else if(token == "ACTIVE")   rfgendata.rampTriggerOptions = RAMP_TRIG_ACTIVE;
  else if(token == "INACTIVE") rfgendata.rampTriggerOptions = RAMP_TRIG_INACTIVE;
  else BADARG;
  SendACK;
}
void getRampTrigger(void)
{
  SendACKonly;
  if(rfgendata.rampTriggerOptions == RAMP_TRIG_OFF)      serial->println("OFF");
  if(rfgendata.rampTriggerOptions == RAMP_TRIG_ACTIVE)   serial->println("ACTIVE");
  if(rfgendata.rampTriggerOptions == RAMP_TRIG_INACTIVE) serial->println("INACTIVE");
}

#endif

void trigRamp_isr(void)
{
  int pin = digitalRead(TRIG);
  digitalWrite(STATUS_LT,LOW);

  if(((pin == LOW) && (rfgendata.triggerLevel == ACTIVE_HIGH)) || ((pin == HIGH) && (rfgendata.triggerLevel == ACTIVE_LOW)))
  {
    if(rfgendata.rampTriggerOptions == RAMP_TRIG_ACTIVE)
    {
      #ifdef RFGEN2
      prepairRamp();
      executeRamp();
      #endif
    }
    else currentBias = rfgendata.Bias;
    writeBIAS;
    digitalWrite(RFDISABLE,LOW);
  }
  else
  {
    if(rfgendata.rampTriggerOptions == RAMP_TRIG_INACTIVE)
    {
      #ifdef RFGEN2
      prepairRamp();
      executeRamp();
      #endif
    }
    else currentBias = 0;
    #ifdef QUENCH
    digitalWrite(RLY1,HIGH);
    delayMicroseconds(100);
    digitalWrite(RLY1,LOW);
    #endif
    writeBIAS;
    digitalWrite(RFDISABLE,HIGH);
  }
  digitalWrite(STATUS_LT,HIGH);
}

void trigFast_isr(void)
{
  int pin = digitalRead(TRIG);
  digitalWrite(STATUS_LT,LOW);

  if(((pin == LOW) && (rfgendata.triggerLevel == ACTIVE_HIGH)) || ((pin == HIGH) && (rfgendata.triggerLevel == ACTIVE_LOW)))
  {
    #ifdef QUENCH
    digitalWrite(RLY1,HIGH);
    digitalWrite(RFDISABLE,HIGH);
    delayMicroseconds(10);
    digitalWrite(RLY1,LOW);
    #endif
    digitalWrite(RFDISABLE,HIGH);
  //if(rfgendata.Enable) setDrive(rfgendata.Drive);
  }
  else
  {
    #ifdef QUENCH
    digitalWrite(RLY1,LOW);
    #endif
    digitalWrite(RFDISABLE,LOW);
    //setDrive(0);
  }
  digitalWrite(STATUS_LT,HIGH);
}

// The trigger input has one interrupt handler, trig_isr, shared by gate mode (STRIG,GATE), the
// fast drive ramp (SFRTRG) and the trigger started script (STRIGSCRIPT). The gate handler runs
// first so its timing is unchanged, then the drive ramp, then the script edge count.
static void (*gateIsr)(void) = NULL;    // The gate handler while STRIG is GATE, NULL when OFF

static void trig_isr(void)
{
  if(!ScriptTriggerOn() && !DriveRampTriggerOn())
  {
    if(gateIsr != NULL) gateIsr();
    return;
  }
  // Read the pin before the gate handler, a ramp can take mS and the input may change meanwhile
  int pin = digitalRead(TRIG);
  bool active = ((pin == LOW) && (rfgendata.triggerLevel == ACTIVE_HIGH)) || ((pin == HIGH) && (rfgendata.triggerLevel == ACTIVE_LOW));
  if(gateIsr != NULL) gateIsr();
  DriveRampTriggerEdge(active);
  ScriptTriggerEdge(active);
}

// Attaches the trigger interrupt if gate mode, the fast drive ramp or a trigger started script
// needs it, detaches it otherwise. Called when any of them changes.
void updateTrigInterrupt(void)
{
  if((gateIsr != NULL) || ScriptTriggerOn() || DriveRampTriggerOn()) attachInterrupt(digitalPinToInterrupt(TRIG), trig_isr, CHANGE);
  else detachInterrupt(digitalPinToInterrupt(TRIG));
}

// External trigger options, OFF | GATE
// In GATE mode:
//              - When gate is active BIAS is set to user defined value
//              - When gate is inactive BIAS is set to 0
void setTrigger(char *val)
{
  String token = val;
  if(token == "OFF")
  {
    rfgendata.tiggerOptions = TRIG_OFF;
    gateIsr = NULL;
    updateTrigInterrupt();
    digitalWrite(RFDISABLE,LOW);
    currentBias = rfgendata.Bias;
  }
  else if(token == "GATE")
  {
    rfgendata.tiggerOptions = TRIG_GATE;
    #if defined(QUENCH) || !defined(RFGEN2)
    gateIsr = trigFast_isr;
    #else
    gateIsr = trigRamp_isr;
    #endif
    updateTrigInterrupt();
  }
  else BADARG;
  SendACK;
}

void getTrigger(void) 
{
  SendACKonly;
  if(rfgendata.tiggerOptions == TRIG_OFF)  serial->println("OFF");
  if(rfgendata.tiggerOptions == TRIG_GATE) serial->println("GATE");
}
void setTriggerLevel(char *val) 
{
  String token = val;
  #ifdef TRIGINVERTED
  if(token == "HIGH")     rfgendata.triggerLevel = ACTIVE_LOW;
  else if(token == "LOW") rfgendata.triggerLevel = ACTIVE_HIGH;
  else BADARG;
  #else
  if(token == "HIGH")     rfgendata.triggerLevel = ACTIVE_HIGH;
  else if(token == "LOW") rfgendata.triggerLevel = ACTIVE_LOW;
  else BADARG;
  #endif
  SendACK;
}
void getTriggerLevel(void) 
{
  SendACKonly;
  #ifdef TRIGINVERTED
  if(rfgendata.triggerLevel == ACTIVE_HIGH) serial->println("LOW");
  if(rfgendata.triggerLevel == ACTIVE_LOW)  serial->println("HIGH");
  #else
  if(rfgendata.triggerLevel == ACTIVE_HIGH) serial->println("HIGH");
  if(rfgendata.triggerLevel == ACTIVE_LOW)  serial->println("LOW");
  #endif
}

// Setup for DMA 
void useDMA(void)
{
  if(myAnalogWriteFunction != myAnalogWriteDMA)
  {
    myAnalogWriteFunction = myAnalogWriteDMA;
    dma_init(0);
    dac_init(0,6);
    writeBIAS;    // Seed constantDacValue with the current bias, otherwise DMA
                  // outputs its stale default until the bias is next changed
  }
  SendACK;
}

