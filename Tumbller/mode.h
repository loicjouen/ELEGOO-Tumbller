// These numbers are sent by the console.
enum FUNCTION_MODE
{
  IDLE = 0,
  EXPLORE = 2,
  BLUETOOTH,
  KEEP_DISTANCE,
  GUARD,
} function_mode = IDLE;

// Written by both loop() and the 5 ms control interrupt.
volatile enum MOTION_MODE
{
  STANDBY,
  FORWARD,
  BACKWARD,
  TURNLEFT,
  TURNRIGHT,
  STOP,
  START,
} motion_mode = START;

// Set when the battery is too low: the motor driver stays off until it is recharged.
volatile bool battery_lockout = false;

// Set by the control interrupt after a fall, a sensor failure or a wheel runaway.
// While it is set the motors stay off, whatever the current mode asks for.
volatile bool safety_stop = false;

// Last battery measurement, in volts.
float battery_voltage = 0;
