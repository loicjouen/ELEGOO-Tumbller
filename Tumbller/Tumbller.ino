#include <Arduino.h>
#include "Pins.h"
#include "mode.h"
#include "Command.h"
#include "BalanceCar.h"
#include "Rgb.h"
#include "Ultrasonic.h"
#include "Auto.h"
#include "KeepDistance.h"
#include "Explore.h"
#include "Guard.h"
#include "voltage.h"
#include "Telemetry.h"

unsigned long start_prev_time = 0;

void functionMode()
{
  if (safety_stop) // no autonomous mode while the motors are locked
  {
    function_mode = IDLE;
    return;
  }
  switch (function_mode)
  {
  case EXPLORE:
    exploreMode();
    break;
  case KEEP_DISTANCE:
    keepDistanceMode();
    break;
  case GUARD:
    guardMode();
    break;
  default:
    break;
  }
}

// Only Bluetooth orders use these. The car can drive and turn at the same time.
const int BLUETOOTH_SPEED = 80;

// Turn the current mode and motion into speeds for the control loop.
void setMotionState()
{
  // Do not carry the speed of the previous mode over to the new one.
  static FUNCTION_MODE previous_mode = IDLE;
  if (function_mode != previous_mode)
  {
    previous_mode = function_mode;
    setting_car_speed = 0;
    setting_turn_speed = 0;
  }

  if (isAutomatic(function_mode) && motion_mode != STOP && motion_mode != START)
  {
    setting_car_speed = auto_speed;
    setting_turn_speed = auto_turn;
    return;
  }

  switch (motion_mode)
  {
  case FORWARD:
  case BACKWARD:
    setting_car_speed = motion_mode == FORWARD ? BLUETOOTH_SPEED : -BLUETOOTH_SPEED;
    break;
  case TURNLEFT:
  case TURNRIGHT:
    setting_turn_speed = motion_mode == TURNLEFT ? BLUETOOTH_SPEED : -BLUETOOTH_SPEED;
    break;
  case STANDBY:
    setting_car_speed = 0;
    setting_turn_speed = holdHeading();
    break;
  case STOP:
    if (millis() - start_prev_time > 1000)
    {
      function_mode = IDLE;
      if (resumeBalance())
      {
        rgb.lightOff();
      }
    }
    break;
  case START:
    if (millis() - start_prev_time > 2000)
    {
      if (balance_angle_min <= carAngle() && carAngle() <= balance_angle_max)
      {
        car_speed_integeral = 0;
        setting_car_speed = 0;
        motion_mode = STANDBY;
        rgb.lightOff();
      }
      else
      {
        motion_mode = STOP;
        carStop();
        rgb.steady(RGB::RED);
      }
    }
    break;
  default:
    break;
  }
}

void keyEventHandle()
{
  if (key_value != '\0')
  {
    const char key = key_value;

    switch (key)
    {
    case 's':
      rgb.lightOff();
      motion_mode = STANDBY;
      break;
    case 'f':
      rgb.flash(RGB::BLUE, RGB::FRONT);
      motion_mode = FORWARD;
      break;
    case 'b':
      rgb.flash(RGB::BLUE, RGB::BACK);
      motion_mode = BACKWARD;
      break;
    case 'l':
      rgb.flash(RGB::BLUE, RGB::LEFT);
      motion_mode = TURNLEFT;
      break;
    case 'i':
      rgb.flash(RGB::BLUE, RGB::RIGHT);
      motion_mode = TURNRIGHT;
      break;
    case '2':
      function_mode = EXPLORE;
      exploreStart();
      break;
    case '4':
      function_mode = IDLE;
      motion_mode = STOP;
      if (balance_angle_min <= carAngle() && carAngle() <= balance_angle_max) // already lying down otherwise
      {
        manual_drive = true;
        carBack(110);
        delay((carAngle() - 30) * (carAngle() - 30) / 8);
        manual_drive = false;
      }
      carStop();
      start_prev_time = millis();
      rgb.steady(RGB::RED);
      break;
    case '5':
      if (motion_mode != STOP) // already balancing: START would suspend the fall detection
      {
        break;
      }
      if (carAngle() < balance_angle_min) // lying on the side it cannot get up from
      {
        rgb.steady(RGB::RED);
      }
      else if (!battery_lockout && millis() - start_prev_time > 500)
      {
        start_prev_time = millis();
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
        {
          safety_stop = false;
          motion_mode = START;
        }
      }
      break;
    case '6':
      rgb.changeBrightness(50);
      break;
    case '7':
      rgb.steady(RGB::RED);
      rgb.changeBrightness(rgb.brightness - 25);
      break;
    case '8':
      rgb.steady(RGB::RED);
      rgb.changeBrightness(rgb.brightness + 25);
      break;
    case '9':
      rgb.changeBrightness(0);
      break;
    case '0':
      function_mode = KEEP_DISTANCE;
      keepDistanceStart();
      break;
    case '3':
      function_mode = GUARD;
      guardStart();
      break;
    default:
      break;
    }
    if (key == key_value)
    {
      key_value = '\0';
    }
  }
}

void setup()
{
  wdt_disable();
  Serial.begin(9600);
  ultrasonicInit();
  keyInit();
  rgb.initialize();
  voltageInit();
  start_prev_time = millis();
  function_mode = IDLE;
  motion_mode = STOP;
  paintStack();
  carInitialize();
}

void loop()
{
  getKeyValue();
  getBluetoothData();
  checkBluetoothOrder();
  keyEventHandle();
  getDistance();
  voltageMeasure();
  setMotionState();
  functionMode();
  checkObstacle();
  rgb.blink(100);
  telemetry();
  static bool auto_start_done = false;
  if (!auto_start_done && millis() >= 2000) // Enter the pendulum, the car balances...
  {
    auto_start_done = true;
    key_value = '5';
  }
}
