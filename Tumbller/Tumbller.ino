#include <Arduino.h>
#include "Pins.h"
#include "mode.h"
#include "Command.h"
#include "BalanceCar.h"
#include "Rgb.h"
#include "Ultrasonic.h"
#include "Explore.h"

const float HOLD_HEADING_GAIN = 2;       // turn speed per degree
#include "Guard.h"
#include "voltage.h"
#include "Telemetry.h"
#include "EnableInterrupt.h"

unsigned long start_prev_time = 0;
boolean carInitialize_en = true;

void functionMode()
{
  if (safety_stop) // no autonomous mode while the motors are locked
  {
    function_mode = IDLE;
    return;
  }
  switch (function_mode)
  {
  case IDLE:
    break;
  case IRREMOTE:
    break;
  case EXPLORE:
    exploreMode();
    break;
  case BLUETOOTH:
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

// Standing still, the car used to turn slowly by itself. Keep the heading, but
// follow when somebody turns the car by hand.
const int HOLD_HEADING_TURN = 15;
const float HOLD_HEADING_RANGE = 15;     // degrees: turned by hand, take the new heading
const unsigned long HOLD_HEADING_SETTLE = 700; // ms, let the previous movement end

int holdHeading()
{
  static float target = 0;
  static unsigned long start_time = 0;
  static unsigned long last_time = 0;
  float heading = carHeading();
  if (millis() - last_time > 100) // just started to stand still
  {
    start_time = millis();
  }
  last_time = millis();
  float error = heading - target; // the raw heading decreases when turning left
  if (millis() - start_time < HOLD_HEADING_SETTLE || abs(error) > HOLD_HEADING_RANGE)
  {
    target = heading;
    return 0;
  }
  return constrain(error * HOLD_HEADING_GAIN, -HOLD_HEADING_TURN, HOLD_HEADING_TURN);
}

void setMotionState()
{
  int car_speed, turn_speed;
  switch (function_mode)
  {
  case BLUETOOTH:
  case IRREMOTE:
    car_speed = 80;
    turn_speed = 80;
    break;
  default:
    car_speed = 40;
    turn_speed = 50;
    break;
  }
  // Over Bluetooth the car can move and turn at the same time.
  bool combine = function_mode == BLUETOOTH;

  // Do not carry the speed of the previous mode over to the new one.
  static FUNCTION_MODE previous_mode = IDLE;
  if (function_mode != previous_mode)
  {
    previous_mode = function_mode;
    setting_car_speed = 0;
    setting_turn_speed = 0;
  }

  if ((function_mode == KEEP_DISTANCE || function_mode == EXPLORE || function_mode == GUARD) && motion_mode != STOP && motion_mode != START)
  {
    setting_car_speed = auto_speed;
    setting_turn_speed = auto_turn;
    return;
  }

  switch (motion_mode)
  {
  case FORWARD:
  case BACKWARD:
    setting_car_speed = motion_mode == FORWARD ? car_speed : -car_speed;
    if (!combine)
    {
      setting_turn_speed = 0;
    }
    break;
  case TURNLEFT:
  case TURNRIGHT:
    setting_turn_speed = motion_mode == TURNLEFT ? turn_speed : -turn_speed;
    if (!combine)
    {
      setting_car_speed = 0;
    }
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
        rgb.brightRedColor();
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
      rgb.flashBlueColorFront();
      motion_mode = FORWARD;
      break;
    case 'b':
      rgb.flashBlueColorback();
      motion_mode = BACKWARD;
      break;
    case 'l':
      rgb.flashBlueColorLeft();
      motion_mode = TURNLEFT;
      break;
    case 'i':
      rgb.flashBlueColorRight();
      motion_mode = TURNRIGHT;
      break;
    case '2':
      function_mode = EXPLORE;
      randomSeed(micros());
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
      rgb.brightRedColor();
      break;
    case '5':
      if (motion_mode != STOP) // already balancing: START would suspend the fall detection
      {
        break;
      }
      if (carAngle() < balance_angle_min) // lying on the side it cannot get up from
      {
        rgb.brightRedColor();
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
      rgb.brightness = 50;
      rgb.setBrightness(rgb.brightness);
      rgb.show();
      break;
    case '7':
      rgb.brightRedColor();
      rgb.brightness -= 25;
      if (rgb.brightness <= 0)
      {
        rgb.brightness = 0;
      }
      rgb.setBrightness(rgb.brightness);
      rgb.show();
      break;
    case '8':
      rgb.brightRedColor();
      rgb.brightness += 25;
      if (rgb.brightness >= 255)
      {
        rgb.brightness = 255;
      }
      rgb.setBrightness(rgb.brightness);
      rgb.show();
      break;
    case '9':
      rgb.brightness = 0;
      rgb.setBrightness(rgb.brightness);
      rgb.show();
      break;
    case '0':
      function_mode = KEEP_DISTANCE;
      keepDistanceStart();
      break;
    case '3':
      function_mode = GUARD;
      guardStart();
      break;
    case '*':
      break;
    case '#':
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
