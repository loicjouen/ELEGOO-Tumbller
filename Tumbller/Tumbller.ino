#include <Arduino.h>
#include "Pins.h"
#include "mode.h"
#include "Command.h"
#include "BalanceCar.h"
#include "Rgb.h"
#include "Ultrasonic.h"
#include "voltage.h"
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
  case OBSTACLE:
    obstacleAvoidanceMode();
    break;
  case FOLLOW:
    followMode();
    break;
  case BLUETOOTH:
    break;
  case FOLLOW2:
    followMode2();
    break;
  default:
    break;
  }
}

void setMotionState()
{
  int car_speed, turn_speed;
  switch (function_mode)
  {
  case FOLLOW:
  case FOLLOW2:
    car_speed = 20;
    turn_speed = 50;
    break;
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
    setting_turn_speed = 0;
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
    case '1':
      function_mode = FOLLOW;
      follow_flag = 0;
      follow_prev_time = millis();
      break;
    case '2':
      function_mode = OBSTACLE;
      obstacle_avoidance_flag = 0;
      obstacle_avoidance_prev_time = millis();
      break;
    case '3':
      // The effects block loop(): stand still, or the car would keep driving
      // without watching for obstacles.
      function_mode = IDLE;
      if (motion_mode != STOP) // also ends START, which suspends the fall detection
      {
        motion_mode = STANDBY;
      }
      setting_car_speed = 0;
      setting_turn_speed = 0;
      do
      {
        key_value = '\0';
        rgb.flag = rgb.flag % 6 + 1;
      } while (rgb.playEffect(rgb.flag) && key_value == '3'); // '3' again: next effect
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
      function_mode = FOLLOW2;
      follow_flag = 0;
      follow_prev_time = millis();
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
  carInitialize();
}
void loop()
{
  getKeyValue();
  getBluetoothData();
  keyEventHandle();
  getDistance();
  voltageMeasure();
  setMotionState();
  functionMode();
  checkObstacle();
  rgb.blink(100);
  static unsigned long print_time;
  if (millis() - print_time > 100)
  {
    print_time = millis();
    Serial.println(carAngle());
  }
  static bool auto_start_done = false;
  if (!auto_start_done && millis() >= 2000) // Enter the pendulum, the car balances...
  {
    auto_start_done = true;
    if (millis() < 3000) // too late if a light effect was started in the meantime
    {
      key_value = '5';
    }
  }
}
