#include "EnableInterrupt.h"

char key_value = '\0';
volatile char key_mode = 0;
char prev_key_mode = 0;
unsigned long key_mode_time = 0;

void keyValue()
{
  if (millis() - key_mode_time > 500)
  {
    key_mode_time = millis();

    key_mode++;

    if (key_mode >= 4)
    {
      key_mode = 0;
    }
  }
}

void getKeyValue()
{
  if (prev_key_mode == key_mode)
  {
    return;
  }
  prev_key_mode = key_mode;
  switch (key_mode)
  {
  case 0:
    key_value = 's';
    function_mode = IDLE;
    break;
  case 1:
    key_value = '2';
    break;
  case 2:
    key_value = '0';
    break;
  case 3:
    key_value = '3';
    break;
  default:
    break;
  }
}

void keyInit()
{
  pinMode(KEY_MODE, INPUT_PULLUP);
  enableInterrupt(KEY_MODE, keyValue, FALLING);
}

// A Bluetooth order to move is only valid for this long. If the connection is
// lost while driving, nobody can send the order to stop.
const unsigned long BLUETOOTH_ORDER_TIME = 3000; // ms
unsigned long bluetooth_time = 0;

void checkBluetoothOrder()
{
  if (function_mode == BLUETOOTH && motion_mode != STANDBY && motion_mode != STOP && motion_mode != START &&
      millis() - bluetooth_time > BLUETOOTH_ORDER_TIME)
  {
    key_value = 's';
    function_mode = IDLE;
  }
}

void getBluetoothData()
{
  if (!Serial.available())
  {
    return;
  }
  char c = Serial.read();
  bluetooth_time = millis();
  if (c == '\0' || c == '\n')
  {
    return;
  }
  key_value = c;
  if (c == 'f' || c == 'b' || c == 'l' || c == 'i')
  {
    function_mode = BLUETOOTH;
  }
  else if (c == 's')
  {
    function_mode = IDLE;
  }
}
