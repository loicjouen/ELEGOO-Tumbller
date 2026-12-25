bool low_voltage_flag = true;
unsigned long vol_measure_time = 0;
// A motor surge can pull the voltage down briefly: require several low readings in a row.
const unsigned char LOW_VOLTAGE_READINGS = 3;
unsigned char low_voltage_count = 0;

// The motor supply is wired to VIN, so 5 V from the USB port leaks back to the
// motors through the regulator of the Nano. The two-cell battery never gets this low.
const double USB_ONLY_VOLTAGE = 5.5;
const double LOW_VOLTAGE = 7.0;
const double GOOD_VOLTAGE = 7.8;
bool usb_only = false; // battery missing or switched off

double readVoltage()
{
  return (analogRead(VOL_MEASURE_PIN) * 1.1 / 1024) * ((10 + 1.5) / 1.5);
}

void voltageInit()
{
  analogReference(INTERNAL);
  for (unsigned char i = 0; i < 5; i++) // the first readings after changing the reference are wrong
  {
    readVoltage();
    delay(5);
  }
  // The motors are off, so this reading is not disturbed: decide before they can start.
  double voltage = readVoltage();
  usb_only = voltage < USB_ONLY_VOLTAGE;
  battery_lockout = voltage < LOW_VOLTAGE;
}

void voltageMeasure()
{
  if (millis() - vol_measure_time > 1000)
  {
    vol_measure_time = millis();
    double voltage = readVoltage();
    if (voltage < USB_ONLY_VOLTAGE)
    {
      delay(5); // ignore a very short dip
      voltage = readVoltage();
    }
    if (voltage < USB_ONLY_VOLTAGE)
    {
      if (!usb_only)
      {
        rgb.lightOff();
      }
      usb_only = true;
      battery_lockout = true;
      motion_mode = STOP;
      digitalWrite(STBY_PIN, LOW);
      return; // no low battery warning: there is no battery to charge
    }
    battery_voltage = voltage;
    if (usb_only && voltage >= LOW_VOLTAGE) // battery switched on
    {
      usb_only = false;
      low_voltage_count = 0;
      battery_lockout = false;
    }
    if (voltage > GOOD_VOLTAGE)
    {
      low_voltage_count = 0;
      battery_lockout = false;
      if (low_voltage_flag)
      {
        rgb.lightOff();
        digitalWrite(STBY_PIN, HIGH);
      }
      low_voltage_flag = false;
    }
    else
    {
      if (voltage < LOW_VOLTAGE) // the battery needs to be charged
      {
        if (low_voltage_count < LOW_VOLTAGE_READINGS)
        {
          low_voltage_count++;
        }
        if (low_voltage_count >= LOW_VOLTAGE_READINGS)
        {
          battery_lockout = true; // cleared above 7.8 V
          motion_mode = STOP;
          digitalWrite(STBY_PIN, LOW);
        }
      }
      else
      {
        low_voltage_count = 0;
      }
      if (motion_mode == STANDBY || motion_mode == STOP || motion_mode == START)
      {
        rgb.flash(RGB::RED);
      }
      low_voltage_flag = true;
    }
  }
}
