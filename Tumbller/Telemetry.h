// Live console, readable over USB or Bluetooth at 9600 baud. Two short lines
// alternate every 100 ms, so that sending never blocks loop():
// M,time(0.1s),mode,motion,flags,angle*10,speed asked,speed measured,turn asked,heading,full power ticks,longest loop(ms)
// E,time(0.1s),state,distance,predicted,infrared left*10,right*10,side,pivots,x*10,y*10,battery*100,gyro side
// flags: 1 safety stop, 2 battery lockout, 4 USB only, 8 sensor failure
void telemetryField(long value)
{
  Serial.print(',');
  Serial.print(value);
}

void telemetry()
{
  static unsigned long print_time = 0;
  static unsigned long loop_time = 0;
  static unsigned int longest_loop = 0;
  static bool explore_line = false;

  unsigned long now = millis();
  longest_loop = max(longest_loop, (unsigned int)(now - loop_time));
  loop_time = now;
  if (now - print_time < 100 || Serial.availableForWrite() < 62)
  {
    return;
  }
  print_time = now;
  explore_line = !explore_line;
  Serial.print(explore_line ? 'E' : 'M');
  telemetryField(now / 100);
  if (explore_line)
  {
    telemetryField(explore_state);
    telemetryField(distance_value);
    telemetryField(explore_distance);
    telemetryField(left_level * 10);
    telemetryField(right_level * 10);
    telemetryField(explore_side);
    telemetryField(explore_pivots);
    telemetryField(explore_x * 10);
    telemetryField(explore_y * 10);
    telemetryField(battery_voltage * 100);
    telemetryField(gyro_side);
  }
  else
  {
    telemetryField(function_mode);
    telemetryField(motion_mode);
    telemetryField(safety_stop | battery_lockout << 1 | usb_only << 2 | (mpu_failures > 0) << 3);
    telemetryField(carAngle() * 10);
    telemetryField(setting_car_speed);
    telemetryField(wheelSpeed());
    telemetryField(setting_turn_speed);
    telemetryField(carHeading());
    telemetryField(saturated_ticks);
    telemetryField(longest_loop);
    longest_loop = 0;
  }
  Serial.println();
}
