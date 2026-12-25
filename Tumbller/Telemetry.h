// Live console, readable over USB or Bluetooth at 9600 baud. Two short lines
// alternate every 100 ms, so that sending never blocks loop():
// M,time(0.1s),mode,motion,flags,angle*10,speed asked,speed measured,turn asked,heading,full power ticks,longest loop(ms)
// E,time(0.1s),state,distance,predicted,infrared left*10,right*10,side,pivots,x*10,y*10,battery*100,gyro side
// G,time(0.1s),state(0 learn,1 watch,2 alarm,3 return),alarms,distance,usual distance,infrared left*10,right*10,usual left*10,right*10,battery*100
//   instead of E in guard mode
// F,number,reason,angle*2,speed asked,speed measured,turn asked,heading (low byte),distance,infrared left,right,state
//   the last 3 s before a safety stop, sent again and again for at least 1 min.
//   reason: 1 sensor failure, 2 runaway, 3 fallen
// flags: 1 safety stop, 2 battery lockout, 4 USB only, 8 sensor failure
void telemetryField(long value)
{
  Serial.print(',');
  Serial.print(value);
}

// S,smallest free memory so far (bytes), every 10 s. The stack is measured with a
// pattern written at start-up: what is still intact has never been used.
extern char __heap_start;
extern char *__brkval;
const unsigned char STACK_PATTERN = 0xA5;

unsigned char *stackLimit()
{
  return (unsigned char *)(__brkval ? __brkval : &__heap_start) + 16; // margin for the heap
}

void paintStack()
{
  unsigned char *end = (unsigned char *)SP - 64;
  for (unsigned char *p = stackLimit(); p < end; p++)
  {
    *p = STACK_PATTERN;
  }
}

unsigned int freeMemory()
{
  unsigned int count = 0;
  for (unsigned char *p = stackLimit(); *p == STACK_PATTERN && p < (unsigned char *)SP; p++)
  {
    count++;
  }
  return count;
}

struct FallSample
{
  signed char angle, speed_asked, speed, turn, heading;
  unsigned char distance;
  unsigned char levels; // bits 0-2 left infrared, 3-5 right infrared, 6-7 exploration state
};
const unsigned char FALL_SAMPLES = 36;
const unsigned char FALL_AFTER = 3;             // samples kept after the stop
const unsigned long FALL_SAMPLE_TIME = 80;      // ms
const unsigned long FALL_KEEP_TIME = 60000;     // ms, the car may be standing again before the console is read
FallSample fall_samples[FALL_SAMPLES];
unsigned char fall_index = 0;                   // next sample to write, i.e. the oldest one
unsigned char fall_after = 0;
bool fall_frozen = false;
unsigned long fall_time = 0;

void recordFall()
{
  if (fall_frozen)
  {
    if (!safety_stop && millis() - fall_time > FALL_KEEP_TIME)
    {
      fall_frozen = false;
      fall_after = 0;
    }
    return;
  }
  if (millis() - fall_time < FALL_SAMPLE_TIME)
  {
    return;
  }
  fall_time = millis();
  FallSample &sample = fall_samples[fall_index];
  sample.angle = constrain(carAngle() * 2, -127, 127);
  sample.speed_asked = constrain(setting_car_speed, -127, 127);
  sample.speed = constrain(wheelSpeed(), -127, 127);
  sample.turn = constrain(setting_turn_speed, -127, 127);
  sample.heading = (long)carHeading();
  sample.distance = min(distance_value, 255);
  sample.levels = (unsigned char)min(left_level, 7) | (unsigned char)min(right_level, 7) << 3 | explore_state << 6;
  fall_index = (fall_index + 1) % FALL_SAMPLES;
  if (safety_stop && ++fall_after >= FALL_AFTER)
  {
    fall_frozen = true;
  }
}

void printFall()
{
  static unsigned char number = 0;
  const FallSample &sample = fall_samples[(fall_index + number) % FALL_SAMPLES];
  Serial.print('F');
  telemetryField(number);
  telemetryField(safety_reason);
  telemetryField(sample.angle);
  telemetryField(sample.speed_asked);
  telemetryField(sample.speed);
  telemetryField(sample.turn);
  telemetryField(sample.heading);
  telemetryField(sample.distance);
  telemetryField(sample.levels & 7);
  telemetryField(sample.levels >> 3 & 7);
  telemetryField(sample.levels >> 6);
  Serial.println();
  number = (number + 1) % FALL_SAMPLES;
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
  recordFall();
  if (now - print_time < 100 || Serial.availableForWrite() < 62)
  {
    return;
  }
  print_time = now;
  static unsigned char lines = 0;
  if (++lines >= 100)
  {
    lines = 0;
    Serial.print('S');
    telemetryField(freeMemory());
    Serial.println();
    return;
  }
  static unsigned char turn_to_print = 0;
  turn_to_print = (turn_to_print + 1) % 4;
  if (fall_frozen && turn_to_print < 2) // half of the lines
  {
    printFall();
    return;
  }
  explore_line = !explore_line;
  bool guard_line = explore_line && function_mode == GUARD;
  Serial.print(guard_line ? 'G' : explore_line ? 'E' : 'M');
  telemetryField(now / 100);
  if (guard_line)
  {
    telemetryField(guard_state);
    telemetryField(guard_alarms);
    telemetryField(distance_value);
    telemetryField(guard_distance);
    telemetryField(left_level * 10);
    telemetryField(right_level * 10);
    telemetryField(guard_left * 10);
    telemetryField(guard_right * 10);
    telemetryField(battery_voltage * 100);
  }
  else if (explore_line)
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
