// What the automatic modes share.

// Speeds they ask for.
int auto_speed = 0;
int auto_turn = 0;

bool isAutomatic(FUNCTION_MODE mode)
{
  return mode == EXPLORE || mode == KEEP_DISTANCE || mode == GUARD;
}

// Show with the lights where the car is going, and tell the console.
void showMotion(bool backing, uint32_t color)
{
  if (backing)
  {
    motion_mode = BACKWARD;
    rgb.flash(color, RGB::BACK);
  }
  else if (auto_turn > 0)
  {
    motion_mode = TURNLEFT;
    rgb.flash(color, RGB::LEFT);
  }
  else if (auto_turn < 0)
  {
    motion_mode = TURNRIGHT;
    rgb.flash(color, RGB::RIGHT);
  }
  else if (auto_speed > 0)
  {
    motion_mode = FORWARD;
    rgb.flash(color, RGB::FRONT);
  }
  else
  {
    motion_mode = STANDBY;
    rgb.steady(color);
  }
}

// Standing still, the car used to turn slowly by itself. Keep the heading, but
// follow when somebody turns the car by hand.
const float HOLD_HEADING_GAIN = 2;       // turn speed per degree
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
