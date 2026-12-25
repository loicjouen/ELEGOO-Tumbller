// Guard mode: stand still, learn what is around, and raise an alarm when
// something comes closer.
//   blue flashing in front   learning: keep out of its sight
//   blue                     watching
//   red flashing             alarm: the car turns towards the intruder
// It only turns on the spot. It sees ahead with the ultrasonic sensor, and
// about 30 cm to the front left and right with the infrared ones.

const float GUARD_RANGE = 150;               // cm, echoes further away come and go: false alarms
const float GUARD_MARGIN = 15;               // cm closer than usual...
const float GUARD_MARGIN_RATIO = 0.15;       // ...and at least this part of the distance
const unsigned char GUARD_CONFIRM = 4;       // measurements (50 ms each) in a row
const unsigned char GUARD_GONE = 40;         // measurements in a row: what was learnt has left, learn again
const float GUARD_IR_MARGIN = 1.5;           // infrared level above the usual one
const float GUARD_DRIFT_UP = 0.005;          // cm per measurement: follow slow changes
const float GUARD_DRIFT_DOWN = 0.02;
const unsigned long GUARD_LEAVE_TIME = 4000; // ms to take the hand away from the button
const unsigned long GUARD_SETTLE_TIME = 1000; // ms, after turning
const unsigned long GUARD_LEARN_TIME = 3000;
const unsigned long GUARD_CALM_TIME = 3000;  // ms without seeing anything before the alarm ends
const unsigned long GUARD_ALARM_TIME = 15000; // still there: probably a moved piece of furniture
const unsigned long GUARD_RETURN_TIME = 4000;
const float GUARD_MAX_ANGLE = 60;            // degrees from the watched direction
const float GUARD_MOVED_ANGLE = 20;          // turned by hand
const int GUARD_TURN = 40;
const int GUARD_HOLD_TURN = 15;

enum GUARD_STATE
{
  GUARD_LEARN,
  GUARD_WATCH,
  GUARD_ALARM,
  GUARD_RETURN,
} guard_state = GUARD_LEARN;

unsigned long guard_state_time = 0;
unsigned long guard_delay = 0;     // ms before learning starts
unsigned long guard_seen_time = 0;
float guard_distance = 0;          // usual distance ahead
float guard_left = 0, guard_right = 0; // usual infrared levels
float guard_last_distance = 0, guard_older_distance = 0;
float guard_home = 0;              // watched direction (raw heading)
unsigned char guard_count = 0;
unsigned char guard_gone = 0;
unsigned int guard_alarms = 0;     // since the mode was started

void guardEnter(GUARD_STATE state)
{
  guard_state = state;
  guard_state_time = millis();
  guard_count = 0;
  guard_gone = 0;
}

void guardLearn(unsigned long wait)
{
  guard_delay = wait;
  guard_distance = GUARD_RANGE;
  guard_last_distance = GUARD_RANGE;
  guard_older_distance = GUARD_RANGE;
  guard_left = 0;
  guard_right = 0;
  guard_home = carHeading();
  guardEnter(GUARD_LEARN);
}

void guardStart()
{
  auto_speed = 0;
  auto_turn = 0;
  guard_alarms = 0;
  guardLearn(GUARD_LEAVE_TIME);
}

void guardMode()
{
  auto_speed = 0;
  if (motion_mode == STOP || motion_mode == START)
  {
    guardStart();
    return;
  }
  motion_mode = STANDBY;

  bool updated = distance_updated;
  distance_updated = false;
  float distance = min(distance_value, GUARD_RANGE);
  unsigned long elapsed = millis() - guard_state_time;
  float away = carHeading() - guard_home; // the raw heading decreases when turning left
  int home_turn = constrain(away * HOLD_HEADING_GAIN, -GUARD_TURN, GUARD_TURN);

  // Something closer than usual? Isolated wrong echoes are ignored.
  float margin = max(GUARD_MARGIN, guard_distance * GUARD_MARGIN_RATIO);
  if (updated)
  {
    guard_count = distance < guard_distance - margin ? min(guard_count + 1, GUARD_CONFIRM) : 0;
    // Somebody was in front while learning: without this the car would stay blind.
    bool gone = distance > guard_distance + margin ||
                left_level < guard_left - GUARD_IR_MARGIN || right_level < guard_right - GUARD_IR_MARGIN;
    guard_gone = gone ? guard_gone + 1 : 0;
  }
  bool seen = guard_count >= GUARD_CONFIRM ||
              left_level > guard_left + GUARD_IR_MARGIN || right_level > guard_right + GUARD_IR_MARGIN;

  switch (guard_state)
  {
  case GUARD_LEARN:
    rgb.flash(RGB::BLUE, RGB::FRONT);
    if (elapsed < guard_delay)
    {
      guard_home = carHeading();
      auto_turn = 0;
      break;
    }
    auto_turn = constrain(home_turn, -GUARD_HOLD_TURN, GUARD_HOLD_TURN);
    if (updated)
    {
      // The closest distance measured 3 times in a row: some places give two
      // echoes in turn, and learning a wrong short one would make the car blind.
      float recent = max(distance, guard_last_distance);
      guard_distance = min(guard_distance, max(recent, guard_older_distance));
      guard_older_distance = guard_last_distance;
      guard_last_distance = distance;
    }
    guard_left = max(guard_left, left_level);
    guard_right = max(guard_right, right_level);
    if (elapsed > guard_delay + GUARD_LEARN_TIME)
    {
      guardEnter(GUARD_WATCH);
    }
    break;

  case GUARD_WATCH:
    rgb.steady(RGB::BLUE);
    auto_turn = constrain(home_turn, -GUARD_HOLD_TURN, GUARD_HOLD_TURN);
    if (abs(away) > GUARD_MOVED_ANGLE)
    {
      guardLearn(GUARD_LEAVE_TIME);
    }
    else if (guard_gone >= GUARD_GONE)
    {
      guardLearn(0);
    }
    else if (seen)
    {
      guard_alarms++;
      guard_seen_time = millis();
      guardEnter(GUARD_ALARM);
    }
    else if (updated)
    {
      guard_distance += distance > guard_distance ? GUARD_DRIFT_UP : -GUARD_DRIFT_DOWN;
    }
    break;

  case GUARD_ALARM:
  {
    rgb.flash(RGB::RED);
    if (seen)
    {
      guard_seen_time = millis();
    }
    // Compared with the usual levels: a wall on one side is not the intruder.
    float side = max(left_level - guard_left, 0) - max(right_level - guard_right, 0);
    auto_turn = 0;
    if (abs(side) > HOLD_TURN_DEADBAND)
    {
      auto_turn = constrain(side * HOLD_TURN_GAIN, -GUARD_TURN, GUARD_TURN);
    }
    if ((away < -GUARD_MAX_ANGLE && auto_turn > 0) || (away > GUARD_MAX_ANGLE && auto_turn < 0))
    {
      auto_turn = 0;
    }
    if (millis() - guard_seen_time > GUARD_CALM_TIME || elapsed > GUARD_ALARM_TIME)
    {
      guardEnter(GUARD_RETURN);
    }
    break;
  }

  case GUARD_RETURN:
    rgb.flash(RGB::BLUE, RGB::FRONT);
    auto_turn = home_turn;
    if (abs(away) < 4 || elapsed > GUARD_RETURN_TIME)
    {
      guardLearn(GUARD_SETTLE_TIME); // what is there now becomes usual
    }
    break;
  }
}
