// Exploration mode: wander around without stopping to think. The car bends its
// path away from obstacles while driving, and only turns on the spot when it is
// blocked, until the way ahead is open again.
// There is no sensor for the edge of a table or a staircase, nor behind the car.

const float EXPLORE_CLEAR = 150;             // cm, further away makes no difference
const float EXPLORE_SLOW = 90;               // start slowing down and bending the path
const float EXPLORE_OPEN = 60;               // open enough to leave after turning
const float EXPLORE_TURN = 30;               // turn on the spot
const float EXPLORE_TOO_CLOSE = 12;          // back up first
const float EXPLORE_NEAR = 1.5;              // infrared level of a close obstacle
const int EXPLORE_MAX_SPEED = 45;
const int EXPLORE_MIN_SPEED = 18;
const int EXPLORE_BACK_SPEED = -25;
const int EXPLORE_TURN_SPEED = 60;
const int EXPLORE_BEND = 45;                 // strongest turn while driving
const int EXPLORE_DRIFT = 12;                // slight random curve in open space
const float EXPLORE_MIN_ANGLE = 20;          // degrees
const float EXPLORE_MAX_ANGLE = 200;
const unsigned long EXPLORE_DRIFT_TIME = 3000; // ms
const unsigned long EXPLORE_BACK_TIME = 500;
const unsigned long EXPLORE_TURN_TIMEOUT = 4000;
const unsigned long EXPLORE_STUCK_TIME = 800;
const unsigned long EXPLORE_SENSOR_TIME = 500;

enum EXPLORE_STATE
{
  EXPLORE_DRIVE,
  EXPLORE_BACK,
  EXPLORE_PIVOT,
} explore_state = EXPLORE_DRIVE;

unsigned long explore_state_time = 0;
unsigned long explore_sample_time = 0;
unsigned long explore_moving_time = 0;
unsigned long explore_drift_time = 0;
float explore_heading = 0;          // heading when the current state began
float explore_last_distance = 0;
float explore_distance = 0;         // smaller of the last two measurements
int explore_drift = 0;
int explore_side = 1;               // side used to get around the current obstacle: 1 left, -1 right

void exploreEnter(EXPLORE_STATE state)
{
  explore_state = state;
  explore_state_time = millis();
  explore_heading = carHeading();
  explore_moving_time = millis();
}

void exploreStart()
{
  auto_speed = 0;
  auto_turn = 0;
  explore_drift = 0;
  explore_last_distance = EXPLORE_CLEAR;
  explore_distance = EXPLORE_SLOW;
  explore_sample_time = millis();
  explore_drift_time = millis();
  exploreEnter(EXPLORE_DRIVE);
}

void exploreDrive(bool new_distance, bool blocked)
{
  if (auto_speed < EXPLORE_MIN_SPEED || wheelSpeed() > auto_speed * 0.3)
  {
    explore_moving_time = millis();
  }
  bool stuck = millis() - explore_moving_time > EXPLORE_STUCK_TIME;

  if (blocked || stuck || explore_distance < EXPLORE_TOO_CLOSE)
  {
    exploreEnter(EXPLORE_BACK);
    return;
  }
  if (explore_distance < EXPLORE_TURN)
  {
    auto_speed = 0;
    exploreEnter(EXPLORE_PIVOT);
    return;
  }

  int target = EXPLORE_MAX_SPEED;
  if (explore_distance < EXPLORE_SLOW)
  {
    // 0 when the obstacle comes into range, 1 when it is time to turn on the spot
    float closeness = (EXPLORE_SLOW - explore_distance) / (EXPLORE_SLOW - EXPLORE_TURN);
    target -= closeness * (EXPLORE_MAX_SPEED - EXPLORE_MIN_SPEED);
    auto_turn = explore_side * closeness * EXPLORE_BEND;
  }
  else
  {
    // Open space: the side for the next obstacle follows the current curve.
    if (millis() - explore_drift_time > EXPLORE_DRIFT_TIME)
    {
      explore_drift_time = millis();
      explore_drift = random(-EXPLORE_DRIFT, EXPLORE_DRIFT + 1);
      explore_side = explore_drift >= 0 ? 1 : -1;
    }
    auto_turn = explore_drift;
  }
  if (left_level > EXPLORE_NEAR || right_level > EXPLORE_NEAR) // seen on one side only
  {
    target = min(target, 25);
    auto_turn = explore_side * EXPLORE_BEND;
  }
  if (new_distance)
  {
    auto_speed += constrain(target - auto_speed, -12, 8);
  }
}

void exploreMode()
{
  if (motion_mode == STOP || motion_mode == START)
  {
    exploreStart();
    return;
  }

  bool new_distance = distance_updated;
  if (new_distance)
  {
    distance_updated = false;
    explore_sample_time = millis();
    // About 805 cm means "no echo": nothing in range, or something touching the
    // sensor. The infrared sensors tell the two apart.
    float distance = min(distance_value, EXPLORE_CLEAR);
    explore_distance = min(distance, explore_last_distance);
    explore_last_distance = distance;
  }
  if (millis() - explore_sample_time > EXPLORE_SENSOR_TIME) // never drive without the sensor
  {
    auto_speed = 0;
    auto_turn = 0;
    exploreEnter(EXPLORE_DRIVE);
    motion_mode = STANDBY;
    rgb.brightYellowColor();
    return;
  }

  unsigned long elapsed = millis() - explore_state_time;
  bool left_near = left_level > EXPLORE_NEAR;
  bool right_near = right_level > EXPLORE_NEAR;
  // Angle turned since the state began, whatever the sign convention of the gyro.
  float turned = abs(carHeading() - explore_heading);

  // Go around on the side where the infrared sensors see nothing. The side is
  // kept while turning on the spot, so that the car cannot hesitate in a corner.
  if (explore_state != EXPLORE_PIVOT && left_near != right_near)
  {
    explore_side = left_near ? -1 : 1;
  }

  switch (explore_state)
  {
  case EXPLORE_DRIVE:
    exploreDrive(new_distance, left_near && right_near);
    break;
  case EXPLORE_BACK:
    auto_speed = EXPLORE_BACK_SPEED;
    auto_turn = 0;
    if (elapsed > EXPLORE_BACK_TIME)
    {
      auto_speed = 0;
      exploreEnter(EXPLORE_PIVOT);
    }
    break;
  case EXPLORE_PIVOT:
    auto_speed = 0;
    auto_turn = explore_side * EXPLORE_TURN_SPEED;
    if (turned >= EXPLORE_MIN_ANGLE && explore_distance >= EXPLORE_OPEN && !left_near && !right_near)
    {
      exploreEnter(EXPLORE_DRIVE); // open: leave at once
    }
    else if (turned >= EXPLORE_MAX_ANGLE || elapsed > EXPLORE_TURN_TIMEOUT)
    {
      exploreEnter(EXPLORE_BACK); // no way out from here: make room and try again
    }
    break;
  }

  if (auto_speed < 0)
  {
    motion_mode = BACKWARD;
    rgb.flashYellowColorback();
  }
  else if (auto_turn > 0)
  {
    motion_mode = TURNLEFT;
    rgb.flashYellowColorLeft();
  }
  else if (auto_turn < 0)
  {
    motion_mode = TURNRIGHT;
    rgb.flashYellowColorRight();
  }
  else if (auto_speed > 0)
  {
    motion_mode = FORWARD;
    rgb.flashYellowColorFront();
  }
  else
  {
    motion_mode = STANDBY;
    rgb.brightYellowColor();
  }
}
