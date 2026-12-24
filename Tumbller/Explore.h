// Exploration mode: wander around, slow down near obstacles, then look left and
// right and leave towards the most open side.
// There is no sensor for the edge of a table or a staircase, nor behind the car.

const float EXPLORE_CLEAR = 150;             // cm, further away makes no difference
const float EXPLORE_SLOW = 100;              // start slowing down
const float EXPLORE_TURN = 35;               // stop and look around
const float EXPLORE_TOO_CLOSE = 12;          // back up first
const float EXPLORE_NEAR = 1.5;              // infrared level of a close obstacle
const int EXPLORE_MAX_SPEED = 40;
const int EXPLORE_MIN_SPEED = 15;
const int EXPLORE_BACK_SPEED = -20;
const int EXPLORE_TURN_SPEED = 45;
const float EXPLORE_LOOK_ANGLE = 60;         // degrees on each side
const unsigned long EXPLORE_BACK_TIME = 700; // ms
const unsigned long EXPLORE_SETTLE_TIME = 400;
const unsigned long EXPLORE_TURN_TIMEOUT = 4000;
const unsigned long EXPLORE_STUCK_TIME = 800;
const unsigned long EXPLORE_SENSOR_TIME = 500;

enum EXPLORE_STATE
{
  EXPLORE_DRIVE,
  EXPLORE_BACK,
  EXPLORE_SETTLE,
  EXPLORE_LOOK_LEFT,
  EXPLORE_LOOK_RIGHT,
  EXPLORE_AIM,
} explore_state = EXPLORE_DRIVE;

unsigned long explore_state_time = 0;
unsigned long explore_sample_time = 0;
unsigned long explore_moving_time = 0;
unsigned long explore_trip = 0;     // how long to drive before looking around again
float explore_heading = 0;          // heading when the current state began
float explore_last_distance = 0;
float explore_distance = 0;
float explore_view = 0;             // smoothed distance while looking around
float explore_best_view = 0;
float explore_best_angle = 0;       // degrees, left of the starting direction
float explore_left_angle = 0;
float explore_aim_angle = 0;
int explore_aim_side = 1;           // 1 left, -1 right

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
  explore_last_distance = EXPLORE_CLEAR;
  explore_distance = EXPLORE_TURN;
  explore_sample_time = millis();
  explore_trip = random(6000, 10001);
  exploreEnter(EXPLORE_DRIVE);
}

// Remember the most open direction. `angle` is positive on the left.
void exploreLook(float angle, bool blocked)
{
  explore_view = explore_view * 0.6 + (blocked ? 0 : explore_last_distance) * 0.4;
  if (explore_view > explore_best_view)
  {
    explore_best_view = explore_view;
    explore_best_angle = angle;
  }
}

void exploreDrive(bool new_distance, bool blocked, unsigned long elapsed)
{
  auto_turn = 0;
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
  if (explore_distance < EXPLORE_TURN || elapsed > explore_trip)
  {
    exploreEnter(EXPLORE_SETTLE);
    return;
  }

  int target = EXPLORE_MAX_SPEED;
  if (explore_distance < EXPLORE_SLOW)
  {
    target = EXPLORE_MIN_SPEED + (explore_distance - EXPLORE_TURN) * (EXPLORE_MAX_SPEED - EXPLORE_MIN_SPEED) / (EXPLORE_SLOW - EXPLORE_TURN);
  }
  float side = left_level - right_level;
  if (left_level > EXPLORE_NEAR || right_level > EXPLORE_NEAR)
  {
    target = min(target, 20);
    auto_turn = constrain(side * -20, -50, 50); // steer away while driving
  }
  if (new_distance)
  {
    auto_speed += constrain(target - auto_speed, -10, 5);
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
  bool blocked = left_level > EXPLORE_NEAR && right_level > EXPLORE_NEAR;
  // Angle turned since the state began, whatever the sign convention of the gyro.
  float turned = abs(carHeading() - explore_heading);
  float angle;

  switch (explore_state)
  {
  case EXPLORE_DRIVE:
    exploreDrive(new_distance, blocked, elapsed);
    break;
  case EXPLORE_BACK:
    auto_speed = EXPLORE_BACK_SPEED;
    auto_turn = 0;
    if (elapsed > EXPLORE_BACK_TIME)
    {
      exploreEnter(EXPLORE_SETTLE);
    }
    break;
  case EXPLORE_SETTLE:
    auto_speed = 0;
    auto_turn = 0;
    if (elapsed > EXPLORE_SETTLE_TIME)
    {
      explore_view = 0;
      explore_best_view = 0;
      explore_best_angle = 0;
      exploreEnter(EXPLORE_LOOK_LEFT);
    }
    break;
  case EXPLORE_LOOK_LEFT:
    auto_turn = EXPLORE_TURN_SPEED;
    if (new_distance)
    {
      exploreLook(turned, blocked);
    }
    if (turned >= EXPLORE_LOOK_ANGLE || elapsed > EXPLORE_TURN_TIMEOUT)
    {
      explore_left_angle = turned;
      exploreEnter(EXPLORE_LOOK_RIGHT);
    }
    break;
  case EXPLORE_LOOK_RIGHT:
    auto_turn = -EXPLORE_TURN_SPEED;
    angle = explore_left_angle - turned;
    if (new_distance)
    {
      exploreLook(angle, blocked);
    }
    if (angle <= -EXPLORE_LOOK_ANGLE || elapsed > EXPLORE_TURN_TIMEOUT)
    {
      if (explore_best_view < EXPLORE_TURN + 10) // dead end: finish the half turn
      {
        explore_aim_side = -1;
        explore_aim_angle = 180 + angle;
      }
      else
      {
        explore_aim_side = 1;
        explore_aim_angle = explore_best_angle - angle;
      }
      exploreEnter(EXPLORE_AIM);
    }
    break;
  case EXPLORE_AIM:
    auto_turn = explore_aim_side * EXPLORE_TURN_SPEED;
    if (turned >= explore_aim_angle || elapsed > EXPLORE_TURN_TIMEOUT)
    {
      auto_turn = 0;
      explore_trip = random(6000, 10001);
      exploreEnter(EXPLORE_DRIVE);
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
