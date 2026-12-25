// Exploration mode: wander around without stopping to think, using every sensor.
//   ultrasonic   distance ahead, and how fast it shrinks, to brake in advance
//   infrared     which side is blocked, and keeping to the middle of a passage
//   gyro         straight lines, and noticing that a turn is blocked
//   encoders     noticing that the car is stuck, and a small map of visited places
//   battery      lower top speed when it gets weak
// There is no sensor for the edge of a table or a staircase, nor behind the car.

const float EXPLORE_CLEAR = 150;             // cm, further away makes no difference
const float EXPLORE_NO_ECHO = 400;           // the sensor returns about 805 cm without an echo
const float EXPLORE_SLOW = 120;              // start slowing down and bending the path
const float EXPLORE_OPEN = 60;               // open enough to leave after turning
const float EXPLORE_WIDE = 110;             // a sure way out of a trap: a corner of the room looks 60 cm deep too
const float EXPLORE_TURN = 30;               // turn on the spot
const float EXPLORE_TOO_CLOSE = 12;          // back up first
const float EXPLORE_LOOKAHEAD = 5;           // measurements (50 ms each) to predict the distance
const float EXPLORE_BRAKING = 0.55;          // cm driven before a new speed takes effect, per unit of speed
const float EXPLORE_NEAR = 1.5;              // infrared level of a close obstacle
const int EXPLORE_MAX_SPEED = 40;
const int EXPLORE_WEAK_SPEED = 32;           // top speed below EXPLORE_WEAK_BATTERY
const float EXPLORE_WEAK_BATTERY = 7.4;      // volts
const int EXPLORE_MIN_SPEED = 18;
const int EXPLORE_BACK_SPEED = -25;
const float EXPLORE_BACK_YAW = 8;            // degrees turned while backing up: a wheel hit something behind
const int EXPLORE_TURN_SPEED = 60;
const int EXPLORE_BEND = 45;                 // strongest turn while driving
const float EXPLORE_HEADING_GAIN = 1.5;      // turn speed per degree of heading error
const int EXPLORE_HEADING_TURN = 25;
const float EXPLORE_MIN_ANGLE = 20;          // degrees
const float EXPLORE_EXTRA_ANGLE = 90;        // keep looking for a less visited way out at most this far
const float EXPLORE_VISITS_ANGLE = 12;       // accept one more visit for every such turn
const float EXPLORE_MAX_ANGLE = 200;
const float EXPLORE_ESCAPE_ANGLE = 150;      // turn at least this much out of a trap
const unsigned char EXPLORE_TRAP_PIVOTS = 3; // this many turns without getting anywhere is a trap
const unsigned long EXPLORE_PLAN_TIME = 3000; // ms
const unsigned long EXPLORE_BACK_TIME = 2500; // at most
const float EXPLORE_BACK_DISTANCE = 150;     // encoder pulses, roughly 5 cm, then the car rolls on for a while
const unsigned long EXPLORE_TURN_TIMEOUT = 4000;
const unsigned long EXPLORE_ESCAPE_TIMEOUT = 6500; // turning out of a trap: 300 degrees take about 5.5 s
const float EXPLORE_BRAKE_SPEED = 18;        // stop rolling actively above this speed before turning; lower makes the car rock back
const float EXPLORE_BRAKE_GAIN = 0.7;
const float EXPLORE_ROLLING_BACK = -10;      // rocking back after braking, not leaning on something
// A wheel that catches an obstacle turns the car the wrong way, just before it falls.
const float EXPLORE_SNAG_ANGLE = 3;            // degrees lost
const unsigned long EXPLORE_SNAG_TIME = 250;   // or no progress for this long (normally 13 degrees)
const unsigned long EXPLORE_BLOCKED_TIME = 900; // turning without the gyro moving
// The car has to lean before it moves: about 1 s was measured from a standstill.
const unsigned long EXPLORE_LAUNCH_TIME = 1600;
const unsigned long EXPLORE_STUCK_TIME = 700;  // stopped after having moved
const float EXPLORE_MOVING = 5;                // wheel speed
// Leaning forward while the wheels stand still: pushing against something that
// the distance sensors do not see.
const float EXPLORE_PUSH_ANGLE = 4.5;
const unsigned long EXPLORE_PUSH_TIME = 200;
// With nothing in sight it may be the edge of a carpet: the car gets over it in
// up to 1 s, leaning about 4 degrees. Insist a little before backing up.
const float EXPLORE_CARPET_ANGLE = 6;
const unsigned long EXPLORE_CARPET_TIME = 1200;
// The same while turning on the spot. A wheel that catches the obstacle then
// throws the car backwards, so back up before that happens.
const float EXPLORE_PIVOT_PUSH_ANGLE = 2.5;
const float EXPLORE_BACK_PUSH_ANGLE = -5;      // backing up against something: there is no sensor behind
const unsigned long EXPLORE_SETTLE_TIME = 700; // the car also leans forward when it stops backing up
// Hitting something: the wheels lose this much speed within 4 measurements (0.2 s).
const float EXPLORE_IMPACT = 15;
const unsigned char EXPLORE_IMPACT_SAMPLES = 4;
const unsigned long EXPLORE_BRAKING_TIME = 1000; // the wheels may still be braking after a turn: not an impact
const unsigned long EXPLORE_SENSOR_TIME = 500;

// Map of visited places: 16 x 16 cells that wrap around. The size of a cell is
// approximate, which only changes the scale of the map.
const unsigned char MAP_SIZE = 16;
const float MAP_CELL = 1200; // encoder pulses, roughly 40 cm
unsigned char explore_map[MAP_SIZE][MAP_SIZE];
unsigned int explore_cell = 0xFFFF;
float explore_x = 0; // in cells
float explore_y = 0;
float explore_odometer = 0;

// 0 to count - 1. The exact time is random enough here, and random() is large.
unsigned char chance(unsigned char count)
{
  return (micros() >> 2) % count;
}

enum EXPLORE_STATE
{
  EXPLORE_DRIVE,
  EXPLORE_BACK,
  EXPLORE_PIVOT,
} explore_state = EXPLORE_DRIVE;

unsigned long explore_state_time = 0;
unsigned long explore_sample_time = 0;
unsigned long explore_moving_time = 0;
unsigned long explore_plan_time = 0;
unsigned long explore_free_time = 0; // last time the car was not pushing
float explore_speeds[EXPLORE_IMPACT_SAMPLES]; // latest wheel speeds while driving, newest first
bool explore_after_back = false; // the car was backing up before the current state
bool explore_after_pivot = false;
float explore_turn_best = 0;     // degrees turned so far in the right direction
unsigned long explore_turn_time = 0; // last progress of the turn
bool explore_launched = false;   // the car has started to move in this state
float explore_state_distance = 0; // odometer when the current state began
float explore_heading = 0;       // heading when the current state began
float explore_goal = 0;          // heading to follow in open space
float explore_last_distance = 0;
float explore_distance = 0;      // predicted distance ahead
float explore_approach = 0;      // cm per measurement
bool explore_echo = false;
float explore_pivot_start = 0;   // odometer at the last way out
unsigned char explore_pivots = 0;
bool explore_no_way_out = false; // the last turn found nothing: take the first opening
bool explore_encounter = false;  // an obstacle is in range
int explore_side = 1;            // side used to get around an obstacle: 1 left, -1 right
char gyro_side = 0;              // sign of the gyro for a left turn, learnt from the first turns

// Heading in degrees, positive on the left. Meaningless until gyro_side is known.
float exploreHeading()
{
  return carHeading() * gyro_side;
}

void exploreEnter(EXPLORE_STATE state)
{
  explore_after_back = explore_state == EXPLORE_BACK;
  explore_after_pivot = explore_state == EXPLORE_PIVOT;
  explore_state = state;
  memset(explore_speeds, 0, sizeof(explore_speeds));
  explore_state_time = millis();
  explore_heading = carHeading();
  explore_moving_time = millis();
  explore_free_time = millis();
  explore_turn_best = 0;
  explore_turn_time = millis();
  if (state == EXPLORE_BACK)
  {
    releasePush();
  }
  explore_launched = false;
  explore_state_distance = carDistance();
}

void exploreClearMap()
{
  memset(explore_map, 0, sizeof(explore_map));
  explore_x = 0;
  explore_y = 0;
  explore_cell = 0xFFFF;
  explore_odometer = carDistance();
}

unsigned char *exploreCell(float x, float y)
{
  return &explore_map[(int)floor(y) & (MAP_SIZE - 1)][(int)floor(x) & (MAP_SIZE - 1)];
}

void exploreMark(unsigned char *cell, unsigned char amount)
{
  *cell = min(*cell + amount, 200);
}

// Follow the position of the car and count the visits of each cell.
void exploreTrack()
{
  float distance = carDistance() - explore_odometer;
  if (abs(distance) < 100)
  {
    return;
  }
  explore_odometer += distance;
  float heading = exploreHeading() * DEG_TO_RAD;
  explore_x += distance / MAP_CELL * cos(heading);
  explore_y += distance / MAP_CELL * sin(heading);
  unsigned char *cell = exploreCell(explore_x, explore_y);
  unsigned int index = cell - &explore_map[0][0];
  if (index != explore_cell)
  {
    explore_cell = index;
    exploreMark(cell, 2);
  }
}

// How often the area in a direction (degrees, relative to the car) has been visited.
int exploreVisits(float direction)
{
  float heading = (exploreHeading() + direction) * DEG_TO_RAD;
  float dx = cos(heading), dy = sin(heading);
  return 2 * *exploreCell(explore_x + dx * 1.2, explore_y + dy * 1.2) + *exploreCell(explore_x + dx * 2.4, explore_y + dy * 2.4);
}

// Prefer the side that has been visited less.
void exploreChooseSide()
{
  int left = exploreVisits(50) + exploreVisits(100);
  int right = exploreVisits(-50) + exploreVisits(-100);
  if (gyro_side == 0 || left == right)
  {
    explore_side = chance(2) ? 1 : -1;
  }
  else
  {
    explore_side = left < right ? 1 : -1;
  }
}

void exploreStart()
{
  auto_speed = 0;
  auto_turn = 0;
  explore_last_distance = EXPLORE_CLEAR;
  explore_distance = EXPLORE_SLOW;
  explore_approach = 0;
  explore_echo = false;
  explore_encounter = false;
  explore_no_way_out = false;
  explore_pivots = 0;
  explore_sample_time = millis();
  explore_plan_time = millis();
  explore_goal = exploreHeading();
  exploreClearMap();
  exploreEnter(EXPLORE_DRIVE);
}

void exploreNewDistance()
{
  // Without an echo there is nothing in range, or something touches the sensor.
  // The infrared sensors tell the two apart.
  explore_echo = distance_value < EXPLORE_NO_ECHO;
  float distance = min(distance_value, EXPLORE_CLEAR);
  float approach = explore_last_distance - distance;
  if (abs(approach) > 30) // another object, not a movement
  {
    approach = 0;
  }
  explore_approach = explore_approach * 0.6 + approach * 0.4;
  explore_distance = min(distance, explore_last_distance);
  // The car reacts slowly: brake for where it will be. The wheels are more
  // reliable, the ultrasonic sensor also sees what comes towards the car.
  float ahead = max(explore_approach * EXPLORE_LOOKAHEAD, wheelSpeed() * EXPLORE_BRAKING);
  explore_distance = max(explore_distance - max(ahead, 0), 0);
  explore_last_distance = distance;
}

void explorePivot()
{
  if (gyro_side != 0)
  {
    // Remember the obstacle, so that the car does not come back to it too soon.
    float heading = exploreHeading() * DEG_TO_RAD;
    exploreMark(exploreCell(explore_x + cos(heading), explore_y + sin(heading)), 1);
  }
  if (abs(carDistance() - explore_pivot_start) > MAP_CELL)
  {
    explore_pivots = 0;
  }
  explore_pivots++;
  explore_pivot_start = carDistance();
  auto_speed = 0;
  exploreEnter(EXPLORE_PIVOT);
}

void exploreDrive(bool new_distance, bool left_near, bool right_near)
{
  // Right after a turn the car may still be braking or rocking.
  bool settling = explore_after_pivot && millis() - explore_state_time < EXPLORE_BRAKING_TIME;
  bool carpet = explore_last_distance >= EXPLORE_OPEN && !left_near && !right_near;
  bool impact = false;
  if (new_distance)
  {
    float speed = max(wheelSpeed(), 0); // still rolling backwards after backing up is not an impact
    impact = explore_speeds[EXPLORE_IMPACT_SAMPLES - 1] - speed >= EXPLORE_IMPACT && auto_speed >= EXPLORE_MIN_SPEED && !settling && !carpet;
    memmove(explore_speeds + 1, explore_speeds, sizeof(explore_speeds) - sizeof(explore_speeds[0]));
    explore_speeds[0] = speed;
  }
  bool moving = wheelSpeed() > EXPLORE_MOVING;
  if (moving && !settling)
  {
    explore_launched = true;
  }
  if (moving || settling || wheelSpeed() < -EXPLORE_MOVING || auto_speed < EXPLORE_MIN_SPEED)
  {
    explore_moving_time = millis();
  }
  bool stuck = millis() - explore_moving_time > (explore_launched ? (carpet ? EXPLORE_CARPET_TIME : EXPLORE_STUCK_TIME) : EXPLORE_LAUNCH_TIME);
  if (moving || carAngle() < (carpet ? EXPLORE_CARPET_ANGLE : EXPLORE_PUSH_ANGLE) || wheelSpeed() < EXPLORE_ROLLING_BACK)
  {
    explore_free_time = millis();
  }
  bool pushing = millis() - explore_free_time > EXPLORE_PUSH_TIME;
  bool touching = left_near && right_near && !explore_echo;

  if (touching || stuck || pushing || impact || explore_last_distance < EXPLORE_TOO_CLOSE)
  {
    exploreEnter(EXPLORE_BACK);
    return;
  }
  if (explore_distance < EXPLORE_TURN)
  {
    explorePivot();
    return;
  }

  int target = battery_voltage < EXPLORE_WEAK_BATTERY ? EXPLORE_WEAK_SPEED : EXPLORE_MAX_SPEED;
  if (explore_distance < EXPLORE_SLOW)
  {
    if (!explore_encounter)
    {
      explore_encounter = true;
      if (left_near == right_near) // otherwise the infrared sensors have already decided
      {
        exploreChooseSide();
      }
    }
    // 0 when the obstacle comes into range, 1 when it is time to turn on the spot
    float closeness = (EXPLORE_SLOW - explore_distance) / (EXPLORE_SLOW - EXPLORE_TURN);
    target -= closeness * (target - EXPLORE_MIN_SPEED);
    auto_turn = explore_side * closeness * EXPLORE_BEND;
    explore_goal = exploreHeading();
    explore_plan_time = millis();
  }
  else
  {
    explore_encounter = false;
    if (millis() - explore_plan_time > EXPLORE_PLAN_TIME)
    {
      // Open space: keep straight, or lean towards a side that is less visited than ahead.
      explore_plan_time = millis();
      exploreChooseSide();
      explore_goal = exploreHeading();
      if (exploreVisits(explore_side * 50) < exploreVisits(0))
      {
        explore_goal += explore_side * (int)(20 + chance(30));
      }
    }
    // Before the first turn the sign of the gyro is unknown: just drive.
    float correction = (explore_goal - exploreHeading()) * EXPLORE_HEADING_GAIN;
    auto_turn = constrain(correction, -EXPLORE_HEADING_TURN, EXPLORE_HEADING_TURN);
  }
  if (left_near || right_near)
  {
    // One side: steer away from it. Both sides: a narrow passage, stay in the middle.
    target = min(target, 25);
    float away = (right_level - left_level) * 15;
    auto_turn = constrain(away, -EXPLORE_BEND, EXPLORE_BEND);
    explore_goal = exploreHeading();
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
    exploreNewDistance();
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
  exploreTrack();

  unsigned long elapsed = millis() - explore_state_time;
  bool left_near = left_level > EXPLORE_NEAR;
  bool right_near = right_level > EXPLORE_NEAR;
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
    exploreDrive(new_distance, left_near, right_near);
    break;

  case EXPLORE_BACK:
    auto_speed = EXPLORE_BACK_SPEED; // slowly: nothing sees what is behind
    auto_turn = 0;
    if (carAngle() > EXPLORE_BACK_PUSH_ANGLE || abs(wheelSpeed()) > EXPLORE_MOVING)
    {
      explore_free_time = millis();
    }
    if (millis() - explore_free_time > EXPLORE_PUSH_TIME || turned > EXPLORE_BACK_YAW)
    {
      releasePush();
      explorePivot();
    }
    else if (carDistance() < explore_state_distance - EXPLORE_BACK_DISTANCE || elapsed > EXPLORE_BACK_TIME)
    {
      explorePivot();
    }
    break;

  case EXPLORE_PIVOT:
  {
    // Brake: with 0 the car would roll on for almost twice as far.
    float rolling = wheelSpeed();
    auto_speed = rolling > EXPLORE_BRAKE_SPEED ? -rolling * EXPLORE_BRAKE_GAIN : 0;
    if (explore_after_back && explore_turn_best == 0 && rolling < EXPLORE_ROLLING_BACK && elapsed < EXPLORE_BRAKING_TIME)
    {
      // Still rolling backwards: a wheel that catches something while turning
      // throws the car over. Stop first, then turn.
      auto_turn = 0;
      explore_heading = carHeading();
      explore_turn_time = millis();
      explore_free_time = millis();
      break;
    }
    auto_turn = explore_side * EXPLORE_TURN_SPEED;
    float progress = (carHeading() - explore_heading) * gyro_side * explore_side; // 0 while gyro_side is unknown
    if (progress > explore_turn_best + 2)
    {
      explore_turn_best = progress;
      explore_turn_time = millis();
    }
    bool snagged = explore_turn_best > 10 &&
                   (progress < explore_turn_best - EXPLORE_SNAG_ANGLE || millis() - explore_turn_time > EXPLORE_SNAG_TIME);
    if (gyro_side == 0 && turned > 15)
    {
      gyro_side = (carHeading() > explore_heading) == (explore_side > 0) ? 1 : -1;
      exploreClearMap(); // the map was drawn without a heading
    }
    bool trapped = explore_pivots >= EXPLORE_TRAP_PIVOTS;
    bool sure = explore_no_way_out || (trapped && explore_last_distance >= EXPLORE_WIDE);
    float min_angle = trapped && !sure ? EXPLORE_ESCAPE_ANGLE : EXPLORE_MIN_ANGLE;
    bool open = explore_last_distance >= EXPLORE_OPEN && explore_distance >= EXPLORE_OPEN && !left_near && !right_near;
    if (new_distance && turned >= min_angle && open)
    {
      // Leave towards a place that has not been visited much, and get less
      // demanding while turning.
      float extra = turned - min_angle;
      if (sure || exploreVisits(0) <= 2 + extra / EXPLORE_VISITS_ANGLE || extra >= EXPLORE_EXTRA_ANGLE)
      {
        if (trapped)
        {
          explore_pivots = 0;
        }
        explore_no_way_out = false;
        explore_goal = exploreHeading();
        explore_plan_time = millis();
        exploreChooseSide();
        exploreEnter(EXPLORE_DRIVE);
        break;
      }
    }
    if (carAngle() < EXPLORE_PIVOT_PUSH_ANGLE || rolling < EXPLORE_ROLLING_BACK || (explore_after_back && elapsed < EXPLORE_SETTLE_TIME))
    {
      explore_free_time = millis();
    }
    if (snagged || millis() - explore_free_time > EXPLORE_PUSH_TIME) // turning against something
    {
      exploreEnter(EXPLORE_BACK);
    }
    else if (elapsed > EXPLORE_BLOCKED_TIME + (explore_after_back ? EXPLORE_BRAKING_TIME : 0) && turned < 8) // something holds the car: try the other way
    {
      explore_side = -explore_side;
      exploreEnter(EXPLORE_BACK);
    }
    else if (turned >= EXPLORE_MAX_ANGLE + (trapped ? 100 : 0) || elapsed > (trapped ? EXPLORE_ESCAPE_TIMEOUT : EXPLORE_TURN_TIMEOUT))
    {
      explore_no_way_out = true;
      exploreEnter(EXPLORE_BACK); // no way out from here: make room and try again
    }
    break;
  }
  }

  if (explore_state == EXPLORE_BACK)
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
