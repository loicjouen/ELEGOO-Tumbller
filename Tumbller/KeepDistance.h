// Keep-distance mode: stay about 20 cm from a hand and turn towards it.
const float HOLD_DISTANCE = 20;             // cm
const float HOLD_DEADBAND = 2;              // cm, stand still within this error
const float HOLD_RANGE = 50;                // cm, anything further away is not the hand
const float HOLD_GAIN = 2.2;                // speed per cm of error
const int HOLD_MAX_SPEED = 45;
const int HOLD_MAX_STEP = 7;                // speed change per measurement, for smooth starts
const float HOLD_TURN_GAIN = 25;            // turn speed per unit of left/right difference
const float HOLD_TURN_DEADBAND = 0.8;       // smaller left/right differences are ignored
const int HOLD_MAX_TURN = 70;
const int HOLD_SEARCH_TURN = 50;            // the hand left the view: keep turning to its last side...
const unsigned long HOLD_SEARCH_TIME = 1000; // ...for at most this long (ms)
const unsigned long HOLD_LOST_TIME = 300;   // ms without seeing the hand before stopping
float hold_samples[3];
unsigned char hold_sample_count = 0;
unsigned long hold_seen_time = 0;
char hold_side = 0; // last side where the hand was seen: 1 left, -1 right
unsigned long hold_side_time = 0;

void keepDistanceStart()
{
  auto_speed = 0;
  auto_turn = 0;
  hold_sample_count = 0;
  hold_side = 0;
}

// Speed for a given distance: 0 near HOLD_DISTANCE, then proportional to the error.
int keepDistanceSpeed(float distance)
{
  float error = distance - HOLD_DISTANCE;
  if (abs(error) <= HOLD_DEADBAND)
  {
    return 0;
  }
  error += error > 0 ? -HOLD_DEADBAND : HOLD_DEADBAND;
  float speed = error * HOLD_GAIN;
  return constrain(speed, -HOLD_MAX_SPEED, HOLD_MAX_SPEED);
}

void keepDistanceMode()
{
  if (motion_mode == STOP || motion_mode == START)
  {
    keepDistanceStart();
    return;
  }

  if (distance_updated)
  {
    distance_updated = false;
    if (distance_value > 0 && distance_value < HOLD_RANGE)
    {
      hold_seen_time = millis();
      hold_samples[0] = hold_samples[1];
      hold_samples[1] = hold_samples[2];
      hold_samples[2] = distance_value;
      if (hold_sample_count < 3)
      {
        hold_sample_count++;
      }
      if (hold_sample_count == 3)
      {
        // The median ignores a single wrong echo.
        float a = hold_samples[0], b = hold_samples[1], c = hold_samples[2];
        float median = max(min(a, b), min(max(a, b), c));
        int step = keepDistanceSpeed(median) - auto_speed;
        auto_speed += constrain(step, -HOLD_MAX_STEP, HOLD_MAX_STEP);
      }
    }
  }
  bool hand_lost = millis() - hold_seen_time > HOLD_LOST_TIME;
  if (hand_lost) // also covers a sensor that stops answering
  {
    auto_speed = 0;
    hold_sample_count = 0;
  }

  // The infrared sensors tell on which side the hand is. This also works while driving.
  float side = left_level - right_level;
  if (abs(side) > HOLD_TURN_DEADBAND)
  {
    float turn = side * HOLD_TURN_GAIN;
    auto_turn = constrain(turn, -HOLD_MAX_TURN, HOLD_MAX_TURN);
    hold_side = side > 0 ? 1 : -1;
    hold_side_time = millis();
  }
  else if (hand_lost && millis() - hold_side_time < HOLD_SEARCH_TIME)
  {
    auto_turn = hold_side * HOLD_SEARCH_TURN;
  }
  else
  {
    auto_turn = 0;
  }

  showMotion(auto_speed < 0 && auto_turn == 0, RGB::GREEN);
}
