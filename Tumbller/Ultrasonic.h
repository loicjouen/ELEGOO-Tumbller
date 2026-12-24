#include "EnableInterrupt.h"

bool left_flag[10] = {false};
unsigned char left_count_flag = 0;
unsigned char left_index = 0;
bool right_flag[10] = {false};
unsigned char right_count_flag = 0;
unsigned char right_index = 0;

volatile char measure_flag = 0;
volatile unsigned long echo_duration = 0;
double distance_value = 0;
bool distance_updated = false; // a new echo has arrived
unsigned long measure_prev_time = 0;
unsigned long get_distance_prev_time = 0;
char obstacle_avoidance_flag = 0;
unsigned long obstacle_avoidance_prev_time = 0;
long int turn_count = 0;

unsigned long ir_send_time = 0;
unsigned char left_receive_flag = 0;
volatile unsigned int left_count = 0;
unsigned long left_count_time = 0;
bool left_is_obstacle = false;

unsigned char right_receive_flag = 0;
volatile unsigned int right_count = 0;
// Smoothed number of infrared echoes per 50 ms (0 to about 3), faster and finer than *_is_obstacle.
float left_level = 0;
float right_level = 0;
unsigned long right_count_time = 0;
bool right_is_obstacle = false;

void rightFilter(bool value)
{
  if (right_flag[right_index])
    right_count_flag--;
  if (value)
    right_count_flag++;
  right_flag[right_index] = value;
  right_index++;
  if (right_index >= 10)
    right_index = 0;
}
void leftFilter(bool value)
{
  if (left_flag[left_index])
    left_count_flag--;
  if (value)
    left_count_flag++;
  left_flag[left_index] = value;
  left_index++;
  if (left_index >= 10)
    left_index = 0;
}
/**
 * @brief 发送40个38KHz的脉冲
 * 
 * @param pin 产生脉冲的引脚
 */
void send38K(int pin)
{
  for (int i = 0; i < 39; i++)
  {
    digitalWrite(pin, LOW);
    delayMicroseconds(9);
    digitalWrite(pin, HIGH);
    delayMicroseconds(9);
  }
}

/**
 * @brief 接收引脚中断服务函数
 * 
 */
void leftReceive()
{
  if (left_receive_flag == 0)
  {
    left_receive_flag = 1;
    enableInterrupt(LEFT_RECEIVE_PIN, leftReceive, RISING);
  }
  else if (left_receive_flag == 1)
  {
    left_count++;
    left_receive_flag = 0;
    enableInterrupt(LEFT_RECEIVE_PIN, leftReceive, FALLING);
  }
}
void rightReceive()
{
  if (right_receive_flag == 0)
  {
    right_receive_flag = 1;
    enableInterrupt(RIGHT_RECEIVE_PIN, rightReceive, RISING);
  }
  else if (right_receive_flag == 1)
  {
    right_count++;
    right_receive_flag = 0;
    enableInterrupt(RIGHT_RECEIVE_PIN, rightReceive, FALLING);
  }
}

void ultrasonicInit()
{
  pinMode(ECHO_PIN, INPUT);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(IR_SEND_PIN, OUTPUT);
  pinMode(LEFT_RECEIVE_PIN, INPUT_PULLUP);
  pinMode(RIGHT_RECEIVE_PIN, INPUT_PULLUP);
  enableInterrupt(LEFT_RECEIVE_PIN, leftReceive, FALLING);
  enableInterrupt(RIGHT_RECEIVE_PIN, rightReceive, FALLING);
}

// Read and clear a counter that is incremented by an interrupt.
unsigned int takeCount(volatile unsigned int &counter)
{
  unsigned int value;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
  {
    value = counter;
    counter = 0;
  }
  return value;
}

void checkObstacle()
{
  if (millis() - ir_send_time > 15)
  {
    send38K(IR_SEND_PIN);
    ir_send_time = millis();
  }

  if (millis() - left_count_time > 50)
  {
    unsigned int count = takeCount(left_count);
    left_level = (left_level + count) / 2;
    if (count >= 3)
    {
      left_is_obstacle = true;
      leftFilter(true);
    }
    else
    {
      left_is_obstacle = false;
      leftFilter(false);
    }

    if (left_count_flag >= 5)
    {
      left_is_obstacle = true;
    }
    else
    {
      left_is_obstacle = false;
    }

    left_count_time = millis();
  }

  if (millis() - right_count_time > 50)
  {
    unsigned int count = takeCount(right_count);
    right_level = (right_level + count) / 2;
    if (count >= 3)
    {
      rightFilter(true);
    }
    else
    {
      rightFilter(false);
    }

    if (right_count_flag >= 5)
    {
      right_is_obstacle = true;
    }
    else
    {
      right_is_obstacle = false;
    }

    right_count_time = millis();
  }
}

void obstacleAvoidanceMode()
{
  unsigned int super_min = 3;
  unsigned int distance_min = 10;
  unsigned int distance_max = 45;
  unsigned int super_max = 400;

  if (left_is_obstacle && right_is_obstacle)
  {
    if (distance_value >= distance_min && distance_value <= distance_max)
    {
      if (turn_count >= 0)
      {
        motion_mode = TURNRIGHT;
        rgb.flashYellowColorRight();
        turn_count++;
      }
      else
      {
        motion_mode = TURNLEFT;
        rgb.flashYellowColorLeft();
        turn_count--;
      }
    }
    else
    {
      motion_mode = BACKWARD;
      rgb.flashYellowColorback();
    }
  }
  else if (left_is_obstacle && !right_is_obstacle)
  {
    motion_mode = TURNRIGHT;
    rgb.flashYellowColorRight();
    turn_count++;
  }
  else if (!left_is_obstacle && right_is_obstacle)
  {
    motion_mode = TURNLEFT;
    rgb.flashYellowColorLeft();
    turn_count--;
  }
  else
  {
    switch (obstacle_avoidance_flag)
    {
    case 0:
      if (distance_value < distance_max || distance_value > super_max)
      {
        obstacle_avoidance_flag = 1;
        motion_mode = STANDBY;
        rgb.brightYellowColor();
      }
      else
      {
        motion_mode = FORWARD;
        rgb.flashYellowColorFront();
      }
      break;
    case 1:
      if (distance_value >= distance_max && distance_value <= super_max)
      {
        obstacle_avoidance_flag = 0;
        motion_mode = FORWARD;
        rgb.flashYellowColorFront();
      }
      else if (distance_value >= super_min && distance_value <= distance_min)
      {
        motion_mode = BACKWARD;
        rgb.flashYellowColorback();
      }
      else
      {
        if (turn_count >= 0)
        {
          motion_mode = TURNRIGHT;
          rgb.flashYellowColorRight();
          turn_count++;
        }
        else
        {
          motion_mode = TURNLEFT;
          rgb.flashYellowColorLeft();
          turn_count--;
        }
      }
      break;
    default:
      break;
    }
  }
}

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
int hold_speed = 0;
int hold_turn = 0;
float hold_samples[3];
unsigned char hold_sample_count = 0;
unsigned long hold_seen_time = 0;
char hold_side = 0; // last side where the hand was seen: 1 left, -1 right
unsigned long hold_side_time = 0;

void keepDistanceStart()
{
  hold_speed = 0;
  hold_turn = 0;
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
        int step = keepDistanceSpeed(median) - hold_speed;
        hold_speed += constrain(step, -HOLD_MAX_STEP, HOLD_MAX_STEP);
      }
    }
  }
  bool hand_lost = millis() - hold_seen_time > HOLD_LOST_TIME;
  if (hand_lost) // also covers a sensor that stops answering
  {
    hold_speed = 0;
    hold_sample_count = 0;
  }

  // The infrared sensors tell on which side the hand is. This also works while driving.
  float side = left_level - right_level;
  if (abs(side) > HOLD_TURN_DEADBAND)
  {
    float turn = side * HOLD_TURN_GAIN;
    hold_turn = constrain(turn, -HOLD_MAX_TURN, HOLD_MAX_TURN);
    hold_side = side > 0 ? 1 : -1;
    hold_side_time = millis();
  }
  else if (hand_lost && millis() - hold_side_time < HOLD_SEARCH_TIME)
  {
    hold_turn = hold_side * HOLD_SEARCH_TURN;
  }
  else
  {
    hold_turn = 0;
  }

  if (hold_turn > 0)
  {
    motion_mode = TURNLEFT;
    rgb.flashGreenColorLeft();
  }
  else if (hold_turn < 0)
  {
    motion_mode = TURNRIGHT;
    rgb.flashGreenColorRight();
  }
  else if (hold_speed > 0)
  {
    motion_mode = FORWARD;
    rgb.flashGreenColorFront();
  }
  else if (hold_speed < 0)
  {
    motion_mode = BACKWARD;
    rgb.flashGreenColorback();
  }
  else
  {
    motion_mode = STANDBY;
    rgb.brightGreenColor();
  }
}

void measureDistance()
{
  if (measure_flag == 0)
  {
    measure_prev_time = micros();
    attachPinChangeInterrupt(ECHO_PIN, measureDistance, FALLING);
    measure_flag = 1;
  }
  else if (measure_flag == 1)
  {
    echo_duration = micros() - measure_prev_time;
    measure_flag = 2;
  }
}

void getDistance()
{
  if (measure_flag == 2) // echo complete: the interrupt no longer touches echo_duration
  {
    distance_value = echo_duration * 0.017; //340.29 m/s / 2 -> (340.29*100 cm) /(1000*1000 us) / 2 = 0.0170145
    distance_updated = true;
    measure_flag = 3;
  }
  if (millis() - get_distance_prev_time > 50)
  {
    get_distance_prev_time = millis();
    measure_flag = 0;
    attachPinChangeInterrupt(ECHO_PIN, measureDistance, RISING);
    digitalWrite(TRIG_PIN, LOW);
    delayMicroseconds(2);
    digitalWrite(TRIG_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG_PIN, LOW);
  }
}
