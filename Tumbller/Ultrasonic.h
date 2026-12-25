// Distance ahead (ultrasonic) and obstacles on the left and right (infrared).
#include "EnableInterrupt.h"

volatile char measure_flag = 0;
volatile unsigned long echo_duration = 0;
double distance_value = 0;
bool distance_updated = false; // a new echo has arrived
unsigned long measure_prev_time = 0;
unsigned long get_distance_prev_time = 0;
unsigned long ir_send_time = 0;
unsigned char left_receive_flag = 0;
volatile unsigned int left_count = 0;
unsigned long left_count_time = 0;

unsigned char right_receive_flag = 0;
volatile unsigned int right_count = 0;
// Smoothed number of infrared echoes per 50 ms (0 to about 5).
float left_level = 0;
float right_level = 0;
unsigned long right_count_time = 0;

// Send about 40 pulses at 38 kHz.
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

// Count the falling and rising edges of an echo as one.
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
    left_level = (left_level + takeCount(left_count)) / 2;
    left_count_time = millis();
  }

  if (millis() - right_count_time > 50)
  {
    right_level = (right_level + takeCount(right_count)) / 2;
    right_count_time = millis();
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
