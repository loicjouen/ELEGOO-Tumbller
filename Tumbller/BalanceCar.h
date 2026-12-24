/*
 * @Description: In User Settings Edit
 * @Author: your name
 * @Date: 2019-10-08 09:35:07
 * @LastEditTime: 2019-10-11 16:25:04
 * @LastEditors: Please set LastEditors
 */
#include "MsTimer2.h"
#include "KalmanFilter.h"
#include "I2Cdev.h"
#include "EnableInterrupt.h"
//#include "MPU6050_6Axis_MotionApps20.h"

#include "MPU6050.h"
#include "Wire.h"
#include <util/atomic.h>
MPU6050 mpu;
KalmanFilter kalmanfilter;

//Setting PID parameters

double kp_balance = 55, kd_balance = 0.75;
double kp_speed = 10, ki_speed = 0.26;
double kp_turn = 2.5, kd_turn = 0.5;

//Setting MPU6050 calibration parameters
double angle_zero = 0;            //x axle angle calibration
double angular_velocity_zero = 0; //x axle angular velocity calibration

volatile unsigned long encoder_count_right_a = 0;
volatile unsigned long encoder_count_left_a = 0;
int16_t ax, ay, az, gx, gy, gz;
float dt = 0.005, Q_angle = 0.001, Q_gyro = 0.005, R_angle = 0.5, C_0 = 1, K1 = 0.05;

int encoder_left_pulse_num_speed = 0;
int encoder_right_pulse_num_speed = 0;
double speed_control_output = 0;
double rotation_control_output = 0;
double speed_filter = 0;
int speed_control_period_count = 0;
double car_speed_integeral = 0;
double speed_filter_old = 0;
int setting_car_speed = 0;
int setting_turn_speed = 0;
double pwm_left = 0;
double pwm_right = 0;
volatile float kalmanfilter_angle;

// Number of consecutive failed MPU6050 reads (5 ms each) before the motors are cut.
const unsigned char MPU_MAX_FAILURES = 5;
unsigned char mpu_failures = 0;

// A float takes several instructions to read on AVR, so the control interrupt
// could change it halfway through. Use this from loop() code.
float carAngle()
{
  float angle;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
  {
    angle = kalmanfilter_angle;
  }
  return angle;
}
// char balance_angle_min = -27;
// char balance_angle_max = 27;
char balance_angle_min = -22;
char balance_angle_max = 22;

void carStop()
{
  digitalWrite(AIN1, HIGH);
  digitalWrite(BIN1, LOW);
  digitalWrite(STBY_PIN, battery_lockout ? LOW : HIGH);
  analogWrite(PWMA_LEFT, 0);
  analogWrite(PWMB_RIGHT, 0);
}

void carForward(unsigned char speed)
{
  digitalWrite(AIN1, 0);
  digitalWrite(BIN1, 0);
  analogWrite(PWMA_LEFT, speed);
  analogWrite(PWMB_RIGHT, speed);
}

void carBack(unsigned char speed)
{
  digitalWrite(AIN1, 1);
  digitalWrite(BIN1, 1);
  analogWrite(PWMA_LEFT, speed);
  analogWrite(PWMB_RIGHT, speed);
}

// Same as mpu.getMotion6(), but reports whether the sensor actually answered.
bool readMotion6()
{
  uint8_t data[14];
  if (I2Cdev::readBytes(MPU6050_DEFAULT_ADDRESS, MPU6050_RA_ACCEL_XOUT_H, 14, data) != 14)
  {
    return false;
  }
  ax = (((int16_t)data[0]) << 8) | data[1];
  ay = (((int16_t)data[2]) << 8) | data[3];
  az = (((int16_t)data[4]) << 8) | data[5];
  gx = (((int16_t)data[8]) << 8) | data[9];
  gy = (((int16_t)data[10]) << 8) | data[11];
  gz = (((int16_t)data[12]) << 8) | data[13];
  return true;
}

// Average the gyro at power-up. If the car is being moved (or the sensor fails),
// the factory default offsets are kept.
void calibrateGyro()
{
  const int samples = 100;
  const int max_spread = 130; // about 1 deg/s
  long sum_x = 0, sum_z = 0;
  int16_t min_x = 32767, max_x = -32768, min_z = 32767, max_z = -32768;
  for (int i = 0; i < samples; i++)
  {
    if (!readMotion6())
    {
      return;
    }
    sum_x += gx;
    sum_z += gz;
    min_x = min(min_x, gx);
    max_x = max(max_x, gx);
    min_z = min(min_z, gz);
    max_z = max(max_z, gz);
    delay(2);
  }
  if ((long)max_x - min_x > max_spread || (long)max_z - min_z > max_spread)
  {
    return;
  }
  kalmanfilter.gyro_x_offset = (float)sum_x / samples;
  kalmanfilter.gyro_z_offset = (float)sum_z / samples;
}

void balanceCar()
{
  // Interrupts are still disabled here: take the encoder counts before
  // re-enabling them, otherwise pulses can be lost.
  encoder_left_pulse_num_speed += pwm_left < 0 ? -encoder_count_left_a : encoder_count_left_a;
  encoder_right_pulse_num_speed += pwm_right < 0 ? -encoder_count_right_a : encoder_count_right_a;
  encoder_count_left_a = 0;
  encoder_count_right_a = 0;
  sei();
  if (!readMotion6())
  {
    // Skip an isolated failure, but never keep driving without a sensor.
    if (mpu_failures < MPU_MAX_FAILURES)
    {
      mpu_failures++;
    }
    if (mpu_failures >= MPU_MAX_FAILURES)
    {
      motion_mode = STOP;
      car_speed_integeral = 0;
      setting_car_speed = 0;
      pwm_left = 0;
      pwm_right = 0;
      carStop();
    }
    return;
  }
  mpu_failures = 0;
  if (battery_lockout)
  {
    motion_mode = STOP;
  }
  kalmanfilter.Angle(ax, ay, az, gx, gy, gz, dt, Q_angle, Q_gyro, R_angle, C_0, K1);
  kalmanfilter_angle = kalmanfilter.angle;
  double balance_control_output = kp_balance * (kalmanfilter_angle - angle_zero) + kd_balance * (kalmanfilter.Gyro_x - angular_velocity_zero);

  speed_control_period_count++; 
  if (speed_control_period_count >= 8)
  {
    speed_control_period_count = 0;
    double car_speed = (encoder_left_pulse_num_speed + encoder_right_pulse_num_speed) * 0.5;
    encoder_left_pulse_num_speed = 0;
    encoder_right_pulse_num_speed = 0;
    speed_filter = speed_filter_old * 0.7 + car_speed * 0.3;
    speed_filter_old = speed_filter;
    car_speed_integeral += speed_filter;
    car_speed_integeral += -setting_car_speed;
    car_speed_integeral = constrain(car_speed_integeral, -3000, 3000);
    speed_control_output = -kp_speed * speed_filter - ki_speed * car_speed_integeral;
    rotation_control_output = setting_turn_speed + kd_turn * kalmanfilter.Gyro_z;
  }

  pwm_left = balance_control_output - speed_control_output - rotation_control_output;
  pwm_right = balance_control_output - speed_control_output + rotation_control_output;

  pwm_left = constrain(pwm_left, -255, 255);
  pwm_right = constrain(pwm_right, -255, 255);
  if (motion_mode != START && motion_mode != STOP && (kalmanfilter_angle < balance_angle_min || balance_angle_max < kalmanfilter_angle))
  {
    motion_mode = STOP;
    carStop();
  }

  if (motion_mode == STOP && key_flag != '4')
  {
    car_speed_integeral = 0;
    setting_car_speed = 0;
    pwm_left = 0;
    pwm_right = 0;
    carStop();
  }
  else if (motion_mode == STOP)
  {
    car_speed_integeral = 0;
    setting_car_speed = 0;
    pwm_left = 0;
    pwm_right = 0;
  }
  else
  {
    if (pwm_left < 0)
    {
      digitalWrite(AIN1, 1);
      analogWrite(PWMA_LEFT, -pwm_left);
    }
    else
    {
      digitalWrite(AIN1, 0);
      analogWrite(PWMA_LEFT, pwm_left);
    }
    if (pwm_right < 0)
    {
      digitalWrite(BIN1, 1);
      analogWrite(PWMB_RIGHT, -pwm_right);
    }
    else
    {
      digitalWrite(BIN1, 0);
      analogWrite(PWMB_RIGHT, pwm_right);
    }
  }
}

void encoderCountRightA()
{
  encoder_count_right_a++;
}

void encoderCountLeftA()
{
  encoder_count_left_a++;
}

void carInitialize()
{
  pinMode(AIN1, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(PWMA_LEFT, OUTPUT);
  pinMode(PWMB_RIGHT, OUTPUT);
  pinMode(STBY_PIN, OUTPUT);
  carStop();
  Wire.begin();
  Wire.setWireTimeout(3000, true); // a stuck I2C bus must not freeze the control loop
  mpu.initialize();
  delay(100); // let the gyro settle after wake-up
  calibrateGyro();
  enableInterrupt(ENCODER_LEFT_A_PIN | PINCHANGEINTERRUPT, encoderCountLeftA, CHANGE);
  enableInterrupt(ENCODER_RIGHT_A_PIN, encoderCountRightA, CHANGE);
  MsTimer2::set(5, balanceCar);
  MsTimer2::start();
}
