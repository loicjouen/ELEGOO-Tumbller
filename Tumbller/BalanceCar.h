#include "MsTimer2.h"
#include "KalmanFilter.h"
#include "I2Cdev.h"
#include "EnableInterrupt.h"

#include "MPU6050.h"
#include "Wire.h"
#include <util/atomic.h>
#include <avr/wdt.h>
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
float dt = 0.005, Q_angle = 0.001, Q_gyro = 0.005, R_angle = 0.5, C_0 = 1;

int encoder_left_pulse_num_speed = 0;
int encoder_right_pulse_num_speed = 0;
double speed_control_output = 0;
double rotation_control_output = 0;
volatile double speed_filter = 0;
int speed_control_period_count = 0;
double car_speed_integeral = 0;
double speed_filter_old = 0;
int setting_car_speed = 0;
int setting_turn_speed = 0;
double pwm_left = 0;
double pwm_right = 0;
volatile float kalmanfilter_angle;
volatile float car_distance = 0;
volatile float car_heading = 0; // degrees, only meaningful as a difference over a few seconds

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

float carHeading()
{
  float heading;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
  {
    heading = car_heading;
  }
  return heading;
}

// Distance driven, in encoder pulses (average of both wheels, negative backwards).
float carDistance()
{
  float distance;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
  {
    distance = car_distance;
  }
  return distance;
}

// Measured speed, in the same unit as setting_car_speed.
float wheelSpeed()
{
  float speed;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
  {
    speed = speed_filter;
  }
  return speed;
}
char balance_angle_min = -22;
char balance_angle_max = 22;

// The control interrupt runs every 5 ms, so 200 ticks are 1 s.
const float RESTART_ANGLE = 15;            // the car must be held closer to vertical than this...
const unsigned char RESTART_TICKS = 60;    // ...for this long before the motors restart
const unsigned char RUNAWAY_TICKS = 200;   // both motors at full power for this long: lifted or stuck
const unsigned int RUNAWAY_HOLD_TICKS = 600; // pause after a runaway
volatile unsigned char upright_ticks = 0;
unsigned char saturated_ticks = 0;
volatile unsigned int hold_ticks = 0;

// The speed loop may ask for this much power at most, i.e. for a lean of about
// 8 degrees (440 / kp_balance). Pushing against an obstacle used to build up a
// larger lean, and the car fell when the obstacle gave way.
const double SPEED_OUTPUT_MAX = 440;
const unsigned char RELEASE_PERIODS = 15; // 40 ms each, to let go of a push smoothly
volatile unsigned char release_periods = 0;
volatile bool manual_drive = false; // loop() is driving the motors itself (key '4')

void carStop()
{
  digitalWrite(AIN1, HIGH);
  digitalWrite(BIN1, LOW);
  digitalWrite(STBY_PIN, battery_lockout ? LOW : HIGH);
  analogWrite(PWMA_LEFT, 0);
  analogWrite(PWMB_RIGHT, 0);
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

// Average the gyro at power-up and start the filter from the real angle. If the car is being moved (or the sensor fails),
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
  kalmanfilter.angle = atan2(ay, az) * 57.3; // otherwise it starts at 0, even lying down
  kalmanfilter_angle = kalmanfilter.angle;
  if ((long)max_x - min_x > max_spread || (long)max_z - min_z > max_spread)
  {
    return;
  }
  kalmanfilter.gyro_x_offset = (float)sum_x / samples;
  kalmanfilter.gyro_z_offset = (float)sum_z / samples;
}

// Forget everything the speed and turn loops accumulated, so that the car
// restarts cleanly after being stopped, moved or rolled by hand.
void resetControl()
{
  car_speed_integeral = 0;
  setting_car_speed = 0;
  setting_turn_speed = 0;
  speed_control_output = 0;
  rotation_control_output = 0;
  speed_filter = 0;
  speed_filter_old = 0;
  speed_control_period_count = 0;
  encoder_left_pulse_num_speed = 0;
  encoder_right_pulse_num_speed = 0;
  pwm_left = 0;
  pwm_right = 0;
  saturated_ticks = 0;
  release_periods = 0;
}

// Forget the push that built up against an obstacle. Otherwise the car keeps
// leaning on it instead of backing up.
void releasePush()
{
  release_periods = RELEASE_PERIODS; // one byte: no need to block the interrupt
}

enum SAFETY_REASON
{
  NO_STOP,
  SENSOR_FAILURE,
  RUNAWAY,
  FALLEN,
};
volatile unsigned char safety_reason = NO_STOP; // cause of the last safety stop

// Called from the control interrupt only.
void safetyStop(unsigned char reason)
{
  if (!safety_stop)
  {
    safety_reason = reason;
  }
  safety_stop = true;
  motion_mode = STOP;
  upright_ticks = 0;
  resetControl();
  carStop();
}

// Leave STOP once the car has been held upright long enough. Returns true if it restarted.
bool resumeBalance()
{
  bool ready;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
  {
    ready = !battery_lockout && hold_ticks == 0 && upright_ticks >= RESTART_TICKS;
    if (ready)
    {
      safety_stop = false;
      upright_ticks = 0;
      motion_mode = STANDBY;
    }
  }
  return ready;
}

void driveMotor(unsigned char direction_pin, unsigned char pwm_pin, double pwm)
{
  digitalWrite(direction_pin, pwm < 0 ? HIGH : LOW);
  analogWrite(pwm_pin, abs((int)pwm));
}

void balanceCar()
{
  wdt_reset(); // if this interrupt ever stops, the board resets and the motors are released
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
      safetyStop(SENSOR_FAILURE);
    }
    return;
  }
  mpu_failures = 0;
  if (hold_ticks > 0)
  {
    hold_ticks--;
  }
  if (battery_lockout || safety_stop)
  {
    motion_mode = STOP;
  }
  kalmanfilter.Angle(ay, az, gx, gz, dt, Q_angle, Q_gyro, R_angle, C_0);
  kalmanfilter_angle = kalmanfilter.angle;
  car_heading += kalmanfilter.Gyro_z * dt;
  double balance_control_output = kp_balance * (kalmanfilter_angle - angle_zero) + kd_balance * (kalmanfilter.Gyro_x - angular_velocity_zero);

  speed_control_period_count++; 
  if (speed_control_period_count >= 8)
  {
    speed_control_period_count = 0;
    double car_speed = (encoder_left_pulse_num_speed + encoder_right_pulse_num_speed) * 0.5;
    car_distance += car_speed;
    encoder_left_pulse_num_speed = 0;
    encoder_right_pulse_num_speed = 0;
    speed_filter = speed_filter_old * 0.7 + car_speed * 0.3;
    speed_filter_old = speed_filter;
    double speed_error = speed_filter - setting_car_speed;
    car_speed_integeral += speed_error;
    car_speed_integeral = constrain(car_speed_integeral, -3000, 3000);
    if (release_periods > 0)
    {
      release_periods--;
      car_speed_integeral *= 0.8;
    }
    speed_control_output = -kp_speed * speed_filter - ki_speed * car_speed_integeral;
    if (abs(speed_control_output) > SPEED_OUTPUT_MAX)
    {
      speed_control_output = constrain(speed_control_output, -SPEED_OUTPUT_MAX, SPEED_OUTPUT_MAX);
      if (speed_error * car_speed_integeral > 0) // do not accumulate what cannot be used
      {
        car_speed_integeral -= speed_error;
      }
    }
    rotation_control_output = setting_turn_speed + kd_turn * kalmanfilter.Gyro_z;
  }

  // Balance comes first: turning only gets the power that is left.
  double upright_output = balance_control_output - speed_control_output;
  double spare = max(255 - abs(upright_output), 0);
  double rotation = constrain(rotation_control_output, -spare, spare);
  pwm_left = upright_output - rotation;
  pwm_right = upright_output + rotation;

  pwm_left = constrain(pwm_left, -255, 255);
  pwm_right = constrain(pwm_right, -255, 255);
  bool fallen = kalmanfilter_angle < balance_angle_min || balance_angle_max < kalmanfilter_angle;
  if (motion_mode != START && motion_mode != STOP)
  {
    if (abs(pwm_left) >= 255 && abs(pwm_right) >= 255)
    {
      saturated_ticks++;
    }
    else
    {
      saturated_ticks = 0;
    }
    if (saturated_ticks >= RUNAWAY_TICKS)
    {
      hold_ticks = RUNAWAY_HOLD_TICKS;
      safetyStop(RUNAWAY);
    }
    else if (fallen)
    {
      safetyStop(FALLEN);
    }
  }

  if (motion_mode == STOP)
  {
    resetControl();
    if (abs(kalmanfilter_angle) > RESTART_ANGLE)
    {
      upright_ticks = 0;
    }
    else if (upright_ticks < RESTART_TICKS)
    {
      upright_ticks++;
    }
    if (!manual_drive)
    {
      carStop();
    }
  }
  else
  {
    upright_ticks = 0;
    driveMotor(AIN1, PWMA_LEFT, pwm_left);
    driveMotor(BIN1, PWMB_RIGHT, pwm_right);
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
  Wire.setClock(400000);           // shorter sensor reads leave more time to loop()
  mpu.initialize();
  mpu.setDLPFMode(MPU6050_DLPF_BW_98); // the sensor is read at 200 Hz: filter out faster vibrations
  delay(100); // let the gyro settle after wake-up
  calibrateGyro();
  enableInterrupt(ENCODER_LEFT_A_PIN | PINCHANGEINTERRUPT, encoderCountLeftA, CHANGE);
  enableInterrupt(ENCODER_RIGHT_A_PIN, encoderCountRightA, CHANGE);
  MsTimer2::set(5, balanceCar);
  MsTimer2::start();
  wdt_enable(WDTO_250MS);
}
