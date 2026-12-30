#include <Arduino.h>
#include "Timer_utils.h"
#include "L293D.h"
#include "L298N.h"
#include "TB6612FNG.h"
#include "Cytron_MDD10A.h"
#include "Quadrature_enc.h"
#include "LPF_1.h"
#include "PID_P.h"

#define MAIN_LOOP_FREQ 250.0

Timer_utils<double> timer(MAIN_LOOP_FREQ);

TB6612FNG<double> motorDriver;
Quadrature_enc<double> encoderMotor_1;
Quadrature_enc<double> encoderMotor_2;

LPF_1<double> lpf_wMotor_1;
LPF_1<double> lpf_wMotor_2;
PID_P<double> controllerMotor_1;
PID_P<double> controllerMotor_2;

double actual_W_motor_1_raw  = 0.0;
double actual_W_motor_2_raw  = 0.0;
double actual_W_motor_1_filt = 0.0;
double actual_W_motor_2_filt = 0.0;

double target_W_motor_1 = 0.0;
double target_W_motor_2 = 0.0;

double Kp = 1.88;
double Ki = 14.0;
double Kd = 0.005;
double fc = 5.0;
double u_motor_1 = 0;
double u_motor_2 = 0;

void setup()
{
  Serial.begin(115200);

  timer.init(MAIN_LOOP_FREQ);

  motorDriver.config(PA6, 12, 255);
  motorDriver.configMotorA(PA3, PA5, PA4, false);
  motorDriver.configMotorB(PB1, PA7, PB0, false);

  motorDriver.init();
  motorDriver.initMotorA();
  motorDriver.initMotorB();

  motorDriver.enableMotorA();
  motorDriver.enableMotorB();

  encoderMotor_1.config(5800, PB12, PB13, []() { encoderMotor_1.isrFunction(); }, true);
  encoderMotor_2.config(5800, PB14, PB15, []() { encoderMotor_2.isrFunction(); }, true);
  encoderMotor_1.init();
  encoderMotor_2.init();

  lpf_wMotor_1.config(fc, 1.0/MAIN_LOOP_FREQ);
  lpf_wMotor_2.config(fc, 1.0/MAIN_LOOP_FREQ);

  controllerMotor_1.init(1.0/MAIN_LOOP_FREQ, Kp, Ki, Kd, 9.4, 12.0, false);
  controllerMotor_2.init(1.0/MAIN_LOOP_FREQ, Kp, Ki, Kd, 9.4, 12.0, false);
}

void loop()
{
  encoderMotor_1.update();
  encoderMotor_2.update();

  actual_W_motor_1_raw = encoderMotor_1.getAngularSpeed();
  actual_W_motor_2_raw = encoderMotor_2.getAngularSpeed();

  actual_W_motor_1_filt = lpf_wMotor_1.update(actual_W_motor_1_raw);
  actual_W_motor_2_filt = lpf_wMotor_2.update(actual_W_motor_2_raw);
  
  while (Serial.available() > 0)
  {
    target_W_motor_1 = Serial.readString().toDouble() * DEG_TO_RAD;
    target_W_motor_2 = target_W_motor_1;
  }
  
  u_motor_1 = 0*controllerMotor_1.update(target_W_motor_1, actual_W_motor_1_filt);
  u_motor_2 = controllerMotor_2.update(target_W_motor_2, actual_W_motor_2_filt);

  motorDriver.commandMotorA(u_motor_1);
  motorDriver.commandMotorB(u_motor_2);

  Serial.print(target_W_motor_2 * RAD_TO_DEG);
  Serial.print(",");
  Serial.print(actual_W_motor_2_filt * RAD_TO_DEG);
  Serial.print(",");
  Serial.print(u_motor_2);
  Serial.print(",");
  Serial.println(0);

  timer.sleep();
}
