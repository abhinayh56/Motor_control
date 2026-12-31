#ifndef TB6612FNG_H
#define TB6612FNG_H

#include <stdint.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pwm.h>

template <typename T>
class TB6612FNG
{
public:
  TB6612FNG();

  ~TB6612FNG() = default;

  void config(const struct gpio_dt_spec &standby, T voltInDriver);

  void configMotorA(const struct pwm_dt_spec &pwm, const struct gpio_dt_spec &in1, const struct gpio_dt_spec &in2, bool reverse);

  void configMotorB(const struct pwm_dt_spec &pwm, const struct gpio_dt_spec &in1, const struct gpio_dt_spec &in2, bool reverse);

  int init();

  int initMotorA();
  
  int initMotorB();

  void disableMotorA();
  void disableMotorB();

  void enableMotorA();
  void enableMotorB();

  void commandMotorA(T voltInMotorA);
  void commandMotorB(T voltInMotorB);

  void eStopDrive();
  void enableDrive();

private:
  void commandMotor(const struct pwm_dt_spec &pwm, const struct gpio_dt_spec &in1, const struct gpio_dt_spec &in2, T voltage, bool reverse);

  void stopMotor(const struct pwm_dt_spec &pwm, const struct gpio_dt_spec &in1, const struct gpio_dt_spec &in2);

private:
  struct gpio_dt_spec m_standby{};

  struct pwm_dt_spec m_pwmA{};
  struct gpio_dt_spec m_inA1{};
  struct gpio_dt_spec m_inA2{};

  struct pwm_dt_spec m_pwmB{};
  struct gpio_dt_spec m_inB1{};
  struct gpio_dt_spec m_inB2{};

  bool m_reverseMotorA = false;
  bool m_reverseMotorB = false;

  T m_voltInDriver{};
};

#include "TB6612FNG.tpp"

#endif