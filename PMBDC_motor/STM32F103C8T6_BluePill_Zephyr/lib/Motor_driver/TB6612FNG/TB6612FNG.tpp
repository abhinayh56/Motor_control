#ifndef TB6612FNG_TPP
#define TB6612FNG_TPP

template <typename T>
TB6612FNG<T>::TB6612FNG()
{
}

template <typename T>
void TB6612FNG<T>::config(const struct gpio_dt_spec &standby, T voltInDriver)
{
  m_standby = standby;
  m_voltInDriver = voltInDriver;
}

template <typename T>
void TB6612FNG<T>::configMotorA(const struct pwm_dt_spec &pwm, const struct gpio_dt_spec &in1, const struct gpio_dt_spec &in2, bool reverse)
{
  m_pwmA = pwm;
  m_inA1 = in1;
  m_inA2 = in2;
  m_reverseMotorA = reverse;
}

template <typename T>
void TB6612FNG<T>::configMotorB(const struct pwm_dt_spec &pwm, const struct gpio_dt_spec &in1, const struct gpio_dt_spec &in2, bool reverse)
{
  m_pwmB = pwm;
  m_inB1 = in1;
  m_inB2 = in2;
  m_reverseMotorB = reverse;
}

template <typename T>
int TB6612FNG<T>::init()
{
  if (!gpio_is_ready_dt(&m_standby))
    return -ENODEV;

  int ret = gpio_pin_configure_dt(&m_standby, GPIO_OUTPUT_INACTIVE);
  if (ret < 0)
    return ret;

  return 0;
}

template <typename T>
int TB6612FNG<T>::initMotorA()
{
  if (!pwm_is_ready_dt(&m_pwmA) || !gpio_is_ready_dt(&m_inA1) || !gpio_is_ready_dt(&m_inA2))
  {
    return -ENODEV;
  }

  int ret = gpio_pin_configure_dt(&m_inA1, GPIO_OUTPUT_INACTIVE);
  if (ret < 0)
    return ret;

  ret = gpio_pin_configure_dt(&m_inA2, GPIO_OUTPUT_INACTIVE);
  if (ret < 0)
    return ret;

  return pwm_set_pulse_dt(&m_pwmA, 0);
}

template <typename T>
int TB6612FNG<T>::initMotorB()
{
  if (!pwm_is_ready_dt(&m_pwmB) || !gpio_is_ready_dt(&m_inB1) || !gpio_is_ready_dt(&m_inB2))
  {
    return -ENODEV;
  }

  int ret = gpio_pin_configure_dt(&m_inB1, GPIO_OUTPUT_INACTIVE);
  if (ret < 0)
    return ret;

  ret = gpio_pin_configure_dt(&m_inB2, GPIO_OUTPUT_INACTIVE);
  if (ret < 0)
    return ret;

  return pwm_set_pulse_dt(&m_pwmB, 0);
}

template <typename T>
void TB6612FNG<T>::stopMotor(const struct pwm_dt_spec &pwm, const struct gpio_dt_spec &in1, const struct gpio_dt_spec &in2)
{
  gpio_pin_set_dt(&in1, 0);
  gpio_pin_set_dt(&in2, 0);
  pwm_set_pulse_dt(&pwm, 0);
}

template <typename T>
void TB6612FNG<T>::disableMotorA()
{
  stopMotor(m_pwmA, m_inA1, m_inA2);
}

template <typename T>
void TB6612FNG<T>::disableMotorB()
{
  stopMotor(m_pwmB, m_inB1, m_inB2);
}

template <typename T>
void TB6612FNG<T>::enableMotorA()
{
  gpio_pin_set_dt(&m_inA1, 1);
  gpio_pin_set_dt(&m_inA2, 0);
  pwm_set_pulse_dt(&m_pwmA, 0);
}

template <typename T>
void TB6612FNG<T>::enableMotorB()
{
  gpio_pin_set_dt(&m_inB1, 1);
  gpio_pin_set_dt(&m_inB2, 0);
  pwm_set_pulse_dt(&m_pwmB, 0);
}

template <typename T>
void TB6612FNG<T>::commandMotor( const struct pwm_dt_spec &pwm, const struct gpio_dt_spec &in1, const struct gpio_dt_spec &in2, T voltage, bool reverse)
{
  if (m_voltInDriver <= static_cast<T>(0))
    return;

  if (reverse)
    voltage = -voltage;

  // Limit the requested voltage.
  if (voltage > m_voltInDriver)
    voltage = m_voltInDriver;

  if (voltage < -m_voltInDriver)
    voltage = -m_voltInDriver;

  // Set motor direction.
  if (voltage < static_cast<T>(0))
  {
    gpio_pin_set_dt(&in1, 1);
    gpio_pin_set_dt(&in2, 0);

    voltage = -voltage;
  }
  else if (voltage > static_cast<T>(0))
  {
    gpio_pin_set_dt(&in1, 0);
    gpio_pin_set_dt(&in2, 1);
  }
  else
  {
    gpio_pin_set_dt(&in1, 0);
    gpio_pin_set_dt(&in2, 0);
    pwm_set_pulse_dt(&pwm, 0);
    return;
  }

  // Convert requested voltage to PWM pulse width.
  uint32_t pulse = static_cast<uint32_t>(
      (static_cast<double>(voltage) /
       static_cast<double>(m_voltInDriver)) *
      static_cast<double>(pwm.period));

  if (pulse > pwm.period)
    pulse = pwm.period;

  pwm_set_pulse_dt(&pwm, pulse);
}

template <typename T>
void TB6612FNG<T>::commandMotorA(T voltInMotorA)
{
  commandMotor(m_pwmA, m_inA1, m_inA2, voltInMotorA, m_reverseMotorA);
}

template <typename T>
void TB6612FNG<T>::commandMotorB(T voltInMotorB)
{
  commandMotor(m_pwmB, m_inB1, m_inB2, voltInMotorB, m_reverseMotorB);
}

template <typename T>
void TB6612FNG<T>::eStopDrive()
{
  gpio_pin_set_dt(&m_standby, 0);

  disableMotorA();
  disableMotorB();
}

template <typename T>
void TB6612FNG<T>::enableDrive()
{
  disableMotorA();
  disableMotorB();

  gpio_pin_set_dt(&m_standby, 1);
}

#endif