/*
 * Motor.h - Asservissement vitesse, pwm = 120 + 30*omega, 10-bit
 */

#ifndef MOTOR_H
#define MOTOR_H

#include <Arduino.h>

class Motor {
public:
  Motor(uint8_t pinPWM_A, uint8_t pinPWM_B, uint8_t pinEncoderA, uint8_t pinEncoderB);

  void begin(uint32_t freq = 20000, uint8_t resolution = 10);

  void setSpeed(float target_rad_per_sec) { _target_rotation_speed = target_rad_per_sec; }
  void PID_controller();
  void send_PID_input();

  void set_Kp(float Kp) { _Kp = Kp; }
  void set_Ki(float Ki) { _Ki = Ki; }
  void set_Kd(float Kd) { _Kd = Kd; }

  void increase_tachy();
  void sendPWM(int PWM);
  void update_rotation_speed();
  float getRotationSpeed() const { return _rotationSpeed; }
  float get_averaged_speed();
  float get_corrected_pwm() const { return _pwm_corrected; }

  int omega_to_pwm(float target_radpersec) const;

private:
  uint8_t _pinPWM_A, _pinPWM_B;
  uint8_t _pinEncoderA, _pinEncoderB;
  int _pwm_max;

  volatile int _tachy;
  long int _total_tachy;
  float _rotationSpeed;
  unsigned long _last_t_tachy;

  static const int _SPEED_MEAS_AVG_MAX = 10;
  float _rot_speed_list[_SPEED_MEAS_AVG_MAX];
  unsigned int _rot_meas_cpt;

  float _target_rotation_speed;
  int _pwm_corrected;
  float _previous_pwm;
  float _Kp, _Ki, _Kd;
  float _sum_d_rpm;
  float _previous_error;
  volatile uint8_t _lastEncoderState;
  static const int _MAX_PWM_DIFF = 80;
};

#endif
