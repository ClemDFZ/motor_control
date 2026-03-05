/*
 * Motor.h - Asservissement vitesse + position en cascade, 10-bit PWM
 */

#ifndef MOTOR_H
#define MOTOR_H

#include <Arduino.h>

class Motor {
public:
  Motor(uint8_t pinPWM_A, uint8_t pinPWM_B, uint8_t pinEncoderA, uint8_t pinEncoderB);

  void begin(uint32_t freq = 20000, uint8_t resolution = 10);

  // --- Boucle vitesse (interne, 100Hz) ---
  void setSpeedSetpoint(float target_rad_per_sec) { _target_rotation_speed = target_rad_per_sec; }
  void speed_PID_controller();
  void send_PID_input();

  void set_speed_Kp(float Kp) { _speed_Kp = Kp; }
  void set_speed_Ki(float Ki) { _speed_Ki = Ki; }
  void set_speed_Kd(float Kd) { _speed_Kd = Kd; }

  // --- Boucle position (externe, 10Hz) ---
  void setTargetPosition(float rad) { _target_position = rad; }
  void position_PID_controller();
  void update_position();

  void set_pos_Kp(float Kp) { _pos_Kp = Kp; }
  void set_pos_Ki(float Ki) { _pos_Ki = Ki; }
  void set_pos_Kd(float Kd) { _pos_Kd = Kd; }

  float getPosition() const { return _current_position; }
  float getTargetPosition() const { return _target_position; }
  float getSpeedSetpoint() const { return _target_rotation_speed; }

  // --- Encodeur / mesure ---
  void increase_tachy();
  void sendPWM(int PWM);
  void update_rotation_speed();
  float getRotationSpeed() const { return _rotationSpeed; }
  float get_averaged_speed();
  float get_corrected_pwm() const { return _pwm_corrected; }

  int omega_to_pwm(float target_radpersec, float actual_speed) const;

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

  // Vitesse PID
  float _target_rotation_speed;
  int _pwm_corrected;
  float _previous_pwm;
  float _speed_Kp = 50.0;
  float _speed_Ki = 3.0;
  float _speed_Kd = 0.0;
  float _speed_sum_error;
  float _speed_previous_error;
  static const int _MAX_PWM_DIFF = 80;

  // Position PID
  float _target_position;
  float _current_position;
  float _pos_Kp = 10.0;
  float _pos_Ki = 0.1;
  float _pos_Kd = 0.0;
  float _pos_sum_error;
  float _pos_previous_error;
  float _max_speed_setpoint = 30.0;

  volatile uint8_t _lastEncoderState;
};

#endif
