/*
 * Motor.cpp - pwm(w) = 120 + 30*w, résolution 10-bit (0-1023)
 */

#include "Motor.h"

#define TICKS_PER_REV 2770
#define TICKS_TO_RAD_S (2.0f * PI / (float)TICKS_PER_REV)
#define TICKS_TO_RAD   (2.0f * PI / (float)TICKS_PER_REV)

Motor::Motor(uint8_t pinPWM_A, uint8_t pinPWM_B, uint8_t pinEncoderA, uint8_t pinEncoderB)
  : _pinPWM_A(pinPWM_A), _pinPWM_B(pinPWM_B),
    _pinEncoderA(pinEncoderA), _pinEncoderB(pinEncoderB),
    _pwm_max(1023),
    _tachy(0), _total_tachy(0), _rotationSpeed(0), _last_t_tachy(0),
    _rot_meas_cpt(0), _target_rotation_speed(0), _pwm_corrected(0),
    _previous_pwm(0),
    _speed_sum_error(0), _speed_previous_error(0), _lastEncoderState(0),
    _target_position(0), _current_position(0),
    _pos_Kp(10.0f), _pos_Ki(0.5f), _pos_Kd(0),
    _pos_sum_error(0), _pos_previous_error(0), _max_speed_setpoint(3.0f) {
  for (int i = 0; i < _SPEED_MEAS_AVG_MAX; i++) _rot_speed_list[i] = 0;
}

void Motor::begin(uint32_t freq, uint8_t resolution) {
  ledcAttach(_pinPWM_A, freq, resolution);
  ledcAttach(_pinPWM_B, freq, resolution);
  _pwm_max = (1 << resolution) - 1;
  pinMode(_pinEncoderA, INPUT_PULLUP);
  pinMode(_pinEncoderB, INPUT_PULLUP);
  _lastEncoderState = (digitalRead(_pinEncoderA) << 1) | digitalRead(_pinEncoderB);
  sendPWM(0);
}

void Motor::increase_tachy() {
  uint8_t a = digitalRead(_pinEncoderA);
  uint8_t b = digitalRead(_pinEncoderB);
  uint8_t state = (a << 1) | b;
  uint8_t prev = _lastEncoderState;
  _lastEncoderState = state;
  if ((prev == 0 && state == 2) || (prev == 2 && state == 3) ||
      (prev == 3 && state == 1) || (prev == 1 && state == 0)) {
    _tachy++;
    _total_tachy++;
  } else if ((prev == 0 && state == 1) || (prev == 1 && state == 3) ||
             (prev == 3 && state == 2) || (prev == 2 && state == 0)) {
    _tachy--;
    _total_tachy--;
  }
}

int Motor::omega_to_pwm(float target_radpersec, float actual_speed) const {
  float pwm;
  if (actual_speed == 0) {
    return (target_radpersec > 0 ? 350 : (target_radpersec < 0 ? -350 : 0));
  }
  else {
    if (target_radpersec > 0) {
      pwm = 150.0f + 28.0f * target_radpersec;
    } else {
      pwm = -150.0f - 28.0f * target_radpersec;
    }
    return pwm;
  }

  return 0;
}

// --- Boucle vitesse (identique a l'ancien PID_controller) ---
void Motor::speed_PID_controller() {
  float d_rpm = _target_rotation_speed - _rotationSpeed;
  float derivate_d_rpm = d_rpm - _speed_previous_error;
  if (!isnan(d_rpm)) _speed_sum_error += d_rpm;

  float target_pwm = (float)omega_to_pwm(_target_rotation_speed, _rotationSpeed);
  float P = d_rpm * _speed_Kp;
  float I = constrain(_speed_Ki * _speed_sum_error, -1000.0f, 1000.0f);
  float D = -_speed_Kd * derivate_d_rpm;

  _pwm_corrected = (int)constrain(target_pwm + P + I + D, (float)-_pwm_max, (float)_pwm_max);
  _speed_previous_error = d_rpm;
}

void Motor::send_PID_input() {
  if (abs(_previous_pwm - _pwm_corrected) <= _MAX_PWM_DIFF) {
    sendPWM(_pwm_corrected);
    _previous_pwm = (float)_pwm_corrected;
  } else {
    float pwm2send = _previous_pwm + (_pwm_corrected > _previous_pwm ? _MAX_PWM_DIFF : -_MAX_PWM_DIFF);
    sendPWM((int)pwm2send);
    _previous_pwm = pwm2send;
  }
}

void Motor::sendPWM(int PWM) {
  PWM = constrain(PWM, -_pwm_max, _pwm_max);
  int u = abs(PWM);
  if (PWM >= 0) {
    ledcWrite(_pinPWM_A, u);
    ledcWrite(_pinPWM_B, 0);
  } else {
    ledcWrite(_pinPWM_A, 0);
    ledcWrite(_pinPWM_B, u);
  }
}

void Motor::update_rotation_speed() {
  unsigned long now = micros();
  float dt = (now - _last_t_tachy) / 1e6f;
  int t;
  noInterrupts();
  t = _tachy;
  _tachy = 0;
  interrupts();
  if (dt > 0)
    _rotationSpeed = (float)t * TICKS_TO_RAD_S / dt;
  _last_t_tachy = now;

  if (_rot_meas_cpt < _SPEED_MEAS_AVG_MAX) {
    _rot_speed_list[_rot_meas_cpt] = _rotationSpeed;
    _rot_meas_cpt++;
  }
}

float Motor::get_averaged_speed() {
  float avg = _rotationSpeed;
  if (_rot_meas_cpt > 0) {
    avg = 0;
    for (int i = 0; i < _rot_meas_cpt; i++) {
      avg += _rot_speed_list[i];
      _rot_speed_list[i] = 0;
    }
    avg /= (float)_rot_meas_cpt;
  }
  _rot_meas_cpt = 0;
  return avg;
}

// --- Boucle position (cascade, sortie = consigne vitesse) ---
void Motor::update_position() {
  noInterrupts();
  long total = _total_tachy;
  interrupts();
  _current_position = (float)total * TICKS_TO_RAD;
}

void Motor::position_PID_controller() {
  float error = _target_position - _current_position;
  _pos_sum_error += error;
  _pos_sum_error = constrain(_pos_sum_error, -10.0f, 10.0f);
  float derivative = error - _pos_previous_error;

  float I = constrain(_pos_Ki * _pos_sum_error, -10.0f, 10.0f);
  float speed_cmd = _pos_Kp * error + I + _pos_Kd * derivative;
  _target_rotation_speed = constrain(speed_cmd, -_max_speed_setpoint, _max_speed_setpoint);
  _pos_previous_error = error;
}
