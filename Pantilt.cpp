/*
 * Pantilt.cpp - 2 moteurs, pwm = 120 + 30*omega
 */

#include "Pantilt.h"

#define MOT1_PWM_A  12
#define MOT1_PWM_B  13
#define MOT2_PWM_A  22
#define MOT2_PWM_B  23
#define ENC1_A      26
#define ENC1_B      27
#define ENC2_A      34
#define ENC2_B      35

Pantilt::Pantilt()
  : _motor1(MOT1_PWM_A, MOT1_PWM_B, ENC1_A, ENC1_B),
    _motor2(MOT2_PWM_A, MOT2_PWM_B, ENC2_A, ENC2_B),
    _omega1(0), _omega2(0), _omega1_setpoint(0), _omega2_setpoint(0) {
  _motors_list[0] = &_motor1;
  _motors_list[1] = &_motor2;
}

void Pantilt::begin(uint32_t freq, uint8_t resolution) {
  _motor1.begin(freq, resolution);
  _motor2.begin(freq, resolution);
}

void Pantilt::tachy_1() { _motor1.increase_tachy(); }
void Pantilt::tachy_2() { _motor2.increase_tachy(); }

void Pantilt::update_motor_PID() {
  _motor1.setSpeed(_omega1_setpoint);
  _motor2.setSpeed(_omega2_setpoint);
  for (int i = 0; i < 2; i++) _motors_list[i]->PID_controller();
}

void Pantilt::update_motors_command() {
  for (int i = 0; i < 2; i++) _motors_list[i]->send_PID_input();
}

void Pantilt::update_tachy() {
  _motor1.update_rotation_speed();
  _motor2.update_rotation_speed();
  _omega1 = _motor1.get_averaged_speed();
  _omega2 = _motor2.get_averaged_speed();
}

void Pantilt::set_setpoints(float omega1, float omega2) {
  _omega1_setpoint = omega1;
  _omega2_setpoint = omega2;
}

void Pantilt::set_motor_Kp(float Kp) {
  _motor1.set_Kp(Kp);
  _motor2.set_Kp(Kp);
}

void Pantilt::set_motor_Ki(float Ki) {
  _motor1.set_Ki(Ki);
  _motor2.set_Ki(Ki);
}

void Pantilt::set_motor_Kd(float Kd) {
  _motor1.set_Kd(Kd);
  _motor2.set_Kd(Kd);
}
