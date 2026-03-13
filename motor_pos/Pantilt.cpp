/*
 * Pantilt.cpp - 2 moteurs, cascade position (10Hz) -> vitesse (100Hz)
 * Kinematics: phi = r1/(2*r2)*(theta1-theta2), psi = (theta1+theta2)/2
 * Inverse: theta1 = psi + (r2/r1)*phi, theta2 = psi - (r2/r1)*phi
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

#define DEG_TO_RAD   (PI / 180.0f)

Pantilt::Pantilt()
  : _motor1(MOT1_PWM_A, MOT1_PWM_B, ENC1_A, ENC1_B),
    _motor2(MOT2_PWM_A, MOT2_PWM_B, ENC2_A, ENC2_B),
    _omega1(0), _omega2(0), _r1(15.0f), _r2(30.0f), _phi_rad(0), _psi_rad(0) {
  _motors_list[0] = &_motor1;
  _motors_list[1] = &_motor2;
}

void Pantilt::begin(uint32_t freq, uint8_t resolution) {
  _motor1.begin(freq, resolution);
  _motor2.begin(freq, resolution);
}

void Pantilt::tachy_1() { _motor1.increase_tachy(); }
void Pantilt::tachy_2() { _motor2.increase_tachy(); }

// --- Boucle vitesse 100Hz ---
void Pantilt::update_tachy() {
  _motor1.update_rotation_speed();
  _motor2.update_rotation_speed();
  _omega1 = _motor1.get_averaged_speed();
  _omega2 = _motor2.get_averaged_speed();
}

void Pantilt::update_speed_PID() {
  for (int i = 0; i < 2; i++) _motors_list[i]->speed_PID_controller();
}

void Pantilt::update_motors_command() {
  for (int i = 0; i < 2; i++) _motors_list[i]->send_PID_input();
}

// --- Boucle position 10Hz ---
void Pantilt::update_position() {
  _motor1.update_position();
  _motor2.update_position();
}

void Pantilt::update_position_PID() {
  _motor1.position_PID_controller();
  _motor2.position_PID_controller();
}

// --- Consignes position ---
void Pantilt::set_position_setpoints(float pos1_rad, float pos2_rad) {
  _motor1.setTargetPosition(pos1_rad);
  _motor2.setTargetPosition(pos2_rad);
}

void Pantilt::set_kinematics(float r1, float r2) {
  _r1 = r1;
  _r2 = r2;
}

void Pantilt::set_yaw_pitch_deg(float phi_deg, float psi_deg, bool update_phi, bool update_psi) {
  if (update_phi) _phi_rad = phi_deg * DEG_TO_RAD;
  if (update_psi) _psi_rad = psi_deg * DEG_TO_RAD;

  float coeff = _r2 / _r1;
  float theta1 = _psi_rad + coeff * _phi_rad;
  float theta2 = _psi_rad - coeff * _phi_rad;
  set_position_setpoints(theta1, -theta2);
}

// --- Gains PID position ---
void Pantilt::set_pos_Kp(float Kp) {
  _motor1.set_pos_Kp(Kp);
  _motor2.set_pos_Kp(Kp);
}

void Pantilt::set_pos_Ki(float Ki) {
  _motor1.set_pos_Ki(Ki);
  _motor2.set_pos_Ki(Ki);
}

void Pantilt::set_pos_Kd(float Kd) {
  _motor1.set_pos_Kd(Kd);
  _motor2.set_pos_Kd(Kd);
}

// --- Gains PID vitesse ---
void Pantilt::set_speed_Kp(float Kp) {
  _motor1.set_speed_Kp(Kp);
  _motor2.set_speed_Kp(Kp);
}

void Pantilt::set_speed_Ki(float Ki) {
  _motor1.set_speed_Ki(Ki);
  _motor2.set_speed_Ki(Ki);
}

void Pantilt::set_speed_Kd(float Kd) {
  _motor1.set_speed_Kd(Kd);
  _motor2.set_speed_Kd(Kd);
}
