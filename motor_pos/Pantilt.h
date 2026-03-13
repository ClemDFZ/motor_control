/*
 * Pantilt.h - 2 moteurs, asservissement position (cascade) + vitesse
 * Kinematics: phi (yaw) = r1/(2*r2)*(theta1-theta2), psi (pitch) = (theta1+theta2)/2
 */

#ifndef PANTILT_H
#define PANTILT_H

#include "Motor.h"

class Pantilt {
public:
  Pantilt();
  void begin(uint32_t freq = 20000, uint8_t resolution = 10);

  void tachy_1();
  void tachy_2();

  // Boucle vitesse 100Hz
  void update_tachy();
  void update_speed_PID();
  void update_motors_command();

  // Boucle position 10Hz
  void update_position();
  void update_position_PID();

  // Consignes position (theta1, theta2 en rad)
  void set_position_setpoints(float pos1_rad, float pos2_rad);

  // Consignes yaw/pitch (degrés) - update_phi/psi = true pour appliquer la valeur
  void set_yaw_pitch_deg(float phi_deg, float psi_deg, bool update_phi, bool update_psi);
  void set_kinematics(float r1, float r2);

  // Gains PID position
  void set_pos_Kp(float Kp);
  void set_pos_Ki(float Ki);
  void set_pos_Kd(float Kd);

  // Gains PID vitesse (fixes, deja regles)
  void set_speed_Kp(float Kp);
  void set_speed_Ki(float Ki);
  void set_speed_Kd(float Kd);

  // Getters
  float get_omega1() const { return _omega1; }
  float get_omega2() const { return _omega2; }
  float get_position1() const { return _motor1.getPosition(); }
  float get_position2() const { return _motor2.getPosition(); }
  float get_position_setpoint1() const { return _motor1.getTargetPosition(); }
  float get_position_setpoint2() const { return _motor2.getTargetPosition(); }
  float get_theta1_setpoint() const { return _motor1.getTargetPosition(); }
  float get_theta2_setpoint() const { return _motor2.getTargetPosition(); }
  float get_yaw_deg() const { return _phi_rad / (PI / 180.0f); }
  float get_pitch_deg() const { return _psi_rad / (PI / 180.0f); }
  float get_speed_setpoint1() const { return _motor1.getSpeedSetpoint(); }
  float get_speed_setpoint2() const { return _motor2.getSpeedSetpoint(); }
  float get_pwm_corrected1() const { return _motor1.get_corrected_pwm(); }
  float get_pwm_corrected2() const { return _motor2.get_corrected_pwm(); }

private:
  Motor _motor1, _motor2;
  Motor* _motors_list[2];
  float _omega1, _omega2;
  float _r1, _r2;
  float _phi_rad, _psi_rad;  // user inputs only, no derivation from theta
};

#endif
