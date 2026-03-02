/*
 * Pantilt.h - 2 moteurs, asservissement vitesse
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
  void update_motor_PID();
  void update_motors_command();
  void update_tachy();

  void set_setpoints(float omega1, float omega2);
  void set_motor_Kp(float Kp);
  void set_motor_Ki(float Ki);
  void set_motor_Kd(float Kd);

  float get_omega1() const { return _omega1; }
  float get_omega2() const { return _omega2; }
  float get_setpoint1() const { return _omega1_setpoint; }
  float get_pwm_corrected1() const { return _motor1.get_corrected_pwm(); }
  float get_pwm_corrected2() const { return _motor2.get_corrected_pwm(); }

private:
  Motor _motor1, _motor2;
  Motor* _motors_list[2];
  float _omega1, _omega2;
  float _omega1_setpoint, _omega2_setpoint;
};

#endif
