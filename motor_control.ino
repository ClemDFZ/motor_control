/*
 * motor_control - Asservissement vitesse 2 moteurs
 * pwm(w) = 120 + 30*omega, résolution 10-bit (1024)
 * Commandes: Sxx Px Ix Dx (setpoint rad/s, PID)
 */

#include "Pantilt.h"

Pantilt panTilt;

#define PWM_FREQ  20000
#define PWM_RES   10
#define SAMPLE_HZ 50
#define SAMPLE_MS (1000 / SAMPLE_HZ)

unsigned long lastSample = 0;
String receivedData = "";

void IRAM_ATTR enc1ISR() { panTilt.tachy_1(); }
void IRAM_ATTR enc2ISR() { panTilt.tachy_2(); }

void readSerial() {
  if (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\n') {
      parseString(receivedData);
      receivedData = "";
    } else {
      receivedData += c;
    }
  }
}

void parseString(String str) {
  int sIdx = str.indexOf('S');
  int pIdx = str.indexOf('P');
  int iIdx = str.indexOf('I');
  int dIdx = str.indexOf('D');

  if (sIdx != -1) {
    int sp = str.indexOf(' ', sIdx);
    if (sp == -1) sp = str.length();
    float v = str.substring(sIdx + 1, sp).toFloat();
    panTilt.set_setpoints(v, v);
  }
  if (pIdx != -1) {
    int sp = str.indexOf(' ', pIdx);
    if (sp == -1) sp = str.length();
    panTilt.set_motor_Kp(str.substring(pIdx + 1, sp).toFloat());
  }
  if (iIdx != -1) {
    int sp = str.indexOf(' ', iIdx);
    if (sp == -1) sp = str.length();
    panTilt.set_motor_Ki(str.substring(iIdx + 1, sp).toFloat());
  }
  if (dIdx != -1) {
    int sp = str.indexOf(' ', dIdx);
    if (sp == -1) sp = str.length();
    panTilt.set_motor_Kd(str.substring(dIdx + 1, sp).toFloat());
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("setpoint,w1,w2");

  panTilt.begin(PWM_FREQ, PWM_RES);

  attachInterrupt(digitalPinToInterrupt(26), enc1ISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(27), enc1ISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(34), enc2ISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(35), enc2ISR, CHANGE);

  lastSample = millis();
}

void loop() {
  readSerial();

  unsigned long now = millis();
  if (now - lastSample >= SAMPLE_MS) {
    lastSample = now;
    panTilt.update_tachy();
    panTilt.update_motor_PID();
    panTilt.update_motors_command();


    Serial.print(panTilt.get_setpoint1(), 4);
    Serial.print(",");
    Serial.print(panTilt.get_omega1(), 4);
    Serial.print(",");
    Serial.println(panTilt.get_pwm_corrected1(), 4);
  }
}
