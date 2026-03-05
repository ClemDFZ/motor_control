/*
 * motor_pos - Asservissement position (cascade) 2 moteurs
 * Boucle position 10Hz -> consigne vitesse -> Boucle vitesse 100Hz -> PWM
 * Commandes: Sxx (position rad), Px Ix Dx (PID position)
 */

#include "Pantilt.h"

Pantilt panTilt;

#define PWM_FREQ   20000
#define PWM_RES    10
#define SPEED_HZ   100
#define SPEED_MS   (1000 / SPEED_HZ)
#define POS_HZ     10
#define POS_MS     (1000 / POS_HZ)

unsigned long lastSpeedSample = 0;
unsigned long lastPosSample   = 0;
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
  int tIdx = str.indexOf('T');
  int pIdx = str.indexOf('P');
  int iIdx = str.indexOf('I');
  int dIdx = str.indexOf('D');

  if (sIdx != -1) {
    int sp = str.indexOf(' ', sIdx);
    if (sp == -1) sp = str.length();
    float v = str.substring(sIdx + 1, sp).toFloat();
    panTilt.set_position_setpoints(v, panTilt.get_position_setpoint2());
  }
  if (tIdx != -1) {
    int sp = str.indexOf(' ', tIdx);
    if (sp == -1) sp = str.length();
    float v = str.substring(tIdx + 1, sp).toFloat();
    panTilt.set_position_setpoints(panTilt.get_position_setpoint1(), v);
  }
  if (pIdx != -1) {
    int sp = str.indexOf(' ', pIdx);
    if (sp == -1) sp = str.length();
    panTilt.set_pos_Kp(str.substring(pIdx + 1, sp).toFloat());
  }
  if (iIdx != -1) {
    int sp = str.indexOf(' ', iIdx);
    if (sp == -1) sp = str.length();
    panTilt.set_pos_Ki(str.substring(iIdx + 1, sp).toFloat());
  }
  if (dIdx != -1) {
    int sp = str.indexOf(' ', dIdx);
    if (sp == -1) sp = str.length();
    panTilt.set_pos_Kd(str.substring(dIdx + 1, sp).toFloat());
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("pos_setpoint,position,speed_setpoint,omega");

  panTilt.begin(PWM_FREQ, PWM_RES);

  attachInterrupt(digitalPinToInterrupt(26), enc1ISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(27), enc1ISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(34), enc2ISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(35), enc2ISR, CHANGE);

  lastSpeedSample = millis();
  lastPosSample   = millis();
}

void loop() {
  readSerial();

  unsigned long now = millis();

  // Boucle vitesse 100Hz
  if (now - lastSpeedSample >= SPEED_MS) {
    lastSpeedSample = now;
    panTilt.update_tachy();
    panTilt.update_speed_PID();
    panTilt.update_motors_command();
  }

  // Boucle position 10Hz
  if (now - lastPosSample >= POS_MS) {
    lastPosSample = now;
    panTilt.update_position();
    panTilt.update_position_PID();

    // Moteur 1 uniquement: setpoint position, position actuelle, setpoint vitesse, vitesse
    Serial.print(panTilt.get_position_setpoint1(), 4);
    Serial.print(",");
    Serial.print(panTilt.get_position1(), 4);
    Serial.print(",");
    Serial.print(panTilt.get_speed_setpoint1(), 4);
    Serial.print(",");
    Serial.println(panTilt.get_omega1(), 4);
  }
}
