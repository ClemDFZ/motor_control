/*
 * motor_pos - Asservissement position (cascade) 2 moteurs
 * Boucle position 10Hz -> consigne vitesse -> Boucle vitesse 100Hz -> PWM
 * Commandes: Yxx (yaw phi deg), Wxx (pitch psi deg), Sxx Txx (theta1/2 rad),
 *            Px Ix Dx (PID position)
 * Joystick: VRX 32, VRY 33, SW 25. Click SW to toggle joystick mode. [-50,50]=[-50°,50°]
 */

#include "Pantilt.h"

Pantilt panTilt;

#define PWM_FREQ   20000
#define PWM_RES    10
#define SPEED_HZ   100
#define SPEED_MS   (1000 / SPEED_HZ)
#define POS_HZ     10
#define POS_MS     (1000 / POS_HZ)

#define JOY_VRX  32
#define JOY_VRY  33
#define JOY_SW   25
#define ADC_MAX  4095
#define CALIB_SAMPLES  50
#define RANGE_SCALE  9

int centerX, centerY;
bool joystickMode = false;
bool lastSw = true;
unsigned long swPressTime = 0;
#define DEBOUNCE_MS  50

unsigned long lastSpeedSample = 0;
unsigned long lastPosSample   = 0;
String receivedData = "";

static int joyRawToOffset(int raw, int center) {
  int delta = raw - center;
  int halfRange = (center > (ADC_MAX / 2)) ? center : (ADC_MAX - center);
  halfRange = (halfRange * RANGE_SCALE) / 10;
  if (halfRange < 100) halfRange = 100;
  int val = (delta * 50) / halfRange;
  if (val < -50) val = -50;
  if (val > 50) val = 50;
  return val;
}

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

static float parseValueAfter(String str, int idx) {
  if (idx == -1) return 0;
  int sp = str.indexOf(' ', idx);
  if (sp == -1) sp = str.length();
  return str.substring(idx + 1, sp).toFloat();
}

void parseString(String str) {
  int yIdx = str.indexOf('Y');
  int wIdx = str.indexOf('W');
  int sIdx = str.indexOf('S');
  int tIdx = str.indexOf('T');
  int pIdx = str.indexOf('P');
  int iIdx = str.indexOf('I');
  int dIdx = str.indexOf('D');

  if (yIdx != -1 || wIdx != -1) {
    float phi = (yIdx != -1) ? parseValueAfter(str, yIdx) : 0;
    float psi = (wIdx != -1) ? parseValueAfter(str, wIdx) : 0;
    panTilt.set_yaw_pitch_deg(phi, psi, (yIdx != -1), (wIdx != -1));
  }
  if (sIdx != -1) {
    float v = parseValueAfter(str, sIdx);
    panTilt.set_position_setpoints(v, panTilt.get_position_setpoint2());
  }
  if (tIdx != -1) {
    float v = parseValueAfter(str, tIdx);
    panTilt.set_position_setpoints(panTilt.get_position_setpoint1(), v);
  }
  if (pIdx != -1) {
    panTilt.set_pos_Kp(parseValueAfter(str, pIdx));
  }
  if (iIdx != -1) {
    panTilt.set_pos_Ki(parseValueAfter(str, iIdx));
  }
  if (dIdx != -1) {
    panTilt.set_pos_Kd(parseValueAfter(str, dIdx));
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("joystick,phi_deg,psi_deg,theta1,theta2,pos_setpoint,position,speed_setpoint,omega");

  panTilt.begin(PWM_FREQ, PWM_RES);

  pinMode(JOY_SW, INPUT_PULLUP);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  long sumX = 0, sumY = 0;
  for (int i = 0; i < CALIB_SAMPLES; i++) {
    sumX += analogRead(JOY_VRX);
    sumY += analogRead(JOY_VRY);
    delay(5);
  }
  centerX = sumX / CALIB_SAMPLES;
  centerY = sumY / CALIB_SAMPLES;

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

    bool sw = (digitalRead(JOY_SW) == LOW);
    if (sw && !lastSw && (now - swPressTime > DEBOUNCE_MS)) {
      joystickMode = !joystickMode;
      swPressTime = now;
    }
    lastSw = sw;

    if (joystickMode) {
      int joyX = joyRawToOffset(analogRead(JOY_VRX), centerX);
      int joyY = joyRawToOffset(analogRead(JOY_VRY), centerY);
      /* Inverted: push right → negative yaw, push up → negative pitch */
      panTilt.set_yaw_pitch_deg((float)joyY, (float)-joyX, true, true);
    }

    panTilt.update_position();
    panTilt.update_position_PID();

    Serial.print(joystickMode ? "1" : "0");
    Serial.print(",");
    Serial.print(panTilt.get_yaw_deg(), 2);
    Serial.print(",");
    Serial.print(panTilt.get_pitch_deg(), 2);
    Serial.print(",");
    Serial.print(panTilt.get_theta1_setpoint(), 4);
    Serial.print(",");
    Serial.print(panTilt.get_theta2_setpoint(), 4);
    Serial.print(",");
    Serial.print(panTilt.get_position1(), 4);
    Serial.print(",");
    Serial.print(panTilt.get_position2(), 4);
    Serial.print(",");
    Serial.print(panTilt.get_speed_setpoint1(), 4);
    Serial.print(",");
    Serial.println(panTilt.get_omega1(), 4);
  }
}
