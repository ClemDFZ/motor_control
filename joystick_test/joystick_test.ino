/*
 * joystick_test - Test joystick (VRX: 32, VRY: 33, SW: 25)
 * Startup position = (0,0). All readings are offset from that.
 */

#define JOY_VRX  32
#define JOY_VRY  33
#define JOY_SW   25

123456789101112131415161718192021222324
  Serial.print(" SW:");
  Serial.print(sw ? "1" : "0");
  Serial.print(" | ");
  Serial.print(vrx);

  Serial.print(",");
  Serial.println(vry);

  delay(100);
}

Not connected. Select a board and a port to connect automatically.
New Line

#define ADC_MAX  4095
#define CALIB_SAMPLES  50
/* 3.3V supply: joystick rarely hits 0V/3.3V. Scale so observed range reaches ±50. */
#define RANGE_SCALE  9   /* 9/10: effective halfRange reduced so edge hits ±50 */

int centerX, centerY;

/* Offset from calibrated center, range [-50, 50]. Integer only. */
static int rawToOffset(int raw, int center) {
  int delta = raw - center;
  int halfRange = (center > (ADC_MAX / 2)) ? center : (ADC_MAX - center);
  halfRange = (halfRange * RANGE_SCALE) / 10;
  if (halfRange < 100) halfRange = 100;
  int val = (delta * 50) / halfRange;
  if (val < -50) val = -50;
  if (val > 50) val = 50;
  return val;
}

void setup() {
  Serial.begin(115200);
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
  Serial.print("Center: ");
  Serial.print(centerX);
  Serial.print(",");
  Serial.println(centerY);
}

void loop() {
  int vrx = analogRead(JOY_VRX);
  int vry = analogRead(JOY_VRY);
  bool sw = (digitalRead(JOY_SW) == LOW);

  int x = rawToOffset(vrx, centerX);
  int y = rawToOffset(vry, centerY);

  Serial.print("X:");
  Serial.print(x);
  Serial.print(" Y:");
  Serial.print(y);
  Serial.print(" SW:");
  Serial.print(sw ? "1" : "0");
  Serial.print(" | ");
  Serial.print(vrx);
  Serial.print(",");
  Serial.println(vry);

  delay(100);
}
