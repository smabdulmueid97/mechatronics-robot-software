// Example only. Check board, sensor address and wiring before power.
// Fixed timing loop at 100 Hz for IMU reading. Sensor read function is a stub
// so the timing pattern stays clear. Replace the stub with your sensor library.

const unsigned long PERIOD_US = 10000;  // 100 Hz.
unsigned long nextTick = 0;
float angle = 0.0;
const float ALPHA = 0.98;

void readImu(float &gyroRate, float &accelAngle) {
  gyroRate = 0.0;
  accelAngle = 0.0;
}

void setup() {
  Serial.begin(115200);
  nextTick = micros();
}

void loop() {
  unsigned long now = micros();
  if ((long)(now - nextTick) >= 0) {
    nextTick += PERIOD_US;
    float gyroRate, accelAngle;
    readImu(gyroRate, accelAngle);
    float dt = PERIOD_US / 1000000.0;
    angle = ALPHA * (angle + gyroRate * dt) + (1.0 - ALPHA) * accelAngle;
    Serial.println(angle, 4);
  }
}
