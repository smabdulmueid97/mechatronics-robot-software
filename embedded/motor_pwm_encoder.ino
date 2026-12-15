// Example only. Check board, driver, wiring and current limit before power.
// Never power motors from the logic supply. Test with wheels off the ground.
// Keep an emergency stop switch in the motor power line.

const int PWM_PIN = 5;
const int DIR_PIN = 4;
const int ENCODER_PIN = 2;
volatile long encoderTicks = 0;

void onEncoder() { encoderTicks++; }

void setup() {
  pinMode(PWM_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  pinMode(ENCODER_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCODER_PIN), onEncoder, RISING);
  Serial.begin(115200);
}

void loop() {
  // Ramp duty slowly from 0 to 60 percent, then stop.
  for (int duty = 0; duty <= 153; duty += 3) {
    digitalWrite(DIR_PIN, HIGH);
    analogWrite(PWM_PIN, duty);
    delay(50);
  }
  analogWrite(PWM_PIN, 0);
  noInterrupts();
  long ticks = encoderTicks;
  interrupts();
  Serial.print("encoder ticks: ");
  Serial.println(ticks);
  delay(2000);
}
