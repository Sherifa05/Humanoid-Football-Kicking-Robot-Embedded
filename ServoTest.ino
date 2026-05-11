#include <Servo.h>

#define SERVO_PIN 9   // change to pin

Servo myServo;
int current = 90;

void setup() {
  Serial.begin(9600);
  myServo.attach(SERVO_PIN);
  myServo.write(90);
  Serial.println("At 90. Commands:");
  Serial.println("  Type any angle: 0 to 180");
  Serial.println("  +   = go up 1 degree");
  Serial.println("  -   = go down 1 degree");
  Serial.println("  ++  = go up 5 degrees");
  Serial.println("  --  = go down 5 degrees");
  Serial.println("  p   = print current angle");
}

void loop() {
  if (!Serial.available()) return;

  String input = Serial.readStringUntil('\n');
  input.trim();

  if      (input == "+")  current = constrain(current + 1,  0, 180);
  else if (input == "-")  current = constrain(current - 1,  0, 180);
  else if (input == "++") current = constrain(current + 5,  0, 180);
  else if (input == "--") current = constrain(current - 5,  0, 180);
  else if (input == "p")  { Serial.print("Current: "); Serial.println(current); return; }
  else {
    int angle = input.toInt();
    if (angle >= 0 && angle <= 180) current = angle;
  }

  myServo.write(current);
  Serial.print("→ ");
  Serial.println(current);
}
