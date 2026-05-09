#include <Servo.h>

Servo leftLeg;
Servo rightLeg;

void setup() {
  rightLeg.attach(9);
  leftLeg.attach(10);
}

void loop() {
  // Step 1
  leftLeg.write(50);
  rightLeg.write(100);
  delay(300);

  // Step 2
  leftLeg.write(100);
  rightLeg.write(50);
  delay(300);
}
