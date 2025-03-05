// Code to be used only to check servo functionality without library

#include "Servo.h"

Servo myflexservo;
Servo myextendservo;

void setup() {
  myflexservo.attach(A4);
  myextendservo.attach(A0);
}

void loop() {
  myflexservo.writeMicroseconds(1000);   //Minimum value for writeMicroseconds
  myextendservo.writeMicroseconds(1000);

  delay(500);

  myflexservo.write(2000);               //Maximum value for writeMicroseconds
  myextendservo.write(2000);

  delay(500);
}
