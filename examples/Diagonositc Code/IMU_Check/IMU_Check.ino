// Code to be used only to check IMU functionality without library
#include "Arduino_BMI270_BMM150.h" // Library to use the onboard IMU

float x, y, z;
float max_z = 0;

void setup() {
  Serial.begin(9600);
  IMU.begin();
}

void loop() {
  IMU.readAcceleration(x, y, z);
  // Serial.println(x);
  // Serial.println(y);
  // Serial.println(z);
  // Serial.println();

  if(max_z < z){
    max_z = z;
  }

  Serial.println(max_z);
}
