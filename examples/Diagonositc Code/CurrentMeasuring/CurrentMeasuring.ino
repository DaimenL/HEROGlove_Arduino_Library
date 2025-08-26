#include <HEROGlove.h>
#include <math.h>

HEROGlove HEROglove;                // Initialize Object
unsigned long shakedebounce = 1000; // Time before accepting IMU input to change mode
unsigned long looptimer = 50;       // This is in milliseconds. When too great or too small, the sensor is very noisy
unsigned long previousMillis = 0;

void setup(){
  Serial.begin(115200);
  Serial1.begin(115200);
  HEROglove.begin(shakedebounce, A1, A0); // Start up all objects nested in HEROGlove object
}

void loop(){
  for(int i = 1000; i < 2000;){
    unsigned long currentMillis = millis();
    if (currentMillis - previousMillis >= looptimer){
      double sample = HEROglove.calibrationcollection(i);
      double force = HEROglove.fsrforce(A7);
      previousMillis = currentMillis;
      i++;

      Serial.print(i); Serial.print(",");
      Serial.print(force); Serial.print(",");
      Serial.println(sample);
    }
  }
}