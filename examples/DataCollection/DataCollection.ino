#include <HEROGlove.h>
#include <math.h>

HEROGlove HEROglove;                // Initialize Object
unsigned long shakedebounce = 1000; // Time before accepting IMU input to change mode
unsigned long looptimer = 100;       // This is in milliseconds. When too great or too small, the sensor is very noisy
unsigned long previousMillis = 0;

void setup(){
  Serial.begin(115200);
  Serial1.begin(115200);
  HEROglove.begin(shakedebounce, A1, A0); // Start up all objects nested in HEROGlove object
  HEROglove.calibrationcollection(1000);
  delay(5000);
}

void loop(){
  unsigned long currentMillis = millis();
  if (currentMillis - previousMillis >= looptimer){
    previousMillis = currentMillis;

    // Whatever function for data collection, just uncomment it:
      HEROglove.cyclemode(); // General Cycling and testing controls
      //HEROglove.fsrforce(A7);  // Measuring FSR and force
      //HEROglove.calibrationcollection(2000);
  }
}
