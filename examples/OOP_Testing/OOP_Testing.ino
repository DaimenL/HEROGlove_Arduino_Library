#include <HEROGlove.h>

HEROGlove HEROglove; // Initialize Object
int shakedebounce = 1000;

unsigned long previousMillis = 0;

void setup(){
  Serial.begin(115200);
  HEROglove.begin(shakedebounce, A0, A1); // Start up all objects nested in HEROGlove object
}

void loop(){
  unsigned long currentMillis = millis();
  if (currentMillis - previousMillis >= 100) {
    previousMillis = currentMillis;
  
    // Check Lock (Maybe make a new class for it?)
    //HEROglove.cyclemode();
    HEROglove.fsrforce(A7);
    HEROglove.currenttomotorforce();

  }
}