// Code to be used only to check FSR and filter functionality (checks 1 sensor using kalman filter)
#include <HEROGlove.h>

HEROGlove HEROglove; // Initialize Object
int shakedebounce = 1000;

unsigned long previousMillis = 0;

void setup() {
  Serial.begin(115200);
  analogReadResolution(12); // Use 12-bit ADC
  HEROglove.begin(shakedebounce, A0, A1); // Start up all objects nested in HEROGlove object
  // Serial.println("Q,Q,Q,FSR,Est,Force");
}

void loop() {
  unsigned long currentMillis = millis();
  if (currentMillis - previousMillis >= 200) {
    previousMillis = currentMillis;
    HEROglove.fsr_diagnostic(A7); // Only checking FSR at analog pin A7

  }
}
