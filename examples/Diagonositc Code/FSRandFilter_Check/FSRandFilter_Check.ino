// Code to be used only to check FSR and filter functionality (checks 1 sensor using kalman filter)without library
#include <SimpleKalmanFilter.h>

SimpleKalmanFilter FSRKalmanFilter(2.0, 0.1, 1.0);
int numfsrs = 5;
unsigned long previousMillis = 0;
int FSRpins [] = {A7, A6, A5, A3, A2}; // FSR Pins

// ---- Moving Average Filter Variables ----
const int numFSRSamples = 6;
float fsrReadings[numFSRSamples] = {0};
int fsrReadIndex = 0;
float totalFSR = 0;
int fsrCount = 0;

void setup() {
  Serial.begin(115200);
  analogReadResolution(12); // Use 12-bit ADC
}

void loop() {
  unsigned long currentMillis = millis();
  if (currentMillis - previousMillis >= 100) {
    previousMillis = currentMillis;
    fsrforce(0); // Only checking FSR at index 0
  }
}

//************************ Filter FSR reading function ******************************
double fsrforce(int index) {
  if (index < 0 || index >= numfsrs) {
    return -1; // Error: index out of bounds
  }

  int pin = FSRpins[index];
  float Raw = analogRead(pin); // Raw ADC reading

  // ---- Moving Average Filter ----
  totalFSR -= fsrReadings[fsrReadIndex];        // Remove oldest reading
  fsrReadings[fsrReadIndex] = Raw;           // Store new reading
  totalFSR += Raw;                           // Add to total
  fsrReadIndex = (fsrReadIndex + 1) % numFSRSamples; // Advance index
  if (fsrCount < numFSRSamples) fsrCount++;     // Track number of valid samples

  float FSRreading = totalFSR / fsrCount;       // Smoothed value

  // Optional Kalman filter (you can uncomment this if needed)
  float estimate = FSRKalmanFilter.updateEstimate(Raw);
  // float force = 0.0000006 * pow(estimate, 3) - 0.0004 * pow(estimate, 2) + 0.129 * estimate - 0.7518;
  
 
  Serial.print(1500); Serial.print(",");
  Serial.print(0); Serial.print(",");
  Serial.print(Raw); Serial.print(",");
  Serial.print(estimate); Serial.print(",");
  Serial.println(FSRreading);
  
  // Serial.println(force);

  return FSRreading; // or return `force` if using the curve
}
