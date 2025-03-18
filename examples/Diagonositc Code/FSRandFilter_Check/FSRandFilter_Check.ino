// Code to be used only to check FSR and filter functionality (checks 1 sensor using kalman filter)without library
#include <SimpleKalmanFilter.h>

SimpleKalmanFilter FSRKalmanFilter(2.0, 0.1, 1.0);
int numfsrs = 5;
unsigned long start_time;
int FSRpins [] = {A7, A6, A5, A3, A2}; // FSR Pins
unsigned long previousMillis = 0;

void setup(){
  Serial.begin(115200);
  analogReadResolution(12); // Increase resolution of the ADC from the standard 10 bits
}

void loop(){
  // Ensure the input is read at least 200 milliseconds after previous reading
  unsigned long currentMillis = millis();
  if(currentMillis - previousMillis >= 100){
    previousMillis = currentMillis;
    fsrforce(0);
  } 
} 

//************************ Filter FSR reading functions******************************
double fsrforce(int index){
  if (index < 0 || index >= numfsrs){
    return -1; // Return error if index is out of bounds
  }
  int pin = FSRpins[index];             // Get the corresponding FSR pin

  // ADC conveter to force using known values and relationships
  
  float FSRreading = analogRead(pin);
  float FSRvoltage = (double(FSRreading) / 4095.0) * 3.3;      // Convert from reading to voltage out of FSR circuit
  
  float RFSR = 5080 * ((3.3 - FSRvoltage) / FSRvoltage);         // Calculate RFSR needed for force

  float GFSR = 1/RFSR;                                         // Calculate the conductance of the FSR AKA 1/RFSR
  //float force = 64499.2 * GFSR;                                // Slope taken from rough estimates from the datasheet graph
  float force =  ((-26064) / FSRreading) + 71.6309;
  float estimate = FSRKalmanFilter.updateEstimate(force); // Filter FSR using Kalman Filter

  Serial.print(FSRreading); Serial.print(",");
  Serial.print(FSRvoltage); Serial.print(",");
  Serial.println(estimate); //Serial.print(",");
  //Serial.print(RFSR); Serial.print(",");
  //Serial.print(GFSR, 6); Serial.print(",");
  //Serial.println(force); //Serial.print(",");
  //return(force);
}