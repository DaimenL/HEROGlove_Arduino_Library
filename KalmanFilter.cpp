#include "KalmanFilter.h"

// Constructor
KalmanFilter::KalmanFilter(float processNoise, float measurementNoise, float estimatedError)
  : kalmanfilter(processNoise, measurementNoise, estimatedError)
{
    
}

double KalmanFilter::updateestimate(double newreading){
  update = kalmanfilter.updateEstimate(newreading);
  return update;
}

double KalmanFilter::fsrtare(int pin){
  tarevalue = 0.0;
  const int numsamples = 50;

  // Collect 10 readings to get the value to tare
  for(int i = 0; i < numsamples; i++){
    tarevalue += analogRead(pin); // Read FSR value
    delay(100);
  }
  
  tarevalue /= numsamples;
  return tarevalue; // Return value to tare (average of readings)
}

// Getters
double KalmanFilter::getupdate() const { return update; }
double KalmanFilter::gettare() const { return tarevalue; }