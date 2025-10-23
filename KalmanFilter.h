#ifndef KalmanFilter_H
#define KalmanFilter_H

#include "Arduino.h"
#include "SimpleKalmanFilter.h"

class KalmanFilter
{
    
public:
    KalmanFilter(float processNoise = 2.0, float measurementNoise = 0.1, float estimatedError = 1.0); // Constructor

    // Functions
    double updateestimate(double newreading); 
    double fsrtare(int pin);

    // Getters
    double getupdate() const;
    double gettare() const;

private:
    SimpleKalmanFilter kalmanfilter;
    double tarevalue = 0.0;
    double update = 0.0;
};

#endif // KalmanFilter_H