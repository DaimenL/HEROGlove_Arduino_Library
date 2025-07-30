#ifndef FilteredSensor_H
#define FilteredSensor_H

#include "SimpleKalmanFilter.h"

class FilteredSensor{
public:
    SimpleKalmanFilter kalman;
    double raw, filtered;

    FilteredSensor(float e_mea, float e_est, float q)
        : kalman(e_mea, e_est, q)
    {

    }

    double update(double value){
        raw= value;
        filtered = kalman.updateEstimate(value);
        return filtered;
    }
};

#endif // FilteredSensor_H