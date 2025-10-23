#ifndef PIDController_H
#define PIDController_H

#include "PID_v1.h"

class PIDController
{

public:
    PIDController(double kp, double ki, double kd, double minOut, double maxOut); // Constructor
    
    // Functions
    void setTunings(double kp, double ki, double kd);
    void setSetpoint(double sp);
    void setOutputLimits(double minOut, double maxOut);
    double compute(double input);

    // Getters
    double getsetpoint() const;
    double getinput() const;
    double getoutput() const;
    double geterror() const;

    // Setters
    void setcompute(int value);
private:
    double error;
    double input, output, setpoint;
    double kp, ki, kd;
    PID pid;
};


#endif //PIDController_H
