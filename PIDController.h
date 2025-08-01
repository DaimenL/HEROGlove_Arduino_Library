#ifndef PIDController_H
#define PIDController_H

#include "PID_v1.h"

<<<<<<< Updated upstream
class PIDController{
public:
    double input, output, setpoint; // Define inputs
    PID pid;                        // Initialize PID object

    PIDController(double kp, double ki, double kd, double minoutput, double maxoutput)
        : pid(&input, &output, &setpoint, kp, ki, kd, DIRECT)
    {
        pid.SetMode(AUTOMATIC);
        pid.SetOutputLimits(minoutput, maxoutput);
        pid.SetTunings(kp, ki, kd);
    }

    void update(){
        pid.Compute();
    }

    void setTunings(double kp, double ki, double kd){
        pid.SetTunings(kp, ki, kd);
    }

    void setSetpoint(double sp){
        setpoint = sp;
    }

    double getOutput() const{
        return output;
    }
private:
};

#endif // PIDController_H
=======
class PIDController
{

public:
    PIDController(double kp, double ki, double kd, double minOut, double maxOut);
    
    // Functions
    void setTunings(double kp, double ki, double kd);
    void setSetpoint(double sp);
    void setOutputLimits(double minOut, double maxOut);
    double compute(double input);

    // Getters
    double getsetpoint() const;
    double getinput() const;
    double getoutput() const;

private:
    double input, output, setpoint;
    double kp, ki, kd;
    PID pid;
};


#endif //PIDController_H
>>>>>>> Stashed changes
