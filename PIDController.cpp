#include "PIDController.h"

PIDController::PIDController(double kp, double ki, double kd, double minOut, double maxOut)
    : input(0), output(0), setpoint(0), kp(0), ki(0), kd(0),
      pid(&input, &output, &setpoint, kp, ki, kd, DIRECT)
{
    pid.SetMode(AUTOMATIC);
}

void PIDController::setTunings(double kp, double ki, double kd){
    pid.SetTunings(kp, ki, kd);
}

void PIDController::setSetpoint(double sp){
    setpoint = sp;
}

void PIDController::setOutputLimits(double minOut, double maxOut){
    pid.SetOutputLimits(minOut, maxOut);
}

double PIDController::compute(double inputvalue){
    input = inputvalue;
    pid.Compute();
    return output;
}

// Getters
double PIDController::getsetpoint() const{ return setpoint; }
double PIDController::getinput() const{ return input; }
double PIDController::getoutput() const{ return output; }
