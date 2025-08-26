#include "PIDController.h"

// Constructor
PIDController::PIDController(double kp, double ki, double kd, double minOut, double maxOut)
    : input(0), output(0), setpoint(0), kp(0), ki(0), kd(0),
      pid(&input, &output, &setpoint, kp, ki, kd, DIRECT)
{
    error = 0;
    pid.SetMode(AUTOMATIC);
    pid.SetOutputLimits(1000, 2000);
    // pid.SetSampleTime(10);  // This value must align with the loop duration timer in your main .ino file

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
    error = setpoint - input;
    pid.Compute();
    return output;
}

// Getters
double PIDController::getsetpoint() const{ return setpoint; }
double PIDController::getinput() const{ return input; }
double PIDController::getoutput() const{ return output; }
double PIDController::geterror() const{ return error; }

// Setters
void PIDController::setcompute(int value){
    // The idea is to reset the error and I term and output to initial conditions between mode changes
    pid.REsetcontroller(value);
}
