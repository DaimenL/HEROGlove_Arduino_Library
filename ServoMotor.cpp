#include "ServoMotor.h"

// Constructor
ServoMotor::ServoMotor()
    : pid(0, 0, 0, 1000, 2000) // Dummy PID constructor so code will run. PIDs are properly in HEROGlove.cpp
{

}

void ServoMotor::attach(int pin){
    servo.attach(pin);
}

void ServoMotor::writeMicroseconds(int us){
    servo.writeMicroseconds(us);
}

void ServoMotor::begin(int pin, double kp, double ki, double kd){
    servo.attach(pin);
    //servo.writeMicroseconds(maxretract);
    pid.setTunings(kp, ki, kd);
    pid.setOutputLimits(1000, 2000);
}

void ServoMotor::update(double feedback){
    pwm = pid.compute(feedback);
    servo.writeMicroseconds((int) pwm);
}

void ServoMotor::setsetpoint(double setpoint){
    pid.setSetpoint(setpoint);
}

void ServoMotor::setgains(double kp, double ki, double kd){
    pid.setTunings(kp, ki, kd);
}

void ServoMotor::setoutputlimits(int min, int max){
    pid.setOutputLimits(min, max);
}

// Getters
int ServoMotor::getcontrolmove() const{ return pwm; }
double ServoMotor::getsetpoint() const{ return pid.getsetpoint(); }
double ServoMotor::geterror() const{ return pid.geterror(); }

int ServoMotor::getmax(int position) { 
    if(position == 0){ return maxretract; }
    else if(position == 1){ return maxextend; }
}

// Setters
void ServoMotor::setcompute(int value){
    pid.setcompute(value);
}