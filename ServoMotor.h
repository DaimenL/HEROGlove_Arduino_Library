#ifndef ServoMotor_H
#define ServoMotor_H

#include "Arduino.h"
#include "Servo.h"
#include "PIDController.h"

class ServoMotor{
public:
    ServoMotor(); // Constructor

    // Functions
    void attach(int pin);
    void writeMicroseconds(int us); // To move to a certain value (Read "us" as microseconds)
    void begin(int pin, double kp, double ki, double kd);

    void update(double feedback);
    void setTarget(double target);

    // Getters
    int getcontrolmove() const;
    double getsetpoint() const;
    int getmax(int position);

private:
    Servo servo;
    int servopin;

    int pwm;
    const int maxextend = 2000;
    const int maxretract = 1000;

    PIDController pid;
};

#endif // ServoMotor_H