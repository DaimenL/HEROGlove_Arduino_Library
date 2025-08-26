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
    void setsetpoint(double setpoint);
    void setgains(double kp, double ki, double kd);
    void setoutputlimits(int min, int max);

    // Getters
    int getcontrolmove() const;
    double getsetpoint() const;
    double geterror() const;
    int getmax(int position);

    // Setters
    void setcompute(int value);

private:
    Servo servo;
    int servopin;

    int pwm;
    const int maxextend = 2000;
    const int maxretract = 1000;

    PIDController pid;
};

#endif // ServoMotor_H