#ifndef HEROGlove_Arduino_Library_H
#define HEROGlove_Arduino_Library_H

#include "Arduino_BMI270_BMM150.h" // Library to use the onboard IMU
#include "Servo.h"                 // Library to control linear actuators
#include <1euroFilter.h>           // Filter Library
#include "PID_v1.h"                // Library to use PIDs

class HEROGlove {
public:
    HEROGlove(); // Our constructor

    // Setup functions
    void setupall(int servoFlexPin, int servoExtendPin, int buttonPin, double kp, double ki, double kd, double outputmax, double outputmin);
    void setupservos(int servoFlexPin, int servoExtendPin);
    void setupbutton(int buttonPin);
    void setupfilters();
    void setuppids(double kp, double ki, double kd, double outputmax, double outputmin);

    // Checking function
    bool checkmotion();
    bool checktimeout();
    // bool checkbutton();
    // void checkobject();

    // Misc Function
    void timeoutsize(int timeoutwindow);
    void movemotors(int fingerposition);  
    double filterfsr(int index);
    void controlledgrip(int index);
    double updatesetpoint(String object);

    // Getters (Get the values)
    int getFingerPosition();
    bool getMotion();
    unsigned long getTimeoutEnd();
    int getFSRPins(int index);

    // Member variables - Status
    static const int EXTEND = 0;
    static const int FLEX = 1;
    static const int RELAX = 2;
    static const int CONTROL = 3;
    static const int empty1 = 4;
    static const int empty2 = 5;
    static const int empty3 = 6;
    static const int LOCK = 7;
  
private:
    int setFingerPosition(int position);
    bool setTimeout(bool timeoutstate);
    int setStatusLED(int status);
    
    // Member variables - Motors
    const int maxretract, maxextend; // Extention value to be passed in by the user (no more than 150)
    int fingerposition;              // Finger position tracker
    unsigned long timeoutend;        // Time when inputs are accepted again
    bool timeout;
    Servo myservoflex;               // Create servo object to control flexion
    Servo myservoextend;             // Create servo object to control extension

    // Member variables - Button (THIS NEEDS TO BE REWORKED)
    int buttonPin;
    // int debouncewindow;
    // unsigned long debounceend;
    // bool lock;

    // Member variables - FSR and filters
    int numfsrs;
    unsigned long start_time;
    int FSR_pins [5];
    OneEuroFilter* filters[5];

    // Member variables - PID (THIS NEEDS TO BE REWORKED)
    double Kp, Ki, Kd; 
    double input, outputflex, outputextend;
    const double outputmax, outputmin;
    double setpoint;                        
    PID myPIDFlex;
    PID myPIDExtend;

    // double low_setpoint = 2.25;  // Newtons
    // double med_setpoint = 2.5;  // Newtons
    // double high_setpoint = 2.75; // Newtons
    // double max_setpoint = 3.00;  // Newtons
};

#endif // HEROGlove_Arduino_Library_H