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
    void setupfilters();
    void setuppids(double kp, double ki, double kd, double outputmax, double outputmin);
    // void setupbutton();

    // Checking function
    bool checkmotion();
    bool checktimeout();
    // void checkobject();
    // void checkbutton();

    // Misc Function
    void timeoutsize(int timeoutwindow);
    void movemotors(int fingerposition);  
    // double eurofilterfsr(int index);
    double kalmanfilterfsr(int index);
    void controlledgrip(int index);
    double updatesetpoint(String object);

    // Getters (Get the values)
    int getFingerPosition();
    bool getMotion();
    unsigned long getTimeoutEnd();
    int getFSRPins(int index);

    // Member variables - Status
    static const int EXTEND = 0;    // Extend mode
    static const int FLEX = 1;      // Flex mode
    static const int RELAX = 3;     // Relax mode
    static const int CONTROL = 2;   // Control mode
    static const int empty1 = 4;    
    static const int empty2 = 5;
    static const int empty3 = 6;
    static const int LOCK = 7;      // Locked mode

    // Member variables - Button (THIS NEEDS TO BE REWORKED)
    // const int BUTTON_PIN = 3; //input pin for button
    // const int BUTTON_POS = 4; 
    // const int BUTTON_NEG = 2;
    // bool volatile lock = false;    //lock state
    // unsigned long debounceend = 0;
  
private:
    int setFingerPosition(int position);
    bool setTimeout(bool timeoutstate);
    int setStatusLED(int status);
    
    // Member variables - Motors and movement
    const int maxretract, maxextend; // Extention value to be passed in by the user
    int fingerposition;              // Finger position tracker
    unsigned long timeoutend;        // Time when inputs are accepted again
    bool timeout;
    Servo myservoflex;               // Create servo object to control flexion
    Servo myservoextend;             // Create servo object to control extension

    // Member variables - FSR and filters
    int numfsrs;
    int FSR_pins [5];
    int filters [5];

    // Member variables - PID (THIS NEEDS TO BE REWORKED)
    double Kp, Ki, Kd; 
    double input, outputflex, outputextend;
    const double outputmax, outputmin;
    double setpoint;                        
    PID myPIDFlex;
    PID myPIDExtend;
    const double threshold = 0.5;

    // double low_setpoint = 2.25;  // Newtons
    // double med_setpoint = 2.5;  // Newtons
    // double high_setpoint = 2.75; // Newtons
    // double max_setpoint = 3.00;  // Newtons
};

#endif // HEROGlove_Arduino_Library_H