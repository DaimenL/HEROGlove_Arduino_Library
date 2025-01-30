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
    double setuptare(int index);
    void setuppids(double kp, double ki, double kd, double outputmax, double outputmin);

    // Checking function
    bool checkmotion();
    bool checktimeout();
    // void checkobject();

    // Misc Function
    void timeoutsize(int timeoutwindow);
    void movemotors(int fingerposition);  
    double movingaveragefilter(double reading);
    double scalereading(double reading);
    double kalmanfilterfsr(int index);
    double rawfsr(int index);
    void controlledgrip(int index, int pin);
    double updatesetpoint(String object);
    double predictposition(double reading);
    double readpositionfrompin(int pin);
    double currenttomotorforce(int pin);

    // Data collection functions
    void sensorcomparison(int index);
    void feedbackcollection(int pin, int position);
    void systemIDcollection(int index, int pin);
    void controlperformancecollection(int index, int pin);
    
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
    static const int SETUP = 4;     // Setup State   
    static const int empty2 = 5;
    static const int empty3 = 6;
    static const int LOCK = 7;      // Locked mode
  
    // Serial mode - Uncomment the Serial being used
    // #define SERIAL_MODE Serial1 //RX TX Serial Connection
    // #define SERIAL_MODE Serial  // USB Serial Connection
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

    // Member variables - FSR and filter
    int numfsrs;
    int FSRpins [5];
    int filters [5];
    double scalingfactor = 4.687; //4.687173479602771 is the scaling factor between FSR and actual force
    double scaledreading;
    double tarevalue; // Value used to tare FSR
    int taresamples;  // Number of samples used

    // Member variables - Position
    double readposition;
    double predictedposition;

    // Member variables - PID (THIS NEEDS TO BE REWORKED)
    double Kp, Ki, Kd; 
    double input, outputflex, outputextend;
    const double outputmax, outputmin;
    double setpoint;                        
    PID myPIDFlex;
    PID myPIDExtend;
    const double threshold = 0.5;

    // Member variables - Robot v Human Effort
    double sensorreading, adjustedreading, rawcurrent, filteredcurrent, motorforce; 
    double torquecoefficient = 0.25000;

    // Data collection variables
    double rawinput, filteredinput;
    double feedbackposition;
};

#endif // HEROGlove_Arduino_Library_H