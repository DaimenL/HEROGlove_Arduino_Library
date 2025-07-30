#ifndef HEROGlove_Arduino_Library_H
#define HEROGlove_Arduino_Library_H


// Include libraries
#include "Arduino_BMI270_BMM150.h" // Library to use the onboard IMU
#include "Servo.h"                 // Library to control linear actuators
#include "PID_v1.h"                // Library to use PIDs
#include "SimpleKalmanFilter.h"    // Library for Kalman Filter
#include "Wire.h"
#include "Adafruit_INA219.h"

// Include other classes
#include "PIDController.h"  // Include header of the PID controller class
#include "FilteredSensor.h" // Include header of the filtered sensor class


// Status indicators
#define EXTEND 0;    // Extend mode (White)
#define FLEX 1;      // Flex mode (Yellow)
#define RELAX 3;     // Relax mode (Green)
#define CONTROL 2;   // Control mode (Blue)
#define SETUP 4;     // Setup State (Magenta)
#define empty2 5;
#define empty3 6;
#define LOCK 7;      // Locked mode (Red)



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
    double fsrforce(int index);
    double currenttomotorforce(int pin);
    void controlledgrip(int index, int pin);
    double updatesetpoint(String object);
    double predictposition(double reading);
    double readpositionfrompin(int pin);
    void progressiveoverload(int index, int pin, int systemset);

    // Data collection functions
    void sensorcomparison(int index);
    void feedbackcollection(int pin, int position);
    void systemIDcollection(int index, int pin);
    void controlperformancecollection(int index, int position);
    
    // Getters (Get the values)
    int getFingerPosition();
    bool getMotion();
    unsigned long getTimeoutEnd();
    int getFSRPins(int index);

    // Serial mode - Uncomment the Serial being used (Does not function)
    // #define SERIAL_MODE Serial1 //RX TX Serial Connection
    // #define SERIAL_MODE Serial  // USB Serial Connection

//private:
    // Setters (Set the values)
    int setFingerPosition(int position);
    bool setTimeout(bool timeoutstate);
    int setStatusLED(int status);
    
    // Member variables - Motors and movement
    const int maxretract, maxextend; // Extention value to be passed in by the user
    int fingerposition;              // Finger position tracker
    unsigned long timeoutend;        // Time when inputs are accepted again
    bool timeout;
    Servo myservoflex;            // Create servo object to control flexion
    Servo myservoextend;          // Create servo object to control extension


    // Member variables - FSR and filters
    int numfsrs;
    int FSRpins [5];
    int filters [5];
    double tarevalue; // Value used to tare FSR
    int taresamples;  // Number of samples used
    double FSRreading, FSRvoltage, RFSR, GFSR, force;
    double Rpulldown = 5080;

    // Member variables - Position
    double readposition;
    double predictedposition;

    // Member variables - PID (THIS NEEDS TO BE REWORKED)
    const double threshold = 0.5;

    // Member variables - Current sensor
    double filteredcurrent, current, motorforce;
    double torquecoefficient = 0.25;

    // Member variables - Porgressive Overload
    double Kp_Current, Ki_Current, Kd_Current; 
    double inputcurrent, outputcurrent;
    
    double systemforce;

    // Data collection variables
    double rawinput, filteredinput;
    double feedbackposition;

private:
    PIDController gripPID;        // PID for gripping 
    PIDController currentPID;     // PID for current
    FilteredSensor fsrFilter;     // Filter for FSR sensor
    FilteredSensor currentFilter; // Filter for current sensor
    Adafruit_INA219 ina219;       // Current sensor object

};

#endif // HEROGlove_Arduino_Library_H