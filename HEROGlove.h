#ifndef HEROGlove_H
#define HEROGlove_H

#include "Arduino.h"
#include "Arduino_BMI270_BMM150.h" // Library to use the onboard IMU
#include "Adafruit_INA219.h"       // Library to use INA 219 current sensor
#include "Wire.h"                  // Library to use I^2C communication
#include "math.h"                  // Library to use more complex math

// Include defined classes
#include "StatusLED.h"
#include "KalmanFilter.h"
#include "ServoMotor.h"
#include "Button.h"
#include "SDreader.h"

class HEROGlove {
public:
    HEROGlove(); // Our constructor

    // Member variables - Status
    static const int RELAX = 0;         // Relax mode (White)
    static const int EXTEND = 1;        // Extend mode (Yellow)
    static const int CONTROL = 2;       // Control mode (Blue)
    static const int FLEX = 3;          // Flex mode (Green)
    static const int COLLABORATION = 4; // Overload mode (Cyan)
    static const int SETUP = 5;         // Setup mode (Magenta)
    static const int MVCCOLLECT = 6;    // Collect MVC mode (No Light)
    static const int LOCK = 7;          // Locked mode (Red)

    // Setup functions
    void begin(int timeoutwindow, int flexpin, int extpin);
    void setupfilters();
    double setupMVC();

    // Motor cycling function
    bool checkmotion();
    bool checktimeout();
    void timeoutsize(int timeoutwindow);
    void movemotors(int fingerposition);
    void cyclemode();
    
    // Control functions
    double fsrforce(int index);
    double currenttomotorforce();
    double movingaverage(double newsample);
    double cvsetpoint();
    void controlledgrip(int pin, double kp, double ki, double kd);
    void controlledcurrent(int pin, double kp, double ki, double kd, double difficultymodifier);
    void staticcollaboration(int pin, double kp, double ki, double kd, double gainmodifier);
    void dynamiccollaboration(int pin, double kp, double ki, double kd);

    // Getters (Get the values)
    int getFingerPosition() const;
    unsigned long getTimeoutEnd() const;
    int getWindow() const;
    double getSetpoint() const;

    // Setters (Set the values)
    int setFingerPosition(int position);
    bool setTimeout(bool timeoutstate);
    int setWindow(int timeoutwindow);
    double setSetpoint(int input, double manualsetpoint);
    
    // Member variables - Motors and movement
    unsigned long timeoutend; // Time when inputs are accepted again
    bool timeout;
    String lastobjectString;
    String objectString;
    int objectInt;

    // Diagnostic code functions
    double calibrationcollection(int i);

private:
    // Object/attributes
    StatusLED statusLED;
    Button lockButton;
    KalmanFilter fsrFilter;
    KalmanFilter currentFilter;
    ServoMotor extendServo;
    ServoMotor flexServo;
    Adafruit_INA219 ina219;

    // States, modes, and key values
    int currentmode;             // Related to statusLED and used for cycling modes
    int fingerposition;          // Finger position tracker
    int window;                  // Shake debounce window set by user in main sketch
    double modetime;             // Used to have time based variable setpoints (Ramp, sine, etc.)
    // double threshhold;           // Used to discern if contact with object is made
    // int position = 1000;         // Position to be incremented until contact with object is made
    // bool contact;                // State to track if contact is made (start with 'false')
    double fsrtare, currenttare; // Tare values used to zero sensors

    // Collaboration mode variables
    double maxvolgrip;           // Maximum voluntary grip used to compare against actual grip in collab. mode
    double currentvolgrip;       // Current voluntary grip used to calculate gain modifier in collab. mode
    double newgrip;              // Most recent grip reading
    double gainmodifier;         // Modify the gains from user effort using this value
    bool firstloop = true;       // Used to check if this is the first time entering a loop
    unsigned long userdelay = 0; // Timer used to track how long user is doing their voluntary grip for

    // Moving average variables
    const int buffersize = 20;
    double readings[20];
    int indexMA = 0;
    double sum = 0;
    double avg = 0;

};

#endif // HEROGlove_H