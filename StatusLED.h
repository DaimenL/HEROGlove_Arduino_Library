#ifndef StatusLED_H
#define StatusLED_H

<<<<<<< Updated upstream

=======
#include <Arduino.h>

class StatusLED{
public: 
    StatusLED(); // Constructor

    // Functions
    void begin();
    void setStatus(int status); // Values between 0-7 only

private:
    // Keep pins here so we know what is being used internally and make sure no function changes those accidentally
    static const int redpin = LEDR;
    static const int greenpin = LEDG; 
    static const int bluepin =  LEDB;

    static const int LED_COLOURS[8][3];  
};
>>>>>>> Stashed changes

#endif // StatusLED_H