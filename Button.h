#ifndef Button_H
#define Button_H

#include "Arduino.h"

class Button{
public:
    Button(uint8_t pin);       // constructor
    void begin();              // set pin modes and attach interrupt
    bool isLocked();           // returns true if button is locked

private:
    uint8_t _pin;
    volatile bool lockFlag;

    static Button* instance;   // pointer to the single instance for ISR
    static void isr();         // static ISR

    void handlePress();        // called by ISR to update lockFlag
};

#endif // Button_H