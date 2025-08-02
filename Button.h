#ifndef Button_H
#define Button_H

#include "Arduino.h"

class Button{
public:
    Button(uint8_t pin);
    void begin();
    bool wasPressed();

private:
    static Button* instances[EXTERNAL_NUM_INTERRUPTS];  // Map pin to instance
    uint8_t pin;
    volatile bool pressed;

    void handleInterrupt();                // Called from static ISR
    static void isrRouter0();              // ISR for interrupt 0
    static void isrRouter1();              // ISR for interrupt 1
    static void callInstance(uint8_t num); // Dispatch function
};

#endif // Button_H