#ifndef Button_H
#define Button_H

#include "Arduino.h"

class Button
{
    
public:
    Button(uint8_t pin); // Constructor

    // Functions
    void begin();       // Set pin modes and attach interrupt
    bool checkbutton(); // Returns "true" is button was pressed

private:
    uint8_t _pin;
    volatile bool lockFlag;

    static Button* instance; // Pointer to the single instance for ISR (Will allow for more buttons in the future)
    static void isr();              // Static ISR

    void handlePress();            // Called by ISR to update lockFlag
    const int debouncewindow = 50; // 50 millisecond debounce window
    int lastinterrupt = 0;         // Used for debouncing button
};

#endif // Button_H