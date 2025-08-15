#include "Button.h"

Button* Button::instance = nullptr;

 // Constructor
Button::Button(uint8_t pin) 
    : _pin(pin), lockFlag(false)
{

}

void Button::begin(){
    pinMode(2, OUTPUT);
    pinMode(4, OUTPUT);
    pinMode(_pin, INPUT_PULLUP); // Pin 3 is what we need to read

    digitalWrite(2, LOW);
    digitalWrite(4, HIGH);
    lockFlag = !digitalRead(_pin);
    instance = this;  // store this object so ISR can access it
    attachInterrupt(digitalPinToInterrupt(_pin), Button::isr, CHANGE);
}

bool Button::checkbutton(){
    return lockFlag;
}

// Static ISR
void Button::isr(){
    if (instance) {
        instance->handlePress();
    }
}

// Updates the lock state
void Button::handlePress(){
    unsigned long currenttime = millis();
    if(currenttime - lastinterrupt > debouncewindow){
        lockFlag = !lockFlag;
    }
    lastinterrupt = currenttime;
    lockFlag = !digitalRead(_pin);  // active-low logic
}
