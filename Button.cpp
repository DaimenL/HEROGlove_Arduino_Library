#include "Button.h"

Button* Button::instance = nullptr;

 // Constructor
Button::Button(uint8_t pin) 
    : _pin(pin), lockFlag(false)
{

}

void Button::begin(){
    pinMode(_pin, INPUT_PULLUP);
    instance = this;  // store this object so ISR can access it
    attachInterrupt(digitalPinToInterrupt(_pin), Button::isr, CHANGE);
}

bool Button::isLocked() {
    return lockFlag;
}

// Static ISR
void Button::isr() {
    if (instance) {
        instance->handlePress();
    }
}

// Updates the lock state
void Button::handlePress() {
    lockFlag = !digitalRead(_pin);  // active-low logic
}
