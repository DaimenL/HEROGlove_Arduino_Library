#include "StatusLED.h"

// Define color table: [RED, GREEN, BLUE] values per status
const int StatusLED::LED_COLOURS[8][3] = {
    {LOW, LOW, LOW},    // 0: Relax (White)
    {LOW, LOW, HIGH},   // 1: Extend (Yellow)
    {HIGH, HIGH, LOW},  // 2: Control (Blue)
    {HIGH, LOW, HIGH},  // 3: Flex (Green)
    {HIGH, LOW, LOW},   // 4: Overload (Cyan)
    {LOW, HIGH, LOW},   // 5: Setup (Magenta)
    {HIGH, HIGH, HIGH}, // 6: MVC Collect (Off)
    {LOW, HIGH, HIGH}   // 7: Lock (Red)
};

// Constructor
StatusLED::StatusLED() 
{
    
}

void StatusLED::begin() {
    pinMode(redpin, OUTPUT);
    pinMode(greenpin, OUTPUT);
    pinMode(bluepin, OUTPUT);
}

void StatusLED::setStatus(int status) {
    if (status < 0 || status > 7){
        Serial.println("LED Status outside of accepted states");
    }
    
    digitalWrite(redpin,   LED_COLOURS[status][0]);
    digitalWrite(greenpin, LED_COLOURS[status][1]);
    digitalWrite(bluepin,  LED_COLOURS[status][2]);
}