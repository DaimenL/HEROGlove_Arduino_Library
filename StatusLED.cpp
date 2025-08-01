#include "StatusLED.h"

// Define color table: [RED, GREEN, BLUE] values per status
const int StatusLED::LED_COLOURS[8][3] = {
    {LOW, LOW, LOW},    // 0: EXTEND (White)
    {LOW, LOW, HIGH},   // 1: FLEX (Yellow)
    {HIGH, LOW, HIGH},  // 2: RELAX (Green)
    {HIGH, HIGH, LOW},  // 3: CONTROL (Blue)
    {LOW, HIGH, LOW},   // 4: SETUP (Magenta)
    {HIGH, LOW, LOW},   // 5: OVERLOAD (Cyan)
    {HIGH, HIGH, HIGH}, // 6: Off (?)
    {LOW, HIGH, HIGH}   // 7: LOCK (Red)
};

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