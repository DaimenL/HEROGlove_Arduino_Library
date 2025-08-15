// Created By Daimen Landori-Hoffmann

#include <HEROGlove.h>

HEROGlove heroGlove;                // Initialize Object
unsigned long shakedebounce = 1000; // Time before accepting IMU input to change mode
unsigned long looptimer = 10;       // This is in milliseconds. When too great or too small, the sensor is very noisy
const int debouncewindow = 50;      // for debouncing button

unsigned long previousMillis = 0;

//button implementation
const int BUTTON_PIN = 3; //input pin for button
const int BUTTON_POS = 4;
const int BUTTON_NEG = 2;
bool volatile lock = false; //lock state

// Time checker
bool messageProcessed = false; // flage to track if we processed the serial command
unsigned long previousMillis = 0;

// ISR for button
// void checkbutton(){
//   if (millis() - previousMillis > debounceend) {
//     lock = ! digitalRead(BUTTON_PIN);         // Toggle lock state 
//     debounceend = millis() + debouncewindow;  // Update debounce timer
//   }
// }

//******************** Setup *******************
void setup(){
  Serial.begin(115200); // Set up Serial Monitor
  heroGlove.begin(shakedebounce, A1, A0); // Start up all objects nested in HEROGlove object
 
  // Button implementation
  pinMode(BUTTON_NEG, OUTPUT);
  digitalWrite(BUTTON_NEG, LOW);
  pinMode(BUTTON_PIN, INPUT);
  pinMode(BUTTON_PIN, INPUT_PULLUP); //lock button
  pinMode(BUTTON_POS, OUTPUT);
  digitalWrite(BUTTON_POS, HIGH);
  lock = !digitalRead(BUTTON_PIN);   // Down state of button means lock
  //attachInterrupt(digitalPinToInterrupt(BUTTON_PIN), checkbutton, CHANGE); // Attach interrupt to the button pin
}

//***************************** Main Loop ***********************************
void loop(){  
  unsigned long currentMillis = millis();

  // Check for lock  
  // if (lock) {
  //   digitalWrite(LEDR, LOW); digitalWrite(LEDG, HIGH); digitalWrite(LEDB, HIGH); // Turn LED to RED for Lock state
  //   return; // Skip the rest of the loop
  // }

  if (currentMillis - previousMillis >= looptimer) {
    previousMillis = currentMillis;
    heroGlove.cyclemode();
  }
}
