// Created By Daimen Landori-Hoffmann
  // Add button functionality into the library

#include <HEROGlove_Arduino_Library.h>
#include <math.h>

HEROGlove heroGlove;
unsigned long timeoutwindow = 1000; // for debouncing state changing
const int debouncewindow = 50;      // for debouncing button

//button implementation
const int BUTTON_PIN = 3; //input pin for button
const int BUTTON_POS = 4;
const int BUTTON_NEG = 2;
bool volatile lock = false;    //lock state
unsigned long debounceend = 0;

// Time checker
unsigned long loopstarttime;
unsigned long loopendtime;
unsigned long loopduration;
unsigned long targetduration = 100; // this value is 5.5 milliseconds (units are microseconds)

bool messageProcessed = false; // flage to track if we processed the serial command

// ISR for button
void checkbutton(){
  if (millis() > debounceend) {
    lock = ! digitalRead(BUTTON_PIN);         // Toggle lock state 
    debounceend = millis() + debouncewindow;  // Update debounce timer
  }
}

//******************** Setup *******************
void setup(){
  // Set up Serial Monitor
  Serial.begin(115200);

  // Set up motors, fsrs, and PIDs
  heroGlove.setupall(A4, A0, D3,         // Motor and button pins
                      100.0, 0.0, 0.0, // Gains
                      2000, 1000);       // Max and min output for PIDs
  
  heroGlove.timeoutsize(timeoutwindow);  // Window before accepting new motion input  

  //button implementation
  pinMode(BUTTON_NEG, OUTPUT);
  digitalWrite(BUTTON_NEG, LOW);
  pinMode(BUTTON_PIN, INPUT);
  pinMode(BUTTON_PIN, INPUT_PULLUP); //lock button
  pinMode(BUTTON_POS, OUTPUT);
  digitalWrite(BUTTON_POS, HIGH);
  lock = !digitalRead(BUTTON_PIN);   // Down state of button means lock
  attachInterrupt(digitalPinToInterrupt(BUTTON_PIN), checkbutton, CHANGE); // Attach interrupt to the button pin
}

//***************************** Main Loop ***********************************
void loop(){  
  loopstarttime = millis(); // Record the start time of the loop

  // Check for lock  
    if (lock) {
      digitalWrite(LEDR, LOW); digitalWrite(LEDG, HIGH); digitalWrite(LEDB, HIGH); // Turn LED to RED for Lock state
      return; // Skip the rest of the loop
    }

  // Check for motion and timeout
  if(heroGlove.checkmotion() == true) {
    if(heroGlove.getFingerPosition() == HEROGlove::RELAX || heroGlove.getFingerPosition() == HEROGlove::FLEX || heroGlove.getFingerPosition() == HEROGlove::CONTROL){
      heroGlove.movemotors(HEROGlove::EXTEND);  
    }
    else if (heroGlove.getFingerPosition() == HEROGlove::EXTEND) {   
      heroGlove.movemotors(HEROGlove::CONTROL);                   
    }
    // else if (heroGlove.getFingerPosition() == HEROGlove::EXTEND) {   
    //   heroGlove.movemotors(HEROGlove::FLEX);                   
    // }
    heroGlove.timeoutsize(timeoutwindow); // Reset timeout after moving
  }
  if(heroGlove.getFingerPosition() == HEROGlove::CONTROL){
    if (Serial.available() > 0) {
      String command = Serial.readStringUntil('\n'); // Read the command from the serial port
      heroGlove.updatesetpoint(command);
      Serial.println();
    }
    heroGlove.controlledgrip(0);
  }

  loopendtime = millis();
  if (loopduration < targetduration){
    delayMicroseconds(targetduration - loopduration);
  }
}
