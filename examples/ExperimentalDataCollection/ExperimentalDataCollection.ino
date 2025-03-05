#include <HEROGlove_Arduino_Library.h>
#include <math.h> 

HEROGlove heroGlove;
unsigned long timeoutwindow = 1000; // for debouncing state changing

//button implementation
const int debouncewindow = 50; // for debouncing button
const int BUTTON_PIN = 3;      //input pin for button
const int BUTTON_POS = 4;
const int BUTTON_NEG = 2;
bool volatile lock = false;    //lock state
unsigned long debounceend = 0;

// Time checker
unsigned long previousMillis = 0;
unsigned long targetduration = 200; // this value is 150 milliseconds (units are milliseconds)

// ISR for button
void checkbutton(){
  if (millis() > debounceend) {
    lock = ! digitalRead(BUTTON_PIN);         // Toggle lock state 
    debounceend = millis() + debouncewindow;  // Update debounce timer
  }
}

void setup() {
  Serial1.begin(115200);
  
  // Set up motors, fsrs, and PIDs
  heroGlove.setupall(A4, A0, 3,    // Motor and button pins
                      183, 51, 45, // Gains
                      2000, 1000); // Max and min output for PIDs
  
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

  while(lock){
    delayMicroseconds(10);
  }

  delay(2000); // delay to sync up collection methods

  // Serial.println("Filtered_FSR Raw_FSR Error Commanded_Position Read_Position Setpoint"); // Feedback Pin Collection
  // Serial.println("Time_Stamp Raw_FSR Error Filtered_FSR"); // System ID
  // Serial1.println("Filtered_FSR Raw_FSR Error Commanded_Position Read_Position Setpoint"); // Control Performance

  // Collect Data for Feedback Pin and commanded position
  //heroGlove.feedbackcollection(A2, 2000);
}

void loop() {
  // Collect Data for system ID
<<<<<<< Updated upstream
  heroGlove.systemIDcollection(0, A2);

=======
  //heroGlove.systemIDcollection(0, A2);
  heroGlove.controlledgrip(0);
>>>>>>> Stashed changes
  // Collect Data for Controls performance
    // if (Serial1.available() > 0) {
    //   String command = Serial1.readStringUntil('\n'); // Read the command from the serial port
    //   heroGlove.updatesetpoint(command);
    //   Serial1.println();
    // }
    
    // Ensure the input is read at least 200 milliseconds after previous reading
    // unsigned long currentMillis = millis();
    // if( currentMillis - previousMillis >= targetduration){
    //   previousMillis = currentMillis;
    //   heroGlove.sensorcomparison(0);
    //   heroGlove.controlperformancecollection(0, A2);
    // }
}
