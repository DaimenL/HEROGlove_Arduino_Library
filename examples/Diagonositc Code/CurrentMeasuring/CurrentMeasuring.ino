// Remeber to use heroGlove. whenever you are accessing something defined in the library within a function such as the kalman filter and PIDs
#include <HEROGlove_Arduino_Library.h>
#include <math.h> 

HEROGlove heroGlove;

// Time checker
unsigned long previousMillis = 0;
unsigned long targetduration = 200; // this value is 150 milliseconds (units are milliseconds)

const int BUTTON_PIN = 3; //input pin for button
const int BUTTON_POS = 4;
const int BUTTON_NEG = 2;
bool volatile lock = false;    //lock state
const int debouncewindow = 50; //for debouncing button
unsigned long debounceend = 0;

// ISR for button
void checkbutton(){
  if (millis() > debounceend) {
    lock = ! digitalRead(BUTTON_PIN);         // Toggle lock state 
    debounceend = millis() + debouncewindow;  // Update debounce timer
  }
}

void setup() {
  Serial1.begin(115200);

  heroGlove.setupall(A4, A0, 3,    // Motor and button pins
                      183, 51, 45, // Gains
                      2000, 1000); // Max and min output for PIDs
  heroGlove.myservoflex.writeMicroseconds(1000); // Flex fingers  

    //button implementation
  pinMode(BUTTON_NEG, OUTPUT);
  digitalWrite(BUTTON_NEG, LOW);
  pinMode(BUTTON_PIN, INPUT);
  pinMode(BUTTON_PIN, INPUT_PULLUP); //lock button
  pinMode(BUTTON_POS, OUTPUT);
  digitalWrite(BUTTON_POS, HIGH);
  lock = !digitalRead(BUTTON_PIN);   // Down state of button means lock
  attachInterrupt(digitalPinToInterrupt(BUTTON_PIN), checkbutton, CHANGE); // Attach interrupt to the button pin

  while (lock){
    delayMicroseconds(10);
  }

}

void loop(){
  heroGlove.myservoflex.writeMicroseconds(2000); // Flex fingers  
  // Ensure the input is read at least 200 milliseconds after previous reading
  unsigned long currentMillis = millis();
  if( currentMillis - previousMillis >= targetduration){
    previousMillis = currentMillis;
    heroGlove.myservoflex.writeMicroseconds(2000); // Flex fingers
    double input = fsrforce(A7);                   // FSR reading
    double motorforce = currenttomotorforce(A1); // Current reading
  }
}

double fsrforce(int pin){
  // ADC conveter to force using known values and relationships
  float FSRreading = analogRead(pin);
  float FSRvoltage = (double(FSRreading) / 4095.0) * 3.3;      // Convert from reading to voltage out of FSR circuit
  
  //float RFSR = 5080 * ((3.3 - FSRvoltage) / FSRvoltage); // Calculate RFSR needed for force
  //float GFSR = 1/RFSR;                                   // Calculate the conductance of the FSR AKA 1/RFSR
  //float force = 64499.2 * GFSR;                          // Slope taken from rough estimates from the datasheet graph

  float force = force =  ((-26064) / FSRreading) + 71.6309;
  float estimate = heroGlove.FSRKalmanFilter.updateEstimate(force); // Filter FSR using Kalman Filter

  // Print collected data
  Serial1.print(FSRreading); Serial1.print(",");
  //Serial.print(FSRvoltage); Serial.print(",");

  //Serial.print(estimate); Serial.print(",");
  //Serial.print(RFSR); Serial.print(",");
  //Serial.print(RFSR_est); Serial.print(",");
  //Serial.print(GFSR); Serial.print(",");
  //Serial.print(GFSR_est); Serial.print(",");
  Serial1.print(force); Serial1.print(",");
  Serial1.print(estimate); Serial1.print(",");
  return(force);
}

double currenttomotorforce(int pin){
  float sensorreading = analogRead(pin);              // Raw sensor reading
  float voltage = (double(sensorreading)/4095.0)*3.3; // Use 3.3 since this is the reference voltage to the circuit (from the 3.3V)
  float current = (voltage + 0.01);                   // Calculate current using known relationship on datasheet in Amps add the 0.01 offset noticed in experimentation
  //double motorforce = current * 0.25;

  // Print data
  Serial1.print(sensorreading); Serial1.print(",");
  Serial1.println(current, 4); //Serial.print(","); // Print with 4 point precision
  //Serial.print(motorforce); Serial.print(",");
  return(current);
}