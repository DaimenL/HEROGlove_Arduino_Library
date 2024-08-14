#include "HEROGlove_Arduino_Library.h"

// Properly set up the cpp and header file for the PIDs
// do the same for the button
// do the same for the controlled grip force
// setup CV stuff

// Constructor
HEROGlove::HEROGlove(int servoFlexPin, int servoExtendPin, int buttonPin)
  : myservoflexPin(servoFlexPin), myservoextendPin(servoExtendPin), maxextend(150), maxretract(50), 
    fingerposition(RELAX), timeoutend(1000), timeout(false),
    buttonPin(buttonPin),
    numfsrs(5)
{
      
}

void HEROGlove::setupall(int servoFlexPin, int servoExtendPin, int buttonPin) {
  this->myservoflexPin = servoFlexPin;
  this->myservoextendPin = servoExtendPin;
  this->buttonPin = buttonPin;

  this->setupservos();  // Set up servos with object
  // this->setupbutton();  // Set up lock button with object
  this->setupfilters(); // Set up FSRs and filters with object
  // this->setuppids();    // Set up PIDs with object
  IMU.begin();          // Begin IMU with object
}

// Setting up servos
void HEROGlove::setupservos(){
  myservoextend.attach(myservoextendPin);
  myservoflex.attach(myservoflexPin);
  this->movemotors(RELAX);
}

// Movement function for finger motors
void HEROGlove::movemotors(int fingerposition){
  if (fingerposition == EXTEND){
    myservoflex.write(maxretract);              // Extend fingers
    myservoextend.write(maxextend);
  }
  else if (fingerposition == FLEX){
    myservoflex.write(maxextend);               // Flex fingers
    myservoextend.write(maxretract);
  }
  else if (fingerposition == RELAX){
    myservoflex.write(maxretract);              // Relax fingers
    myservoextend.write(maxretract);
  }
  else if (fingerposition == CONTROL){          // Enter Control mode
  }
  this->setFingerPosition(fingerposition); // Set finger position
  this->setStatusLED(fingerposition);      // Set status LED based on fingerposition variable
}

// Motion detection function
bool HEROGlove::checkmotion(){
  if (this->checktimeout() == false){
    float x, y, z;
    IMU.readAcceleration(x, y, z); // Read acceleration
    if(z > 2 || z < -2){           // If tap occurs, mark as true
      return true;                                   
    }
    else{
      return false;
    }
  }
  else{
    return false;
  } 
}

// Input timeout function
void HEROGlove::timeoutsize(int timeoutwindow){
  this->setTimeout(true);                      // Set timeout flag
  this->timeoutend = millis() + timeoutwindow; // Set end of input timeout
}

bool HEROGlove::checktimeout(){
  if (millis() > this->getTimeoutEnd()){
    return false;
  }
  else{
    return true;
  }
}

// Setting up button
// void HEROGlove::setupbutton(){
//   pinMode(this->buttonPin, INPUT_PULLUP);
//   attachInterrupt(digitalPinToInterrupt(this->buttonPin), glove_callback, CHANGE);
// }

// Checking if button was pressed
// bool HEROGlove::checkbutton(){
//   if (millis() > debounceend) {
//     this->lock = digitalRead(buttonPin) == HIGH;
//   }
//   this->debounceend = millis() + this->debouncewindow;
// }

// Setting up filters
void HEROGlove::setupfilters(){
  this->start_time = micros();
  const uint16_t samples = 32;
  int FSR_pins [] = {A7, A6, A5, A3, A2}; // FSR Pins
  double mincutoff = 0.1;                 // These two values work for the FSRs used in the Glove
  double beta = 0.001;
  static OneEuroFilter f1;
  for (int i =0; i < numfsrs; i++){
    this->FSR_pins[i] = FSR_pins[i]; // Assign FSR pins to class variable
    this->filters[i] = new OneEuroFilter(DEFAULT_FREQUENCY, mincutoff, beta);
  }
}

// Filter FSR Reading
int HEROGlove::filterfsr(int index){
  if (index < 0 || index >= numfsrs) {
        return -1; // Return error if index is out of bounds
  }
  int pin = this->FSR_pins[index];              // Get the corresponding FSR pin
  OneEuroFilter* filter = this->filters[index]; // Get the corresponding filter
  float elapsed_time = 1E-6 * (micros() - start_time); // in seconds
  float filtered_FSR_Val = filter->filter(float(analogRead(pin)), elapsed_time);
  return filtered_FSR_Val;
}

// Setters
int HEROGlove::setFingerPosition(int position){
  if(position >= 0 || position <= 3){
    this->fingerposition = position;
  }
  else{
    return -1; // Return an invalid fingerposition if position is out of bounds
  }
}

bool HEROGlove::setTimeout(bool timeoutstate){
  this->timeout = timeoutstate;
}

int HEROGlove::setStatusLED(int status){
  if (status < 0 || status > 7){
    return -1; // If status does not exist, return invalid status
  }
  static const int LED_COLOUR[8][3] = {
    {LOW, LOW, LOW},    // White for EXTEND
    {LOW, LOW, HIGH},   // Yellow for FLEX
    {HIGH, LOW, HIGH},  // Green for RELAX
    {HIGH, HIGH, LOW},  // Blue for CONTROL
    {LOW, HIGH, LOW},   // Magenta for ??
    {HIGH, LOW, LOW},   // Cyan for SETUP
    {HIGH, HIGH, HIGH}, // Off for ??
    {LOW, HIGH, HIGH},  // Red for LOCK
  };
  digitalWrite(LEDR, LED_COLOUR[status][0]);
  digitalWrite(LEDG, LED_COLOUR[status][1]);
  digitalWrite(LEDB, LED_COLOUR[status][2]);
}

// Getters
int HEROGlove::getFingerPosition(){
  return fingerposition;
}

unsigned long HEROGlove::getTimeoutEnd(){
  return timeoutend;
}

int HEROGlove::getFSRPins(int index) {
  if (index >= 0 && index < numfsrs) {
    return FSR_pins[index];
  }
  return -1; // Return an invalid pin number if the index is out of bounds
}