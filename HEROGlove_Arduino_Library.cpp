#include "HEROGlove_Arduino_Library.h"

// Add button functionality to  library
// Improve lights to track when lock is on/off and produce previous state
// Get back into relaxed mode without resetting the arduino
// setup CV stuff to library
// Get proper control of BOTH actuators (consider MISO System)
// Do proper gain scheduling for control system
// Depth camera to predict object based on proximity
// Multiple FSR to check each other

// Constructor
HEROGlove::HEROGlove()
  : maxextend(2000), maxretract(1000), 
    fingerposition(RELAX), timeoutend(1000), timeout(false),
    numfsrs(5),

    input(0), outputflex(0), outputextend(0), setpoint(),
    Kp(60), Ki(40), Kd(20), outputmax(150), outputmin(50),
    myPIDFlex(&input, &outputflex, &setpoint, Kp, Ki, Kd, DIRECT),
    myPIDExtend(&input, &outputextend, &setpoint, Kp, Ki, Kd, REVERSE)
{
      
}

// Setting up everything
void HEROGlove::setupall(int servoFlexPin, int servoExtendPin, int buttonPin, double kp, double ki, double kd, double outputmax, double outputmin) {
  this->setupservos(servoFlexPin, servoExtendPin);   // Set up servos with object
  //this->setupbutton(buttonPin);  // Set up lock button with object
  this->setupfilters();                              // Set up FSRs and filters with object
  this->setuppids(kp, ki, kd, outputmax, outputmin); // Set up PIDs with object
  IMU.begin();                                       // Begin IMU with object
}

// Setting up servos
void HEROGlove::setupservos(int servoFlexPin, int servoExtendPin){
  myservoextend.attach(servoExtendPin);
  myservoflex.attach(servoFlexPin);
  this->movemotors(RELAX);
}

// Setting up filters
void HEROGlove::setupfilters(){
  int FSR_pins [] = {A7, A6, A5, A3, A2}; // FSR Pins
  for (int i =0; i < numfsrs; i++){
    this->FSR_pins[i] = FSR_pins[i]; // Assign FSR pins to class variable
  }
}

// Setting up PIDs
void HEROGlove::setuppids(double kp, double ki, double kd, double outputmax, double outputmin){
  myPIDFlex.SetMode(AUTOMATIC);
  myPIDFlex.SetOutputLimits(outputmin, outputmax);
  myPIDFlex.SetTunings(kp, ki, kd);

  myPIDExtend.SetMode(AUTOMATIC);
  myPIDExtend.SetOutputLimits(outputmin, outputmax);
  myPIDExtend.SetTunings(kp, ki, kd);
}

// Setting up button
// void HEROGlove::setupbutton(){
//   const int BUTTON_PIN = 3; //input pin for button
//   const int BUTTON_POS = 4; 
//   const int BUTTON_NEG = 2;
//   bool volatile lock = false;    //lock state
//   unsigned long debounceend = 0;
// }

// Checking for motion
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

// Checking for timeout
bool HEROGlove::checktimeout(){
  if (millis() > this->getTimeoutEnd()){
    return false;
  }
  else{
    return true;
  }
}

// Checking button state
// void HEROGlove::checkbutton(){
//     if (millis() > debounceend) {
//     lock = ! digitalRead(BUTTON_PIN);         // Toggle lock state 
    
//     debounceend = millis() + debouncewindow;  // Update debounce timer
//   }
// }

// Input timeout function
void HEROGlove::timeoutsize(int timeoutwindow){
  this->setTimeout(true);                      // Set timeout flag
  this->timeoutend = millis() + timeoutwindow; // Set end of input timeout
}

// Finger movement function
void HEROGlove::movemotors(int fingerposition){
  if (fingerposition == EXTEND){
    myservoflex.writeMicroseconds(maxretract);              // Extend fingers
    myservoextend.writeMicroseconds(maxextend);
  }
  else if (fingerposition == FLEX){
    myservoflex.writeMicroseconds(maxextend);               // Flex fingers
    myservoextend.writeMicroseconds(maxretract);
  }
  else if (fingerposition == RELAX){
    myservoflex.writeMicroseconds(maxretract);              // Relax fingers
    myservoextend.writeMicroseconds(maxretract);
  }
  else if (fingerposition == CONTROL){          // Enter Control mode
  }
  this->setFingerPosition(fingerposition); // Set finger position
  //this->setStatusLED(fingerposition);      // Set status LED based on fingerposition variable
}

double HEROGlove::kalmanfilterfsr(int index){
  if (index < 0 || index >= numfsrs) {
    return -1; // Return error if index is out of bounds
  }
  int pin = this->FSR_pins[index]; // Get the corresponding FSR pin
  double U = analogRead(pin);      // Read the corrresponding FSR reading
  static const double R = 1;   // Noise covariance (I don't know this)
  static const double H = 1;    // Measurement map scalar (I don't know this)
  static double Q = 40;            // Initial estimated covariance (I don't know this)
  static double P = 1;             // Initial error covariance
  static double U_hat = 0;         // Initial estimate of filtered signal
  static double K = 0;             // Initial Kalman pain

  K = P*H / (H*P*H+R); 
  U_hat = U_hat + K*(U-H*U_hat); // Updated estimate of filtered signal
  P = (1-K*H)*P+Q;

  return double(U_hat);
}

// Controlled gripping function
void HEROGlove::controlledgrip(int index){
  input = this->kalmanfilterfsr(index);        // Kalman filtered value as input
  myservoextend.writeMicroseconds(maxretract); // Extension servo always in max retraction for control
  // If the threshold is not reached, use course control
  if (input < threshold){
    // myPIDExtend.SetTunings(1000, 20, 90);
    myPIDFlex.SetTunings(1000, 20, 90);
    
  }
  // If the threshold is reached, use fine control
  else if (input > threshold){
    // myPIDExtend.SetTunings(Kp, Ki, Kd);
    myPIDFlex.SetTunings(Kp, Ki, Kd);
  }

  Serial.print(input); Serial.print(",");    // Print filtered input
  Serial.print(setpoint); Serial.print(","); // Print setpoint

  myPIDFlex.Compute();
  // myPIDExtend.Compute();
  myservoflex.writeMicroseconds(outputflex);
  // myservoextend.writeMicroseconds(outputextend);

  Serial.println(outputflex); //Serial.print(",");   // Print flex servo command
  // Serial.print(outputextend); Serial.print(","); // Print extend servo command
  //Serial.println(outputextend);
}

// Update setpoint function
double HEROGlove::updatesetpoint(String object){
  if (object == "bottle"){
    setpoint =  0.5;
  }
  else if (object == "person") {              // YOLO says "bottle"
    setpoint =  1;
  }
  else if (object == "phone") {               // YOLO says "phone"
    setpoint =  1.5;
  }
  else if (object == "mouse") {               // YOLO says "mouse"
    setpoint =   2;
  }
  else{                                       // None of the options are available
     setpoint = 0;
  }
}

// Setters
int HEROGlove::setFingerPosition(int position){
  if(position >= 0 || position <= 3){
    this->fingerposition = position;
    this->setStatusLED(fingerposition);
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
    {HIGH, LOW, LOW},   // Cyan for ??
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