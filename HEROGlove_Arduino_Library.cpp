#include "HEROGlove_Arduino_Library.h"

// Add button functionality to  library
// Add something rigid behind FSR
// setup CV stuff

// Constructor
HEROGlove::HEROGlove()
  : maxextend(2000), maxretract(1000), 
    fingerposition(RELAX), timeoutend(1000), timeout(false),
    numfsrs(5),

    input(0), outputflex(0), outputextend(0), setpoint(0.2),
    Kp(60), Ki(40), Kd(20), outputmax(150), outputmin(50),
    myPIDFlex(&input, &outputflex, &setpoint, Kp, Ki, Kd, DIRECT),
    myPIDExtend(&input, &outputextend, &setpoint, Kp, Ki, Kd, REVERSE)
{
      
}

// Setting up everything
void HEROGlove::setupall(int servoFlexPin, int servoExtendPin, int buttonPin, double kp, double ki, double kd, double outputmax, double outputmin) {
  this->setupservos(servoFlexPin, servoExtendPin);   // Set up servos with object
  //this->setupbutton(buttonPin);  // Set up lock button with object
  //this->setupfilters();                              // Set up FSRs and filters with object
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

// Setting up PIDs
void HEROGlove::setuppids(double kp, double ki, double kd, double outputmax, double outputmin){
  myPIDFlex.SetMode(AUTOMATIC);
  myPIDFlex.SetOutputLimits(outputmin, outputmax);
  myPIDFlex.SetTunings(kp, ki, kd);

  myPIDExtend.SetMode(AUTOMATIC);
  myPIDExtend.SetOutputLimits(outputmin, outputmax);
  myPIDExtend.SetTunings(kp, ki, kd);
}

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
  this->setStatusLED(fingerposition);      // Set status LED based on fingerposition variable
}

// Filter FSR reading function
double HEROGlove::eurofilterfsr(int index){
  if (index < 0 || index >= numfsrs) {
        return -1; // Return error if index is out of bounds
  }
  int pin = this->FSR_pins[index];              // Get the corresponding FSR pin
  OneEuroFilter* filter = this->filters[index]; // Get the corresponding filter
  float elapsed_time = 1E-6 * (micros() - start_time); // in seconds
  float filtered_FSR_Val = filter->filter(float (analogRead(pin)), elapsed_time);
  return filtered_FSR_Val;
}

double HEROGlove::kalmanfilterfsr(int index){
  if (index < 0 || index >= numfsrs) {
    return -1; // Return error if index is out of bounds
  }
  int pin = this->FSR_pins[index]; // Get the corresponding FSR pin
  double U = analogRead(pin);      // Read the corrresponding FSR reading
  //double U = reading;
  static const double R = 100;      // Noise covariance (I don't know this)
  static const double H = 6330;      // Measurement map scalar (I don't know this)
  static double Q = 40;            // Initial estimated covariance (I don't know this)
  static double P = 0;             // Initial error covariance
  static double U_hat = 0;         // Initial estimate of filtered signal
  static double K = 0;             // Initial Kalman pain

  K = P*H / (H*P*H+R); 
  U_hat = U_hat + K*(U-H*U_hat);
  P = (1-K*H)*P+Q;

  return U_hat;
}

// Controlled gripping function
void HEROGlove::controlledgrip(int index){
  //input = this->eurofilterfsr(index);
  input = this->kalmanfilterfsr(index);

  Serial.print(input); Serial.print(",");    // Print filtered input
  Serial.print(0); Serial.print(",");     // Print upper bound constant for scale
  Serial.print(0.4); Serial.print(",");   // Print lower bound constant for scale
  Serial.println(setpoint); //Serial.print(","); // Print setpoint

  myPIDFlex.Compute();
  myPIDExtend.Compute();
  myservoflex.writeMicroseconds(outputflex);
  myservoextend.writeMicroseconds(outputextend);

  //Serial.print(outputflex); Serial.print(",");   // Print flex servo command
  //Serial.print(outputextend); Serial.print(","); // Print extend servo command
}

// Update setpoint function
double HEROGlove::updatesetpoint(String object){
  if (object == "bottle"){
    setpoint =  0.05;
  }
  else if (object == "person") {              // YOLO says "bottle"
    setpoint =   0.1;
  }
  else if (object == "phone") {               // YOLO says "phone"
    setpoint =   0.15;
  }
  else if (object == "mouse") {               // YOLO says "mouse"
    setpoint =   0.35;
  }
  else{                                       // None of the options are available
     setpoint = 0;
  }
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