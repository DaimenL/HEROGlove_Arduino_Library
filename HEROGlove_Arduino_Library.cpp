#include "HEROGlove_Arduino_Library.h"

// Next steps and imporovements
  // Add button functionality to  library
  // Improve lights to track when lock is on/off and produce previous state
  // Get back into relaxed mode without resetting the arduino
  // setup CV stuff to library
  // Get proper control of BOTH actuators (consider MISO System)
  // Do proper gain scheduling for control system
  // Depth camera to predict object based on proximity
  // Multiple FSR to check each other
  // Bluetooth for the Arduino so I don't need to be connect to the computer
  // Include a screen on V2 or V3 of the PCB for debugging/ user communication
  // Driver for linear actuators for PCB V2
  // Step Down converter for PCB V2

// Constructor
HEROGlove::HEROGlove()
  : maxextend(2000), maxretract(1000), 
    fingerposition(RELAX), timeoutend(1000), timeout(false),
    numfsrs(5),

    input(0), outputflex(0), outputextend(0), setpoint(8),
    Kp(60), Ki(40), Kd(20), outputmax(maxextend), outputmin(maxretract),
    myPIDFlex(&input, &outputflex, &setpoint, Kp, Ki, Kd, DIRECT),
    myPIDExtend(&input, &outputextend, &setpoint, Kp, Ki, Kd, REVERSE)
{
      
}

// Setting up everything
void HEROGlove::setupall(int servoFlexPin, int servoExtendPin, int buttonPin, double kp, double ki, double kd, double outputmax, double outputmin) {
  this->setupservos(servoFlexPin, servoExtendPin);   // Set up servos with object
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
}

// Reading raw FSR data function
double HEROGlove::rawfsr(int index){
  if (index < 0 || index >= numfsrs) {
    return -1; // Return error if index is out of bounds
  }
  int pin = this->FSR_pins[index]; // Get the corresponding FSR pin
  double U = analogRead(pin);      // Read the corrresponding (noisy) FSR reading
  return double(U / scaling_factor);
}

// Filtering the FSR reading function
double HEROGlove::kalmanfilterfsr(int index){
  if (index < 0 || index >= numfsrs) {
    return -1; // Return error if index is out of bounds
  }
  int pin = this->FSR_pins[index]; // Get the corresponding FSR pin
  double U = analogRead(pin);      // Read the corrresponding (noisy) FSR reading
  static const double R = 1;      // Noise covariance (how much noise you expect in the FSR measurements)
  static const double H = 1;       // Measurement map scalar (I am measuring 1 state so it is set to 1)
  static double Q_int = 0.1;     // Process noise covariance, representing the uncertainty in the model (how much you expect the state to change unpredictably between measurements).
  static double P = 1;             // Error covariance, representing the uncertainty in your estimate. This is updated at every iteration.
  static double U_hat = 0;         // Initial estimate of filtered signal
  static double K = 0;             // Initial Kalman pain

  K = P*H / (H*P*H+R); 
  U_hat = U_hat + K*(U-H*U_hat); // Updated estimate of filtered signal
  P = (1-K*H)*P + Q_int;
  return double(U_hat / scaling_factor);
}

// Controlled gripping function
void HEROGlove::controlledgrip(int index){
  // input = this->kalmanfilterfsr(index);        // Kalman filtered value as input
  input = this->rawfsr(index);        // Kalman filtered value as input
  myservoextend.writeMicroseconds(maxretract); // Extension servo always in max retraction for control

  myPIDFlex.SetTunings(Kp, Ki, Kd);
  myPIDFlex.Compute();
  // myPIDExtend.Compute();
  myservoflex.writeMicroseconds(outputflex);
  // myservoextend.writeMicroseconds(outputextend);
  //delayMicroseconds(outputflex);
  
  // Print data for collection
  Serial.print(outputflex); Serial.print(",");   // Print flex servo position
  Serial.print(input); Serial.print(",");        // Print filtered fsr value
  //Serial.print(threshold); Serial.print(",");    // Print threshold
  Serial.println(setpoint);

  //Serial.print(outputextend); Serial.print(","); // Print extend servo command
  //Serial.println(outputextend);
}

// Controlled Grip Collection Function
void HEROGlove::controlledcollection(int index){
  myservoextend.writeMicroseconds(maxretract); // Extension servo always in max retraction for control
  double touchpoint;                           // Touchpoint tracking

  // Iterate through each possible step of actuator's range
  for(int i = maxretract; i < maxextend; i++ ){
    input = this->kalmanfilterfsr(index);        // Kalman filtered value as input
    myservoflex.writeMicroseconds(i);
    delay(10);

    // Check if the touchpoint has been reach
    if(this->threshold > input){
      touchpoint = i;                                   // Keep the value of the touchpoint in line with the current step
      Serial.print(input); Serial.print(",");           // Print force value
      Serial.print(this->threshold); Serial.print(","); // Print threshold
      Serial.print(i); Serial.print(",");               // Print absolute position
      Serial.print(touchpoint); Serial.print(",");      // Print touchpoint
      Serial.println(i - touchpoint);                   // Print relative position
    }

    else if(this->threshold < input){
      Serial.print(input); Serial.print(",");           // Print force value
      Serial.print(this->threshold); Serial.print(","); // Print threshold
      Serial.print(i); Serial.print(",");               // Print absolute position
      Serial.print(touchpoint); Serial.print(",");      // Print touchpoint
      Serial.println(i - touchpoint);                   // Print relative position
    }
  }
}

void HEROGlove::sensorcomparison(int index){
  raw_input = this->rawfsr(index);
  filtered_input = this->kalmanfilterfsr(index);

  Serial.print(millis()); Serial.print(",");

  Serial.print(raw_input);  Serial.print(","); Serial.print(millis()); Serial.print(",");
  Serial.print(filtered_input); Serial.print(","); Serial.println(millis()); 
}

// Update setpoint function
double HEROGlove::updatesetpoint(String object){
  if (object == "bottle"){         // YOLO says "bottle"
    setpoint =  15;
  }
  else if (object == "phone") {    // YOLO says "phone"
    setpoint =  20;
  }
  else if (object == "pencil") {   // YOLO says "pencil"
    setpoint =  8;
  }
  else if (object == "mouse") {    // YOLO says "mouse"
    setpoint =   8;
  }
  else{                            // None of the options are available
     setpoint = 15;
  }
  return setpoint;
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