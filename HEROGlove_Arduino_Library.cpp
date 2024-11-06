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
  // Voltage regulator for FSR sensors
  // Find a way to work in the timer to get consistent readings every X milliseconds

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
  static const double R = 10;      // Noise covariance (how much noise you expect in the FSR measurements)
  static const double H = 1;       // Measurement map scalar (I am measuring 1 state so it is set to 1)
  static double Q_int = 0.001;     // Process noise covariance, representing the uncertainty in the model (how much you expect the state to change unpredictably between measurements).
  static double P = 1;             // Error covariance, representing the uncertainty in your estimate. This is updated at every iteration.
  static double U_hat = 0;         // Initial estimate of filtered signal
  static double K = 0;             // Initial Kalman pain

  K = P*H / (H*P*H+R); 
  U_hat = U_hat + K*(U-H*U_hat); // Updated estimate of filtered signal
  P = (1-K*H)*P + Q_int;
  return double(U_hat / scaling_factor);
}

double HEROGlove::predictposition(double reading){
  if (reading < 0 || reading >= 1024) {
    return -1; // Return error if reading is out of bounds
  }
  predicted_position = (-1.018) * reading + 2064; 
  return predicted_position;
}

double HEROGlove::readposition(int pin){
  read_position = analogRead(pin);
  predicted_position = this->predictposition(read_position);
  return predicted_position;
}

// Controlled gripping function
void HEROGlove::controlledgrip(int index){
  // input = this->kalmanfilterfsr(index);        // Kalman filtered value as input
  input = this->rawfsr(index);                 // Kalman filtered value as input
  myservoextend.writeMicroseconds(maxretract); // Extension servo always in max retraction for control

  myPIDFlex.SetTunings(Kp, Ki, Kd);
  myPIDFlex.Compute();
  myservoflex.writeMicroseconds(outputflex);
  
  // Print data for collection
  Serial.print(outputflex); Serial.print(",");   // Print flex servo position
  Serial.print(input); Serial.print(",");        // Print filtered fsr value
  Serial.println(setpoint);
}

// Collecting data to build a system ID curve
void HEROGlove::systemIDcollection(int index, int pin){
  myservoextend.writeMicroseconds(maxretract); // Extension servo always in max retraction for control
  myservoflex.writeMicroseconds(maxextend);    // Flex servo to max flexion
  delay(150);
  
  feedbackposition = analogRead(pin);          // Read position pin
  raw_input = this->rawfsr(index);             // Raw value as input
  filtered_input = this->kalmanfilterfsr(index); // Kalman filtered value as input
  
  Serial.print(millis()); Serial.print(",");         // Print timestamp 
  Serial.print(feedbackposition); Serial.print(","); // Print feedback position position
  Serial.print(raw_input); Serial.print(",");        // Print raw FSR value
  Serial.println(filtered_input);                    // Print filtered FSR value
}

// Collecting data to compare raw vs filtered FSR readings
void HEROGlove::sensorcomparison(int index){
  raw_input = this->rawfsr(index);
  filtered_input = this->kalmanfilterfsr(index);

  Serial.print(millis()); Serial.print(",");       // Time stamp 1
  Serial.print(raw_input);  Serial.print(",");     // Raw FSR reading
  Serial.print(millis()); Serial.print(",");       // Time stamp 2
  Serial.print(filtered_input); Serial.print(","); // Filtered FSR reading
  Serial.println(millis());                        // Time stamp 3
}

// Collecting data to compare the commanded actuator position and the reading from the feedback pin
void HEROGlove::feedbackcollection(int pin, int position){
  for(int i = maxretract; i <= position; i++){
    myservoflex.writeMicroseconds(i);
    delay(100);

    feedbackposition = analogRead(pin);
    Serial.print(millis()); Serial.print(","); // Time stamp
    Serial.print(i); Serial.print(",");        // Commanded position
    Serial.println(feedbackposition);          // Feedback pin reading
  }
}

void HEROGlove::controlperformancecollection(int index, int pin){
  // 400 0.01 5 gains according to MATLAB model
  myservoextend.writeMicroseconds(maxretract); // Extension servo always in max retraction for control

  filtered_input = this->kalmanfilterfsr(index);   // Kalman filtered value as an input
  raw_input = this->rawfsr(index);                 // Kalman filtered value as an input

  Serial.print(filtered_input); Serial.print(",");            // Print filtered FSR reading
  Serial.print(raw_input); Serial.print(",");                 // Print raw FSR reading
  Serial.print(setpoint - filtered_input); Serial.print(","); // Print error
  
  myPIDFlex.SetTunings(Kp, Ki, Kd);          // Assign gains based on gains in arduino sketch
  myPIDFlex.Compute();                       // Compute new commanded position
  myservoflex.writeMicroseconds(outputflex); // Extend/retract actuator to new position
  
  Serial.print(outputflex); Serial.print(",");   // Print flex servo position
  Serial.println(setpoint);                      // Print setpoint
}


// Update setpoint function
double HEROGlove::updatesetpoint(String object){
  if (object == "bottle"){         // YOLO says "bottle"
    setpoint = 3;
  }
  else if (object == "phone") {    // YOLO says "phone"
    setpoint = 7;
  }
  else if (object == "pencil") {   // YOLO says "pencil"
    setpoint = 13;
  }
  else if (object == "mouse") {    // YOLO says "mouse"
    setpoint = 20;
  }
  else{                            // None of the options are available
     setpoint = 0;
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