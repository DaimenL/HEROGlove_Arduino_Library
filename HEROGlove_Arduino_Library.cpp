#include "HEROGlove_Arduino_Library.h"

/*
Next steps and imporovements
  Code
    Add button functionality to  library
    Setup CV stuff to library
    Find a way to work in the timer to get consistent readings every X milliseconds
    Get proper control of BOTH actuators (consider MISO System) (Might not need to. Switching to one actuator)
      Only downside is you can't control the stiffness of the fingers if you use one actutator for both flexion and extension
    Do proper gain scheduling for control system
    Depth camera to predict object based on proximity
    Try to collect IMU data consistently to send along to be analyzed be ML to classify fatigue
    Investigate slippage vs assigning a setpoint for each object
    Mode selection should be a function in this library where the arguments taken are the motion limit taken automatically for each user
  Mech and Elec
    Driver for linear actuators for PCB V3
    Include current sensor in PCB V3
    Multiple FSR to check each other?
  User
    Improve lights to track when lock is on/off and produce previous state  
    Include a screen on V2 or V3 of the PCB for debugging/ user communication (Daniel is looking into this)

CURRENTLY:
  LEDs are not working correctly (Setup is wrong colour, indexing of states is wrong?)
  Robot vs Human effort is not working as expected.
  To do the progressive overload, you need a usersetpoint and systemsetpoint to be able to vary the grip of the glove
    while keeping the grip of the system (glove and human) the same

TO DO
  Open loop tests with Kalman filter
*/

// Constructor
HEROGlove::HEROGlove()
  : maxextend(2000), maxretract(1000), 
    fingerposition(SETUP), timeoutend(1000), timeout(false),
    numfsrs(5),

    input(0), outputflex(0), outputextend(0), setpoint(30),
    Kp_Grip(60), Ki_Grip(40), Kd_Grip(20), outputmax(maxextend), outputmin(maxretract),
    GripPID(&input, &outputflex, &setpoint, Kp_Grip, Ki_Grip, Kd_Grip, DIRECT),
    CurrentPID(&input, &outputcurrent, &setpoint, Kp_Current, Ki_Current, Kd_Current, DIRECT),
    FSRKalmanFilter(2.0, 0.1, 1.0), CurrentKalmanFilter(2.0, 0.1, 1.0)
{
      
}

// Setting up everything
void HEROGlove::setupall(int servoFlexPin, int servoExtendPin, int buttonPin, double kp, double ki, double kd, double outputmax, double outputmin) {
  this->setFingerPosition(SETUP);                    // Set finger position to SETUP mode
  this->setupfilters();                              // Set up FSRs and filters with object
  analogReadResolution(12);                          // Increase resolution of the ADC from the standard 10 bits
  tarevalue = this->setuptare(0);                    // Set up the Tare function to zero the FSR readings
  Serial1.print(tarevalue);                           // Print value for debugging
  this->setuppids(kp, ki, kd, outputmax, outputmin); // Set up PIDs with object
  IMU.begin();                                       // Begin IMU with object
  this->setupservos(servoFlexPin, servoExtendPin);   // Set up servos with object
}

// Setting up servos
void HEROGlove::setupservos(int servoFlexPin, int servoExtendPin){
  myservoextend.attach(servoExtendPin);
  myservoflex.attach(servoFlexPin);
  this->movemotors(RELAX);
}

// Setting up filters (I don't think this is needed since we are using only 1 FSR sensor for now)
void HEROGlove::setupfilters(){
  int FSRpins [] = {A7, A6, A5, A3, A2}; // FSR Pins
  for (int i =0; i < numfsrs; i++){
    this->FSRpins[i] = FSRpins[i]; // Assign FSR pins to class variable
  }
}

// Setting up FSR zeroing
double HEROGlove::setuptare(int index){
  if (index < 0 || index >= numfsrs) {
    return -1; // Return error if index is out of bounds
  }
  int pin = this->FSRpins[index]; // Get the corresponding FSR pin
  tarevalue = 0;
  
  // Collect 10 readings to get the value to tare
  for(taresamples = 0; taresamples < 50; taresamples ++){
    double reading = analogRead(pin); // Read FSR value
    tarevalue = tarevalue + reading;  // Sum the readings to tare
    delay(100);
  }
  
  return tarevalue = double(tarevalue / taresamples); // Return value to tare (average of readings)
}

// Setting up PIDs
void HEROGlove::setuppids(double kp, double ki, double kd, double outputmax, double outputmin){
  myPIDFlex.SetMode(AUTOMATIC);
  myPIDFlex.SetOutputLimits(outputmin, outputmax);
  myPIDFlex.SetTunings(kp, ki, kd);
  myPIDFlex.SetSampleTime(200);

  myPIDExtend.SetMode(AUTOMATIC);
  myPIDExtend.SetOutputLimits(outputmin, outputmax);
  myPIDExtend.SetTunings(kp, ki, kd);
  myPIDExtend.SetSampleTime(200);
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
    //controlledgrip(0, A7); // find a way to automatically select the pins for the this function or call it in the constructor
  }
  else if (fingerposition == SETUP){          // Setup mode
  }
  this->setFingerPosition(fingerposition); // Set finger position
}

// Reading and filtering raw FSR data function
double HEROGlove::fsrforce(int index){
  if (index < 0 || index >= numfsrs) {
    return -1; // Return error if index is out of bounds
  }
  int pin = this->FSRpins[index];             // Get the corresponding FSR pin

  // ADC conveter to force using known values and relationships
  FSRreading = analogRead(pin) - tarevalue;
  float estimate = FSRKalmanFilter.updateEstimate(FSRreading); // Filter FSR using Kalman Filter
  // FSRvoltage = (double(FSRreading) / 4095.0) * 3.3;         // Convert from reading to voltage out of FSR circuit
  // RFSR = Rpulldown * ((3.3 - FSRreading) / FSRreading);     // Calculate RFSR needed for force
  // GFSR = 1/RFSR;                                            // Calculate the conductance of the FSR AKA 1/RFSR
  // force = 64499.2 * GFSR;                                   // Slope taken from rough estimates from the datasheet graph

  force =  0.0000006*pow(estimate,3) - 0.0004*pow(estimate,2) + 0.129*estimate - 0.7518;

  //Serial1.print(FSRvoltage); Serial1.print(",");
  //Serial1.print(RFSR); Serial1.print(",");
  //Serial1.print(GFSR); Serial1.print(",");
  Serial1.print(estimate); Serial1.print(",");
  Serial1.println(force); //Serial1.print(",");
  return(force);
}

// Current reading and motor force conversion function (NEEDS WORK)
double HEROGlove::currenttomotorforce(int pin){
  float sensorreading = analogRead(pin);                              // Raw sensor reading
  float estimate = CurrentKalmanFilter.updateEstimate(sensorreading); // Filter current sensor reading using Kalman filter
  // float voltage = (double(sensorreading)/4095.0)*3.3;              // Use l3.3 since this is the reference voltage to the circuit (from the 3.3V)
  // float current = (voltage + 0.01);                                // Calcuate current using known relationship on datasheet in Amps add the 0.01 offset noticed in experimentation
  // float current = 0.0455 * sensorreading - 2.6963;    
  motorforce = 0.0455 * estimate - 2.6963;                            // Linear fit based on trials and MATLAB (fits current to force)

  // Print data
  //Serial1.print(current, 4); Serial1.print(","); // Print with 4 point precision
  //Serial1.print(estimate); Serial1.print(",");
  Serial.print(motorforce); Serial1.print(",");
  return(motorforce);
}

// Controlled gripping function
void HEROGlove::controlledgrip(int index, int pin){
  input = this->fsrforce(index);               // Filtered value as input
  myservoextend.writeMicroseconds(maxretract); // Extension servo always in max retraction for control
  
  // Control moves
  GripPID.SetTunings(Kp_Grip, Ki_Grip, Kd_Grip);
  GripPID.Compute();
  myservoflex.writeMicroseconds(outputflex);

  // Print data for collection
  //Serial1.print(outputflex); Serial1.print(",");   // Print flex servo position
  //Serial1.print(input); Serial1.print(",");        // Print filtered fsr value
  Serial1.println(setpoint); //Serial1.print(",");  // Print setpoint value
}

// Collecting data to build a system ID curve
void HEROGlove::systemIDcollection(int index, int position){
  myservoextend.writeMicroseconds(maxretract); // Extension servo always in max retraction for control
  myservoflex.writeMicroseconds(position);     // Flex servo to user defined position
  //delay(100);
  
  float frce = fsrforce(index);             // Reading force each iteration to ensure we can see why we have that dip at the start
  //input = this->fsrforce(index);        // Kalman filter and adjusted value as input
  
  //Serial1.print(millis()); Serial1.print(",");      // Print timestamp 
  //Serial1.print(feedbackposition); Serial1.print(","); // Print feedback position position
  //Serial1.print(input); Serial1.print(",");         // Print FSR value
}

// Collecting data to compare raw vs filtered FSR readings
void HEROGlove::sensorcomparison(int index){
  input = this->fsrforce(index);

  Serial1.print(millis()); Serial1.print(",");      // Time stamp 1
  Serial1.print(rawinput);  Serial1.print(",");     // Raw FSR reading
  Serial1.print(millis()); Serial1.print(",");      // Time stamp 2
  Serial1.print(filteredinput); Serial1.print(","); // Filtered FSR reading
  Serial1.println(millis());                        // Time stamp 3
}

// Records the way the controller behaves
void HEROGlove::controlperformancecollection(int index, int pin){
  myservoextend.writeMicroseconds(maxretract); // Extension servo always in max retraction for control

  input = this->fsrforce(index);                       // Kalman filtered value as an input

  Serial1.print(input); Serial1.print(",");            // Print filtered FSR reading
  Serial1.print(rawinput); Serial1.print(",");         // Print raw FSR reading
  Serial1.print(input - setpoint); Serial1.print(","); // Print error
  
  GripPID.SetTunings(Kp_Grip, Ki_Grip, Kd_Grip);          // Assign gains based on gains in arduino sketch
  GripPID.Compute();                       // Compute new commanded position
  myservoflex.writeMicroseconds(floor(outputflex)); // Extend/retract actuator to new position
  
  Serial1.print(floor(outputflex)); Serial1.print(","); // Print flex servo position
  //Serial1.print(analogRead(pin)); Serial1.print(","); // Print Read servo position
  Serial1.println(setpoint);                            // Print setpoint
}

// Changing setpoint of current while maintaining setpoint for system
void HEROGlove::progressiveoverload(int index, int pin, int systemset){
  systemset = setpoint + systemset; // Add systemset to the setpoint to get the new overall setpoint for system

  systemforce = this->fsrforce(index);         // Filtered FSR value as the overall force
  myservoextend.writeMicroseconds(maxretract); // Extension servo is always retracted for thi
  input = currenttomotorforce(pin);            // Get the motor force as input to the control system
  double humanforce = systemforce - input;     // Calculated force of the human

  // Control moves
  GripPID.SetTunings(Kp_Grip, Ki_Grip, Kd_Grip);
  GripPID.Compute();
  myservoflex.writeMicroseconds(outputflex);

  // Print data
  //Serial.print(input); Serial.print(","); 
  //Serial.print(motorforce); Serial.print(","); 
  Serial1.print(humanforce); Serial1.print(","); 
  Serial1.print(systemset); Serial1.print(","); 
  Serial1.println(setpoint); 
}

// Update setpoint function
double HEROGlove::updatesetpoint(String object){
  if (object == "pen"){         // YOLO says "bottle"
    setpoint = 4;
  }
  else if (object == "dyna") {    // YOLO says "phone"
    setpoint = 5;
  }
  else if (object == "phone") {   // YOLO says "pencil"
    setpoint = 7;
  }
  else if (object == "bottle") {    // YOLO says "mouse"
    setpoint = 10;
  }
  else{                            // None of the options are available
     setpoint = 1;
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
    {LOW, HIGH, LOW},   // Magenta for SETUP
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
    return FSRpins[index];
  }
  return -1; // Return an invalid pin number if the index is out of bounds
}


// OLD FUNCTIONS WHICH SERVE NO MORE USE DURING MY THESIS
// Collecting data to compare the commanded actuator position and the reading from the feedback pin
void HEROGlove::feedbackcollection(int pin, int position){
  for(int i = maxretract; i <= position; i++){
    myservoflex.writeMicroseconds(i);
    delay(100);

    feedbackposition = analogRead(pin);
    Serial1.print(millis()); Serial1.print(","); // Time stamp
    Serial1.print(i); Serial1.print(",");        // Commanded position
    Serial1.println(feedbackposition);          // Feedback pin reading
  }
}
double HEROGlove::readpositionfrompin(int pin){
  readposition = analogRead(pin);
  predictedposition = this->predictposition(readposition);
  return predictedposition;
}
double HEROGlove::predictposition(double reading){
  if (reading < 0 || reading >= 1024) {
    return -1; // Return error if reading is out of bounds
  }
  predictedposition = (-1.018) * reading + 2064; 
  return predictedposition;
}