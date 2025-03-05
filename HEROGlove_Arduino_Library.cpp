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
  // Include a screen on V2 or V3 of the PCB for debugging/ user communication
  // Driver for linear actuators for PCB V2
  // Step Down converter for PCB V2
  // Voltage regulator for FSR sensors
  // Find a way to work in the timer to get consistent readings every X milliseconds
  // Try to collect IMU data consistently to send along to be analyzed be ML to classify fatigue
  // Remember there is only 1 ADC on the arduino so we have to let it "cool down" between readings. Or find another method of reaidng 2 analog pins quickly
  // Add the diagnostic code to the "examples" folders in the library to make GitHub more manageable

// Constructor
HEROGlove::HEROGlove()
  : maxextend(2000), maxretract(1000), 
    fingerposition(SETUP), timeoutend(1000), timeout(false),
    numfsrs(5),

    input(0), outputflex(0), outputextend(0), setpoint(0),
    Kp(60), Ki(40), Kd(20), outputmax(maxextend), outputmin(maxretract),
    myPIDFlex(&input, &outputflex, &setpoint, Kp, Ki, Kd, DIRECT),
    myPIDExtend(&input, &outputextend, &setpoint, Kp, Ki, Kd, REVERSE)
{
      
}

// Setting up everything
void HEROGlove::setupall(int servoFlexPin, int servoExtendPin, int buttonPin, double kp, double ki, double kd, double outputmax, double outputmin) {
  this->setFingerPosition(SETUP); // Set finger position
  this->setupfilters();                              // Set up FSRs and filters with object
  analogReadResolution(12);                          // Increase resolution of the ADC from the standard 10 bits
  tarevalue = this->setuptare(0);                    // Set up the Tare function to zero the FSR readings
  Serial1.print(tarevalue);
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

// Setting up filters
void HEROGlove::setupfilters(){
  int FSRpins [] = {A7, A6, A5, A3, A2}; // FSR Pins
  for (int i =0; i < numfsrs; i++){
    this->FSRpins[i] = FSRpins[i]; // Assign FSR pins to class variable
  }
}

double HEROGlove::scalereading(double reading){
  scaledreading = -0.0006919*(reading)*(reading) + 0.196*(reading) + 2.714;
  return this->scaledreading;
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
  
  return double(tarevalue / taresamples); // Return value to tare (average of readings)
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
  }
  else if (fingerposition == SETUP){          // Enter Control mode
  }
  this->setFingerPosition(fingerposition); // Set finger position
}

<<<<<<< Updated upstream
=======
// Moving average filter for multiple functions
double HEROGlove::movingaveragefilter(double reading){
  static float buffer[25] = {0};  // Circular buffer
  static int index = 0;                    // Current index
  static float sum = 0;                    // Sum of buffer values
  static bool filled = false;              // Flag to check if buffer is full

  sum -= buffer[index];   // Remove oldest value from sum
  buffer[index] =reading; // Store new value
  sum += reading;         // Add new value to sum

  index = (index + 1) % 25; // Move to next position

  if (!filled && index == 0) filled = true; // Mark buffer as filled

  return sum / (filled ? 25 : index); // Compute moving average
}

>>>>>>> Stashed changes
// Reading raw FSR data function
double HEROGlove::rawfsr(int index){
  if (index < 0 || index >= numfsrs) {
    return -1; // Return error if index is out of bounds
  }
  int pin = this->FSRpins[index];             // Get the corresponding FSR pin
  // double U = analogRead(pin) / scalingfactor; // Read the corrresponding (noisy) FSR reading
  //double U = analogRead(pin) - tarevalue;
  // U = scalereading(U);
  //return double(U/scalingfactor);

  // ADC conveter to force using known values and relationships
  FSRvoltage = analogRead(pin);
  FSRvoltage = (double(FSRvoltage) / 4095.0) * 3.3;     // Convert from reading to voltage out of FSR circuit
  RFSR = Rpulldown * ((3.3 - FSRvoltage) / FSRvoltage); // Calculate RFSR needed for force
  CapFSR = 1/RFSR;                                      // Calculate the conductance of the FSR AKA 1/RFSR
  force = 64499.2 * CapFSR;                             // Slope taken from rough estimates from the datasheet graph

  //Serial1.print(FSRvoltage); Serial1.print(",");
  //Serial1.print(RFSR); Serial1.print(",");
  //Serial1.print(CapFSR); Serial1.print(",");
  Serial1.print(force); Serial1.print(",");
  return(force);
}

// Filtering the FSR reading function
double HEROGlove::kalmanfilterfsr(int index){
  if (index < 0 || index >= numfsrs) {
    return -1; // Return error if index is out of bounds
  }
  int pin = this->FSRpins[index]; // Get the corresponding FSR pin
  double U = analogRead(pin);     // Read the corrresponding (noisy) FSR reading
  static const double R = 1;      // Noise covariance (how much noise you expect in the FSR measurements)
  static const double H = 1;      // Measurement map scalar (I am measuring 1 state so it is set to 1)
  static double Q_int = 0.1;      // Process noise covariance, representing the uncertainty in the model (how much you expect the state to change unpredictably between measurements).
  static double P = 1;            // Error covariance, representing the uncertainty in your estimate. This is updated at every iteration.
  static double U_hat = 0;        // Initial estimate of filtered signal
  static double K = 0;            // Initial Kalman gain

  K = P*H / (H*P*H+R); 
  U_hat = U_hat + K*(U-H*U_hat);  // Updated estimate of filtered signal
  P = (1-K*H)*P + Q_int;
  return double(scalereading(U_hat - tarevalue));
}

double HEROGlove::predictposition(double reading){
  if (reading < 0 || reading >= 1024) {
    return -1; // Return error if reading is out of bounds
  }
  predictedposition = (-1.018) * reading + 2064; 
  return predictedposition;
}

double HEROGlove::readpositionfrompin(int pin){
  readposition = analogRead(pin);
  predictedposition = this->predictposition(readposition);
  return predictedposition;
}

<<<<<<< Updated upstream
// Controlled gripping function
void HEROGlove::controlledgrip(int index){
  // input = this->kalmanfilterfsr(index);        // Kalman filtered value as input
  input = this->rawfsr(index);                 // Kalman filtered value as input
=======
// Current reading and motor force conversion function (MAYBE FIND THE RELATIONSHIP EXPERIMENTALLY)
double HEROGlove::currenttomotorforce(int pin){
  float sensorreading = analogRead(pin);                 // Raw sensor reading
  //sensorreading = movingaveragefilter(sensorreading);  // Filter the signal
  float voltage = (double(sensorreading)/4095.0)*3.3;    // Use 3300 since this is the reference voltage to the circuit (from the 3.3V)
  float current = (voltage + 0.01);                      // Calculate current using known relationship on datasheet in Amps add the 0.01 offset noticed in experimentation
  filteredcurrent = movingaveragefilter(current);        // Filter the output current
  motorforce = filteredcurrent * torquecoefficient;

  // Print data
  Serial1.print(filteredcurrent, 4); Serial1.print(","); // Print with 4 point precision
  Serial1.print(motorforce); Serial1.print(",");
  return(motorforce);
}

// Controlled gripping function
void HEROGlove::controlledgrip(int index, int pin){
  //input = this->kalmanfilterfsr(index);        // Kalman filtered value as input
  input = this->rawfsr(index);                 // Raw value as input
>>>>>>> Stashed changes
  myservoextend.writeMicroseconds(maxretract); // Extension servo always in max retraction for control

  myPIDFlex.SetTunings(Kp, Ki, Kd);
  myPIDFlex.Compute();
  myservoflex.writeMicroseconds(outputflex);
  
  // Print data for collection
  //Serial1.print(outputflex); Serial1.print(",");   // Print flex servo position
<<<<<<< Updated upstream
  //Serial1.print(input); Serial1.print(",");        // Print filtered fsr value
  //Serial1.println(setpoint);
=======
  Serial1.print(input); Serial1.print(",");        // Print filtered fsr value
  Serial1.println(setpoint); //Serial.print(",");  // Print setpoint value
>>>>>>> Stashed changes
}

// Collecting data to build a system ID curve
void HEROGlove::systemIDcollection(int index, int pin){
  myservoextend.writeMicroseconds(maxretract); // Extension servo always in max retraction for control
  myservoflex.writeMicroseconds(maxextend);    // Flex servo to max flexion
  delay(100);
  
  //feedbackposition = analogRead(pin);           // Read position pin
  rawinput = this->rawfsr(index);               // Raw value as input
  filteredinput = this->kalmanfilterfsr(index); // Kalman filtered value as input
  
  Serial1.print(millis()); Serial1.print(",");         // Print timestamp 
  //Serial1.print(feedbackposition); Serial1.print(","); // Print feedback position position
  Serial1.print(rawinput); Serial1.print(",");         // Print raw FSR value
  Serial1.println(filteredinput);                      // Print filtered FSR value
}

// Collecting data to compare raw vs filtered FSR readings
void HEROGlove::sensorcomparison(int index){
  rawinput = this->rawfsr(index);
  filteredinput = this->kalmanfilterfsr(index);

  Serial1.print(millis()); Serial1.print(",");      // Time stamp 1
  Serial1.print(rawinput);  Serial1.print(",");     // Raw FSR reading
  Serial1.print(millis()); Serial1.print(",");      // Time stamp 2
  Serial1.print(filteredinput); Serial1.print(","); // Filtered FSR reading
  Serial1.println(millis());                        // Time stamp 3
}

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

void HEROGlove::controlperformancecollection(int index, int pin){
  myservoextend.writeMicroseconds(maxretract); // Extension servo always in max retraction for control

  input = this->kalmanfilterfsr(index); // Kalman filtered value as an input
  rawinput = this->rawfsr(index);        // Kalman filtered value as an input

  Serial1.print(input); Serial1.print(",");            // Print filtered FSR reading
  Serial1.print(rawinput); Serial1.print(",");         // Print raw FSR reading
  Serial1.print(input - setpoint); Serial1.print(","); // Print error
  
  myPIDFlex.SetTunings(Kp, Ki, Kd);          // Assign gains based on gains in arduino sketch
  myPIDFlex.Compute();                       // Compute new commanded position
  myservoflex.writeMicroseconds(floor(outputflex)); // Extend/retract actuator to new position
  
  Serial1.print(floor(outputflex)); Serial1.print(","); // Print flex servo position
  //Serial1.print(analogRead(pin)); Serial1.print(","); // Print Read servo position
  Serial1.println(setpoint);                            // Print setpoint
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