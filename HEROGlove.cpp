#include "HEROGlove.h"

/*
Next steps and imporovements
  Code
    Add button functionality to  library
    Setup CV stuff to library
    Get proper control of BOTH actuators (consider MISO System) (Might not need to. Switching to one actuator)
      Only downside is you can't control the stiffness of the fingers if you use one actutator for both flexion and extension
    Do proper gain scheduling for control system
    Depth camera to predict object based on proximity
    Try to collect IMU data consistently to send along to be analyzed be ML to classify fatigue
    Investigate slippage vs assigning a setpoint for each object
  Mech and Elec
    Driver for linear actuators for PCB V3
    Include current sensor in PCB V3
    Multiple FSR to check each other?
  User
    Improve lights to track when lock is on/off and produce previous state  
    Include a screen on V2 or V3 of the PCB for debugging/ user communication (Daniel is looking into this)
  Control
    Anti windup
      If difference in control moves is greater than a certain amount, only send X amount instead
    every time the glove is put on, sensor changes positions, not a rigid system, you can't get perfect gains on this system
CURRENTLY:
  Robot vs Human effort is not working as expected.

TO DO

*/

// Constructor
HEROGlove::HEROGlove()
  : fingerposition(SETUP), timeoutend(1000), timeout(false)
{
      
}

// Setting up everything
void HEROGlove::begin(int timeoutwindow, int flexpin, int extpin) {
  setFingerPosition(SETUP);               // Set finger position to SETUP mode
  statusLED.begin();                      // Begin status LED
  IMU.begin();                            // Begin IMU
  ina219.begin();                         // Begin INA219 current sensor
  flexServo.begin(flexpin, 50, 10, 5);  // Begin flexServo with PID
  extendServo.begin(extpin, 183, 51, 45); // Begin extendServo with PID
  setupfilters();                         // Begin filters and zero them
  setWindow(timeoutwindow);               // Set Shake debounce window
  timeoutsize(getWindow());               // Shake debounce window
  analogReadResolution(12);               // Increase resolution of the ADC from the standard 10 bits
  setFingerPosition(RELAX);               // Set finger position to RELAX mode
}

// Setting up filters
void HEROGlove::setupfilters(){
  currenttare = 0.0;
  fsrtare =  fsrFilter.fsrtare(A7); // A7 is the pin used for the HERO Glove Insight
  Serial.println(fsrtare);
  Serial.println(currenttare);
}

// Checking for motion
bool HEROGlove::checkmotion(){
  if(checktimeout() == false){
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
  if(millis() > getTimeoutEnd()){
    return false;
  }
  else{
    return true;
  }
}

// // Input timeout function
void HEROGlove::timeoutsize(int timeoutwindow){
  setTimeout(true);                      // Set timeout flag
  timeoutend = millis() + getWindow(); // Set end of input timeout
}

// Finger movement function
void HEROGlove::movemotors(int fingerposition){
  if(fingerposition == RELAX){
    flexServo.writeMicroseconds(flexServo.getmax(0));        // Relax fingers
    extendServo.writeMicroseconds(extendServo.getmax(0));
  }
  else if(fingerposition == EXTEND){
    flexServo.writeMicroseconds(flexServo.getmax(0));        // Extend fingers
    extendServo.writeMicroseconds(extendServo.getmax(1));
  }
  else if(fingerposition == CONTROL){
    modetime += 0.01; // Increment the time in current mode by 200 ms (~ loop time)
    controlledgrip(A7, 10, 7, 7); // find a way to automatically select the pins for the this function or call it in the constructor
  }
  else if(fingerposition == FLEX){
    flexServo.writeMicroseconds(flexServo.getmax(1));        // Flex fingers
    extendServo.writeMicroseconds(extendServo.getmax(0));
  }
  else if(fingerposition == OVERLOAD){
    collaboration(A7, 183, 51, 45);
  }
  else if(fingerposition == SETUP){
    flexServo.writeMicroseconds(flexServo.getmax(0));        // Relax fingers
    extendServo.writeMicroseconds(extendServo.getmax(0));   
  }
  setFingerPosition(fingerposition); // Set finger position
}

// Handles moving the motors and checking for motion etc.
void HEROGlove::cyclemode(){
  // PUT FUNCTION FOR CHECKING FOR LOCK IN HERE
  if(checkmotion() == true){
    currentmode = (currentmode + 1) % 5;  // Cycle finger modes
    timeoutsize(getWindow());             // Reset timeout
    setFingerPosition(currentmode);       // Update device mode
    modetime = 0.0;                       // Reset mode time
    CVsetpoint = cvsetpoint();            // Get setpoint from the Computer vision
    // Confirm with CV that message is received
  }
  movemotors(getFingerPosition());// Move motors based on mode
}

// Reading and filtering raw FSR data function
double HEROGlove::fsrforce(int pin){
  float fsrreading = analogRead(pin) - fsrtare;
  float estimate = fsrFilter.updateestimate(fsrreading); // Filter FSR using Kalman Filter
  float gripforce = 0.000009005372*pow(estimate,3) - 0.002680*pow(estimate,2) + 0.295884*estimate + 0.149392;
  //float gripforce = 0.016 * estimate + 4;

  // Print data
  // Serial.print(fsrreading); Serial.print(",");
  // Serial.print(estimate); Serial.print(",");
  //Serial.println(gripforce); // Serial.print(",");
  return(gripforce);
}

// Current reading and motor force conversion function (NEEDS WORK)
double HEROGlove::currenttomotorforce(){
  float currentreading = ina219.getCurrent_mA(); // Raw sensor reading
  float estimate = currentFilter.updateestimate(currentreading); // Filter current sensor reading using Kalman filter 
  //float motorforce = 0.0455 * estimate - 2.6963;                 // Linear fit based on trials and MATLAB (fits current to force)

  // Print data
  //Serial.print(currentreading, 4); Serial.print(","); // Print with 4 point precision
  //Serial.println(estimate);
  //Serial.print(motorforce); Serial.print(",");
  //return(motorforce);
  return(estimate);
}

// Acquire setpoint from computer-vision
double HEROGlove::cvsetpoint(){
  if(Serial.available()>0){
    objectString = Serial.readStringUntil('\n');
    if(objectString !=lastobjectString){
      lastobjectString = objectString;
    }
    objectInt = objectString.toInt();
  }
  return((double) objectInt);
}

// Controlled grip function
void HEROGlove::controlledgrip(int pin, double kp, double ki, double kd){
  extendServo.writeMicroseconds(extendServo.getmax(0)); // Extension servo always in max retraction for control
  flexServo.setgains(kp, ki, kd);                       // Reset gains from cycling
  double actualforce = fsrforce(pin); // Filtered value as input
  flexServo.update(actualforce);      // Control moves
  setSetpoint(0, CVsetpoint);         // Get setpoint from CV and update setpoint for flexServo

  // Print data for collection
  // Serial.print(flexServo.getcontrolmove()); Serial.print(",");  // Print flex servo position
  // Serial.print(flexServo.geterror()); Serial.print(",");        // Print flex servo error
  // Serial.print(actualforce); Serial.print(",");                 // Print filtered fsr value
  //Serial.println(flexServo.getsetpoint()); //Serial.print(","); // Print setpoint value
}

// Controlled current function
void HEROGlove::controlledcurrent(int pin, double kp, double ki, double kd, double difficultymodifier){
  extendServo.writeMicroseconds(extendServo.getmax(0));     // Extension servo always in max retraction for control modes
  flexServo.setgains(kp, ki, kd);                           // Reset gains from cycling
  double actualforce = fsrforce(pin);                // Filtered value as global control system input?
  double motorforce = currenttomotorforce();         // Filtered value as flexServo input
  flexServo.update(motorforce);                      // Control moves
  // setSetpoint(4, difficultymodifier * 0.8);          // Setpoint is force from current->motorforce

  // Print data for collection
  // Serial.print(flexServo.getcontrolmove()); Serial.print(",");  // Print flex servo position
  // Serial.print(flexServo.geterror()); Serial.print(",");        // Print flex servo error
  // Serial.print(motorforce); Serial.print(",");                  // Print filtered motor force value
  // Serial.print(actualforce); Serial.print(",");                 // Print filtered fsr value
  // Serial.println(flexServo.getsetpoint()); //Serial.print(","); // Print setpoint value
}

// Progressive overload function (setpoint is a function of overall error of grip) MAKE THIS WORK PROPERLY
void HEROGlove::collaboration(int pin, double kp, double ki, double kd){
  extendServo.writeMicroseconds(extendServo.getmax(0)); // Extension servo always in max retraction for control modes
  flexServo.setgains(kp, ki, kd);                       // Reset gains from cycling
  double actualforce = fsrforce(pin);                   // Filtered value as global control system input
  double currentsetpoint = cvsetpoint() - actualforce;  // Vary setpoint based on error of grip setpoint
  setSetpoint(0, currentsetpoint);                      // Setpoint is force from current->motorforce
  double motorforce = currenttomotorforce();            // Filtered value as flexServo input
  flexServo.update(motorforce);                         // Control moves

  // Print data for collection
  // Serial.print(flexServo.getcontrolmove()); Serial.print(",");  // Print flex servo position
  // Serial.print(flexServo.geterror()); Serial.print(",");        // Print flex servo error
  // Serial.print(motorforce); Serial.print(",");                  // Print filtered motor force value
  // Serial.print(actualforce); Serial.print(",");                 // Print filtered fsr value
  // Serial.println(flexServo.getsetpoint()); //Serial.print(","); // Print setpoint value
}

int HEROGlove::handshake(){
  // Recieve data from CV side
  // Send back "Yes I got data"
  // CV stops sending data until a new value is seen
}



// Setters
int HEROGlove::setFingerPosition(int position){
  if(position >= 0 || position <= 5){
    fingerposition = position;
    statusLED.setStatus(position);
  }
  else{
    return -1; // Return an invalid fingerposition if position is out of bounds
  }
}

bool HEROGlove::setTimeout(bool timeoutstate){
  timeout = timeoutstate;
}

int HEROGlove::setWindow(int timeoutwindow){
  window = timeoutwindow;
}

double HEROGlove::setSetpoint(int input, double manualsetpoint){
  double newSetpoint;
  double X = modetime; // approximate elapsed time in current mode
  // Decide how to set the setpoint
  if(input == 0){
    newSetpoint = manualsetpoint; // Manual input
  }
  else if(input == 1){
    newSetpoint = X/10 + 1.4; // Ramp Input
  }
  else if(input == 2){
    newSetpoint = 3 * sin(2 * PI * 0.02 * X) + 3; // Sine Input
  }
  else if(input == 3){
    if(X < 1){
      newSetpoint = X/10;
    }
    else if(X < 4){
      newSetpoint = 4;
    }
    else if(X < 8){
      newSetpoint =X/5;
    }
  }
  flexServo.setsetpoint(newSetpoint);
}

// Getters
int HEROGlove::getFingerPosition() const { return fingerposition; }
unsigned long HEROGlove::getTimeoutEnd() const { return timeoutend; }
int HEROGlove::getWindow() const {return window; }
double HEROGlove::getSetpoint() const {return flexServo.getsetpoint(); }

// Calibration Function
double HEROGlove::calibrationcollection(){
  int position;
  int position1 = 1000;
  int position2 = 1500;
  int position3 = 1800;
  int position4 = 1200;
  int position5 = 2000;

  unsigned long thetime = millis();

  extendServo.writeMicroseconds(extendServo.getmax(0)); // Extension servo always in max retraction for control
  
  while(millis() - thetime < 5000){
    flexServo.writeMicroseconds(position1);
    double force = fsrforce(A7); // Filtered value as input
    Serial.println(force);
  }
    
  while(millis() - thetime < 10000){
    flexServo.writeMicroseconds(position2);
    double force = fsrforce(A7); // Filtered value as input
    Serial.println(force);
  }

  while(millis() - thetime < 15000){
    flexServo.writeMicroseconds(position1);
    double force = fsrforce(A7); // Filtered value as input
    Serial.println(force);
  }
}
