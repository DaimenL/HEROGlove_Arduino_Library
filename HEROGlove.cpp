#include "HEROGlove.h"

/*
Next steps and imporovements
  Code
    Setup CV stuff to library
    Get proper control of BOTH actuators (consider MISO System) (Might not need to. Switching to one actuator)
      Only downside is you can't control the stiffness of the fingers if you use one actutator for both flexion and extension
    Do proper gain scheduling for control system
    Depth camera to predict object based on proximity
    More information on the object (size, material, predict pose before reaching object etc.)
    Try to collect IMU data consistently to send along to be analyzed be ML to classify fatigue
    Investigate slippage vs assigning a setpoint for each object
    Make the collaboration modes have functions which will do the calculation of the modifiers (its a bit messy right now)
  Mech and Elec
    Driver for linear actuators for PCB V3?
    Include current sensor in PCB V3
    Multiple FSR to check each other?
    Add SD Card Reader for clinical studies
  User
    Include a screen on V2 or V3 of the PCB for debugging/ user communication (Daniel is looking into this)
    Add in a second button to bring to relax without needed to restart the glove
    A method to control the force setpoint without needing to reflash code
  Control
CURRENTLY:
  Adding SD card reader functionality
*/

// Constructor
HEROGlove::HEROGlove()
  : fingerposition(SETUP), timeoutend(1000), timeout(false), lockButton(3)
{
      
}

// Setting up everything
void HEROGlove::begin(int timeoutwindow, int flexpin, int extpin) {
  flexServo.begin(flexpin, 10, 7, 7);     // Begin flexServo with PID
  extendServo.begin(extpin, 183, 51, 45); // Begin extendServo with PID
  movemotors(SETUP);                      // Set finger position to SETUP mode and move motors to RELAX state
  statusLED.begin();                      // Begin status LED
  IMU.begin();                            // Begin IMU
  //ina219.begin();                         // Begin INA219 current sensor
  lockButton.begin();                     // Begin lockButton
  //setupfilters();                         // Begin filters and zero them
  setWindow(timeoutwindow);               // Set Shake debounce window
  timeoutsize(getWindow());               // Shake debounce window
  analogReadResolution(12);               // Increase resolution of the ADC from the standard 10 bits
  //setupMVC();                             // Collect user's MVC
  // Begin SD Card reader
}

// Setting up filters
void HEROGlove::setupfilters(){
  fsrtare =  fsrFilter.fsrtare(A7); // A7 is the pin used for the HERO Glove Insight

  // Tare the current sensor
  currenttare = 0.0;
  for(int i = 0; i < 50; i++){
    currenttare += ina219.getCurrent_mA(); // Read FSR value
    delay(100);
  }
  currenttare /= 50;

  // Initialize the moving average filter zone to all zeroes
  for(int i = 0; i < buffersize; i++){
    readings[i] = 0;
  }

  Serial.println(fsrtare);
  Serial.println(currenttare);
}

// Get max voluntary grip of the wearer
double HEROGlove::setupMVC(){
  setFingerPosition(MVCCOLLECT); // Set finger position to MVCCOLLECT mode
  
  maxvolgrip = 0;
  for(int i = 0; i < 10; i++){
    maxvolgrip += fsrforce(A7); // Read FSR value
  }
  maxvolgrip /= 10;           // Average the readings
  maxvolgrip = 7;             // Use this just for testing while I figure out how to get the timing or indicator working
  Serial.println(maxvolgrip); // Print MVC value
  setFingerPosition(RELAX);   // Set finger position to RELAX mode
  return maxvolgrip;          // Return maximum voluntary grip force
  }

// Checking for motion
bool HEROGlove::checkmotion(){
  if(checktimeout() == false){
    float x, y, z;
    IMU.readAcceleration(x, y, z); // Read acceleration
    if(z > 2 || z < -2){           // If tap occurs, mark as true
      return(true);                                   
    }
    else{
      return(false);
    }
  }
  else{
    return(false);
  } 
}

// Checking for timeout
bool HEROGlove::checktimeout(){
  if(millis() > getTimeoutEnd()){
    return(false);
  }
  else{
    return(true);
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
  // else if(fingerposition == CONTROL){
  //   modetime += 0.01; // Increment the time in current mode by 10 ms (~ loop time)
  //   controlledgrip(A7, 10, 7, 7); // find a way to automatically select the pins for the this function or call it in the constructor
  //   //controlledcurrent(A7, 2.1, 3.5, 1.2, 80);
  // }
  else if(fingerposition == FLEX){
    flexServo.writeMicroseconds(flexServo.getmax(1));        // Flex fingers
    extendServo.writeMicroseconds(extendServo.getmax(0));
  }
  //else if(fingerposition == COLLABORATION){
    // Collect gainmodifier for first loop only (after first loop it will consider robot too, we don't want that)
    // if(firstloop == true){
    //   unsigned long prevtime = millis();
    //   // Let user grasp as much as they want for 5 seconds, max is the amount used for modifier
    //   while(userdelay < 5000){
    //     currentvolgrip = fsrforce(A7);
    //     if(newgrip > currentvolgrip){ 
    //       currentvolgrip = newgrip;
    //     }
    //     userdelay = millis() - prevtime;
    //   }
    //   gainmodifier = currentvolgrip / maxvolgrip; // Get the modifier as a percent
    //   firstloop = false;
    //   if(gainmodifier > 1){
    //     gainmodifier = 1;
    //   }
    // } 
    // staticcollaboration(A7, 10, 7, 7, gainmodifier); 
    //dynamiccollaboration(A7, 10, 7, 7);
  //}
  else if(fingerposition == SETUP){
    flexServo.writeMicroseconds(flexServo.getmax(0));        // Relax fingers
    extendServo.writeMicroseconds(extendServo.getmax(0));   
  }
  //else if(fingerposition == MVCCOLLECT){
//     flexServo.writeMicroseconds(flexServo.getmax(0));        // Relax fingers
//     extendServo.writeMicroseconds(extendServo.getmax(0));
//   }
  setFingerPosition(fingerposition); // Set finger position
}

// Handles moving the motors and checking for motion etc.
void HEROGlove::cyclemode(){
  if(lockButton.checkbutton()){
    statusLED.setStatus(LOCK);
    return;
  }
  if(checkmotion()){
    currentmode = (currentmode + 1) % 5;  // Cycle finger modes
    timeoutsize(getWindow());             // Reset timeout
    setFingerPosition(currentmode);       // Update device mode
    modetime = 0.0;                       // Reset mode time
  
    // Only to be used when collecting data with CV
    cvsetpoint();               // Webcam uses Serial1
    flexServo.setcompute(1000); // Reset the output of the PID between mode changes
  }
  movemotors(getFingerPosition()); // Move motors based on mode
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
  // Serial.println(gripforce); // Serial.print(",");
  return(gripforce);
}

// Current reading and motor force conversion function (NEEDS WORK)
double HEROGlove::currenttomotorforce(){
  float currentreading = ina219.getCurrent_mA();                 // Raw sensor reading
  float estimate = currentFilter.updateestimate(currentreading); // Filter current sensor reading using Kalman filter 
  float average = movingaverage(estimate);                       // Filter again using moving average
  float motorforce = 0.014721*average - 0.857643; // Linear fit based on trials and MATLAB (fits current to force)

  // Print data
  // Serial.print(currentreading, 4); Serial.print(","); // Print with 4 point precision
  // Serial.println(estimate); Serial.print(",");
  // Serial.println(motorforce); 
  return(motorforce);
}

// Moving average filter to smooth out noisy data
double HEROGlove::movingaverage(double newsample){
  sum -= readings[indexMA];
  readings[indexMA] = newsample;
  sum += newsample;
  indexMA ++;
  if(indexMA >= buffersize){
    indexMA = 0;
  }
  avg = sum / buffersize;
  return(avg);
}

// Acquire setpoint from computer-vision
double HEROGlove::cvsetpoint(){
  if(Serial1.available()>0){
    objectString = Serial1.readStringUntil('\n');
    if(objectString !=lastobjectString){
      lastobjectString = objectString;
    }
    objectInt = objectString.toInt(); // Convert string to integer
  }
  return((double) objectInt);
}

// Controlled grip function
void HEROGlove::controlledgrip(int pin, double kp, double ki, double kd){
  extendServo.writeMicroseconds(extendServo.getmax(0)); // Extension servo always in max retraction for control
  flexServo.setgains(kp, ki, kd);                       // Reset gains from cycling
  double actualforce = fsrforce(pin); // Filtered value as input
  flexServo.update(actualforce);      // Control moves
  setSetpoint(0, 3);                 // Get setpoint from CV and update setpoint for flexServo
  //double motorforce = currenttomotorforce();

  // Print data for collection
  Serial.print(flexServo.getcontrolmove()); Serial.print(",");  // Print flex servo position
  Serial.print(flexServo.geterror()); Serial.print(",");        // Print flex servo error
  Serial.print(actualforce); Serial.print(",");                 // Print filtered fsr value
  Serial.println(flexServo.getsetpoint()); //Serial.print(","); // Print setpoint value
}

// Controlled current function
void HEROGlove::controlledcurrent(int pin, double kp, double ki, double kd, double difficultymodifier){
  double difficulty = difficultymodifier / 100;         // Get the percentage of the difficulty modifier
  extendServo.writeMicroseconds(extendServo.getmax(0)); // Extension servo always in max retraction for control modes
  flexServo.setgains(kp, ki, kd);                       // Reset gains from cycling
  double actualforce = fsrforce(pin);                   // Filtered value as global control system input?
  double motorforce = currenttomotorforce();            // Filtered value as flexServo input
  flexServo.update(motorforce);                         // Control moves
  setSetpoint(3, 7 * difficulty);                       // Setpoint is force from current->motorforce

  // Print data for collection
  Serial.print(flexServo.getcontrolmove()); Serial.print(",");  // Print flex servo position
  Serial.print(flexServo.geterror()); Serial.print(",");        // Print flex servo error
  Serial.print(motorforce); Serial.print(",");                  // Print filtered motor force value
  Serial.print(actualforce); Serial.print(",");                 // Print filtered fsr value
  Serial.println(flexServo.getsetpoint()); //Serial.print(","); // Print setpoint value
}

// Static Collaboration function
void HEROGlove::staticcollaboration(int pin, double kp, double ki, double kd, double gainmodifier){
  extendServo.writeMicroseconds(extendServo.getmax(0)); // Extension servo always in max retraction for control modes
  
  double actualforce = fsrforce(pin);         // Filtered value as global control system input
  double motorforce = currenttomotorforce();  // Filtered value for force from motor
 
  // Modify the gains based on the gainmodifier calculated before control loop starts
  if(gainmodifier > 1.00){
    gainmodifier = 1.00;
  }
  else if(gainmodifier < 0.00){
    gainmodifier = 0.00;
  }
  double kp_mod = kp * gainmodifier; 
  double ki_mod = ki * gainmodifier; 
  double kd_mod = kd * gainmodifier; 
  
  flexServo.setgains(kp_mod, ki_mod, kd_mod); // Reset gains from cycling
  setSetpoint(0, 7);                          // Setpoint is for total system (user and robot)
  flexServo.update(actualforce);              // Control moves

  // Print data for collection
  Serial.print(flexServo.getcontrolmove()); Serial.print(","); // Print flex servo commanded position
  Serial.print(flexServo.geterror()); Serial.print(",");       // Print flex servo error
  Serial.print(actualforce); Serial.print(",");                // Print filtered fsr value
  Serial.print(motorforce); Serial.print(",");                 // Print filtered estimated motor force
  Serial.print(flexServo.getsetpoint()); Serial.print(",");    // Print setpoint value
  Serial.println(gainmodifier);                                // Print gain modifier
}

// Dynamic Collaboration function
void HEROGlove::dynamiccollaboration(int pin, double kp, double ki, double kd){
  extendServo.writeMicroseconds(extendServo.getmax(0)); // Extension servo always in max retraction for control modes
  
  double actualforce = fsrforce(pin);         // Filtered value as global control system input
  double motorforce = currenttomotorforce();  // Filtered value for force from motor
  currentvolgrip = actualforce - motorforce;  // Find the current voluntary grip of the user

  // Calculate the new PID constants for varying system response behaviour
  gainmodifier = currentvolgrip / maxvolgrip;
  if(gainmodifier > 1.00){
    gainmodifier = 1.00;
  }
  else if(gainmodifier < 0.00){
    gainmodifier = 0.00;
  }
  double kp_mod = kp * gainmodifier; 
  double ki_mod = ki * gainmodifier; 
  double kd_mod = kd * gainmodifier; 
  
  flexServo.setgains(kp_mod, ki_mod, kd_mod); // Reset gains from cycling
  setSetpoint(0, 7);                          // Setpoint is force from current->motorforce
  flexServo.update(actualforce);              // Control moves

  // Print data for collection
  Serial.print(flexServo.getcontrolmove()); Serial.print(","); // Print flex servo commanded position
  Serial.print(flexServo.geterror()); Serial.print(",");       // Print flex servo error
  Serial.print(actualforce); Serial.print(",");                // Print filtered fsr value
  Serial.print(motorforce); Serial.print(",");                 // Print filtered estimated motor force
  Serial.print(currentvolgrip); Serial.print(",");             // Print current voluntary grip of the user
  Serial.print(flexServo.getsetpoint()); Serial.print(",");    // Print setpoint value
  Serial.println(gainmodifier);                                // Print response modifier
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
    if(X < 15){
      newSetpoint = X/10;
    }
    else if(X < 30){
      newSetpoint = 4;
    }
    else if(X < 45){
      newSetpoint =X/5;
    }
  }
  else if(input == 4){
    newSetpoint = cvsetpoint();
  }
  flexServo.setsetpoint(newSetpoint);
}

// Getters
int HEROGlove::getFingerPosition() const { return fingerposition; }
unsigned long HEROGlove::getTimeoutEnd() const { return timeoutend; }
int HEROGlove::getWindow() const {return window; }
double HEROGlove::getSetpoint() const {return flexServo.getsetpoint(); }

// Calibration Function
double HEROGlove::calibrationcollection(int i){
  for(int j = 1000; j < i; j++){
    flexServo.writeMicroseconds(j);  
    float currentreading = ina219.getCurrent_mA();                 // Raw sensor reading
    float estimate = currentFilter.updateestimate(currentreading); // Filter current sensor reading using Kalman filter 
    float average = movingaverage(estimate);                       // Filter again using moving average
    float motorforce = 0.014721*average - 0.857643;                // Linear fit based on trials and MATLAB (fits current to force)

    // Print data
    Serial.print(currentreading, 4); Serial.print(","); // Print with 4 point precision
    Serial.print(estimate); Serial.print(",");
    Serial.println(motorforce);
  } 
}
