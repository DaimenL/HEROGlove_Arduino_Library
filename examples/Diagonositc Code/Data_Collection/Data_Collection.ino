// Code to be used only to tune PID parameters (Requires Library)

// Tick the actuator up until the touchpoint is reached
// pause
// begin recording FSR, Raw FSR, Actuator position
  // Actuator position is recorded as current signal - touchpoint

#include <HEROGlove_Arduino_Library.h>
#include <math.h>

Servo extendservo;
Servo flexservo;
int flexposition = 1000;

// FSR and Filer
const int FSR_sig = A7;      // FSR Pin is pin A7
double fsr_kalman;
double fsr_raw;

double prevFilteredValue = 0.0;
double threshold = 0.5;

double setpoint;
double forcethreshhold = 5.0; // Threshold amount
int position = 1000;        // starting position
int touchpoint;             // Actuator position after touchpoint reached
int touchposition;          // Adjusted position based on touchpoint

//button implementation
const int BUTTON_PIN = 3; //input pin for button
const int BUTTON_POS = 4;
const int BUTTON_NEG = 2;
bool volatile lock = false;    //lock state
const int debouncewindow = 50; //for debouncing button
unsigned long debounceend = 0;

// Time checker
unsigned long loopstarttime;
unsigned long loopendtime;
unsigned long loopduration;
unsigned long targetduration = 5000; // this value is 5.5 milliseconds (units are microseconds)

// ISR for button
void checkbutton(){
  if (millis() > debounceend) {
    lock = ! digitalRead(BUTTON_PIN);         // Toggle lock state 
    debounceend = millis() + debouncewindow;  // Update debounce timer
  }
}

//******************** Setup *******************
void setup(){
  Serial.begin(115200);
  flexservo.attach(A4);
  extendservo.attach(A0);

  relaxmotors();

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

  while (kalmanfilter_FSR() <= forcethreshhold){
    Serial.print(kalmanfilter_FSR());  Serial.print(',');
    
    position = position + 1;
    flexservo.writeMicroseconds(position);
    Serial.println(position);

    delay(10);
  }
  delay(1000);
  int touchpoint = position;
}

//***************************** Main Loop ***********************************
void loop(){  
  loopstarttime = millis();
  fsr_raw = analogRead(A7);
  fsr_kalman = kalmanfilter_FSR();
  //Serial.println(fsr_kalman);
  
  while (fsr_kalman > forcethreshhold && position < 2000){
    fsr_raw = analogRead(A7);               // Read raw data
    fsr_kalman = kalmanfilter_FSR();      // Read filtered data
    position = position + 1;                // Increment the position for System Identification
    touchposition  = position - touchpoint; // Record the relative position of the actuator

    flexservo.writeMicroseconds(position);  // Move actuator

    // Print desired data
    //Serial.print(touchpoint); Serial.print(',');    // which position the actuator was in when the force threshold was reached
    //Serial.print(position); Serial.print(',');      // absolute position of the actuator
    Serial.print(touchposition); Serial.print(','); // relative position of the actuator
    Serial.print(fsr_kalman); Serial.print(',');    // filtered FSR reading
    Serial.println(fsr_raw);                        // unfiltered FSR reading
    delay(10);                                      // small delay to allow the writeMicroseconds to catch up with incrementing
  }

  double kalmanInput = fsr_kalman;  // Get Kalman filtered value for FSR sensor
  double filteredValue = spikeFilter(kalmanInput, prevFilteredValue, threshold);
    
  // Update the previous filtered value
  prevFilteredValue = filteredValue;

  // Use the filtered value for further processing
  Serial.print(filteredValue); Serial.print(',');

  Serial.print(fsr_kalman); Serial.print(',');    // filtered FSR reading
  Serial.println(fsr_raw);                        // unfiltered FSR reading
  loopendtime = millis();
  //if (loopduration < targetduration){
   // delayMicroseconds(targetduration - loopduration);
  //}    
}

//************** Motor movement functions ******************************
void movemotors(int flexionvalue){
  flexservo.writeMicroseconds(flexionvalue);
  extendservo.writeMicroseconds(3000 - flexionvalue);
}

void relaxmotors(){
  flexservo.write(1000);
  extendservo.write(1000);
}

//************** FSR Filtering functions ******************************
double kalmanfilter_FSR(){
  //double U = analogRead(pin);      // Read the corrresponding FSR reading
  double U = analogRead(A7);      // Read the corrresponding FSR reading
  //double U = reading;
  static const double R = 1;    // Noise covariance (I don't know this)
  static const double H = 1;       // Measurement map scalar (I don't know this)
  static double Q = 40;            // Initial estimated covariance (I don't know this)
  static double P = 1;
  static double U_hat = 0;         // Initial estimate of filtered signal
  static double K = 0;             // Initial Kalman pain

  K = P*H / (H*P*H+R); 
  U_hat = U_hat + K*(U-H*U_hat);
  P = (1-K*H)*P+Q;

  return U_hat;
}

// Spike filter function
double spikeFilter(double kalmanInput, double prevFilteredValue, double threshold) {
    // Compare the difference between the current Kalman filter input and the previous filtered value
    if (abs(kalmanInput - prevFilteredValue) > threshold) {
        // If the difference is greater than the threshold, reject the current input (spike detected)
        return prevFilteredValue;  // Keep the previous filtered value
    } else {
        // If no spike is detected, accept the current input as the new filtered value
        return kalmanInput;
    }
}