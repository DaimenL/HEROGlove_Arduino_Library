// Code to be used only to tune PID parameters (Requires Library)

#include <HEROGlove_Arduino_Library.h>
#include <math.h>

Servo extendservo;
Servo flexservo;
int flexposition;

const int potpin = A1;
int potValue;
int outputValue;

// FSR and Filer
static OneEuroFilter f;      // Initialize a single filter object
unsigned long start_time;    // time to be used for the filter
const uint16_t samples = 32; //This value MUST ALWAYS be a power of 2
const int FSR_sig = A7;      // FSR Pin is pin A7
double fsr_kalman;
double fsr_euro;

double setpoint = 0.20;

//button implementation
const int BUTTON_PIN = 3; //input pin for button
const int BUTTON_POS = 4;
const int BUTTON_NEG = 2;
bool volatile lock = false;    //lock state
const int debouncewindow = 50; //for debouncing button
unsigned long debounceend = 0;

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

  // FSR and Filters
  start_time=micros();
  f.setMinCutoff(0.1); // THIS IS THE VALUE FOR 1 FSR DO NOT CHANGE THIS COMMENTED LINE
  f.setBeta(0.001);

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
}

//***************************** Main Loop ***********************************
void loop(){  
  potValue = analogRead(potpin);
  outputValue = map(potValue, 160, 1023, 1700, 2000);
  movemotors(outputValue);
  fsr_euro = eurofilter_FSR(A7);
  //fsr_kalman = kalmanfilter_FSR(A7);

  // Print all data
  //Serial.print(outputValue); Serial.print(',');        // flex set position
  //Serial.print(3000 - outputValue); Serial.print(','); // extension set position
  //Serial.print(fsr_kalman); Serial.print(',');         // kalman output
  Serial.print(fsr_euro); Serial.print(',');           // euro output
  Serial.println(setpoint); //Serial.print(',');           // setpoint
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
double eurofilter_FSR(int pin){
  float elapsed_time = 1E-6 * (micros() - start_time); // in seconds
  float filtered_FSR_Val = f.filter(float(analogRead(pin)), elapsed_time);
  return filtered_FSR_Val;
}

double kalmanfilter_FSR(int pin){
  double U = analogRead(pin);      // Read the corrresponding FSR reading
  //double U = reading;
  static const double R = 10;      // Noise covariance (I don't know this)
  static const double H = 40;      // Measurement map scalar (I don't know this)
  static double Q = 40;            // Initial estimated covariance (I don't know this)
  static double P = 0;             // Initial error covariance
  static double U_hat = 0;         // Initial estimate of filtered signal
  static double K = 0;             // Initial Kalman pain

  K = P*H / (H*P*H+R); 
  U_hat = U_hat + K*(U-H*U_hat);
  P = (1-K*H)*P+Q;

  return U_hat;
}