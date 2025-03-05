// Code to be used only to check FSR and filter functionality (checks 2 sensors using 2 methods with 2 filtering methods each)without library

#include <1euroFilter.h>

OneEuroFilter* filters[5];
int numfsrs = 5;
unsigned long start_time;
//int FSR_pins [] = {A7, A6, A5, A3, A2}; // FSR Pins

const int FSR_VD_pin = A7; // Voltage Divder signal pin
// const int FSR_OA_pin = A7; // Opamp signal pin
double FSR_VD;             // Voltage Divder signal
// double FSR_OA;             // Opamp signal


void setup() {
  Serial.begin(115200);
  //Serial.println("Started:");

  // Print the header of each row so we can know what our data is later
  Serial.print("FSR Voltage Divider Raw"); Serial.print(",");
  // Serial.print("FSR Voltage Divider Euro Filter"); Serial.print(",");
  Serial.println("FSR Voltage Divider Kalman Filter"); // Serial.print(",");
  // Serial.print("FSR Opamp Raw"); Serial.print(",");
  // Serial.print("FSR Opamp Euro Filter"); Serial.print(",");
  // Serial.println("FSR Opamp Kalman Filter");
}

void loop() {
  // Read signals
  FSR_VD = analogRead(FSR_VD_pin); // Raw voltage divider signal
  //FSR_OA = analogRead(FSR_OA_pin); // Raw op amp signal  

  // Print values
  Serial.print(FSR_VD); Serial.print(",");                     // Raw Voltage Divider Values
  // Serial.print(eurofilterfsr(0, FSR_VD)); Serial.print(",");   // Euro Filter Voltage Divider Values
  Serial.println(kalmanfilterfsr(FSR_VD_pin, FSR_VD)); // Serial.print(","); // Kalman Filter Voltage Divider Values

  // Serial.print(FSR_OA); Serial.print(",");                     // Raw OpAmp Values
  // Serial.print(eurofilterfsr(1, FSR_OA)); Serial.print(",");   // Euro Filter OpAmp Values
  // Serial.println(kalmanfilterfsr(1, FSR_OA));                  // Kalman Filter OpAmp Values
} 


//************************ Filter FSR reading functions******************************
// void setupfilters(){
//   start_time = micros();
//   const uint16_t samples = 32;
//   double mincutoff = 0.1;                 // These two values work for the FSRs used in the Glove
//   double beta = 0.001;
//   static OneEuroFilter f1;
//   for (int i =0; i < numfsrs; i++){
//     FSR_pins[i] = FSR_pins[i]; // Assign FSR pins to class variable
//     filters[i] = new OneEuroFilter(DEFAULT_FREQUENCY, mincutoff, beta);
//   }
// }

// double eurofilterfsr(int index, double reading){
//   if (index < 0 || index >= numfsrs) {
//         return -1; // Return error if index is out of bounds
//   }
//   int pin = FSR_pins[index];              // Get the corresponding FSR pin
//   OneEuroFilter* filter = filters[index]; // Get the corresponding filter
//   float elapsed_time = 1E-6 * (micros() - start_time); // in seconds
//   float filtered_FSR_Val = filter->filter(reading, elapsed_time);
//   return filtered_FSR_Val;
// }

double kalmanfilterfsr(int pin, double reading){
  // if (index < 0 || index >= numfsrs) {
  //   return -1; // Return error if index is out of bounds
  // }
  //int pin = FSR_pins[index]; // Get the corresponding FSR pin
  double U = analogRead(pin);      // Read the corrresponding FSR reading
  //double U = reading;
  static const double R = 4000;      // Noise covariance (I don't know this)
  static const double H = 1;     // Measurement map scalar (I don't know this)
  static double Q = 40;             // Initial estimated covariance (I don't know this)
  static double P = 0;              // Initial error covariance
  static double U_hat = 0;          // Initial estimate of filtered signal
  static double K = 0;              // Initial Kalman pain

  K = P*H / (H*P*H+R); 
  U_hat = U_hat + K*(U-H*U_hat);
  P = (1-K*H)*P+Q;

  return U_hat;
}