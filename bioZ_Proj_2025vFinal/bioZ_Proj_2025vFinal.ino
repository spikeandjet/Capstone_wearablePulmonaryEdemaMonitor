#include <WiFiMulti.h>
WiFiMulti wifiMulti;
#define DEVICE "ESP32"
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <Wire.h>
#include <Filters.h>
#include <movingAvg.h> 
#include <PeakDetection.h> 
#include <cmath>
#include <complex>
#include <SPI.h>
#include "MAX30105.h"
#include "heartRate.h"
#include "Protocentral_MAX30205.h"
#include "BLEManager.h"
#include "Accelerometer.h"
#include "MAX30003.h"
#include "Adafruit_MAX1704X.h"

// WiFi credentials
//#define WIFI_SSID "NETGEAR-Guest"       //wifi name
//#define WIFI_SSID "ORBI99"
//#define WIFI_PASSWORD "SunnyDays0)"  // Replace with your WiFi password
#define WIFI_SSID "Student5" //"SpectrumSetup-12" //WiFi name
#define WIFI_PASSWORD "Go Chargers!"//"bravecanoe618"//"Go Chargers!"   // WiFi password


// MQTT broker details
//#define MQTT_SERVER "192.168.1.47"
//#define MQTT_SERVER "10.4.160.60"
#define MQTT_SERVER "146.229.163.175"
#define MQTT_PORT 1883              // Default MQTT port
#define MQTT_TOPIC "sensors/esp32c6" // Topic to publish sensor data


//uint32_t tsLastReport = 0;
#define REPORTING_PERIOD_MS    10

BLEManager ble;
MAX30205 tempSensor; //temperature sensor
MAX30105 particleSensor;
Accelerometer acc; //accelerometer
MAX30003 ecg;
Adafruit_MAX17048 maxlipo;
float beatsPerMinute;
long lastBeat = 0;
float breathingRate = 0;

float gyro_x_angle = 0, gyro_y_angle = 0, gyro_z_angle = 0; // Cumulative angles
const float dt = 0.5;  // Sampling time interval in seconds
float temp_fahrenheit = 0;

//pins for UART
#define RX_PIN 16
#define TX_PIN 17
#define BAUD_RATE 9600 // OpenLog baud rate

// Define the Serial port for OpenLog 
HardwareSerial OpenLogSerial(1); // Using UART1

//ECG sensor config
#define MAX30003_CS_PIN  14  // Chip Select
#define SCK_PIN          21  // SPI Clock
#define MISO_PIN         23  // SPI MISO
#define MOSI_PIN         22  // SPI MOSI


#define ECG_FIFO  0x21  // ECG FIFO register
#define WREG      0x00
#define RREG      0x01
//SPISettings SPI_SETTINGS(1000000, MSBFIRST, SPI_MODE0);


// Initialize WiFi and MQTT clients
WiFiClient espClient;
PubSubClient client(espClient);

//Bioz board stuff
uint16_t BioZConfig1Mem;
uint16_t BioZConfig7Mem;

movingAvg adcI_breathRate(40);
movingAvg adcI_mean(20);

unsigned long sampleRateStart = 0;
unsigned long heartRateUpdateStart = 0;
unsigned long breathRateUpdateStart = 0;
unsigned long freqSwitchTime = 0;
unsigned long LEDWakeStart = 0;
unsigned long switchTimeLoopStart = 0;

//stuff for breathing counter
int flag;// for breathin counter
float secSinceLastBreath;
float stoppedBreathingCount;

int32_t adcValue_I;             //ADC_I value read from MAX30009
int32_t adcValue_Q;             //ADC_Q value read from MAX30009
uint8_t breathRate;
//for timer stuff
uint32_t lastReportBreath;

#define REPORTING_PERIOD_MS     2.5
uint32_t tsLastReport = 0;

int32_t Z_I;             //Converted Z_I value read from MAX30009
int32_t Z_Q;             //Converted Z_Q value read from MAX30009
float Load_real = 0.0;
float Load_imag = 0.0;
float Load_mag;
float Load_angle;

PeakDetection breathDetection;

//GLOBAL variables  Z = impedance magnitude,height = height in meters, weight = weight in kg,sex = 0 for female, 1 for male
// R = resistance in ohms, Xc = Reactance
float Z128;
float Z8;
float height = 1.78;// is 5ft 10in 
float weight = 145*(1/2.204); // lbs * 1kg/2.204 lbs = kg
float sex = 1; // 1 for male 0 for female
float age = 22;//age
float ECW; // extracellullar water
float TBW; // total body water
float EI; //  Edema index


//Calibration values we need these for each frequency we will make our measurment at.*
float I_offset8 = -995.00;//-550
float Q_offset8 = -417.00;//-270
float I_coef8 = 292.16;//
float Q_coef8 = 290.84;//
float I_phase_coef8 = -6.00;//
float Q_phase_coef8 = -6.23;//

float I_offset16 = 426.00;//9050
float Q_offset16 = 10892;//-2550
float I_coef16 = 294.3;
float Q_coef16= 314.07;
float I_phase_coef16 = -7.39;
float Q_phase_coef16 = -2.82;

float I_offset32 = -860;//-540
float Q_offset32 = 135;//-250
float I_coef32 = 294.66;
float Q_coef32 = 294.62;
float I_phase_coef32 = -1.35;
float Q_phase_coef32 = -1.33;

float I_offset64 = -444;//-550
float Q_offset64 = -148;//-260
float I_coef64 = 296.45;
float Q_coef64 = 296.58;
float I_phase_coef64 = -0.60;
float Q_phase_coef64 = -0.53;

float I_offset128 = -276;//-530
float Q_offset128 = -19;//-227
float I_coef128 = 304.99;
float Q_coef128 = 305.69;
float I_phase_coef128 = 0.15;
float Q_phase_coef128 = 0.33;

float I_offset256 = -157;//-550
float Q_offset256 = 101;// -263
float I_coef256 = 342.79;
float Q_coef256 = 343.95;
float I_phase_coef256 = 3.11;
float Q_phase_coef256 = 3.35;

float I_offset512 = -422;//-1087
float Q_offset512 = 25;//-214
float I_coef512 = 503.03;
float Q_coef512 = 503.60;//-348
float I_phase_coef512 = 24.45;
float Q_phase_coef512 = 24.55;


uint8_t clearFIFOafterRead = 1; //if sample rates are mismatched, ensure the FIFO is always cleared so you get the latest sample
#define outputType 1

// Define debug level: 1 = on / 0 = off
#define debug 0
int mode = 2; //*Frequency switching mode *1 for frequencyies 8-512 mode2 for swapping 8 and 128 khz
int currentFrequency;
float calculatedSampleRate;
int loopCount = 0;

#include <movingAvg.h>


/*filters */
#include <Filters.h>
#include <Filters/Butterworth.hpp>

const double fs = 512.0; // Sampling frequency
const double low_fc = 0.5;  // High-pass cutoff
const double high_fc = .7; // Low-pass cutoff

// Normalized frequencies
const double fn_low = 2 * low_fc / fs;
const double fn_high = 2 * high_fc / fs;

// 2nd order Butterworth filters
auto hp = butter<2>(fn_low); // high-pass
auto lp = butter<2>(fn_high); // low-passauto lowpass_Q = butter<6>(f_n);


// Filter stuff

//
unsigned long nsamp = 0;
float hrCalc;
int fdiffBZBRTH[3]; // differential of the ECG signal
float BreathInterval =0;  //Interbeat Interval
uint16_t BPM =0;  //Beats per minute

int maxBreathRate = 40;

// Processing states
// possible states, negative peak in pulse is heart beat

enum PROC_STATES_BZBRTH { SEARCH_PEAK_BZBRTH, PEAK_CANDIDATE_BZBRTH } procState_BZBRTH;
uint32_t ipeakCandidateStart_BZBRTH; // beginning of the possible peak candidate


#define MIN_BREATH_SAMPLES 10
#define BIOZ_DERIVATIVE_THRESHOLD -0.5 //Start looking for the negative peak of the maximum 1st derivative for PPG data

uint16_t candidatePulseWidth_BZBRTH; // width of the current pulse candidate
float currentMaxDiff_BZBRTH;  // current maximum of the differential
uint32_t indMaxDiff_BZBRTH; // index of the currentMaxDiff
uint32_t lastindMaxDiff_BZBRTH;  //Index of last peak

/* Setup Frequency Switching Here */
bool FreqLoop;
uint32_t switchTimeInterval = 60000; //milliseconds between frequency switches

bool isTimeElapsed(unsigned long start, unsigned long interval){
  return (millis() - start >= interval);
}
// prototype
//void calibrateICoefQCoefMultiFreq(float tolerance = 0.1);


void setup() {
  Serial.begin(115200);

  flag = 1;


  //BioZ sensor setup Stuff:
  MAX30009setup();
  delay(2000);


// moving average functions
  adcI_breathRate.begin();
  adcI_mean.begin();

  if(mode == 1)
  {
    BioZfrequency(8); // in kHz - calls a function that sets freq w/ 512 SPS
    //delay(100);
    //BioZfrequency(128);

  }
  else if(mode == 2){
  BioZfrequency(8); // in kHz - calls a function that sets freq w/ 512 SPS
  }
  
  if(debug == 1){
    readMaxConfig();
  }
  freqSwitchTime = 60000;
  FreqLoop = false; // enables freq switcing

  breathDetection.begin(16,.8,0.7);

  //manual400SPSConfig(65);
  Serial.print("Setup MAX30009 Complete");

  // Setup WiFi
  WiFi.mode(WIFI_STA);
  wifiMulti.addAP(WIFI_SSID, WIFI_PASSWORD);


  Serial.print("Connecting to WiFi");
  while (wifiMulti.run() != WL_CONNECTED) {
    Serial.print(".");
    delay(100);
  }
  Serial.println("\nConnected to WiFi");

  ble.begin();

  ecg.begin();
  Serial.println("MAX30003 Initialized.");
  Serial.println("1");
  Wire.begin(); //added for temp sensor
 Serial.println("2");
  //setup max30102 PPG 
  if (!particleSensor.begin(Wire, I2C_SPEED_FAST)) {
    Serial.println("MAX30102 not found. Check wiring/power.");
    //while (1);
  }
Serial.println("3");
  particleSensor.setup(); // Use default settings
  particleSensor.setPulseAmplitudeRed(0x0A); 
Serial.println("4");
 
    //scan for temperature in every 30 sec untill a sensor is found. Scan for both addresses 0x48 and 0x49
  if(!tempSensor.scanAvailableSensors()){
    Serial.println("Couldn't find the temperature sensor, please connect the sensor." );
    delay(30000);
  }
Serial.println("5");
  tempSensor.begin();
  Serial.println("6");
  maxlipo.begin();
Serial.println("7");
  // Configure MQTT server
  client.setServer(MQTT_SERVER, MQTT_PORT);
Serial.println("8");
  // Connect to MQTT broker
  reconnect();

   // Initialize Serial2 for OpenLog communication
  OpenLogSerial.begin(BAUD_RATE, SERIAL_8N1, RX_PIN, TX_PIN);
  Serial.println("Accelerometer::begin() being called"); 
  acc.begin();
  Serial.println("Accelerometer::begin() called");
  //noInterrupts(); //temp for
}



void reconnect() {
  // Reconnect to MQTT if connection is lost
  while (!client.connected()) {
    Serial.print("Attempting MQTT connection...");
    if (client.connect("ESP32Client")) {  // Unique client ID
      Serial.println("connected");
    } else {
      Serial.print("failed, rc=");
      Serial.print(client.state());
      Serial.println(" try again in 2 seconds");
      delay(2000);
    }
  }
}

//***** peak processingfiltering for PPG
void peakProcessingBZBRTH(void) {
//float secSinceLastBreath;
//float stoppedBreathingCount;
  switch (procState_BZBRTH) {

    case SEARCH_PEAK_BZBRTH:
        // Common peak/trough detection logic
        if (fdiffBZBRTH[0] < BIOZ_DERIVATIVE_THRESHOLD && fdiffBZBRTH[1] > BIOZ_DERIVATIVE_THRESHOLD) { // if negative edge folloed by a positive
          ipeakCandidateStart_BZBRTH = nsamp - 1;
          indMaxDiff_BZBRTH = nsamp;
          currentMaxDiff_BZBRTH = fdiffBZBRTH[0];
          candidatePulseWidth_BZBRTH = 1;
          procState_BZBRTH = PEAK_CANDIDATE_BZBRTH;
        }
      break;

    case PEAK_CANDIDATE_BZBRTH:
      candidatePulseWidth_BZBRTH = nsamp - ipeakCandidateStart_BZBRTH;

      if (fdiffBZBRTH[0] < BIOZ_DERIVATIVE_THRESHOLD) { // if negative edge
        indMaxDiff_BZBRTH = nsamp;


      } else { // if positive edge following a negative edge
        BreathInterval = (indMaxDiff_BZBRTH - lastindMaxDiff_BZBRTH) / 10.0;// this last number must be a float
        breathingRate = 60/BreathInterval;
        if(secSinceLastBreath >= 10){
          stoppedBreathingCount++;
        }
        lastindMaxDiff_BZBRTH = indMaxDiff_BZBRTH;

        // Debug output
        Serial.print("Final Pulse Width: ");
        Serial.println(candidatePulseWidth_BZBRTH);
        procState_BZBRTH = SEARCH_PEAK_BZBRTH;
      }
      break;
  }
}


void BioZfrequency(uint16_t freq){
  if(freq == 512){
    manualBioZconfig(512, 1,0,32,64,1); //manualBioZconfig(uint16_t MDIV,uint8_t KDIV,uint8_t NDIV,uint8_t DAC_OSR,uint8_t ADC_OSR,uint8_t clk)
    currentFrequency = 512;
    //manual400SPSConfig(65);
    //getBioZCalibration(); //prints calibration to terminal
  }
  else if(freq == 256){
    manualBioZconfig(512, 2,0,32,64,1); //manualBioZconfig(uint16_t MDIV,uint8_t KDIV,uint8_t NDIV,uint8_t DAC_OSR,uint8_t ADC_OSR,uint8_t clk)
    currentFrequency = 256;
    //manual400SPSConfig(65);
   // getBioZCalibration(); //prints calibration to terminal
  }
  else if(freq == 128){
    manualBioZconfig(512, 4,0,32,64,1); //manualBioZconfig(uint16_t MDIV,uint8_t KDIV,uint8_t NDIV,uint8_t DAC_OSR,uint8_t ADC_OSR,uint8_t clk)
    currentFrequency = 128;
    //manual400SPSConfig(65);
    //getBioZCalibration(); //prints calibration to terminal
  }
  else if(freq == 64){
    manualBioZconfig(512, 8,0,32,64,1); //manualBioZconfig(uint16_t MDIV,uint8_t KDIV,uint8_t NDIV,uint8_t DAC_OSR,uint8_t ADC_OSR,uint8_t clk)
    currentFrequency = 64;
    //manual400SPSConfig(65);
   // getBioZCalibration(); //prints calibration to terminal
  }

  else if(freq == 32){
    manualBioZconfig(512, 16,0,32,64,1); //manualBioZconfig(uint16_t MDIV,uint8_t KDIV,uint8_t NDIV,uint8_t DAC_OSR,uint8_t ADC_OSR,uint8_t clk)
    currentFrequency = 32;
    //manual400SPSConfig(65);
   // getBioZCalibration(); //prints calibration to terminal
  }
  else if(freq == 16){
    manualBioZconfig(512, 32,0,32,64,1); //manualBioZconfig(uint16_t MDIV,uint8_t KDIV,uint8_t NDIV,uint8_t DAC_OSR,uint8_t ADC_OSR,uint8_t clk)
    currentFrequency = 16;
    //manual400SPSConfig(65);
    //getBioZCalibration(); //prints calibration to terminal
  }
  else if(freq == 8){
    manualBioZconfig(512, 64,0,32,64,1); //manualBioZconfig(uint16_t MDIV,uint8_t KDIV,uint8_t NDIV,uint8_t DAC_OSR,uint8_t ADC_OSR,uint8_t clk)
    currentFrequency = 8;
    //manual400SPSConfig(65);
    //getBioZCalibration(); //prints calibration to terminal
  }
  if(debug ==1){
    //getBioZCalibration(); //prints calibration to terminal
    Serial.print(currentFrequency);
    Serial.print(" ,");
    Serial.print(currentFrequency);
    Serial.print(" ,");
    Serial.print(currentFrequency);
    Serial.print(" ,");
    Serial.print(currentFrequency);
    Serial.print(" ,");
    Serial.println(currentFrequency);
  }
  else{
   
  }
}

void loop() {

  ecg.getEcgSamples();
  ecg.getHRandRR();

  //Reading from ECG, PPG, Temperature
  float temp = (1.8 * tempSensor.getTemperature()) + 32; //converting celceus to ferienhieght
  long irValue = particleSensor.getIR();
  //float hr = beatsPerMinute; //this is ppg heart rate
  float hr = ecg.heartRate;
  float ax, ay, az;
 // Serial.println(irValue);
  if (checkForBeat(irValue)) { //checking for beat with PPG
    long delta = millis() - lastBeat;
    lastBeat = millis();
    beatsPerMinute = 60 / (delta / 1000.0);

    int battery = maxlipo.cellPercent();

    //sending the ble data
    String data = String("H") + String(hr,0) + "T" + String(temp,1) + "B" + String(breathingRate,0) + "E" + String(EI,2) + "L" + battery;
    // make a new string for saving it to the sd card.
    String dataSd = "H" + String(hr) + "," +
                "T" + String(temp, 1) + "," +
                "B" + String(breathingRate) + "," +
                "E" + String(EI, 2) + "," +
                "L" + String(battery);
    // make a new string for saving it to the sd card.
      // Update the characteristic value
      ble.update(data); //update data to send via ble
      Serial.println("Sent: " + data);
      OpenLogSerial.print(dataSd + "\n"); // Send data to OpenLog SD card reader
  }


 

    //Serial.println(data);
    /*Serial.print(gyro_x_angle);
    Serial.print("°, Y: ");
    Serial.print(gyro_y_angle);
    Serial.print("°, Z: ");
    Serial.println(gyro_z_angle);*/


  //BioZ Stuff:
  uint8_t value = readMaxRegister(0xFF);

  if (Serial.available() > 0) {
        String input = Serial.readStringUntil('\n');  // Read input from serial monitor
        input.trim();  // Remove whitespace
        
        String varName = input.substring(0, input.indexOf(' '));  // Extract variable name
        String valueStr = input.substring(input.indexOf(' ') + 1);  // Extract value
        float value = valueStr.toFloat();  // Convert string to float
        
       
        //type # to change freq in kHz
        if (varName == "8") BioZfrequency(8);
        else if (varName == "16") BioZfrequency(16);
        else if (varName == "32") BioZfrequency(32);
        else if (varName == "64") BioZfrequency(64);
        else if (varName == "128") BioZfrequency(128);
        else if (varName == "256") BioZfrequency(256);
        else if (varName == "512") BioZfrequency(512);

        //type c# in order to print calibration numbers for that freq
        else if (varName == "c8") {Serial.println(I_offset8);Serial.println(Q_offset8);Serial.println(I_coef8);Serial.println(Q_coef8);Serial.println(I_phase_coef8);Serial.println(Q_phase_coef8);delay(10000);}
        else if (varName == "c16") {Serial.println(I_offset16);Serial.println(Q_offset16);Serial.println(I_coef16);Serial.println(Q_coef16);Serial.println(I_phase_coef16);Serial.println(Q_phase_coef16);delay(10000);}
        else if (varName == "c32") {Serial.println(I_offset32);Serial.println(Q_offset32);Serial.println(I_coef32);Serial.println(Q_coef32);Serial.println(I_phase_coef32);Serial.println(Q_phase_coef32);delay(10000);}
        else if (varName == "c64") {Serial.println(I_offset64);Serial.println(Q_offset64);Serial.println(I_coef64);Serial.println(Q_coef64);Serial.println(I_phase_coef64);Serial.println(Q_phase_coef64);delay(10000);}
        else if (varName == "c128") {Serial.println(I_offset128);Serial.println(Q_offset128);Serial.println(I_coef128);Serial.println(Q_coef128);Serial.println(I_phase_coef128);Serial.println(Q_phase_coef128);delay(10000);}
        else if (varName == "c256") {Serial.println(I_offset256);Serial.println(Q_offset256);Serial.println(I_coef256);Serial.println(Q_coef256);Serial.println(I_phase_coef256);Serial.println(Q_phase_coef256);delay(10000);}
        else if (varName == "c512") {Serial.println(I_offset512);Serial.println(Q_offset512);Serial.println(I_coef512);Serial.println(Q_coef512);Serial.println(I_phase_coef512);Serial.println(Q_phase_coef512);delay(10000);}
        
   

        else {
            Serial.println("Unknown variable!");
            delay(2000);
            return;
        }

        // Confirm update
        Serial.print(varName);
        Serial.print(" updated to: ");
        Serial.println(value);
        delay(2000);
    }

 // Serial.print("Value: ");
 // Serial.println(value);

  unsigned long currentMicros = micros();
  unsigned long currentMillis = millis();


  if(isTimeElapsed(breathRateUpdateStart, 100)){ // every 250 ms, update breath   use to be 250ms


   if(acc.readAccelData(&ax, &ay, &az)){
        float pitch = atan2(-ax, sqrt(ay * ay + az * az)) * 180.0 / PI; //forward or backwards tilt of the device
        float roll = atan2(ay, az) * 180.0 / PI; //side to side tilt of the device

        String posture = acc.getPosture(pitch, roll);

        //Serial.print("Psoture: ");
        //Serial.println(posture);
    }


    //breathRateUpdate = 0;
     nsamp++; // for breathingrate

     if (breathingRate <= 6.0){
          breathingRate = 0.0;
        }

    Serial.print(secSinceLastBreath);Serial.print(",");
    Serial.print(stoppedBreathingCount);Serial.print(",");
    breathRateUpdateStart = currentMillis; //reset timer
    lastReportBreath = millis();

    breathDetection.add(adcI_breathRate.getAvg());
    int peak = breathDetection.getPeak();
    fdiffBZBRTH[1] = fdiffBZBRTH[0];
    fdiffBZBRTH[0] = peak;  // Derivative value
    peakProcessingBZBRTH();

    secSinceLastBreath = (indMaxDiff_BZBRTH - lastindMaxDiff_BZBRTH) / 10.0;
    Serial.print(adcI_breathRate.getAvg()); Serial.print(",");

    Serial.print(breathingRate); Serial.print(",");
    //Serial.print(peak); Serial.print(",");

    if(mode == 2){  Serial.print(EI);Serial.print(","); }

     Serial.print(Load_real);Serial.print(","); 
     Serial.print(Load_imag);Serial.print(",");
     Serial.print(Load_mag);Serial.print(",");
     Serial.println(Load_angle);


  }

  if(FreqLoop){ //this only executes if frequency switching is enabled  
    if(isTimeElapsed(freqSwitchTime, 10000)){// previously 60000
      freqSwitchTime = currentMillis;
      changeFreq();
    }
  }

  //sampling period
  if (millis() - tsLastReport > REPORTING_PERIOD_MS) {
      
      sampleRateStart = currentMicros;//reset timer
      calculatedSampleRate = 1/((currentMicros-sampleRateStart)*1e-6);
      
      digitalWrite(15, LOW);  // Select MAX30009
      digitalWrite(14, HIGH); // Deselect MAX30003
      getBioZSamples();
      digitalWrite(15, HIGH);

     Load_mag = lp(Load_mag); //Load_mag = lp(hp(Load_mag));
      

      adcI_breathRate.reading(Load_mag);

      tsLastReport = millis();

    }

  
  // Ensure MQTT connection is active
  if (!client.connected()) {
    reconnect();
  }
  client.loop();

  // Create JSON object
  StaticJsonDocument<200> doc;
  //doc["temperature"] = temperature;
  //doc["heart_rate"] = heart_rate;
  doc["temperature"] = temp;
  doc["ecg"] = ecg.ecgdata;
  doc["ppg_ir"] = irValue;
  //doc["Resp"] = Load_mag;
  doc["Resp"] = breathingRate;
  doc["Edema_index"] = EI;
  doc["Posture"] = "h";

  // Serialize JSON to string
  char jsonBuffer[512];
  serializeJson(doc, jsonBuffer);


  // Publish to MQTT topic
  if (client.publish(MQTT_TOPIC, jsonBuffer)) {
  //  Serial.println("Published: " + String(jsonBuff\r));
  } else {
    Serial.println("Publish failed");
  }

  // Wait 1 second before next publication
  delay(10);
  
  if(flag == 1){
    delay(20000);
   BioZfrequency(128);
  flag = 0;
  }

}

void changeFreq(void){
  if (mode == 1){
        if (currentFrequency == 8){
        currentFrequency = 16;
        BioZfrequency(16); // in kHz - calls a function that sets freq w/ 512 SPS
        Serial.println("the frequency is now 16kHz!");
    }
     else if(currentFrequency == 16){
        currentFrequency = 32;
        BioZfrequency(32); // in kHz - calls a function that sets freq w/ 512 SPS
          Serial.println("the frequency is now 32kHz!");
    }
     else if(currentFrequency == 32){
        currentFrequency = 64;
        BioZfrequency(64); // in kHz - calls a function that sets freq w/ 512 SPS
          Serial.println("the frequency is now 64kHz!");
    }
     else if(currentFrequency == 64){
        currentFrequency = 128;
        BioZfrequency(128); // in kHz - calls a function that sets freq w/ 512 SPS
          Serial.println("the frequency is now 128kHz!");
    }
      else if(currentFrequency == 128){
        currentFrequency = 256;
        BioZfrequency(256); // in kHz - calls a function that sets freq w/ 512 SPS
          Serial.println("the frequency is now 256kHz!");
    }
     else if(currentFrequency == 256){
        currentFrequency = 512;
        BioZfrequency(512); // in kHz - calls a function that sets freq w/ 512 SPS
          Serial.println("the frequency is now 512kHz!");
    }
     else if(currentFrequency == 512){
        currentFrequency = 8;
        BioZfrequency(8); // in kHz - calls a function that sets freq w/ 512 SPS
          Serial.println("the frequency is now 8kHz!");
    }
      else{}

  }
    else if (mode == 2)
    {
          if (currentFrequency == 8){
        currentFrequency = 128;
        BioZfrequency(128); // in kHz - calls a function that sets freq w/ 512 SPS
        Serial.println("the frequency is now 128kHz!");
    }
      else if(currentFrequency == 128){
        currentFrequency = 8;
        BioZfrequency(8); // in kHz - calls a function that sets freq w/ 512 SPS
          Serial.println("the frequency is now 8kHz!");
    }
    else{}
    }
}