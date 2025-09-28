#include "MAX30009.h"

#include <SPI.h>
#include <math.h>
#define MAX30009_SPI_SPEED 1000000

static uint8_t spiDataBuf[18] = {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0}; 
static uint16_t spiData[9] = {0,0,0,0,0,0,0,0,0}; 
//uint16_t samplesToRead =96;
uint8_t regReadBuff[96];


// int32_t adcValue_I;             //ADC value read from AFE
// int32_t adcValue_Q;             //ADC value read from AFE

// int32_t Z_I;             //ADC value read from AFE
// int32_t Z_Q;             //ADC value read from AFE

uint8_t PIN_CS = 15;    //Chip Select Pin on esp32c6devkitc
uint8_t FIFO_ready = 0;
uint8_t reset_ready = 0;
uint8_t status_ready = 0;
uint16_t quickReg = 0;
float R_CAL = 542.57; // //RCAL = 600ohm*1+(-49/512) = 542.57ohm calibration resistor
float stimCurrent;

float I_offset;
float Q_offset;

float I_rcal_in;
float Q_rcal_in;

float I_rcal_quad;
float Q_rcal_quad;

float I_cal_in;
float Q_cal_in;

float I_cal_quad;
float Q_cal_quad;

float I_coef;
float Q_coef;

float I_phase_coef;
float Q_phase_coef;

float I_load_offset;
float Q_load_offset;

float I_cal_real;
float Q_cal_real;

float I_cal_imag;
float Q_cal_imag;

/*float Load_real;
float Load_imag;
float Load_mag;
float Load_angle;
*/

signed long exponential = pow(2,19);


//  signed long bioz_data;
void MAX30009setup(void){
  SPI.begin(21,23,22,PIN_CS);  //Start the SPI library, SCK, MISO, MOSI, CS 5-20-19-18
  //SPI.begin(36,37,35,PIN_CS);
  pinMode(PIN_CS, OUTPUT);
  digitalWrite(PIN_CS, HIGH);
  //SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  delay(100);
  resetBoard();
  delay(500);
  writeMaxRegister(BIOZ_MUX_CONFIG_3, 0xA0);
  readMaxRegister(PART_ID);
  if ((readMaxRegister((PART_ID)) & 0x42) != 0x42){ 
    Serial.println("MAX30009 was not found. Please check wiring/power.");
   // partNotDetected(); ****************
  }
}

void Max30009Loop(void){
  //FIFO_ready = readMaxRegister(STATUS_1) & 0x80; //read "A_FULL" bit
  if ((readMaxRegister(STATUS_1) & 0x80) == 0x80){ //read "A_FULL" bit, if 1, condition has been met, read FIFO
    getBioZSamples();
  }
  else{
    //Serial.println(readMaxRegister(FIFO_WRITE_POINTER),HEX);
    delay(1);
  }
}

void getBioZCalibration(void){
 // stimCurrent = 0.000000226;//0.0000905;//0.000000226;its set to 0x38 = 90.5 microA this value is closer to actual values though
  //1.) Set the stim frequency  done in main before this function call
  //2.)Measure the I and Q offsets
  //2.1 set the stim frequency to the minimum 0x00
  writeMaxRegister(BIOZ_CONFIG_3,0x00); delay(20);//stimCurrent = 0.000000016;// minimum current
  uint16_t BioZConfig1Mem = readMaxRegister(BIOZ_CONFIG_1);
  uint16_t BioZConfig7Mem;
  //2.2 enable short circuit
  writeMaxRegister(BIOZ_CONFIG_1,BioZConfig1Mem & 0xFC); //disable I and Q
  uint16_t BioZMuxConfig1Mem = readMaxRegister(BIOZ_MUX_CONFIG_1); //save mux config
  writeMaxRegister(BIOZ_MUX_CONFIG_1,0x80); //turn off external pins 0x80
  uint16_t BioZConfig6Mem = readMaxRegister(BIOZ_CONFIG_6);
  writeMaxRegister(BIOZ_CONFIG_6,(BioZConfig6Mem | 0x20)); //enable short circuit
  delay(6);
  //2.3 enable I and Q measurements
  writeMaxRegister(BIOZ_CONFIG_1,BioZConfig1Mem); //re enable I and Q
  //2.4 Record data untill the impedance signal is settled and record the average impedance in ohms. 
  writeMaxRegister(FIFO_CONFIG_2,0x1E); //clear FIFO
  delay(1500); //allow to settle
  getCalSamples();

  I_offset  = adcValue_I;
  Q_offset  = adcValue_Q;
//Note from datasheet:I offset and Q offset should be measured using intended measurment current magnitude not the minimum of 16 nArms
//Personally I found this to be false. measure I and Q offset with biozconfig3 = 0x00

  //3.)measure calibration resistor, both channels in phase
  //set cal resistor mux
  // 3.1 set the stimulus current magnitude to your desired value
  writeMaxRegister(BIOZ_CONFIG_3,0x38);delay(20); // set stimulation current magnitude to 64microArms MAG 0x3 RGE 0x2
  //stimCurrent = 0.0000905;
  //3.2 disable BioZ_DRV_RESET[5] 0x25
  // disable short circuit
  writeMaxRegister(BIOZ_CONFIG_6,BioZConfig6Mem); //disable short circuit
  //measure calibration resistor, both channels in phase
  //set cal resistor mux
  writeMaxRegister(BIOZ_MUX_CONFIG_1,0xA0); //internal resistor, 600 Ohms // this use to be A0   00100000 is 5100 ohm
  //3.3 set BIOZ_QCLK_PHASE[3]0x28 to 1 
  BioZConfig7Mem = readMaxRegister(BIOZ_CONFIG_7); //store reg value
  writeMaxRegister(BIOZ_CONFIG_7,(BioZConfig7Mem|0x08)); //set Q to in phase
  //3.4 Set BIOZ_I_EN[0] and BIOZ_Q_ENABLE[1] to = 1
  writeMaxRegister(BIOZ_CONFIG_1,(BioZConfig1Mem | 0x03));delay(20); 
  //3.5 record data untill the impedance data is settled  then record the average impedance. 
  writeMaxRegister(FIFO_CONFIG_2,0x1E); //clear FIFO
  delay(1500); //allow to settle
  getCalSamples();

  I_rcal_in  = adcValue_I;
  Q_rcal_in  = adcValue_Q;

  //4.)measure calibration resistor, both channels quadrature phase 
  // 4.1 set bio_QCLK phase[3] 0x28 to 0
  writeMaxRegister(BIOZ_CONFIG_7,(BioZConfig7Mem & 0xF7));delay(20);
  //4.2 Shift the I channels demodulation clock to quadrature phase
  BioZConfig7Mem = 0x02; // og value of this register
  writeMaxRegister(BIOZ_CONFIG_7,(BioZConfig7Mem | 0x04));delay(20);
// 4.3  Set BIOZ_I_EN[0] and BIOZ_Q_ENABLE[1] to 1
  BioZConfig1Mem = readMaxRegister(BIOZ_CONFIG_1);
  writeMaxRegister(BIOZ_CONFIG_1,(BioZConfig1Mem | 0x03));delay(20);
  //4.4 Record data until the impedance data is settled record the average
  writeMaxRegister(FIFO_CONFIG_2,0x1E); //clear FIFO
  delay(1500); //allow to settle
  getCalSamples();

  /* calculate the calibration variables  */
  I_rcal_quad  = adcValue_I;
  Q_rcal_quad  = adcValue_Q;

  //reset BioZConfig7
  writeMaxRegister(BIOZ_CONFIG_7,0x02);//og value of this register
  // reset mux
  writeMaxRegister(BIOZ_MUX_CONFIG_1,BioZMuxConfig1Mem);

//5.) Subtract the offsets from the resistor measurements
  I_cal_in = I_rcal_in - I_offset;
  Q_cal_in = Q_rcal_in - Q_offset;

  I_cal_quad = I_rcal_quad - I_offset;
  Q_cal_quad = Q_rcal_quad - Q_offset;

//6.) Calculate the calibaration magnitude and phase delay coeefecients.
  I_coef = sq(I_cal_in) + sq(I_cal_quad);
  I_coef = sqrt(I_coef)/R_CAL;
  Q_coef = sq(Q_cal_in) + sq(Q_cal_quad);
  Q_coef = sqrt(Q_coef)/R_CAL;

  I_phase_coef = atan(I_cal_quad/I_cal_in) *180/3.1415926;
  Q_phase_coef = atan(Q_cal_quad/Q_cal_in) *180/3.1415926;

//DONE now save the calibration coeffecients for this frequency somewhere safe. 
  if (currentFrequency == 8)
  {
    I_offset8 = I_offset;
    Q_offset8 = Q_offset;
    I_coef8 = I_coef;
    Q_coef8 = Q_coef;
    I_phase_coef8 = I_phase_coef;
    Q_phase_coef8 = Q_phase_coef;
  }
  else if(currentFrequency == 16)
  {
    I_offset16 = I_offset;
    Q_offset16 = Q_offset;
    I_coef16 = I_coef;
    Q_coef16 = Q_coef;
    I_phase_coef16 = I_phase_coef;
    Q_phase_coef16 = Q_phase_coef;
  }
  else if(currentFrequency == 32)
  {
    I_offset32 = I_offset;
    Q_offset32 = Q_offset;
    I_coef32 = I_coef;
    Q_coef32 = Q_coef;
    I_phase_coef32 = I_phase_coef;
    Q_phase_coef32 = Q_phase_coef;
  }
  else if(currentFrequency == 64)
  {
    I_offset64 = I_offset;
    Q_offset64 = Q_offset;
    I_coef64 = I_coef;
    Q_coef64 = Q_coef;
    I_phase_coef64 = I_phase_coef;
    Q_phase_coef64 = Q_phase_coef;
  }
  else if(currentFrequency == 128)
  {
    I_offset128 = I_offset;
    Q_offset128 = Q_offset;
    I_coef128 = I_coef;
    Q_coef128 = Q_coef;
    I_phase_coef128 = I_phase_coef;
    Q_phase_coef128 = Q_phase_coef;
  }
  else if(currentFrequency == 256)
  {
    I_offset256 = I_offset;
    Q_offset256 = Q_offset;
    I_coef256 = I_coef;
    Q_coef256 = Q_coef;
    I_phase_coef256 = I_phase_coef;
    Q_phase_coef256 = Q_phase_coef;
  }
  else if(currentFrequency == 512)
  {
    I_offset512 = I_offset;
    Q_offset512 = Q_offset;
    I_coef512 = I_coef;
    Q_coef512 = Q_coef;
    I_phase_coef512 = I_phase_coef;
    Q_phase_coef512 = Q_phase_coef;
  }
  else
  {
    
  }

  if(debug ==1){
   /* Serial.print("Calibration Values: "); //Calibration Values: 16,14,-38009,31775
      Serial.print(I_offset);Serial.print(",");
    Serial.print(Q_offset);Serial.print(",");
    Serial.print(I_coef);Serial.print(",");
    Serial.print(Q_coef);Serial.print(",");
    Serial.print(I_phase_coef);Serial.print(",");
    Serial.println(Q_phase_coef);*/
   /*  
   8[-15,703,290,,292,-6.41,-5.78]
   16[216,-12639,291,269,-6.83,-2.02]
   32[1120,-1325,294,294,-1.48,-1.10]
   64[-1156,-899,296,297,-0.6,-0.47]
   128[-446,-48,305,305,0.50,-0.05]
   256[-293,111,342,342,3.24,3.27]
   512[620,79,502,503,24.42,24.51]
    */
  }
  else{
   
  }
  adcValue_I = 0;
  adcValue_Q = 0;
}
void getCalSamples(void){
  //uint16_t quickReg1 = readMaxRegister(BIOZ_CONFIG_1);
  //writeMaxRegister(BIOZ_CONFIG_1,quickReg1 & 0xFC); //disable I and Q

  uint8_t numSamples = readMaxRegister(0x0B); //read num of samples avaliable

  //if(numSamples > 30){
    numSamples = 120;
  //}
  adcValue_I = 0;
  adcValue_Q = 0;
  Z_I=0;
  Z_Q=0;
  //numSamples = numSamples*3; //*3, each sample is 3 bytes
  //uint8_t regReadBuff[numSamples*3]; //set an empty array to hold num of samples

  FIFORead(FIFO_DATA_REGISTER, regReadBuff,numSamples); //call FIFOread with the buffer and sample#
  //writeMaxRegister(BIOZ_CONFIG_1,quickReg1); //re-enable I and Q

  for (int i = 0; i <numSamples; i+=6){
        int32_t  combined1 = (regReadBuff[i] << 16) | (regReadBuff[i+1] << 8) | regReadBuff[i+2];
       if (combined1 & 0x80000) {
        combined1 |= 0xFF000000;
    }
    int32_t  combined2 = (regReadBuff[i+3] << 16) | (regReadBuff[i+4] << 8) | regReadBuff[i+5];
        if (combined2 & 0x80000) {
        combined2 |= 0xFF000000;
    }

    int32_t combined3 = regReadBuff[i] << 28 | regReadBuff[i+1] << 20 | regReadBuff[i+2] <<12;
    combined3 = combined3 >>12;
    int32_t combined4 = regReadBuff[i+3] << 28 | regReadBuff[i+4] << 20 | regReadBuff[i+5] <<12;
    combined4 = combined4 >>12;

 

    if ((combined1 & 0x100000) ==0x100000) {
        adcValue_I = adcValue_I + combined3; 
        adcValue_Q = adcValue_Q + combined4;
    }
    else{
      adcValue_I = adcValue_I + combined4; 
      adcValue_Q = adcValue_Q + combined3;
    }
    if(debug ==1){
      Serial.println(adcValue_I,HEX);
      Serial.println(adcValue_Q,HEX);
    
      Serial.print(regReadBuff[i],HEX); Serial.print(" ");Serial.print(regReadBuff[i+1],HEX); Serial.print(" ");Serial.print(regReadBuff[i+2],HEX);Serial.print(" ;; ");
      Serial.print(regReadBuff[i+3],HEX);Serial.print(" ");Serial.print(regReadBuff[i+4],HEX);Serial.print(" ");Serial.print(regReadBuff[i+5],HEX); Serial.print(" ;; ");
      Serial.print(combined3);Serial.print(" , ");Serial.println(combined4);
    }
  } 
  adcValue_I = adcValue_I/(20);// could this be a problem? doubt it
  adcValue_Q = adcValue_Q/(20);

 // Z_I = adcValue_I/(exponential * 10 * 2 / 3.14158 * stimCurrent); //equation from datasheet pg 38 
 // Z_Q = adcValue_Q/(exponential * 10 * 2 / 3.14158 * stimCurrent);//Zbioz = ADC_COUNT x Vref/((2^19)xBIOZ_GAIN x ImagnitudeAPK)

  if(debug ==1){
 /*   Serial.print("cal: ");
    Serial.print(adcValue_I);Serial.print(",");
    Serial.print(adcValue_Q);Serial.print(",");
    Serial.print(Z_I);Serial.print(",");
    Serial.println(Z_Q);*/
  }

}//    return bioz_data;

void set10kHz(void){
  writeMaxRegister(PLL_CONFIG_1,0xA7);
  writeMaxRegister(PLL_CONFIG_2,0x70);
  writeMaxRegister(BIOZ_CONFIG_1,0xEF);
  writeMaxRegister(BIOZ_CONFIG_3,0x3C);
  //writeMaxRegister(BIOZ_CONFIG_3,0x34);
  writeMaxRegister(FIFO_CONFIG_1,0xE0); // set fifo 
  writeMaxRegister(FIFO_CONFIG_2,0x0E); // set fifo
}

void FIFORead(uint8_t Reg_address, uint8_t * buff, uint8_t numRead){
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  digitalWrite(PIN_CS, LOW);

  SPI.transfer(FIFO_DATA_REGISTER); //send reg location
  SPI.transfer(0x80); // send 'read'

  for ( int i = 0; i < numRead; i++){
      buff[i] = SPI.transfer(0xff); //clock out data
  }
  digitalWrite(PIN_CS, HIGH);
  SPI.endTransaction();
}

void getBioZSamples(void){

 //*******************************************
  if(currentFrequency == 8)
  {
    I_offset = I_offset8;
    Q_offset = Q_offset8;
    I_coef = I_coef8;
    Q_coef = Q_coef8;
    I_phase_coef = I_phase_coef8;
    Q_phase_coef = Q_phase_coef8;
  }
   else if(currentFrequency == 16)
  {
    I_offset = I_offset16;
    Q_offset = Q_offset16;
    I_coef = I_coef16;
    Q_coef = Q_coef16;
    I_phase_coef = I_phase_coef16;
    Q_phase_coef = Q_phase_coef16;
  }
   else if(currentFrequency == 32)
  {
    I_offset = I_offset32;
    Q_offset = Q_offset32;
    I_coef = I_coef32;
    Q_coef = Q_coef32;
    I_phase_coef = I_phase_coef32;
    Q_phase_coef = Q_phase_coef32;
  }
   else if(currentFrequency == 64)
  {
    I_offset = I_offset64;
    Q_offset = Q_offset64;
    I_coef = I_coef64;
    Q_coef = Q_coef64;
    I_phase_coef = I_phase_coef64;
    Q_phase_coef = Q_phase_coef64;
  }
  else if(currentFrequency == 128)
  {
    I_offset = I_offset128;
    Q_offset = Q_offset128;
    I_coef = I_coef128;
    Q_coef = Q_coef128;
    I_phase_coef = I_phase_coef128;
    Q_phase_coef = Q_phase_coef128;
  }
   else if(currentFrequency == 256)
  {
    I_offset = I_offset256;
    Q_offset = Q_offset256;
    I_coef = I_coef256;
    Q_coef = Q_coef256;
    I_phase_coef = I_phase_coef256;
    Q_phase_coef = Q_phase_coef256;
  }
   else if(currentFrequency == 512)
  {
    I_offset = I_offset512;
    Q_offset = Q_offset512;
    I_coef = I_coef512;
    Q_coef = Q_coef512;
    I_phase_coef = I_phase_coef512;
    Q_phase_coef = Q_phase_coef512;
  }
  else{

  }
  //**********************************************

  // uint8_t numSamples= ( readMaxRegister(FIFO_COUNTER_2)); //read num of samples avaliable
  // //Serial.println(readMaxRegister(FIFO_COUNTER_2),HEX);
  // if(numSamples == 0){
  //   writeMaxRegister(FIFO_CONFIG_2,0x1E);
  // }
  uint8_t numSamples= 2;
  adcValue_I = 0;
  adcValue_Q = 0;
  //numSamples = 24; //*3, each sample is 3 bytes
  uint16_t samplesToRead = numSamples*3;//*3, each sample is 3 bytes
  // uint8_t regReadBuff[samplesToRead]; //set an empty array to hold num of samples*3

  FIFORead(FIFO_DATA_REGISTER, regReadBuff,samplesToRead); //call FIFOread with the buffer and sample#

  // Serial.print("numSamples =");
  // Serial.println(numSamples);
  for (int i = 0; i <samplesToRead; i+=6){
    long combined1 = ((uint32_t)regReadBuff[i] << 16) | ((uint32_t)regReadBuff[i+1] << 8) | (uint32_t)regReadBuff[i+2];
    long combined2 = ((uint32_t)regReadBuff[i+3] << 16) | ((uint32_t)regReadBuff[i+4] << 8) | (uint32_t)regReadBuff[i+5];
  //  Serial.print(combined1);Serial.print(",1,");
   // Serial.print(combined2);Serial.println(",2,");
    // Serial.print(Load_mag);Serial.print(",");
    // Serial.print(Load_angle);Serial.print(",");
    int32_t combined3 = regReadBuff[i] << 28 | regReadBuff[i+1] << 20 | regReadBuff[i+2] <<12; //is 20 bit data in 24 bit word, put in a 32 bit signed data type. left shift to remove marker, right shift to preserve sign
    combined3 = combined3 >>12;
    int32_t combined4 = regReadBuff[i+3] << 28 | regReadBuff[i+4] << 20 | regReadBuff[i+5] <<12;
    combined4 = combined4 >>12;
    //Serial.print(combined3);Serial.print(",3,");
    // Serial.print(combined4);Serial.println(",4,");
    if ((combined1 & 0x100000) ==0x100000) { //check marker tag
      adcValue_I = combined3; 
      adcValue_Q = combined4;
    }
    else{
      adcValue_I = combined4; 
      adcValue_Q = combined3;
    }
    // Serial.print(combined3);Serial.print(",");
    // Serial.println(combined4);  
     
    // Z_I = adcValue_I/(exponential * 10 * 2 / 3.14158 * stimCurrent); //equation from datasheet pg 38 
    // Z_Q = adcValue_Q/(exponential * 10 * 2 / 3.14158 * stimCurrent);//Zbioz = ADC_COUNT x Vref/((2^19)xBIOZ_GAIN x ImagnitudeAPK)

   //STEP 1  Get I and Q offsets
    //STEP 2 Subtract offsets from the load impedances
     I_load_offset  = adcValue_I - I_offset;//*************************I_load_offset = adcValue_I - I_offset;//*************************
     Q_load_offset  = adcValue_Q - Q_offset;//****************Q_load_offset  = adcValue_Q - Q_offset;
    //STEP 3 Apply I and Q coefficients to correct magnitude and phase delay of each channel
     I_cal_real = (I_load_offset/I_coef)*cos(I_phase_coef*3.14159/180);
     I_cal_imag = (I_load_offset/I_coef)*sin(I_phase_coef*3.14159/180);
     Q_cal_real = (Q_load_offset/Q_coef)*sin(Q_phase_coef*3.14159/180);
     Q_cal_imag = (Q_load_offset/Q_coef)*cos(Q_phase_coef*3.14159/180);
    //STEP 4 Calculate the corrected load impedance:
     Load_real = I_cal_real - Q_cal_real; // calibrated resistance
     Load_imag = (I_cal_imag + Q_cal_imag); // // calibrated reactance
     //Load_imag = Load_imag*120; // ***********************************
     Load_mag = sq(Load_real) + sq(Load_imag);
     Load_mag = sqrt(Load_mag); // magnitude of impedance
     Load_angle = atan(Load_imag/Load_real)*180/3.14159; //phase angle
     //edema index calculations Deurenburg method
     if(mode == 2){
     if(currentFrequency == 8)
     {
      Z8 = Load_mag;
     }
     else if (currentFrequency == 128)
     {
      Z128 = Load_mag;
     }
     else{}
    TBW = 6.69 + ((height*height)/Z128) + 0.17065*weight - 0.11*age +2.66*sex;
    ECW = 2.53 + ((0.18903*height*height)/Z8) + 0.06753*weight- 0.02*age;
    EI = ECW/TBW;
     }
    // Done Applying calibration Coeffiecients!!! :D
    //Serial.print(Load_real);Serial.print(",");
    // Serial.print(Load_imag);Serial.print(",");
    // Serial.print(Load_mag);Serial.print(",");
    // Serial.println(Load_angle);
     
    // Serial.print(adcValue_I);Serial.print(",");
    // Serial.print(adcValue_Q);Serial.print(",");
   //  Serial.print(Z_I);Serial.print(",");
    // Serial.println(Z_Q);
    // if(debug ==1){
    //   Serial.print(adcValue_I,HEX);Serial.print(",");
    //   Serial.println(adcValue_Q,HEX);
    // }
  } 

  if(clearFIFOafterRead ==1){
    writeMaxRegister(FIFO_CONFIG_2,0x1E); //flush FIFO
  }
  //
}//    return bioz_data;

void manualBioZconfig(uint16_t MDIV,uint8_t KDIV,uint8_t NDIV,uint8_t DAC_OSR,uint8_t ADC_OSR,uint8_t clk) {
  /* note: use 1 for NDIV = 1024 and clk = 32.768, use 0 for NDIV = 512/clk = 32000 */ 
  uint8_t MDIV_MSB = MDIV >>14; //2 MSB
  KDIV = log(KDIV)/log(2);

  uint8_t PLLconfig1 = ((MDIV_MSB << 7) | (NDIV <<5) | (KDIV <<1) | 1);
  uint8_t PLLconfig2 = MDIV;
  uint8_t BioZconfig = (DAC_OSR <<7) | (ADC_OSR << 5) |0x7;
  uint8_t clkConfig = clk << 5;

  writeMaxRegister(PLL_CONFIG_1,PLLconfig1);
  writeMaxRegister(PLL_CONFIG_2,PLLconfig2);
  writeMaxRegister(BIOZ_CONFIG_1,BioZconfig);
  writeMaxRegister(PLL_CONFIG_4,clkConfig);
}

void manual400SPSConfig(uint16_t freq) { // samples per second SPS

  if (freq == 65){
  writeMaxRegister(PLL_CONFIG_1,0x41);
  writeMaxRegister(PLL_CONFIG_2,0xFF);
  writeMaxRegister(BIOZ_CONFIG_1,0xDF); //512
  // writeMaxRegister(BIOZ_CONFIG_1,0xEF); //128
  writeMaxRegister(BIOZ_CONFIG_2,0x30);
  writeMaxRegister(BIOZ_CONFIG_3,0x38);
  writeMaxRegister(PLL_CONFIG_4,0x20);
  }


  else if (freq == 51){
  writeMaxRegister(PLL_CONFIG_1,0xE7);
  writeMaxRegister(PLL_CONFIG_2,0x1F);
  writeMaxRegister(BIOZ_CONFIG_1,0x5F);
  writeMaxRegister(PLL_CONFIG_4,0x20);
  }

  else if (freq == 25){
  writeMaxRegister(PLL_CONFIG_1,0xE7);
  writeMaxRegister(PLL_CONFIG_2,0x1F);
  writeMaxRegister(BIOZ_CONFIG_1,0x9F);
  writeMaxRegister(PLL_CONFIG_4,0x20);
  }

  else if (freq == 102){
  writeMaxRegister(PLL_CONFIG_1,0xE7);
  writeMaxRegister(PLL_CONFIG_2,0x1F);
  writeMaxRegister(BIOZ_CONFIG_1,0x1F);
  writeMaxRegister(PLL_CONFIG_4,0x20);
  }

  else if (freq == 204){
  writeMaxRegister(PLL_CONFIG_1,0xE1);
  writeMaxRegister(PLL_CONFIG_2,0x1F);
  writeMaxRegister(BIOZ_CONFIG_1,0x9F);
  writeMaxRegister(PLL_CONFIG_4,0x20);
  }

  else if (freq == 409){
  writeMaxRegister(PLL_CONFIG_1,0xE1);
  writeMaxRegister(PLL_CONFIG_2,0x1F);
  writeMaxRegister(BIOZ_CONFIG_1,0x5F);
  writeMaxRegister(PLL_CONFIG_4,0x20);
  }
  else if (freq == 820){
  writeMaxRegister(PLL_CONFIG_1,0xE1);
  writeMaxRegister(PLL_CONFIG_2,0x1F);
  writeMaxRegister(BIOZ_CONFIG_1,0x1F);
  writeMaxRegister(PLL_CONFIG_4,0x20);
  }

}

uint16_t calculateMDIV(uint32_t pll_clk, uint32_t ref_clk) {
  return (round((pll_clk + ref_clk - 1) / static_cast<double>(ref_clk) - 1));
}

// Function to calculate the NDIV value based on pll_clk
uint8_t calculateNDIV(uint32_t pll_clk) {
  if((pll_clk / 512) >= 36375){
    return 0;
  }
  else {
  return 1;
  }
}

// Function to configure BioZ timing parameters
void configureBioZTiming(uint32_t target_stimulus_freq) {
  // Calculate PLL_CLK based on target stimulus frequency
  uint32_t pll_clk = target_stimulus_freq * 256;
  uint16_t mdiv = calculateMDIV(pll_clk, 32768);
  uint8_t ndiv = calculateNDIV(pll_clk);
  uint8_t kdiv = 0;
  uint16_t bioz_dac_osr = 1;
  uint32_t bioz_adc_clk;
  bioz_adc_clk = pll_clk/ndiv;
  
  if (target_stimulus_freq<54668){
    bioz_dac_osr = 256;
    pll_clk = target_stimulus_freq*bioz_dac_osr*1;
    if((pll_clk / kdiv) > 28000000){
      while ((pll_clk / kdiv) > 28000000) {
        kdiv <<= 1;
      }
    }
    else{
      while ((pll_clk / kdiv) < 14000000) {
        kdiv >>= 1;
      }
    }
    pll_clk = target_stimulus_freq*bioz_dac_osr*kdiv;
    mdiv = calculateMDIV(pll_clk, 32768);
    ndiv = calculateNDIV(pll_clk);
    kdiv = log(kdiv)/log(2);
  }
  else{
    kdiv = 1;
    //pll_clk = target_stimulus_freq*1;
    bioz_dac_osr = 32;
    if((target_stimulus_freq* bioz_dac_osr) > 28000000){ 
      while ((target_stimulus_freq * bioz_dac_osr) > 28000000) {
        bioz_dac_osr >>= 1;
        Serial.println("2");
      }
    }
    else if((target_stimulus_freq* bioz_dac_osr) < 14000000){
      while ((target_stimulus_freq* bioz_dac_osr) < 14000000) {
        bioz_dac_osr <<= 1;
        Serial.println("3");
        Serial.println(bioz_dac_osr);
      }
    }
    
    pll_clk = target_stimulus_freq*bioz_dac_osr*kdiv;
    mdiv = calculateMDIV(pll_clk, 32768);
    ndiv = calculateNDIV(pll_clk);
    kdiv = 0x00;
  }
  
  /*Serial.println("mdiv: ");
  Serial.println(mdiv);
  Serial.println("kdiv: ");
  Serial.println(kdiv);
  Serial.println("pll_clk: ");
  Serial.println(pll_clk);
  Serial.println("ndiv: ");
  Serial.println(ndiv);*/
  // Set the registers
  uint16_t mdivUP = mdiv >> 8;
  writeMaxRegister(PLL_CONFIG_1, ((mdivUP << 6) | (ndiv << 5) | (kdiv << 4) | 1));
  //  writeMaxRegister(PLL_CONFIG_1,0x52);
  writeMaxRegister(PLL_CONFIG_2, mdiv & 0xFF);
  writeMaxRegister(PLL_CONFIG_3, 0x01);
  writeMaxRegister(PLL_CONFIG_4, 0x20);  // Additional PLL configuration

  //  writeMaxRegister(BIOZ_CONFIG_2, (bioz_dac_osr << 6));
  Serial.println("3");
  // Calculate C_BIOZ
  uint16_t c_bioz = (ndiv * 8 * bioz_dac_osr) / 256;

  // Set BIOZ_ADC_OSR so that C is an integer
  uint8_t bioz_adc_osr = 1;
  while (((ndiv * bioz_adc_osr * bioz_dac_osr) % 256) != 0) {
    bioz_adc_osr++;
  }
  if(bioz_adc_osr!=1){
   bioz_adc_osr= log(bioz_adc_osr)/log(2);
  }
  
  Serial.println("biozDacosr: ");
  Serial.println(bioz_dac_osr);
  Serial.println("biozadcosr: ");
  Serial.println(bioz_adc_osr);
  writeMaxRegister(BIOZ_CONFIG_1, (bioz_dac_osr << 6) | (bioz_adc_osr << 3) | 0x7);

  writeMaxRegister(BIOZ_CONFIG_2, 0x00);
  Serial.println("4");  
  // Set BIOZ_CH_FSEL based on target stimulus frequency
  uint8_t bioz_ch_fsel = (target_stimulus_freq == (32000 / 8)) ? 0x80 : 0x00;
  writeMaxRegister(BIOZ_CONFIG_6, bioz_ch_fsel);

  // Set BIOZ_INA_CHOP_EN based on target stimulus frequency
  uint8_t bioz_ina_chop_en = (target_stimulus_freq == (32000 / 2)) ? 0x00 : 0x04;
  writeMaxRegister(BIOZ_CONFIG_7, bioz_ina_chop_en);

  writeMaxRegister(BIOZ_MUX_CONFIG_1, 0x02);
}

void writeMaxRegister(uint8_t regAddress, uint8_t data){
  //Break the data into two 8bit segments
//added for SPI testing
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  digitalWrite(PIN_CS, LOW);  //Must be set to LOW to enable communication
  delayMicroseconds(10);
  SPI.transfer(regAddress); //Send the register address, Bit 21 needs to be 0
  
  SPI.transfer(0x00);  //Set write
  //delayMicroseconds(10);
  SPI.transfer(data); //Send the data
  delayMicroseconds(10);
  
  digitalWrite(PIN_CS, HIGH);  //Must be set to HIGH to disable communication
  SPI.endTransaction();
} //end of writeMaxRegister()

uint8_t readMaxRegister(uint8_t regAddress){
  uint8_t spiReceive = 0;  //Holds the final 16-bit data received

  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  digitalWrite(PIN_CS, LOW);  //Must be set to LOW to enable communication
  delayMicroseconds(10);

  SPI.transfer(regAddress);  //Bits [24:16] to enable a read and pass the register address 
  SPI.transfer(0x80);
  spiReceive= SPI.transfer(0xFF);  //Bits[15:8] to read the first byte in the register
  delayMicroseconds(10);
  digitalWrite(PIN_CS, HIGH);  //Must be set to HIGH to disable communication
  SPI.endTransaction();

  return spiReceive;
} //end of readRegister()