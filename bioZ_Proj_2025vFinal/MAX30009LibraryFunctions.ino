#include "MAX30009.h"


void enablePLL(){
  writeMaxRegister(BIOZ_CONFIG_1,0x04);
}
void resetBoard(){ //this copies the MAX30009 EVKIT setup

//SOFT RESET PROCESS
//***************************************
  writeMaxRegister(SYS_CONFIG_1,0x00);
  writeMaxRegister(PLL_CONFIG_4,0x00);
  writeMaxRegister(BIOZ_CONFIG_1,0x04);
  delay(1);
  writeMaxRegister(SYS_CONFIG_1,0x01);delay(20); //reset

  // writeMaxRegister(SYS_CONFIG_1,0x02); was here originally
  writeMaxRegister(PLL_CONFIG_1,0x45);delay(20);
  writeMaxRegister(PLL_CONFIG_2,0xFF);delay(20);
  writeMaxRegister(PLL_CONFIG_3,0x01);delay(20);
  writeMaxRegister(PLL_CONFIG_4,0x20);delay(20);
//*******************************************************

  writeMaxRegister(BIOZ_CONFIG_1,0x5F);delay(20);
  writeMaxRegister(BIOZ_CONFIG_2,0x20);delay(20); //low pass filter @ ~128 Hz (removes transients)

  writeMaxRegister(BIOZ_CONFIG_3,0x38);delay(20); //  this controls the current drive magnitude. 
  //0x38 is 90.5microA : 0x34 is 4.525 microA  0x30 is 226nA

  writeMaxRegister(BIOZ_CONFIG_4,0x00);delay(20);//03
  writeMaxRegister(BIOZ_CONFIG_5,0x73);delay(20); //F3
  writeMaxRegister(BIOZ_CONFIG_6,0xCF);delay(20);  //0F
  writeMaxRegister(BIOZ_CONFIG_7,0x02);delay(20);
  writeMaxRegister(BIOZ_MUX_CONFIG_1,0x86);delay(20);// this sets internal resistors and or external calibration ports 0x86
  writeMaxRegister(BIOZ_MUX_CONFIG_2,0x01);delay(20);
  writeMaxRegister(BIOZ_MUX_CONFIG_3, 0xEB);delay(20);
  writeMaxRegister(LEAD_BIAS_CONFIG_1,0x07);delay(20);
  writeMaxRegister(INTERRUPT_ENABLE_1,0x00);delay(20);
  writeMaxRegister(FIFO_CONFIG_1,0xFF);delay(20);
  writeMaxRegister(FIFO_CONFIG_2,0x1E);delay(20);
  writeMaxRegister(SYS_CONFIG_1,0x00);delay(20);

}

void readMaxConfig(){
    //    Serial.println("*******************************");
        delay(5);

uint8_t quickReg = readMaxRegister(PLL_CONFIG_1) & 0xA7;
// while(quickReg != 0xA7){
//   writeMaxRegister(PLL_CONFIG_1,0xA7); //wait at least 6 ms after enabling BG to enable PLL
//   quickReg = readMaxRegister(PLL_CONFIG_1) & 0xA7;
// }

    //    Serial.print("PLL_CONFIG_1: 0x");
    //    Serial.println(quickReg,HEX);
writeMaxRegister(PLL_CONFIG_2,0x71);

quickReg = readMaxRegister(PLL_CONFIG_2) & 0x71;
// while(quickReg != 0x71){
//   writeMaxRegister(PLL_CONFIG_2,0x71); //wait at least 6 ms after enabling BG to enable PLL
//   quickReg = readMaxRegister(PLL_CONFIG_2) & 0x71;
// }
     //   Serial.print("PLL_CONFIG_2: 0x");
    //    Serial.println(quickReg,HEX);
writeMaxRegister(PLL_CONFIG_3,0x01);

quickReg = readMaxRegister(PLL_CONFIG_3) & 0x01;
// while(quickReg != 0x01){
//   writeMaxRegister(PLL_CONFIG_3,0x01); //wait at least 6 ms after enabling BG to enable PLL
//   quickReg = readMaxRegister(PLL_CONFIG_3) & 0x01;
// }
  //      Serial.print("PLL_CONFIG_3: 0x");
    //    Serial.println(quickReg,HEX);
writeMaxRegister(PLL_CONFIG_4,0x20);

quickReg = readMaxRegister(PLL_CONFIG_4) & 0x20;
// while(quickReg != 0x20){
//   writeMaxRegister(PLL_CONFIG_4,0x20); //wait at least 6 ms after enabling BG to enable PLL
//   quickReg = readMaxRegister(PLL_CONFIG_4) & 0x20;
// }

   //     Serial.print("PLL_CONFIG_1: 0x");
        quickReg = readMaxRegister(PLL_CONFIG_1) & 0xFF;
   //     Serial.println(quickReg,HEX);

  //      Serial.print("PLL_CONFIG_2: 0x");
       quickReg = readMaxRegister(PLL_CONFIG_2);
  //      Serial.println(quickReg,HEX);
  //      Serial.print("PLL_CONFIG_3: 0x");
          quickReg = readMaxRegister(PLL_CONFIG_3);
   //     Serial.println(quickReg,HEX);
   //     Serial.print("PLL_CONFIG_4: 0x");
          quickReg = readMaxRegister(PLL_CONFIG_4);
   //     Serial.println(quickReg,HEX);
      
   //     Serial.print("BIOZ_CONFIG_1: 0x");
          quickReg = readMaxRegister(BIOZ_CONFIG_1);
    //    Serial.println(quickReg,HEX);
   //     Serial.print("BIOZ_CONFIG_2: 0x");
       quickReg = readMaxRegister(BIOZ_CONFIG_2);
   //     Serial.println(quickReg,HEX);
   //     Serial.print("BIOZ_CONFIG_3: 0x");
        quickReg = readMaxRegister(BIOZ_CONFIG_3);
    //    Serial.println(quickReg,HEX);
    //    Serial.print("BIOZ_CONFIG_4: 0x");
        quickReg = readMaxRegister(BIOZ_CONFIG_4);
    //    Serial.println(quickReg,HEX);
    //    Serial.print("BIOZ_CONFIG_5: 0x");
        quickReg = readMaxRegister(BIOZ_CONFIG_5);
    //    Serial.println(quickReg,HEX);
    //    Serial.print("BIOZ_CONFIG_6: 0x");
        quickReg = readMaxRegister(BIOZ_CONFIG_6);
    //    Serial.println(quickReg,HEX);
      
    /*    Serial.print("BIOZ_MUX_CONFIG_1: 0x");
        Serial.println(readMaxRegister(BIOZ_MUX_CONFIG_1), HEX);
        Serial.print("BIOZ_MUX_CONFIG_2: 0x");
        Serial.println(readMaxRegister(BIOZ_MUX_CONFIG_2), HEX);
        Serial.print("BIOZ_MUX_CONFIG_3: 0x");
        Serial.println(readMaxRegister(BIOZ_MUX_CONFIG_3), HEX);
        Serial.print("BIOZ_MUX_CONFIG_4: 0x");
        Serial.println(readMaxRegister(BIOZ_MUX_CONFIG_4), HEX);
        
      delay(5);
      Serial.print("PART_ID: 0x");
        Serial.println(readMaxRegister(PART_ID), HEX);
        Serial.println("*******************************");*/
} //end of readConfig()
