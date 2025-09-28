// MAX30003.h
#ifndef MAX30003_H
#define MAX30003_H

#include <Arduino.h>

//SPI pin defs
#define BB_MOSI  6
#define BB_MISO  5
#define BB_SCLK  7
#define BB_CS    8

// SPI command bits
#define WREG     0x00
#define RREG     0x01

// Register addresses
#define SW_RST    0x08
#define SYNCH     0x09
#define CNFG_GEN  0x10
#define CNFG_CAL  0x12
#define CNFG_EMUX 0x14
#define CNFG_ECG  0x15
#define ECG_FIFO  0x21
#define RTOR      0x25
#define INFO      0x0F
//#define CNFG_RTOR1  0x20
#define CNFG_RTOR1 0x1D

class MAX30003 {
public:
    // Raw ECG sample (24-bit signed)
    int32_t ecgdata;

    // Built-in heart-rate & R-R interval
    unsigned int heartRate;    // BPM
    unsigned int RRinterval;   // ms

    MAX30003(int cs_pin = BB_CS);
    void begin();

    // Read one raw ECG sample
    void getEcgSamples();

    // Read RTOR → heartRate, RRinterval
    void getHRandRR();

private:
    int _cs_pin;
    void setupBitBangSPI();
    uint8_t bitBangTransfer(uint8_t dataOut);
    void regWrite(uint8_t reg, uint32_t data);
    void regRead(uint8_t reg, uint8_t *buff);
};
#endif // MAX30003_H
