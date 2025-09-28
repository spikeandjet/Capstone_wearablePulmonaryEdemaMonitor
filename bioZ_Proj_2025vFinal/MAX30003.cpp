#include "MAX30003.h"

// Constructor
MAX30003::MAX30003(int cs_pin) {
  _cs_pin = cs_pin;
}

// Initialize
void MAX30003::begin() {
  setupBitBangSPI();
  // Soft reset
  regWrite(SW_RST, 0x000000);
  delay(100);
  // Standard config sequence
  regWrite(CNFG_GEN,  0x080004);  // Lead-off detection disabled
  regWrite(CNFG_CAL,  0x000000);  // Calibration disabled
  regWrite(CNFG_EMUX, 0x000000);  // Connect ECG leads, disconnect calibration
  regWrite(CNFG_ECG, 0x405000);  // 128 sps, DLPF and DHPF enabled
  regWrite(CNFG_RTOR1, 0x3FC600);
  // Enable R-to-R detection (assuming CNFG_RTOR1 is at address 0x24)
  //regWrite(0x24, 0x000001);  // Set en_rtor = 1
  
  // Manage interrupts (optional, but keep as is for now)
 // regWrite(0x04, 0x000001);  // MNGR_INT: set CLR_RRINT = 01

  // Synch to start
  regWrite(SYNCH,     0x000000);
}

// Setup GPIOs for SPI
void MAX30003::setupBitBangSPI() {
  pinMode(BB_MOSI, OUTPUT);
  pinMode(BB_MISO, INPUT);
  pinMode(BB_SCLK, OUTPUT);
  pinMode(_cs_pin, OUTPUT);
  digitalWrite(_cs_pin, HIGH);
  digitalWrite(BB_SCLK, LOW);
}

uint8_t MAX30003::bitBangTransfer(uint8_t dataOut) {
  uint8_t dataIn = 0;
  for (int i = 7; i >= 0; i--) {
    digitalWrite(BB_MOSI, (dataOut >> i) & 1);
    digitalWrite(BB_SCLK, HIGH);
    delayMicroseconds(2);
    dataIn = (dataIn << 1) | digitalRead(BB_MISO);
    digitalWrite(BB_SCLK, LOW);
    delayMicroseconds(2);
  }
  return dataIn;
}

// Write 24-bit register
void MAX30003::regWrite(uint8_t reg, uint32_t data) {
  uint8_t cmd = (reg << 1) | WREG;
  digitalWrite(_cs_pin, LOW); delayMicroseconds(2);
    bitBangTransfer(cmd);
    bitBangTransfer((data >> 16) & 0xFF);
    bitBangTransfer((data >>  8) & 0xFF);
    bitBangTransfer(data & 0xFF);
  delayMicroseconds(2); digitalWrite(_cs_pin, HIGH);
}

// Read 3 bytes from a register
void MAX30003::regRead(uint8_t reg, uint8_t *buff) {
  uint8_t cmd = (reg << 1) | RREG;
  digitalWrite(_cs_pin, LOW); delayMicroseconds(2);
    bitBangTransfer(cmd);
    for (int i = 0; i < 3; i++)
      buff[i] = bitBangTransfer(0xFF);
  delayMicroseconds(2); digitalWrite(_cs_pin, HIGH);
}

// Read one ECG sample from FIFO
void MAX30003::getEcgSamples() {
  uint8_t buf[3];
  regRead(ECG_FIFO, buf);
  int32_t raw = ((uint32_t)buf[0] << 16) |
                ((uint32_t)buf[1] <<  8) |
                (uint32_t)buf[2];
  // Sign-extend 24→32 bits
  ecgdata = (raw << 8) >> 8;
}

// Read RTOR register to update heartRate & RRinterval
void MAX30003::getHRandRR() {
  uint8_t buf[3];
  regRead(RTOR, buf);
  uint16_t rtor = ((uint16_t)buf[0] << 8) | buf[1];
  rtor >>= 2;  // per datasheet bottom two bits are fractional :contentReference[oaicite:0]{index=0}
  RRinterval = rtor * 7.8125;          // ms
  heartRate   = 60.0f / (RRinterval / 1000.0f);
}
