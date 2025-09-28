#include "Accelerometer.h"


void Accelerometer::begin() {
    Wire.begin(I2C_SDA, I2C_SCL);
    writeRegister(BMX055_ACCEL_ADDR, BMX055_ACCEL_PWR_CTRL_REG_ADDR, 0x00);
    writeRegister(BMX055_GYRO_ADDR, BMX055_GYRO_PWR_CTRL_REG_ADDR, 0x00);
    delay(100);
}

void Accelerometer::writeRegister(uint8_t deviceAddr, uint8_t regAddr, uint8_t data) {
    Wire.beginTransmission(deviceAddr);
    Wire.write(regAddr);
    Wire.write(data);
    Wire.endTransmission();
}

bool Accelerometer::readRegister(uint8_t deviceAddr, uint8_t regAddr, uint8_t *buffer, size_t len) {
    Wire.beginTransmission(deviceAddr);
    Wire.write(regAddr);
    Wire.endTransmission(false);
    Wire.requestFrom(deviceAddr, len);
    for (size_t i = 0; i < len; i++) {
        buffer[i] = Wire.read();
    }
    return true;
}

bool Accelerometer::readGyroData(int16_t *gx, int16_t *gy, int16_t *gz) {
    uint8_t data[6];
    if (readRegister(BMX055_GYRO_ADDR, BMX055_GYRO_X_LSB, data, 6)) {
        *gx = (int16_t)(data[1] << 8 | data[0]);
        *gy = (int16_t)(data[3] << 8 | data[2]);
        *gz = (int16_t)(data[5] << 8 | data[4]);
        return true;
    }
    return false;
}

bool Accelerometer::readAccelData(float *ax, float *ay, float *az) {
  uint8_t data[6];
  readRegister(BMX055_ACCEL_ADDR, BMX055_ACCEL_X_LSB, data, 6);

  int16_t raw_ax = (int16_t)(data[1] << 8 | data[0]);
  int16_t raw_ay = (int16_t)(data[3] << 8 | data[2]);
  int16_t raw_az = (int16_t)(data[5] << 8 | data[4]);

  *ax = raw_ax * ACCEL_SENSITIVITY;
  *ay = raw_ay * ACCEL_SENSITIVITY;
  *az = raw_az * ACCEL_SENSITIVITY;

  return true;
}

// Function to read temperature data
bool Accelerometer::readTemperature(int8_t *temp) {
  readRegister(BMX055_GYRO_ADDR, BMX055_TEMP_REG_ADDR, (uint8_t *)temp, 1);
  return true;
}

String Accelerometer::getPosture(float pitch, float roll){
    String posture;
     if (abs(roll) > 65 && abs(roll) < 115 ){// && abs(roll) < 100 && abs(roll) > 70) {
      posture = "Standing upright";
    }
     else if (abs(roll) > 150 && abs(roll) < -150) {
    }
      else if (abs(roll) < 65) {
      posture = "Leaning forward";
    }else if (abs(roll) >115 && abs(roll) < 150) {
      posture = "Leaning backward";
    }
     else {
      posture = "laying down";
    }
    return posture;
}
