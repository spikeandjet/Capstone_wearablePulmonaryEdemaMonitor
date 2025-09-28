#ifndef ACCELEROMETER_H
#define ACCELEROMETER_H

// https://github.com/kriswiner/BMX-055 - library used for this device
#include <Wire.h>
#include <Arduino.h>

// BMX055 I2C addresses
#define BMX055_ACCEL_ADDR 0x18
#define BMX055_GYRO_ADDR 0x68
#define BMX055_ACCEL_PWR_CTRL_REG_ADDR 0x11
#define BMX055_GYRO_PWR_CTRL_REG_ADDR 0x11

// Accelerometer data registers
#define BMX055_ACCEL_X_LSB 0x02
#define BMX055_ACCEL_Y_LSB 0x04
#define BMX055_ACCEL_Z_LSB 0x06
#define ACCEL_SENSITIVITY 0.00098

// Gyroscope data registers
#define BMX055_GYRO_X_LSB 0x02
#define BMX055_GYRO_Y_LSB 0x04
#define BMX055_GYRO_Z_LSB 0x06
#define BMX055_TEMP_REG_ADDR 0x08  // Temperature register in Gyroscope

#define I2C_SDA 20  // SDA pin
#define I2C_SCL 19  // SCL pin
#define GYRO_SENSITIVITY 16.4 // Gyroscope sensitivity


class Accelerometer {
public:
    //Accelerometer();
    void begin();
    bool readGyroData(int16_t *gx, int16_t *gy, int16_t *gz);
    bool readAccelData(float *ax, float *ay, float *az);
    bool readTemperature(int8_t *temp);
    String getPosture(float pitch, float roll);

private:

    void writeRegister(uint8_t deviceAddr, uint8_t regAddr, uint8_t data);
    bool readRegister(uint8_t deviceAddr, uint8_t regAddr, uint8_t *buffer, size_t len);

};

#endif  // ACCELEROMETER_H
