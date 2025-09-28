#ifndef BLE_MANAGER_H
#define BLE_MANAGER_H

#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <Arduino.h>

#define SERVICE_UUID "12345678-1234-1234-1234-1234567890ab"
#define CHARACTERISTIC_UUID "87654321-4321-4321-4321-abcdef123456"

class BLEManager {
public:
    BLEManager();
    void begin();
    void update(const String &data);

private:
    class MyServerCallbacks : public BLEServerCallbacks {
        void onConnect(BLEServer *pServer);
        void onDisconnect(BLEServer *pServer);
    };
    BLECharacteristic *pCharacteristic;
};

#endif  // BLE_MANAGER_H
