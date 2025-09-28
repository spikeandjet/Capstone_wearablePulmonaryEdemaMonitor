#include "BLEManager.h"

BLEManager::BLEManager() : pCharacteristic(nullptr) {}

void BLEManager::begin() {
    BLEDevice::init("ESP32-C6 BLE Server");
    BLEServer *pServer = BLEDevice::createServer();
    pServer->setCallbacks(new MyServerCallbacks());

    BLEService *pService = pServer->createService(SERVICE_UUID);
    pCharacteristic = pService->createCharacteristic(
        CHARACTERISTIC_UUID, BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
    pCharacteristic->addDescriptor(new BLE2902());
    pService->start();

    pServer->getAdvertising()->start();
    Serial.println("BLE Server is advertising...");
}

void BLEManager::update(const String &data) {
    pCharacteristic->setValue(data.c_str());
    pCharacteristic->notify();
}

void BLEManager::MyServerCallbacks::onConnect(BLEServer *pServer) {
    Serial.println("Client connected!");
}

void BLEManager::MyServerCallbacks::onDisconnect(BLEServer *pServer) {
    Serial.println("Client disconnected!");
    pServer->startAdvertising();
}
