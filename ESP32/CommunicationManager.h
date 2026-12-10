#ifndef COMMUNICATION_MANAGER_H
#define COMMUNICATION_MANAGER_H

#include <Arduino.h>
#include <WiFi.h>
#include <Adafruit_MQTT.h>
#include <Adafruit_MQTT_Client.h>

// Pines UART2 del modulo AI Thinker ESP32-CAM hacia Arduino UNO
#define RXD2 33
#define TXD2 4

enum ConnectionType {
  PERSONAL,
  EDUROAM
};

class CommunicationManager {
  public:
    CommunicationManager();
    void beginSerial(unsigned long baudRate);
    bool connectToWifi(ConnectionType type);
    bool connectToMQTT();
    bool ensureConnections(ConnectionType type);
    void sendReady();
    bool receiveEvent(char* message, size_t messageSize);
    bool publishEvent(const char* message);
    void keepAlive();

  private:
    // Comunicacion UART con Arduino
    char rxBuffer[256];
    size_t rxIndex;
    bool rxOverflow;

    // Cliente WiFi y MQTT
    WiFiClient wifiClient;
    Adafruit_MQTT_Client mqtt;
    Adafruit_MQTT_Publish publisher;
};

#endif