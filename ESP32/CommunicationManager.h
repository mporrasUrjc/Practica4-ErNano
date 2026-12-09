#ifndef COMMUNICATION_MANAGER_H
#define COMMUNICATION_MANAGER_H

#include <WiFi.h>
#include <Adafruit_MQTT.h>
#include <Adafruit_MQTT_Client.h>

enum ConnectionType {
  PERSONAL,
  EDUROAM
};
class CommunicationManager {
  public:
    CommunicationManager();
    void beginSerial(unsigned long baudRate);
    bool connectToWifi(ConnectionType type);
    bool receiveEvent(char* message, size_t messageSize);
    bool connectToMQTT();
    bool publishEvent(const char* message);
  
  private:
    // Comunicacion UART
    char rxBuffer[256];
    size_t rxIndex;
    bool rxOverflow;

    // MQTT
    WiFiClient wifiClient;
    Adafruit_MQTT_Client mqtt;
    Adafruit_MQTT_Publish publisher;

};

#endif