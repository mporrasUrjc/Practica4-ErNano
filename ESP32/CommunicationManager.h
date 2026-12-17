// Guardas de inclusion: evitan que el compilador incluya este archivo mas de una vez
#ifndef COMMUNICATION_MANAGER_H
#define COMMUNICATION_MANAGER_H

#include <Arduino.h>
#include <WiFi.h>
#include <Adafruit_MQTT.h>
#include <Adafruit_MQTT_Client.h>

// Pines GPIO asignados a UART2 hacia el Arduino UNO
#define RXD2 33     // Recepcion en ESP32 (conectado a TX del Arduino UNO)
#define TXD2 4      // Transmision desde ESP32 (conectado a RX del Arduino UNO)

// Tipos de red WiFi soportados
enum ConnectionType {
  PERSONAL,
  EDUROAM
};

// Clase que encapsula la UART hacia el Arduino UNO y la comunicacion WiFi + MQTT
class CommunicationManager {
  public:
    CommunicationManager();                                 // Constructor: enlaza MQTT y reinicia estado RX
    void beginSerial(unsigned long baudRate);               // Abre Serial (USB) y Serial2 (UART UNO)
    bool connectToWifi(ConnectionType type);                // Conecta a la red WiFi seleccionada
    bool connectToMQTT();                                   // Conecta al broker MQTT configurado
    void sendReady();                                       // Envia la confirmacion READY por Serial2
    bool receiveEvent(char* message, size_t messageSize);   // Lee una linea completa de Serial2 sin bloquear
    bool publishEvent(const char* message);                 // Publica un evento en el topic MQTT

  private:
    // Estado y buffer de recepcion UART desde Arduino UNO
    char rxBuffer[256];   // Buffer interno para ensamblar lineas entrantes
    size_t rxIndex;       // Indice actual de escritura en rxBuffer
    bool rxOverflow;      // Bandera activa si una linea supera sizeof(rxBuffer) - 1

    // Objetos de cliente de red y MQTT
    WiFiClient wifiClient;            // Transporte TCP sobre WiFi
    Adafruit_MQTT_Client mqtt;        // Cliente MQTT sobre wifiClient
    Adafruit_MQTT_Publish publisher;  // Publicador asociado al topic de destino
};

#endif