#ifndef COMMUNICATION_MANAGER_H
#define COMMUNICATION_MANAGER_H

#include <Arduino.h>
#include <stdio.h>
#include <string.h>
#include <math.h>

#include "Configuration.h"
#include "UARTMessage.h"

// Clase encargada de serializar los eventos a JSON por puerto serie y gestionar el handshake inicial (HELLO / READY) con el ESP32
class CommunicationManager {
  public:
    // Constructor: inicializa el indice del buffer de recepcion a 0
    CommunicationManager() : rxIndex(0) {}

    // Abre el puerto serie hardware (conectado al ESP32 cuando el switch S1 esta en "CAM")
    void begin() {
      rxIndex = 0;
      rxOverflow = false;
    }

    // Construye y envia el JSON terminado en '\n'
    
    
    void sendEvent(const UARTMessage& message) {

    Serial.print(F("{\"team_name\":\""));
    Serial.print(F(TEAM_NAME));

    Serial.print(F("\",\"id\":\""));
    Serial.print(F(TEAM_ID));

    Serial.print(F("\",\"action\":\""));

    switch (message.action) {

        case START_LAP:
            Serial.print(F("START_LAP"));
            break;

        case END_LAP:
            Serial.print(F("END_LAP"));
            break;

        case OBSTACLE_DETECTED:
            Serial.print(F("OBSTACLE_DETECTED"));
            break;

        case LINE_LOST:
            Serial.print(F("LINE_LOST"));
            break;

        case PING:
            Serial.print(F("PING"));
            break;

        case INIT_LINE_SEARCH:
            Serial.print(F("INIT_LINE_SEARCH"));
            break;

        case STOP_LINE_SEARCH:
            Serial.print(F("STOP_LINE_SEARCH"));
            break;

        case LINE_FOUND:
            Serial.print(F("LINE_FOUND"));
            break;

        case VISIBLE_LINE:
            Serial.print(F("VISIBLE_LINE"));
            break;

        default:
            return;
    }

    Serial.print(F("\""));

    switch (message.action) {

        case END_LAP:
        case PING:
            Serial.print(F(",\"time\":"));
            Serial.print(message.time);
            break;

        case OBSTACLE_DETECTED:
            Serial.print(F(",\"distance\":"));
            Serial.print(message.distance);
            break;

        case VISIBLE_LINE:
            Serial.print(F(",\"value\":"));
            Serial.print(message.value, 2);
            break;

        default:
            break;
    }

    Serial.println(F("}"));
}

    // Solicita confirmacion al ESP32 mientras espera WiFi + MQTT
    void sendHello() {
      Serial.println(F("HELLO"));
    }

    // Devuelve true cuando recibe "READY\n" del ESP32
    // Lectura no bloqueante caracter a caracter para no detener el planificador de FreeRTOS
  
    bool receiveMessage(char* message, size_t messageSize) {
      while (Serial.available() > 0) {
        char c = (char)Serial.read();

        if (c == '\r') {
          continue;
        }

        if (c == '\n') {
          if (rxOverflow) {
            rxIndex = 0;
            rxOverflow = false;
            return false;
          }

          if (rxIndex == 0) {
            continue;
          }

          if (rxIndex >= messageSize) {
            rxIndex = 0;
            return false;
          }

          memcpy(message, rxBuffer, rxIndex);
          message[rxIndex] = '\0';
          rxIndex = 0;
          return true;
        }

        if (rxOverflow) {
          continue;
        }

        if (rxIndex >= sizeof(rxBuffer) - 1) {
          rxOverflow = true;
          continue;
        }

        rxBuffer[rxIndex++] = c;
      }
      return false;
    }
    

  private:
    char rxBuffer[UART_BUFFER_SIZE];
    size_t rxIndex = 0;
    bool rxOverflow = false;
};

#endif