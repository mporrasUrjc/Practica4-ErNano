#ifndef COMMUNICATION_MANAGER_H
#define COMMUNICATION_MANAGER_H

#include <Arduino.h>
#include <ArduinoJson.h>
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
    void sendEvent(UARTMessage message) {
      // Documento temporal de ArduinoJson v7 (libera su memoria automaticamente al salir de la funcion)
      JsonDocument doc;

      // Parametros fijos del equipo
      // La macro F(...) deja las cadenas en memoria Flash para ahorrar SRAM con FreeRTOS
      doc[F("team_name")] = F(TEAM_NAME);
      doc[F("id")] = F(TEAM_ID);

      // Accion y campo extra segun el evento
      switch (message.action) {
        case START_LAP:
          doc[F("action")] = F("START_LAP");
          break;

        case END_LAP:
          doc[F("action")] = F("END_LAP");
          doc[F("time")] = message.time;                // Tiempo total de vuelta en ms
          break;

        case OBSTACLE_DETECTED:
          doc[F("action")] = F("OBSTACLE_DETECTED");
          doc[F("distance")] = message.distance;        // Distancia medida al obstaculo en cm
          break;

        case LINE_LOST:
          doc[F("action")] = F("LINE_LOST");
          break;

        case PING:
          doc[F("action")] = F("PING");
          doc[F("time")] = message.time;                // Tiempo desde START_LAP en ms
          break;

        case INIT_LINE_SEARCH:
          doc[F("action")] = F("INIT_LINE_SEARCH");
          break;

        case STOP_LINE_SEARCH:
          doc[F("action")] = F("STOP_LINE_SEARCH");
          break;

        case LINE_FOUND:
          doc[F("action")] = F("LINE_FOUND");
          break;

        case VISIBLE_LINE:
          doc[F("action")] = F("VISIBLE_LINE");
          // Redondeo a 2 decimales para el porcentaje de linea visible
          doc[F("value")] = roundf(message.value * 100.0f) / 100.0f;
          break;
      }

      // Escribe el JSON compacto en el puerto serie y cierra la trama con '\n' (delimitador que lee el ESP32)
      serializeJson(doc, Serial);
      Serial.println();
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