// Guardas de inclusion: evitan que el compilador incluya este archivo mas de una vez
#ifndef COMMUNICATION_MANAGER_H
#define COMMUNICATION_MANAGER_H

#include <Arduino.h>
#include <string.h>
#include "Configuration.h"
#include "UARTMessage.h"

// Clase encargada de serializar los eventos a JSON por puerto serie y leer/enviar tramas UART con el ESP32
class CommunicationManager {
  public:
    // Constructor: inicializa el indice del buffer de recepcion a 0
    CommunicationManager() : rxIndex(0) {}

    // Reinicia el estado interno del buffer de recepcion UART
    void begin() {
      rxIndex = 0;
      rxOverflow = false;
    }

    // Se construye y envia por Serial el evento en formato JSON compacto terminado en '\n'
    // Se usa la macro F(...) para almacenar las cadenas fijas en memoria Flash y asi ahorrar SRAM
    void sendEvent(const UARTMessage& message) {
      Serial.print(F("{\"team_name\":\""));
      Serial.print(F(TEAM_NAME));

      Serial.print(F("\",\"id\":\""));
      Serial.print(F(TEAM_ID));

      Serial.print(F("\",\"action\":\""));

      // Se serializa el nombre de la accion correspondiente al evento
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

      // Se añade el campo numerico adicional requerido segun el tipo de evento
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

      // Se cierra el objeto JSON y se envia el salto de linea delimitador
      Serial.println(F("}"));
    }

    // Se envia la trama de saludo al ESP32 mientras espera confirmacion de conexion WiFi + MQTT
    void sendHello() {
      Serial.println(F("HELLO"));
    }

    // Se lee de forma no bloqueante los bytes disponibles en Serial hasta completar una linea ('\n')
    // Se devuelve true y se copia la cadena resultante en 'message' cuando recibe una linea valida
    bool receiveMessage(char* message, size_t messageSize) {
      while (Serial.available() > 0) {
        char c = (char)Serial.read();

        // Se ignoran los retornos de carro ('\r')
        if (c == '\r') {
          continue;
        }

        // Al detectar el fin de linea se valida la trama acumulada
        if (c == '\n') {
          // Se descarta la linea completa si se supera el tamaño del buffer interno
          if (rxOverflow) {
            rxIndex = 0;
            rxOverflow = false;
            return false;
          }

          // Se ignoran las lineas vacias
          if (rxIndex == 0) {
            continue;
          }

          // Se evita desbordar el buffer de destino proporcionado por el llamador
          if (rxIndex >= messageSize) {
            rxIndex = 0;
            return false;
          }

          // Se copia la cadena terminada en nulo y se reinicia el buffer para la siguiente trama
          memcpy(message, rxBuffer, rxIndex);
          message[rxIndex] = '\0';
          rxIndex = 0;
          return true;
        }

        // Si la linea actual ya ha desbordado, se ignoran caracteres hasta encontrar '\n'
        if (rxOverflow) {
          continue;
        }

        // Se comprueba si queda espacio en rxBuffer (reservando 1 byte para '\0')
        if (rxIndex >= sizeof(rxBuffer) - 1) {
          rxOverflow = true;
          continue;
        }

        rxBuffer[rxIndex++] = c;
      }
      return false;
    }

  private:
    char rxBuffer[UART_BUFFER_SIZE];    // Buffer interno para acumular tramas entrantes del ESP32
    size_t rxIndex = 0;                 // Posicion actual de escritura en rxBuffer
    bool rxOverflow = false;            // Bandera de desbordamiento de la linea en curso
};

#endif