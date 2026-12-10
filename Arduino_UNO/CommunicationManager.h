#ifndef COMMUNICATION_MANAGER_H
#define COMMUNICATION_MANAGER_H

#include <Arduino.h>
#include <ArduinoJson.h>
#include <string.h>
#include "Configuracion.h"
#include "UARTMessage.h"

// Clase encargada de serializar los eventos a JSON por puerto serie y gestionar el handshake inicial (HELLO / READY) con el ESP32
class CommunicationManager {
  public:
    // Constructor: inicializa el indice del buffer de recepcion a 0
    CommunicationManager() : rxIndex(0) {}

    // Abre el puerto serie hardware (conectado al ESP32 cuando el switch S1 esta en "CAM")
    void begin(unsigned long baudRate) {
      Serial.begin(baudRate);
      rxIndex = 0;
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
    bool checkReady() {
      bool listo = false;

      while (Serial.available() > 0 && !listo) {
        char c = (char)Serial.read();

        // Ignora retornos de carro ('\r') enviados por println o monitores serie
        if (c != '\r') {
          if (c == '\n') {
            rxBuf[rxIndex] = '\0';                // Termina la cadena estilo C
            rxIndex = 0;                          // Reinicia el indice para la siguiente linea
            if (strcmp(rxBuf, "READY") == 0) {
              listo = true;                       // El ESP32 confirma WiFi + MQTT listos
            }
          } else if (rxIndex < sizeof(rxBuf) - 1) {
            // Acumula el caracter si queda espacio en el buffer
            rxBuf[rxIndex++] = c;
          } else {
            // Si llega ruido o una linea demasiado larga, descarta y reinicia para evitar desbordamiento
            rxIndex = 0;
          }
        }
      }

      return listo;
    }

  private:
    char rxBuf[16];     // Buffer temporal para comandos entrantes desde el ESP32
    uint8_t rxIndex;    // Posicion actual de escritura en rxBuf
};

#endif